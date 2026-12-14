// Coordinate time-aligned sensor callbacks, mission changes, map freezing and reporting.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

// step C: ROS helper libraries for the geometry
#include <image_geometry/pinhole_camera_model.hpp>   // pixel <-> ray, uses CameraInfo
#include <tf2_eigen/tf2_eigen.hpp>                   // TF -> Eigen matrix
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>       // transform a whole PointCloud2
#include <pcl_conversions/pcl_conversions.h>         // PointCloud2 <-> PCL cloud
#include <pcl/filters/voxel_grid.h>                  // thin out the accumulated LiDAR map
#include <pcl/console/print.h>                       // silence PCL's harmless RANSAC messages
#include <opencv2/imgproc.hpp>                       // cv::pointPolygonTest

#include <pv_interfaces/msg/mission_context.hpp>
#include <pv_interfaces/msg/module.hpp>
#include <pv_interfaces/msg/module_map.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <pv_interfaces/srv/freeze_module_map.hpp>
#include <pv_interfaces/msg/thermal_report.hpp>
#include <pv_interfaces/msg/module_measurement.hpp>

#include "pv_perception/module_detector.hpp"
#include "pv_perception/module_localizer.hpp"
#include "pv_perception/module_tracker.hpp"
#include "pv_perception/thermal_evaluator.hpp"

using namespace std::chrono_literals;

class ModuleDetectorNode : public rclcpp::Node
{
public:
  ModuleDetectorNode() : Node("pv_perception")
  {
    // Remember when this node started (ROS time). Used to detect a restart
    // in the middle of a running mission.
    node_start_time_ = this->now();

    // RANSAC sometimes picks 3 points on one LiDAR scan line and just retries;
    // PCL prints a warning each time. Only show real errors.
    pcl::console::setVerbosityLevel(pcl::console::L_ERROR);

    diag_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    diag_timer_ = this->create_wall_timer(1s, [this]() { publishDiagnostics(); });

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/pv/drone/odometry", sensor_qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdometry(msg); });

    rgb_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/pv/camera/rgb/image_raw", sensor_qos,
      [this](const sensor_msgs::msg::Image::SharedPtr msg) { onRgbImage(msg); });

    rgb_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/pv/camera/rgb/camera_info", sensor_qos,
      [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) { onRgbInfo(msg); });

    lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      this->declare_parameter<std::string>("lidar_topic", "/pv/lidar/down/points"),
      sensor_qos,
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { onLidar(msg); });

    // Mission context from Navigation.
    // QoS from docs/ARCHITEKTUR.md: RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1),
    // so we also receive the last context if Navigation published it before we started.
    auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    context_sub_ = this->create_subscription<MissionContext>(
      "/pv/mission/context", latched_qos,
      [this](const MissionContext::SharedPtr msg) { onMissionContext(msg); });

    // Test option: the 16 known modules of house_01 are put into the map, so the freeze
    // and the thermal evaluation can be tested before the LiDAR localization works.
    // test_drone_start_x/y/z = where the drone starts in the Gazebo world
    // (PX4 puts the origin of 'map' there).
    use_fake_modules_ = this->declare_parameter<bool>("test_fake_modules", false);
    // Test option for step E until Navigation calls the freeze and sends INSPECTION:
    // the test modules are frozen automatically at every new mission, and thermal
    // images are evaluated already in phase SURVEY.
    test_thermal_ = this->declare_parameter<bool>("test_thermal", false);
    if (test_thermal_) {
      use_fake_modules_ = true;
      RCLCPP_WARN(this->get_logger(),
        "TEST MODE test_thermal: map is frozen automatically at mission start, "
        "thermal evaluation also runs in phase SURVEY");
    }
    test_drone_start_ = Eigen::Vector3d(
      this->declare_parameter<double>("test_drone_start_x", 0.0),
      this->declare_parameter<double>("test_drone_start_y", 0.0),
      this->declare_parameter<double>("test_drone_start_z", 0.0));
    if (use_fake_modules_) {
      RCLCPP_WARN(this->get_logger(),
        "TEST MODE: the 16 house_01 modules are put into the map "
        "(drone start in the Gazebo world: x=%.2f y=%.2f z=%.2f)",
        test_drone_start_.x(), test_drone_start_.y(), test_drone_start_.z());
    }

    // Module map: same QoS as the mission context
    map_pub_ = this->create_publisher<ModuleMap>("/pv/modules/map", latched_qos);
    module_markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/pv/modules/markers", latched_qos);
    map_timer_ = this->create_wall_timer(500ms, [this]() {
        publishMapIfChanged();
        publishReportIfChanged();   // step E: thermal report, also max 2 Hz
      });

    // step F: all tunable values are ROS parameters (values in config/perception.yaml)
    declareParameters();

    // step E: thermal evaluation. Parameters = shared evaluation rule (docs/ARCHITEKTUR.md)
    pv_perception::ThermalParams thermal_params;
    thermal_params.min_valid_pixels = static_cast<int>(
      this->declare_parameter<int64_t>("min_valid_thermal_pixels", thermal_params.min_valid_pixels));
    thermal_params.hotspot_delta_k =
      this->declare_parameter<double>("hotspot_delta_k", thermal_params.hotspot_delta_k);
    thermal_params.max_view_angle_deg = this->declare_parameter<double>(
      "thermal_max_view_angle_deg", thermal_params.max_view_angle_deg);
    thermal_params.inner_margin =
      this->declare_parameter<double>("thermal_inner_margin", thermal_params.inner_margin);
    thermal_params.max_occluded_fraction = this->declare_parameter<double>(
      "thermal_max_occluded_fraction", thermal_params.max_occluded_fraction);
    thermal_ = pv_perception::ThermalEvaluator(thermal_params);
    RCLCPP_INFO(this->get_logger(),
      "Thermal rule: hotspot if max - mean >= %.1f K, at least %d valid pixels, view angle <= %.0f deg",
      thermal_params.hotspot_delta_k, thermal_params.min_valid_pixels,
      thermal_params.max_view_angle_deg);

    thermal_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/pv/camera/thermal/image_raw", sensor_qos,
      [this](const sensor_msgs::msg::Image::SharedPtr msg) { onThermalImage(msg); });
    thermal_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/pv/camera/thermal/camera_info", sensor_qos,
      [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) { onThermalInfo(msg); });
    report_pub_ = this->create_publisher<ThermalReport>("/pv/thermal/report", latched_qos);

    // Freeze service: Navigation calls it after the survey flight
    freeze_srv_ = this->create_service<FreezeModuleMap>(
      "/pv/modules/freeze",
      [this](const std::shared_ptr<FreezeModuleMap::Request> request,
             std::shared_ptr<FreezeModuleMap::Response> response) { onFreeze(request, response); });

    RCLCPP_INFO(this->get_logger(), "ModuleDetectorNode started");
  }

private:
  // ---------------------------------------------------------------------------
  // Mission state (step A)
  // ---------------------------------------------------------------------------
  enum class MissionState
  {
    NO_MISSION,   // no active mission received yet
    ACTIVE,       // mission running, we have all data since its start
    STATE_LOST,   // mission running, but we (re)started in the middle of it
    ENDED         // mission finished (active = false)
  };

  using MissionContext = pv_interfaces::msg::MissionContext;
  using Module = pv_interfaces::msg::Module;
  using ModuleMap = pv_interfaces::msg::ModuleMap;
  using FreezeModuleMap = pv_interfaces::srv::FreezeModuleMap;
  using ThermalReport = pv_interfaces::msg::ThermalReport;
  using ModuleMeasurement = pv_interfaces::msg::ModuleMeasurement;
  using Uuid = std::array<uint8_t, 16>;

  void onMissionContext(const MissionContext::SharedPtr msg)
  {
    const bool first_context = !seen_any_context_;
    seen_any_context_ = true;

    const bool same_mission =
      mission_state_ != MissionState::NO_MISSION && msg->mission_id.uuid == mission_id_;

    // Case 1: mission is not active (finished or aborted)
    if (!msg->active) {
      if (same_mission && mission_state_ != MissionState::ENDED) {
        mission_state_ = MissionState::ENDED;
        mission_phase_ = msg->phase;
        RCLCPP_INFO(this->get_logger(), "Mission %s ended (phase %s)",
          uuidToString(mission_id_).c_str(), phaseName(msg->phase).c_str());
      }
      // An inactive context of another mission is old news: never start anything from it.
      return;
    }

    // Case 2: same mission, maybe a new phase
    if (same_mission) {
      if (msg->phase != mission_phase_) {
        RCLCPP_INFO(this->get_logger(), "Mission %s: phase %s -> %s",
          uuidToString(mission_id_).c_str(), phaseName(mission_phase_).c_str(),
          phaseName(msg->phase).c_str());
        mission_phase_ = msg->phase;
      }
      return;
    }

    // Case 3: a new mission (new UUID)
    startNewMission(*msg, first_context);
  }

  void startNewMission(const MissionContext & msg, bool first_context)
  {
    // Contract: new UUID -> clear all observations, IDs and reports
    resetMissionData();

    mission_id_ = msg.mission_id.uuid;
    mission_phase_ = msg.phase;
    mission_started_at_ = rclcpp::Time(msg.started_at, this->get_clock()->get_clock_type());

    // Contract: after a restart in the middle of a mission, report missing state,
    // do not silently continue with an empty map.
    // We can only have missed something if this is the very first context we see.
    std::string lost_reason;
    if (first_context) {
      if (msg.phase != MissionContext::SURVEY) {
        lost_reason = "node started during phase " + phaseName(msg.phase);
      } else if (node_start_time_.nanoseconds() > 0 &&
        mission_started_at_ < node_start_time_ - rclcpp::Duration::from_seconds(startup_grace_s_))
      {
        lost_reason = "mission started before this node";
      }
    }

    if (lost_reason.empty()) {
      mission_state_ = MissionState::ACTIVE;
      lost_reason_.clear();
      RCLCPP_INFO(this->get_logger(), "New mission %s (house '%s', phase %s): data reset",
        uuidToString(mission_id_).c_str(), msg.house_id.c_str(), phaseName(msg.phase).c_str());
      if (use_fake_modules_) {
        setModules(makeFakeModules());
        if (test_thermal_) {
          freezeNow();   // TEST: what Navigation will do after the survey
        }
      }
      publishMapIfChanged();   // contract: replace the old map immediately
      publishReportIfChanged();   // ... and the old thermal report
    } else {
      mission_state_ = MissionState::STATE_LOST;
      map_changed_ = false;    // never publish a map for a mission we lost track of
      report_changed_ = false;
      lost_reason_ = lost_reason;
      RCLCPP_ERROR(this->get_logger(), "Mission %s: state lost (%s). Cannot continue this mission.",
        uuidToString(mission_id_).c_str(), lost_reason_.c_str());
    }
  }

  // Everything that belongs to one mission is cleared here.
  // Later (steps D-E) the merged observations and the thermal report are cleared here too.
  void resetMissionData()
  {
    last_detection_count_ = 0;
    rgb_before_start_count_ = 0;

    // a new mission starts with an empty, unfrozen map
    modules_.clear();
    map_revision_ = 1;            // contract: revision starts at 1
    map_frozen_ = false;
    frozen_map_ = ModuleMap();
    map_changed_ = true;

    // step C: LiDAR and 3D results of the old mission are worthless now
    lidar_map_->clear();
    clouds_since_downsample_ = 0;
    last_localized_.clear();
    localized_total_ = 0;
    rejected_total_ = 0;
    last_reject_reason_ = "-";

    // step D: forget all modules of the old mission, IDs start at 1 again
    tracker_.reset();
    tracker_changed_ = false;

    // step E: contract: replace the old report with an empty one for the new UUID
    thermal_.reset();
    report_changed_ = true;
    thermal_used_count_ = 0;
    thermal_rejected_total_ = 0;
    last_thermal_reject_reason_ = "-";
  }

  static std::string uuidToString(const Uuid & u)
  {
    char buf[37];
    std::snprintf(buf, sizeof(buf),
      "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
      u[0], u[1], u[2], u[3], u[4], u[5], u[6], u[7],
      u[8], u[9], u[10], u[11], u[12], u[13], u[14], u[15]);
    return std::string(buf);
  }

  static std::string phaseName(uint8_t phase)
  {
    switch (phase) {
      case MissionContext::SURVEY: return "SURVEY";
      case MissionContext::PLANNING: return "PLANNING";
      case MissionContext::INSPECTION: return "INSPECTION";
      case MissionContext::RETURNING: return "RETURNING";
      case MissionContext::FINISHED: return "FINISHED";
      case MissionContext::FAILED: return "FAILED";
      default: return "UNKNOWN(" + std::to_string(phase) + ")";
    }
  }

  static std::string stateName(MissionState s)
  {
    switch (s) {
      case MissionState::NO_MISSION: return "NO_MISSION";
      case MissionState::ACTIVE: return "ACTIVE";
      case MissionState::STATE_LOST: return "STATE_LOST";
      case MissionState::ENDED: return "ENDED";
    }
    return "UNKNOWN";
  }

  // ---------------------------------------------------------------------------
  // Module map and freeze service (step B)
  // ---------------------------------------------------------------------------

  // Builds the complete map message from the current state
  ModuleMap buildMapMsg()
  {
    ModuleMap map;
    map.header.frame_id = "map";
    map.header.stamp = this->now();
    map.mission_id.uuid = mission_id_;
    map.revision = map_revision_;
    map.frozen = map_frozen_;
    map.modules = modules_;
    return map;
  }

  // Called by the timer every 0.5 s: only publishes if something changed
  void publishMapIfChanged()
  {
    // step D: take the latest confirmed modules from the tracker into the map
    // (here, not per image, so the revision grows at most twice per second)
    if (tracker_changed_ && mission_state_ == MissionState::ACTIVE && !map_frozen_) {
      setModules(modulesFromTracker());
      tracker_changed_ = false;
    }

    if (!map_changed_) {
      return;
    }
    if (mission_state_ != MissionState::ACTIVE && mission_state_ != MissionState::ENDED) {
      return;
    }
    publishMap(buildMapMsg());
    map_changed_ = false;
  }

  void publishMap(const ModuleMap & map)
  {
    map_pub_->publish(map);

    using visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray markers;
    Marker clear;
    clear.header = map.header;
    clear.action = Marker::DELETEALL;
    markers.markers.push_back(clear);
    for (const auto & module : map.modules) {
      Marker marker;
      marker.header = map.header;
      marker.ns = "pv_modules";
      marker.id = static_cast<int32_t>(module.id);
      marker.type = Marker::CUBE;
      marker.action = Marker::ADD;
      marker.pose = module.pose.pose;
      marker.scale.x = module.width_m;
      marker.scale.y = module.height_m;
      marker.scale.z = 0.04;
      marker.color.r = 0.10f;
      marker.color.g = map.frozen ? 0.85f : 0.72f;
      marker.color.b = map.frozen ? 0.25f : 1.0f;
      marker.color.a = 0.6f;
      markers.markers.push_back(marker);
    }
    module_markers_pub_->publish(markers);
  }

  // The ONLY place where the map content changes (used by steps C/D later)
  void setModules(std::vector<Module> modules)
  {
    if (map_frozen_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "Map is frozen: change ignored");
      return;
    }
    modules_ = std::move(modules);
    ++map_revision_;              // contract: increase revision on every content change
    map_changed_ = true;
  }

  // Freeze service: checks everything, then locks the map and returns exactly that state
  void onFreeze(
    const std::shared_ptr<FreezeModuleMap::Request> request,
    std::shared_ptr<FreezeModuleMap::Response> response)
  {
    response->success = false;

    if (mission_state_ == MissionState::NO_MISSION) {
      response->reason = "no active mission";
    } else if (mission_state_ == MissionState::STATE_LOST) {
      response->reason = "perception state lost: " + lost_reason_;
    } else if (request->mission_id.uuid != mission_id_) {
      response->reason = "mission_id does not match the active mission";
    } else if (mission_state_ == MissionState::ENDED) {
      response->reason = "mission is not active anymore";
    } else if (map_frozen_) {
      // contract: repeating the call with the same UUID returns the same state
      response->success = true;
      response->reason = "already frozen";
      response->map = frozen_map_;
    } else if (modules_.empty()) {
      response->reason = "map is empty: no confirmed modules";
    } else {
      std::string problem;
      for (const auto & m : modules_) {
        std::string why;
        if (!isValidModule(m, why)) {
          problem = "module " + std::to_string(m.id) + ": " + why;
          break;
        }
      }
      if (!problem.empty()) {
        response->reason = "insufficient geometry: " + problem;
      } else {
        // everything OK: freeze
        freezeNow();
        response->success = true;
        response->map = frozen_map_;
      }
    }

    if (!response->success) {
      RCLCPP_WARN(this->get_logger(), "Freeze rejected: %s", response->reason.c_str());
    }
  }

  // Freezes the current map (checks are done by the caller)
  void freezeNow()
  {
    map_frozen_ = true;
    frozen_map_ = buildMapMsg();
    publishMap(frozen_map_);
    map_changed_ = false;
    RCLCPP_INFO(this->get_logger(), "Map frozen: revision %u with %zu module(s)",
      frozen_map_.revision, frozen_map_.modules.size());

    // step E: contract: the thermal report is initialised after the freeze,
    // one UNOBSERVED entry per frozen module
    thermal_.setModules(thermalModulesFromMap(frozen_map_));
    report_changed_ = true;
  }

  // Contract: thermal evaluation only in phase INSPECTION
  // (test_thermal: also in SURVEY, because Navigation does not send INSPECTION yet)
  bool thermalPhase() const
  {
    return mission_phase_ == MissionContext::INSPECTION ||
           (test_thermal_ && mission_phase_ == MissionContext::SURVEY);
  }

  // Contract: positive size, finite pose, valid quaternion, checked uncertainty
  static bool isValidModule(const Module & m, std::string & why)
  {
    const auto & p = m.pose.pose.position;
    const auto & q = m.pose.pose.orientation;

    if (!(m.width_m > 0.0F) || !(m.height_m > 0.0F)) {
      why = "size must be positive";
      return false;
    }
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      why = "position is not finite";
      return false;
    }
    const double q_norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (!std::isfinite(q_norm) || std::abs(q_norm - 1.0) > 1e-3) {
      why = "orientation is not a valid unit quaternion";
      return false;
    }
    if (!(m.confidence >= 0.0F && m.confidence <= 1.0F)) {
      why = "confidence outside 0..1";
      return false;
    }
    for (int i : {0, 7, 14}) {    // variances of x, y, z in the 6x6 covariance
      const double v = m.pose.covariance[i];
      if (!std::isfinite(v) || v <= 0.0) {
        why = "position uncertainty missing (covariance must be > 0)";
        return false;
      }
    }
    return true;
  }

  // ---------------------------------------------------------------------------
  // 3D localization (step C)
  // ---------------------------------------------------------------------------

  // C1: every LiDAR cloud is moved into the map frame and added to one big
  //     "LiDAR map". The roof doesn't move, so points from earlier clouds stay valid.
  void addCloudToLidarMap(const sensor_msgs::msg::PointCloud2::SharedPtr & msg)
  {
    if (mission_state_ == MissionState::STATE_LOST) {
      return;
    }
    if (mission_state_ == MissionState::ACTIVE &&
      rclcpp::Time(msg->header.stamp, this->get_clock()->get_clock_type()) < mission_started_at_)
    {
      return;   // contract: data from before the mission start does not belong to it
    }

    // Where was the LiDAR in 'map' when this cloud was measured?
    geometry_msgs::msg::TransformStamped map_T_lidar;
    std::string tf_why;
    if (!lookupPoseAt(msg->header.frame_id, rclcpp::Time(msg->header.stamp), map_T_lidar, tf_why)) {
      ++lidar_tf_fail_count_;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "LiDAR cloud dropped: no TF map -> %s at cloud time (%s)",
        msg->header.frame_id.c_str(), tf_why.c_str());
      return;
    }

    // ROS library (tf2_sensor_msgs): transform the whole cloud in one call
    sensor_msgs::msg::PointCloud2 cloud_in_map;
    tf2::doTransform(*msg, cloud_in_map, map_T_lidar);

    // ROS library (pcl_conversions): ROS message -> PCL cloud
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(cloud_in_map, cloud);

    for (const auto & p : cloud) {
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
        lidar_map_->push_back(p);   // rays that hit nothing (inf) are skipped
      }
    }

    // Every 10 clouds: keep at most one point per 10 cm cube, so the map doesn't grow forever
    if (++clouds_since_downsample_ >= 10) {
      clouds_since_downsample_ = 0;
      pcl::VoxelGrid<pcl::PointXYZ> voxel;
      voxel.setInputCloud(lidar_map_);
      voxel.setLeafSize(
        static_cast<float>(voxel_size_m_), static_cast<float>(voxel_size_m_),
        static_cast<float>(voxel_size_m_));
      auto thinned = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      voxel.filter(*thinned);
      lidar_map_ = thinned;
    }
  }

  // C2 + C3: for every detection in this image: build the 4 corner rays,
  //          find the LiDAR points on the module, call the localizer.
  void localizeDetections(
    const std::vector<pv_perception::ModuleDetection> & detections,
    const geometry_msgs::msg::TransformStamped & map_T_cam_msg)
  {
    last_localized_.clear();
    if (detections.empty() || !rgb_info_) {
      return;
    }
    if (lidar_map_->empty()) {
      ++rejected_total_;
      last_reject_reason_ = "no LiDAR points in the map yet";
      return;
    }

    // ROS library (image_geometry): camera model from CameraInfo (fx, fy, cx, cy, distortion)
    camera_model_.fromCameraInfo(*rgb_info_);

    // ROS library (tf2_eigen): camera pose as an Eigen matrix
    const Eigen::Isometry3d map_T_cam = tf2::transformToEigen(map_T_cam_msg);
    const Eigen::Isometry3d cam_T_map = map_T_cam.inverse();

    // Project the whole LiDAR map into this image once: (pixel, depth, map point)
    struct Projected
    {
      cv::Point2f pixel;
      double depth;
      pcl::PointXYZ point;
    };
    std::vector<Projected> projected;
    projected.reserve(lidar_map_->size());
    for (const auto & p : *lidar_map_) {
      const Eigen::Vector3d in_cam = cam_T_map * Eigen::Vector3d(p.x, p.y, p.z);
      if (in_cam.z() < 0.3 || in_cam.z() > max_range_m_) {
        continue;   // behind the camera, too close, or too far
      }
      const cv::Point2d px = camera_model_.project3dToPixel(
        cv::Point3d(in_cam.x(), in_cam.y(), in_cam.z()));
      projected.push_back({cv::Point2f(static_cast<float>(px.x), static_cast<float>(px.y)),
          in_cam.z(), p});
    }

    for (const auto & det : detections) {
      // Corner pixels -> rectified pixels -> rays (camera frame) -> rays (map frame)
      pv_perception::ModuleRays rays;
      rays.origin = map_T_cam.translation();
      rays.focal_px = camera_model_.fx();
      std::vector<cv::Point2f> polygon;
      for (std::size_t i = 0; i < 4; ++i) {
        const cv::Point2d rect = camera_model_.rectifyPoint(
          cv::Point2d(det.corners[i].x, det.corners[i].y));
        polygon.emplace_back(static_cast<float>(rect.x), static_cast<float>(rect.y));
        const cv::Point3d ray = camera_model_.projectPixelTo3dRay(rect);
        rays.directions[i] = (map_T_cam.linear() * Eigen::Vector3d(ray.x, ray.y, ray.z)).normalized();
      }

      // LiDAR points whose projection falls inside the module outline
      std::vector<const Projected *> inside;
      for (const auto & pr : projected) {
        if (cv::pointPolygonTest(polygon, pr.pixel, false) >= 0.0) {
          inside.push_back(&pr);
        }
      }

      // Keep only the front-most surface: points seen "through" the module from
      // other viewpoints (e.g. the ground behind it) are farther away and removed.
      pcl::PointCloud<pcl::PointXYZ> module_points;
      if (!inside.empty()) {
        std::vector<double> depths;
        depths.reserve(inside.size());
        for (const auto * pr : inside) {
          depths.push_back(pr->depth);
        }
        const std::size_t k = depths.size() / 20;   // 5 % quantile: robust against single stray points
        std::nth_element(depths.begin(), depths.begin() + static_cast<long>(k), depths.end());
        const double front = depths[k];
        for (const auto * pr : inside) {
          if (pr->depth <= front + front_surface_depth_m_) {
            module_points.push_back(pr->point);
          }
        }
      }

      std::string why;
      const auto located = localizer_.localize(rays, module_points, why);   // pure geometry class
      if (located) {
        last_localized_.push_back(*located);
        ++localized_total_;
      } else {
        ++rejected_total_;
        last_reject_reason_ = why;
      }
    }
  }

  // ---------------------------------------------------------------------------
  // Merging sightings into stable modules (step D)
  // ---------------------------------------------------------------------------

  // Converts one confirmed module into a Module message (contract conventions)
  Module toModuleMsg(const pv_perception::TrackedModule & t) const
  {
    Module m;
    m.id = t.id;
    m.pose.pose.position.x = t.center.x();
    m.pose.pose.position.y = t.center.y();
    m.pose.pose.position.z = t.center.z();
    m.pose.pose.orientation = tf2::toMsg(t.orientation);
    for (int i : {0, 7, 14}) {
      m.pose.covariance[i] = t.position_variance_m2;
    }
    for (int i : {21, 28, 35}) {
      m.pose.covariance[i] = t.rotation_variance_rad2;
    }
    m.width_m = static_cast<float>(t.width_m);
    m.height_m = static_cast<float>(t.height_m);
    m.confidence = static_cast<float>(t.confidence);
    m.observation_count = t.observations;
    m.last_seen = rclcpp::Time(t.last_seen_ns, this->get_clock()->get_clock_type());
    return m;
  }

  // All confirmed modules as messages, sorted by ID
  std::vector<Module> modulesFromTracker() const
  {
    std::vector<Module> list;
    for (const auto & t : tracker_.confirmed()) {
      list.push_back(toModuleMsg(t));
    }
    return list;
  }

  // TEST ONLY: the 16 modules of house_01, measured from the house model
  // (Gazebo world coordinates, 1.02 x 1.82 m, tilted 14.3 deg around x).
  // IDs: 1-7 front row (y = 0.03), 8-14 middle row (y = 2.43), 15-16 back row (y = 4.83).
  std::vector<Module> makeFakeModules()
  {
    std::vector<Eigen::Vector3d> centers;
    for (double y : {0.03, 2.43}) {
      for (int i = 0; i < 7; ++i) {
        centers.emplace_back(6.32 + 1.30 * i, y, 6.62);
      }
    }
    centers.emplace_back(6.32, 4.83, 6.62);
    centers.emplace_back(7.62, 4.83, 6.62);

    const Eigen::Quaterniond tilt(Eigen::AngleAxisd(14.3 * M_PI / 180.0, Eigen::Vector3d::UnitX()));
    std::vector<Module> list;
    for (std::size_t i = 0; i < centers.size(); ++i) {
      const Eigen::Vector3d p = centers[i] - test_drone_start_;   // Gazebo world -> map
      Module m;
      m.id = static_cast<uint32_t>(i + 1);           // contract: IDs start at 1
      m.pose.pose.position.x = p.x();
      m.pose.pose.position.y = p.y();
      m.pose.pose.position.z = p.z();
      m.pose.pose.orientation.x = tilt.x();
      m.pose.pose.orientation.y = tilt.y();
      m.pose.pose.orientation.z = tilt.z();
      m.pose.pose.orientation.w = tilt.w();
      for (int k : {0, 7, 14}) {
        m.pose.covariance[k] = 0.0004;               // position: 2 cm standard deviation
      }
      for (int k : {21, 28, 35}) {
        m.pose.covariance[k] = 0.0003;               // rotation: about 1 deg
      }
      m.width_m = 1.02F;
      m.height_m = 1.82F;
      m.confidence = 0.9F;
      m.observation_count = 1;
      m.last_seen = this->now();
      list.push_back(m);
    }
    return list;
  }

  // ---------------------------------------------------------------------------
  // Diagnostics
  // ---------------------------------------------------------------------------
  static diagnostic_msgs::msg::KeyValue makeKv(const std::string & key, const std::string & value)
  {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = value;
    return kv;
  }

  struct SensorCheck
  {
    uint8_t level;
    std::string text;
    double age_s;
  };

  SensorCheck checkSensor(
    const std::string & name, std::size_t count,
    std::chrono::steady_clock::time_point last_time, double timeout_s) const
  {
    using Status = diagnostic_msgs::msg::DiagnosticStatus;
    if (count == 0) {
      return {Status::WARN, "waiting for " + name, -1.0};
    }
    const double age_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - last_time).count();
    if (age_s > timeout_s) {
      return {Status::ERROR, name + " timeout", age_s};
    }
    return {Status::OK, name + " ok", age_s};
  }

  void publishDiagnostics()
  {
    using Status = diagnostic_msgs::msg::DiagnosticStatus;

    // --- Status 1: sensors (as before) ---
    Status sensors;
    sensors.name = "pv_perception: module_detector";
    sensors.hardware_id = "pv_perception";

    const double timeout_s = max_sensor_age_s_;
    const auto odom = checkSensor("odometry", odom_count_, last_odom_time_, max_pose_age_s_);
    const auto rgb = checkSensor("rgb image", rgb_count_, last_rgb_time_, timeout_s);
    const auto info = checkSensor("rgb camera info", rgb_info_count_, last_rgb_info_time_, timeout_s);
    const auto lidar = checkSensor("lidar", lidar_count_, last_lidar_time_, timeout_s);

    sensors.level = std::max<uint8_t>({odom.level, rgb.level, info.level, lidar.level});
    sensors.message = odom.text + ", " + rgb.text + ", " + info.text + ", " + lidar.text;

    sensors.values.push_back(makeKv("odometry_msgs", std::to_string(odom_count_)));
    sensors.values.push_back(makeKv("odometry_age_s", odom_count_ == 0 ? "-" : std::to_string(odom.age_s)));
    sensors.values.push_back(makeKv("rgb_images", std::to_string(rgb_count_)));
    sensors.values.push_back(makeKv("rgb_age_s", rgb_count_ == 0 ? "-" : std::to_string(rgb.age_s)));
    sensors.values.push_back(makeKv("rgb_images_with_tf", std::to_string(rgb_tf_ok_count_)));
    sensors.values.push_back(makeKv("rgb_images_dropped_no_tf", std::to_string(rgb_tf_fail_count_)));
    sensors.values.push_back(makeKv("lidar_clouds", std::to_string(lidar_count_)));
    sensors.values.push_back(makeKv("lidar_valid_points", std::to_string(last_lidar_valid_points_)));
    sensors.values.push_back(makeKv("modules_in_last_image", std::to_string(last_detection_count_)));
    // step C
    sensors.values.push_back(makeKv("lidar_map_points", std::to_string(lidar_map_->size())));
    sensors.values.push_back(makeKv("lidar_clouds_dropped_no_tf", std::to_string(lidar_tf_fail_count_)));
    sensors.values.push_back(makeKv("modules_localized_last", std::to_string(last_localized_.size())));
    sensors.values.push_back(makeKv("localized_total", std::to_string(localized_total_)));
    sensors.values.push_back(makeKv("localize_rejected_total", std::to_string(rejected_total_)));
    // step D
    sensors.values.push_back(makeKv("modules_confirmed", std::to_string(tracker_.confirmedCount())));
    sensors.values.push_back(makeKv("module_candidates_pending", std::to_string(tracker_.tentativeCount())));
    sensors.values.push_back(makeKv("last_reject_reason", last_reject_reason_));

    // --- Status 2: mission readiness for Navigation ---
    Status mission;
    mission.name = "pv_perception: mission";
    mission.hardware_id = "pv_perception";

    const bool sensors_ok = (sensors.level == Status::OK);
    bool ready = false;

    switch (mission_state_) {
      case MissionState::NO_MISSION:
        mission.level = Status::OK;
        mission.message = "idle: no active mission";
        break;
      case MissionState::ACTIVE:
        ready = sensors_ok;
        mission.level = ready ? Status::OK : Status::WARN;
        mission.message = ready ? "ready" : "not ready: sensor problem (see module_detector status)";
        break;
      case MissionState::STATE_LOST:
        mission.level = Status::ERROR;
        mission.message = "state lost: " + lost_reason_;
        break;
      case MissionState::ENDED:
        mission.level = Status::OK;
        mission.message = "mission ended";
        break;
    }

    mission.values.push_back(makeKv("state", stateName(mission_state_)));
    mission.values.push_back(makeKv("ready", ready ? "true" : "false"));
    if (mission_state_ != MissionState::NO_MISSION) {
      // Contract: session-related diagnostics contain mission_id as KeyValue
      mission.values.push_back(makeKv("mission_id", uuidToString(mission_id_)));
      mission.values.push_back(makeKv("phase", phaseName(mission_phase_)));
    }
    mission.values.push_back(makeKv("rgb_images_before_mission_start", std::to_string(rgb_before_start_count_)));
    mission.values.push_back(makeKv("map_revision", std::to_string(map_revision_)));
    mission.values.push_back(makeKv("map_modules", std::to_string(modules_.size())));
    mission.values.push_back(makeKv("map_frozen", map_frozen_ ? "true" : "false"));
    if (use_fake_modules_) {
      mission.values.push_back(makeKv("test_fake_modules", "true"));
      mission.message += " [TEST: fake modules]";
    }
    if (test_thermal_) {
      mission.values.push_back(makeKv("test_thermal", "true"));
      mission.message += " [TEST: auto freeze, thermal in SURVEY]";
    }

    // --- Status 3: thermal evaluation (step E) ---
    Status thermal;
    thermal.name = "pv_perception: thermal";
    thermal.hardware_id = "pv_perception";

    const bool inspecting = mission_state_ == MissionState::ACTIVE && thermalPhase();
    if (!inspecting) {
      thermal.level = Status::OK;
      thermal.message = "idle: thermal evaluation starts in phase INSPECTION";
    } else if (!map_frozen_) {
      thermal.level = Status::WARN;
      thermal.message = "phase INSPECTION, but the module map is not frozen";
    } else {
      const auto img = checkSensor("thermal image", thermal_count_, last_thermal_time_, timeout_s);
      const auto tinfo = checkSensor("thermal camera info", thermal_info_count_,
        last_thermal_info_time_, timeout_s);
      thermal.level = std::max<uint8_t>(img.level, tinfo.level);
      thermal.message = img.text + ", " + tinfo.text + ", " + std::to_string(thermal_.validCount()) +
        "/" + std::to_string(thermal_.measurements().size()) + " module(s) measured";
    }
    if (mission_state_ != MissionState::NO_MISSION) {
      thermal.values.push_back(makeKv("mission_id", uuidToString(mission_id_)));
    }
    thermal.values.push_back(makeKv("thermal_images", std::to_string(thermal_count_)));
    thermal.values.push_back(makeKv("thermal_images_evaluated", std::to_string(thermal_used_count_)));
    thermal.values.push_back(makeKv("thermal_images_dropped_no_tf", std::to_string(thermal_tf_fail_count_)));
    thermal.values.push_back(makeKv("modules_total", std::to_string(thermal_.measurements().size())));
    thermal.values.push_back(makeKv("modules_measured", std::to_string(thermal_.validCount())));
    thermal.values.push_back(makeKv("hotspot_modules", std::to_string(thermal_.hotspotCount())));
    thermal.values.push_back(makeKv("thermal_rejected_total", std::to_string(thermal_rejected_total_)));
    thermal.values.push_back(makeKv("last_thermal_reject_reason", last_thermal_reject_reason_));

    diagnostic_msgs::msg::DiagnosticArray msg;
    msg.header.stamp = this->now();
    msg.status.push_back(sensors);
    msg.status.push_back(mission);
    msg.status.push_back(thermal);
    diag_pub_->publish(msg);
  }

  // ---------------------------------------------------------------------------
  // Parameters (step F)
  // ---------------------------------------------------------------------------
  double dblParam(const std::string & name, double default_value)
  {
    return this->declare_parameter<double>(name, default_value);
  }

  int intParam(const std::string & name, int default_value)
  {
    return static_cast<int>(this->declare_parameter<int64_t>(name, default_value));
  }

  // Reads all tunable values. Defaults = the values used during development;
  // the justified values for the team live in config/perception.yaml.
  void declareParameters()
  {
    // Contract parameters (docs/ARCHITEKTUR.md)
    max_pose_age_s_ = dblParam("max_pose_age_s", max_pose_age_s_);
    max_sensor_age_s_ = dblParam("max_sensor_age_s", max_sensor_age_s_);
    max_sync_error_s_ = dblParam("max_sync_error_s", max_sync_error_s_);
    startup_grace_s_ = dblParam("startup_grace_s", startup_grace_s_);

    // Detector (step 8)
    pv_perception::DetectorParams d;
    d.h_min = intParam("detector.h_min", d.h_min);
    d.h_max = intParam("detector.h_max", d.h_max);
    d.s_min = intParam("detector.s_min", d.s_min);
    d.s_max = intParam("detector.s_max", d.s_max);
    d.v_min = intParam("detector.v_min", d.v_min);
    d.v_max = intParam("detector.v_max", d.v_max);
    d.open_kernel_px = intParam("detector.open_kernel_px", d.open_kernel_px);
    d.close_kernel_px = intParam("detector.close_kernel_px", d.close_kernel_px);
    d.min_area_px = dblParam("detector.min_area_px", d.min_area_px);
    d.max_area_fraction = dblParam("detector.max_area_fraction", d.max_area_fraction);
    d.min_aspect = dblParam("detector.min_aspect", d.min_aspect);
    d.max_aspect = dblParam("detector.max_aspect", d.max_aspect);
    d.min_rectangularity = dblParam("detector.min_rectangularity", d.min_rectangularity);
    d.border_margin_px = intParam("detector.border_margin_px", d.border_margin_px);
    detector_ = pv_perception::ModuleDetector(d);

    // 3D localization (step C)
    pv_perception::LocalizerParams l;
    l.plane_distance_m = dblParam("localizer.plane_distance_m", l.plane_distance_m);
    l.min_plane_points = intParam("localizer.min_plane_points", l.min_plane_points);
    l.min_inlier_ratio = dblParam("localizer.min_inlier_ratio", l.min_inlier_ratio);
    l.max_tilt_deg = dblParam("localizer.max_tilt_deg", l.max_tilt_deg);
    l.expected_width_m = dblParam("localizer.expected_width_m", l.expected_width_m);
    l.expected_height_m = dblParam("localizer.expected_height_m", l.expected_height_m);
    l.size_tolerance = dblParam("localizer.size_tolerance", l.size_tolerance);
    l.max_corner_angle_dev_deg =
      dblParam("localizer.max_corner_angle_dev_deg", l.max_corner_angle_dev_deg);
    l.pixel_sigma_px = dblParam("localizer.pixel_sigma_px", l.pixel_sigma_px);
    l.min_position_sigma_m = dblParam("localizer.min_position_sigma_m", l.min_position_sigma_m);
    localizer_ = pv_perception::ModuleLocalizer(l);
    voxel_size_m_ = dblParam("localizer.voxel_size_m", voxel_size_m_);
    max_range_m_ = dblParam("localizer.max_range_m", max_range_m_);
    front_surface_depth_m_ = dblParam("localizer.front_surface_depth_m", front_surface_depth_m_);
    localize_interval_s_ = dblParam("localizer.interval_s", localize_interval_s_);

    // Merging into stable modules (step D). Two of them are contract parameters.
    pv_perception::TrackerParams t;
    t.min_confidence = dblParam("min_module_confidence", t.min_confidence);
    t.max_position_sigma_m = dblParam("max_module_position_stddev_m", t.max_position_sigma_m);
    t.gate_m = dblParam("tracker.gate_m", t.gate_m);
    t.max_normal_angle_deg = dblParam("tracker.max_normal_angle_deg", t.max_normal_angle_deg);
    t.min_observations = intParam("tracker.min_observations", t.min_observations);
    t.min_position_sigma_m = dblParam("tracker.min_position_sigma_m", t.min_position_sigma_m);
    t.tentative_timeout_s = dblParam("tracker.tentative_timeout_s", t.tentative_timeout_s);
    tracker_ = pv_perception::ModuleTracker(t);

    RCLCPP_INFO(this->get_logger(),
      "Parameters: pose age <= %.2f s, sensor age <= %.2f s, sync error <= %.3f s | "
      "detector H %d-%d, max area %.0f %% | module %.2f x %.2f m | "
      "map: >= %d sightings, sigma <= %.2f m, confidence >= %.2f",
      max_pose_age_s_, max_sensor_age_s_, max_sync_error_s_, d.h_min, d.h_max,
      100.0 * d.max_area_fraction, l.expected_width_m, l.expected_height_m,
      t.min_observations, t.max_position_sigma_m, t.min_confidence);
  }

  // Pose of 'frame' in 'map' at 'stamp' (contract: TF at the image time).
  // If TF has no data for exactly that time, the nearest pose is accepted only if it is
  // at most max_sync_error_s away. 'why' explains a failure, including the time gap.
  bool lookupPoseAt(
    const std::string & frame, const rclcpp::Time & stamp,
    geometry_msgs::msg::TransformStamped & out, std::string & why)
  {
    try {
      out = tf_buffer_->lookupTransform("map", frame, stamp);
      return true;
    } catch (const tf2::TransformException & e) {
      why = e.what();
    }
    try {
      const auto latest = tf_buffer_->lookupTransform("map", frame, tf2::TimePointZero);
      const double gap_s = 1e-9 * static_cast<double>(
        rclcpp::Time(latest.header.stamp).nanoseconds() - stamp.nanoseconds());
      if (std::abs(gap_s) <= max_sync_error_s_) {
        out = latest;
        return true;
      }
      char buf[160];
      std::snprintf(buf, sizeof(buf),
        "nearest pose is %.3f s away from the image time (max_sync_error_s = %.3f)",
        gap_s, max_sync_error_s_);
      why = buf;
    } catch (const tf2::TransformException &) {
      // keep the first error text
    }
    return false;
  }

  // ---------------------------------------------------------------------------
  // Thermal evaluation (step E)
  // ---------------------------------------------------------------------------

  // The values of our enum must be the same as the constants of the message
  static_assert(ModuleMeasurement::UNOBSERVED ==
    static_cast<uint8_t>(pv_perception::ThermalState::UNOBSERVED), "state numbers differ");
  static_assert(ModuleMeasurement::REJECTED ==
    static_cast<uint8_t>(pv_perception::ThermalState::REJECTED), "state numbers differ");
  static_assert(ModuleMeasurement::VALID_NORMAL ==
    static_cast<uint8_t>(pv_perception::ThermalState::VALID_NORMAL), "state numbers differ");
  static_assert(ModuleMeasurement::VALID_HOTSPOT ==
    static_cast<uint8_t>(pv_perception::ThermalState::VALID_HOTSPOT), "state numbers differ");

  // Frozen map message -> modules for the thermal evaluation
  static std::vector<pv_perception::ThermalModule> thermalModulesFromMap(const ModuleMap & map)
  {
    std::vector<pv_perception::ThermalModule> list;
    for (const auto & m : map.modules) {
      pv_perception::ThermalModule t;
      t.id = m.id;
      const auto & p = m.pose.pose.position;
      const auto & q = m.pose.pose.orientation;
      t.center = Eigen::Vector3d(p.x, p.y, p.z);
      t.orientation = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized();
      t.width_m = m.width_m;
      t.height_m = m.height_m;
      list.push_back(t);
    }
    return list;
  }

  ThermalReport buildReportMsg()
  {
    ThermalReport report;
    report.header.frame_id = "map";
    report.header.stamp = this->now();          // contract: time of the report
    report.mission_id.uuid = mission_id_;
    report.module_map_revision = map_frozen_ ? frozen_map_.revision : map_revision_;
    for (const auto & m : thermal_.measurements()) {
      ModuleMeasurement mm;
      mm.module_id = m.module_id;
      mm.state = static_cast<uint8_t>(m.state);
      if (m.image_stamp_ns > 0) {
        mm.image_stamp = rclcpp::Time(m.image_stamp_ns, this->get_clock()->get_clock_type());
      }
      mm.mean_temperature_c = m.mean_c;          // NaN without an accepted measurement
      mm.max_temperature_c = m.max_c;
      mm.valid_pixel_count = m.valid_pixels;
      mm.reason = m.reason;
      report.measurements.push_back(mm);
    }
    return report;
  }

  // Called by the timer every 0.5 s (max 2 Hz), like the map
  void publishReportIfChanged()
  {
    if (!report_changed_) {
      return;
    }
    if (mission_state_ != MissionState::ACTIVE && mission_state_ != MissionState::ENDED) {
      return;
    }
    report_pub_->publish(buildReportMsg());
    report_changed_ = false;
  }

  void onThermalInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    if (thermal_info_count_ == 0) {
      RCLCPP_INFO(this->get_logger(),
        "Thermal camera info: %ux%u, fx=%.1f fy=%.1f cx=%.1f cy=%.1f, frame '%s'",
        msg->width, msg->height, msg->k[0], msg->k[4], msg->k[2], msg->k[5],
        msg->header.frame_id.c_str());
    }
    thermal_info_ = msg;
    ++thermal_info_count_;
    last_thermal_info_time_ = std::chrono::steady_clock::now();
  }

  void rejectThermalImage(const std::string & reason)
  {
    last_thermal_reject_reason_ = reason;
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
      "Thermal image not used: %s", reason.c_str());
  }

  void onThermalImage(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    ++thermal_count_;
    last_thermal_time_ = std::chrono::steady_clock::now();

    // Contract: evaluation only for the frozen map and only in phase INSPECTION
    if (mission_state_ != MissionState::ACTIVE || !map_frozen_ || !thermal_.hasModules() ||
      !thermalPhase())
    {
      return;
    }
    const rclcpp::Time stamp(msg->header.stamp, this->get_clock()->get_clock_type());
    if (stamp < mission_started_at_) {
      return;   // older than the mission
    }

    // Check the image and its calibration
    if (msg->encoding != "32FC1") {
      rejectThermalImage("encoding '" + msg->encoding + "', expected 32FC1 (degrees C)");
      return;
    }
    if (!thermal_info_) {
      rejectThermalImage("no thermal camera info received yet");
      return;
    }
    if (thermal_info_->header.frame_id != msg->header.frame_id ||
      thermal_info_->width != msg->width || thermal_info_->height != msg->height)
    {
      rejectThermalImage("thermal camera info does not belong to this image (frame or size differ)");
      return;
    }
    for (const double d : thermal_info_->d) {
      if (std::abs(d) > 1e-9) {
        rejectThermalImage("thermal camera has lens distortion: not supported yet");
        return;
      }
    }

    cv_bridge::CvImageConstPtr cv_img;
    try {
      cv_img = cv_bridge::toCvShare(msg);   // keeps 32FC1, no copy
    } catch (const cv_bridge::Exception & e) {
      rejectThermalImage(std::string("cv_bridge error: ") + e.what());
      return;
    }

    // Contract: pose of the thermal camera at the image time, never the latest pose
    geometry_msgs::msg::TransformStamped map_T_cam_msg;
    std::string tf_why;
    if (!lookupPoseAt(msg->header.frame_id, stamp, map_T_cam_msg, tf_why)) {
      ++thermal_tf_fail_count_;
      rejectThermalImage("no TF map -> " + msg->header.frame_id + " at image time: " + tf_why);
      return;
    }
    const Eigen::Isometry3d map_T_cam = tf2::transformToEigen(map_T_cam_msg);

    thermal_model_.fromCameraInfo(*thermal_info_);
    auto project = [this](const Eigen::Vector3d & p, cv::Point2d & px) {
        if (p.z() <= 0.0) {
          return false;
        }
        px = thermal_model_.project3dToPixel(cv::Point3d(p.x(), p.y(), p.z()));
        return true;
      };

    pv_perception::ThermalImageResult res;
    if (thermal_.evaluate(cv_img->image, map_T_cam, project, stamp.nanoseconds(), &res)) {
      report_changed_ = true;   // the timer publishes it (max 2 Hz)
    }
    ++thermal_used_count_;
    thermal_rejected_total_ += res.rejected;
    if (!res.last_reject_reason.empty()) {
      last_thermal_reject_reason_ = res.last_reject_reason;
    }

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "Thermal image #%zu: %zu module(s) in view, %zu accepted, %zu rejected | "
      "measured %zu/%zu, hotspots %zu",
      thermal_count_, res.modules_in_view, res.accepted, res.rejected,
      thermal_.validCount(), thermal_.measurements().size(), thermal_.hotspotCount());
  }

  // ---------------------------------------------------------------------------
  // Sensor callbacks
  // ---------------------------------------------------------------------------
  void onOdometry(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    ++odom_count_;
    last_odom_time_ = std::chrono::steady_clock::now();
    const auto & p = msg->pose.pose.position;
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "Odometry #%zu in frame '%s': x=%.2f y=%.2f z=%.2f",
      odom_count_, msg->header.frame_id.c_str(), p.x, p.y, p.z);
  }

  void onRgbImage(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    // ROS image -> OpenCV image (cv::Mat)
    cv_bridge::CvImageConstPtr cv_img;
    try {
      cv_img = cv_bridge::toCvShare(msg, "rgb8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN(this->get_logger(), "cv_bridge error: %s", e.what());
      return;   // unusable image: skip it
    }

    ++rgb_count_;
    last_rgb_time_ = std::chrono::steady_clock::now();

    // Contract: during a mission, ignore images taken before the mission started
    if (mission_state_ == MissionState::ACTIVE &&
      rclcpp::Time(msg->header.stamp, this->get_clock()->get_clock_type()) < mission_started_at_)
    {
      ++rgb_before_start_count_;
      return;
    }

    // Where was the camera in 'map' when this image was taken?
    geometry_msgs::msg::TransformStamped map_T_cam;
    std::string tf_why;
    if (!lookupPoseAt(msg->header.frame_id, rclcpp::Time(msg->header.stamp), map_T_cam, tf_why)) {
      ++rgb_tf_fail_count_;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "Image dropped: no TF map -> %s at image time (%s)",
        msg->header.frame_id.c_str(), tf_why.c_str());
      return;   // contract: no valid pose -> drop the observation
    }
    ++rgb_tf_ok_count_;

    const cv::Mat & image = cv_img->image;
    std::vector<pv_perception::ModuleDetection> detections;
    try {
      detections = detector_.detect(image);
    } catch (const std::exception & e) {
      RCLCPP_WARN(this->get_logger(), "Detector error: %s", e.what());
      return;
    }
    last_detection_count_ = detections.size();

    // step C: 3D localization, at most 5 times per second (it projects the whole LiDAR map)
    const auto now = std::chrono::steady_clock::now();
    if (!detections.empty() &&
      std::chrono::duration<double>(now - last_localize_time_).count() >= localize_interval_s_)
    {
      last_localize_time_ = now;
      try {
        localizeDetections(detections, map_T_cam);
      } catch (const std::exception & e) {   // e.g. image_geometry: unsupported distortion model
        last_localized_.clear();
        ++rejected_total_;
        last_reject_reason_ = std::string("localization error: ") + e.what();
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "%s",
          last_reject_reason_.c_str());
      }
      // step D: merge this image's sightings into the known modules.
      // Only during a running mission and before the freeze (contract: frozen map never changes).
      if (mission_state_ == MissionState::ACTIVE && !map_frozen_ && !use_fake_modules_ &&
        !last_localized_.empty())
      {
        const int64_t stamp_ns =
          rclcpp::Time(msg->header.stamp, this->get_clock()->get_clock_type()).nanoseconds();
        if (tracker_.update(last_localized_, stamp_ns)) {
          tracker_changed_ = true;   // the map timer takes it over (max 2 Hz)
        }
      }
    }

    const auto & t = map_T_cam.transform.translation;
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "RGB image #%zu (%dx%d): camera at x=%.2f y=%.2f z=%.2f, %zu candidate(s), %zu localized, "
      "%zu module(s) confirmed, %zu candidate(s) pending",
      rgb_count_, image.cols, image.rows, t.x, t.y, t.z, detections.size(), last_localized_.size(),
      tracker_.confirmedCount(), tracker_.tentativeCount());
  }

  void onRgbInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    if (rgb_info_count_ == 0) {
      RCLCPP_INFO(this->get_logger(),
        "RGB camera info: %ux%u, fx=%.1f fy=%.1f cx=%.1f cy=%.1f, frame '%s'",
        msg->width, msg->height, msg->k[0], msg->k[4], msg->k[2], msg->k[5],
        msg->header.frame_id.c_str());
    }
    rgb_info_ = msg;
    ++rgb_info_count_;
    last_rgb_info_time_ = std::chrono::steady_clock::now();
  }

  void onLidar(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    ++lidar_count_;
    last_lidar_time_ = std::chrono::steady_clock::now();

    std::size_t valid = 0;
    double nearest_m = std::numeric_limits<double>::infinity();
    try {
      sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");
      for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
        const float x = *it_x;
        const float y = *it_y;
        const float z = *it_z;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
          continue;   // rays that hit nothing
        }
        ++valid;
        nearest_m = std::min(nearest_m, static_cast<double>(std::sqrt(x * x + y * y + z * z)));
      }
    } catch (const std::runtime_error & e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "LiDAR cloud has no x/y/z fields: %s", e.what());
      return;
    }
    last_lidar_valid_points_ = valid;

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "LiDAR cloud #%zu: %zu points, %zu valid, nearest %.2f m, frame '%s', LiDAR map %zu points",
      lidar_count_, static_cast<std::size_t>(msg->width) * msg->height, valid, nearest_m,
      msg->header.frame_id.c_str(), lidar_map_->size());

    // step C: add the cloud to the LiDAR map (map frame)
    addCloudToLidarMap(msg);
  }

  // ---------------------------------------------------------------------------
  // Members
  // ---------------------------------------------------------------------------
  // Timing (step F: parameters, defaults here, team values in config/perception.yaml)
  double max_pose_age_s_{1.0};      // odometry older than this = pose lost
  double max_sensor_age_s_{1.0};    // sensor data older than this = sensor lost
  double max_sync_error_s_{0.05};   // max time between image and the pose used for it
  double startup_grace_s_{2.0};     // mission started this shortly before us: still fine

  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr diag_timer_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  std::size_t odom_count_{0};
  std::chrono::steady_clock::time_point last_odom_time_{};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub_;
  std::size_t rgb_count_{0};
  std::chrono::steady_clock::time_point last_rgb_time_{};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::size_t rgb_tf_ok_count_{0};
  std::size_t rgb_tf_fail_count_{0};

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr rgb_info_sub_;
  sensor_msgs::msg::CameraInfo::SharedPtr rgb_info_;
  std::size_t rgb_info_count_{0};
  std::chrono::steady_clock::time_point last_rgb_info_time_{};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  std::size_t lidar_count_{0};
  std::chrono::steady_clock::time_point last_lidar_time_{};
  std::size_t last_lidar_valid_points_{0};

  pv_perception::ModuleDetector detector_;
  std::size_t last_detection_count_{0};

  // Mission (step A)
  rclcpp::Subscription<MissionContext>::SharedPtr context_sub_;
  MissionState mission_state_{MissionState::NO_MISSION};
  Uuid mission_id_{};
  uint8_t mission_phase_{MissionContext::SURVEY};
  rclcpp::Time mission_started_at_;
  rclcpp::Time node_start_time_;
  bool seen_any_context_{false};
  std::string lost_reason_;
  std::size_t rgb_before_start_count_{0};

  // Module map and freeze (step B)
  rclcpp::Publisher<ModuleMap>::SharedPtr map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr module_markers_pub_;
  rclcpp::TimerBase::SharedPtr map_timer_;
  rclcpp::Service<FreezeModuleMap>::SharedPtr freeze_srv_;
  std::vector<Module> modules_;
  uint32_t map_revision_{0};
  bool map_frozen_{false};
  bool map_changed_{false};
  ModuleMap frozen_map_;
  bool use_fake_modules_{false};
  bool test_thermal_{false};
  Eigen::Vector3d test_drone_start_{Eigen::Vector3d::Zero()};

  // 3D localization (step C). Parameters (step F), defaults here.
  double voxel_size_m_{0.10};           // LiDAR map: one point per 10 cm cube
  double max_range_m_{40.0};            // ignore LiDAR points farther from the camera
  double front_surface_depth_m_{2.0};   // depth window for "front-most surface"
  double localize_interval_s_{0.2};     // localize at most 5 times per second

  pcl::PointCloud<pcl::PointXYZ>::Ptr lidar_map_{std::make_shared<pcl::PointCloud<pcl::PointXYZ>>()};
  std::size_t clouds_since_downsample_{0};
  std::size_t lidar_tf_fail_count_{0};
  image_geometry::PinholeCameraModel camera_model_;
  pv_perception::ModuleLocalizer localizer_;
  std::vector<pv_perception::LocalizedModule> last_localized_;
  std::size_t localized_total_{0};
  std::size_t rejected_total_{0};
  std::string last_reject_reason_{"-"};
  std::chrono::steady_clock::time_point last_localize_time_{};

  // Merging sightings into stable modules (step D)
  pv_perception::ModuleTracker tracker_;
  bool tracker_changed_{false};

  // Thermal evaluation (step E)
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr thermal_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr thermal_info_sub_;
  sensor_msgs::msg::CameraInfo::SharedPtr thermal_info_;
  rclcpp::Publisher<ThermalReport>::SharedPtr report_pub_;
  image_geometry::PinholeCameraModel thermal_model_;
  pv_perception::ThermalEvaluator thermal_;
  bool report_changed_{false};
  std::size_t thermal_count_{0};
  std::chrono::steady_clock::time_point last_thermal_time_{};
  std::size_t thermal_info_count_{0};
  std::chrono::steady_clock::time_point last_thermal_info_time_{};
  std::size_t thermal_used_count_{0};
  std::size_t thermal_tf_fail_count_{0};
  std::size_t thermal_rejected_total_{0};
  std::string last_thermal_reject_reason_{"-"};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ModuleDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
