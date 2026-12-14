// Fit the supporting plane and intersect calibrated corner rays in map coordinates.
#ifndef PV_PERCEPTION__MODULE_LOCALIZER_HPP_
#define PV_PERCEPTION__MODULE_LOCALIZER_HPP_

#include <array>
#include <cstddef>
#include <optional>
#include <string>

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace pv_perception
{

// Tuning values for turning one image detection into a 3D module.
// The defaults are starting values and must be checked in the Gazebo world.
struct LocalizerParams
{
  // Plane fit through the LiDAR points that lie on the module
  double plane_distance_m = 0.05;    // RANSAC: a point counts as "on the plane" within 5 cm
  int min_plane_points = 8;          // fewer LiDAR points on the module -> no reliable plane
  double min_inlier_ratio = 0.6;     // at least 60 % of the points must lie on the plane
  double max_tilt_deg = 70.0;        // steeper planes are walls, not roofs

  // Expected module size (contract: width = local x, height = local y)
  double expected_width_m = 1.0;     // short side
  double expected_height_m = 1.7;    // long side
  double size_tolerance = 0.25;      // +-25 % accepted

  // The 4 corners on the roof must form a rectangle
  double max_corner_angle_dev_deg = 15.0;

  // Uncertainty model
  double pixel_sigma_px = 1.5;       // how precise the detector corners are, in pixels
  double min_position_sigma_m = 0.02;
};

// The 4 viewing rays from the camera through the 4 detected corners, in the map frame.
struct ModuleRays
{
  Eigen::Vector3d origin{Eigen::Vector3d::Zero()};   // camera position in map
  std::array<Eigen::Vector3d, 4> directions{};       // unit vectors, corners in order around the rectangle
  double focal_px = 0.0;                             // focal length, for the uncertainty
};

// A plane n . x + d = 0 with unit normal n pointing up (out of the roof).
struct Plane
{
  Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
  double d = 0.0;
  double rms_m = 0.0;          // how well the points fit the plane
  std::size_t inliers = 0;
  std::size_t total = 0;
};

// One module located in 3D (map frame), following the Module.msg convention:
// centre = module centre, local x = width, local y = height, local z = normal out of the roof.
struct LocalizedModule
{
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  double width_m = 0.0;
  double height_m = 0.0;
  std::array<Eigen::Vector3d, 4> corners{};
  double range_m = 0.0;                  // distance camera -> module
  double position_variance_m2 = 0.0;     // per axis (x, y, z)
  double rotation_variance_rad2 = 0.0;   // per axis (roll, pitch, yaw)
  Plane plane;
};

// Pure geometry: no ROS inside, so it can be tested without Gazebo.
class ModuleLocalizer
{
public:
  explicit ModuleLocalizer(const LocalizerParams & params = LocalizerParams());

  // Fits a plane through LiDAR points (RANSAC). Returns nothing and a reason on failure.
  std::optional<Plane> fitPlane(
    const pcl::PointCloud<pcl::PointXYZ> & points, std::string & why) const;

  // Where does the ray origin + t * direction (t > 0) hit the plane?
  static std::optional<Eigen::Vector3d> intersect(
    const Eigen::Vector3d & origin, const Eigen::Vector3d & direction, const Plane & plane);

  // Main function: corner rays + LiDAR points on the module -> 3D module.
  std::optional<LocalizedModule> localize(
    const ModuleRays & rays, const pcl::PointCloud<pcl::PointXYZ> & module_points,
    std::string & why) const;

  const LocalizerParams & params() const {return params_;}

private:
  LocalizerParams params_;
};

}  // namespace pv_perception

#endif  // PV_PERCEPTION__MODULE_LOCALIZER_HPP_
