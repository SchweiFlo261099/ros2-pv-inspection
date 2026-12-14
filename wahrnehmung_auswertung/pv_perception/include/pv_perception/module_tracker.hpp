// Associate repeated detections while preserving module identity throughout one mission.
#ifndef PV_PERCEPTION__MODULE_TRACKER_HPP_
#define PV_PERCEPTION__MODULE_TRACKER_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Geometry>

#include "pv_perception/module_localizer.hpp"

namespace pv_perception
{

// Tuning values for merging repeated sightings into one module.
// Starting values; later parameters (contract: min_module_confidence,
// max_module_position_stddev_m).
struct TrackerParams
{
  double gate_m = 0.45;                 // sightings closer than this belong to the same module
  double max_normal_angle_deg = 20.0;   // ... and their roof normals must roughly agree
  int min_observations = 3;             // sightings needed before a module enters the map
  double max_position_sigma_m = 0.15;   // a module enters the map only if this precise
  double min_confidence = 0.5;          // ... and at least this confident
  double min_position_sigma_m = 0.02;   // never claim better than 2 cm
  double tentative_timeout_s = 5.0;     // forget unconfirmed candidates not seen for this long
};

// One module the tracker knows about (map frame).
struct TrackedModule
{
  uint32_t id = 0;                      // 0 = not confirmed yet; confirmed IDs start at 1
  bool confirmed = false;
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  double width_m = 0.0;
  double height_m = 0.0;
  double position_variance_m2 = 0.0;    // per axis
  double rotation_variance_rad2 = 0.0;  // per axis
  double confidence = 0.0;              // algorithm score 0..1, not a probability
  uint32_t observations = 0;
  int64_t last_seen_ns = 0;             // stamp of the latest image that saw it

  // running sums for the averages (internal)
  double weight_sum = 0.0;
  Eigen::Vector3d weighted_pos_sum{Eigen::Vector3d::Zero()};
  Eigen::Vector4d quat_sum{Eigen::Vector4d::Zero()};
  double width_sum = 0.0;
  double height_sum = 0.0;
  double rot_var_sum = 0.0;
  Eigen::Vector3d mean_pos{Eigen::Vector3d::Zero()};   // plain mean (for the spread)
  double spread_m2 = 0.0;                              // sum of squared deviations (Welford)
};

// Turns many single-image sightings into a stable list of modules.
// Pure C++ (Eigen only), so it can be tested without ROS.
class ModuleTracker
{
public:
  explicit ModuleTracker(const TrackerParams & params = TrackerParams());

  // Adds all sightings of one image. Returns true if the confirmed modules changed.
  bool update(const std::vector<LocalizedModule> & sightings, int64_t stamp_ns);

  // Confirmed modules, sorted by ID (these go into the map).
  std::vector<TrackedModule> confirmed() const;

  std::size_t confirmedCount() const;
  std::size_t tentativeCount() const;

  // New mission: forget everything, IDs start at 1 again.
  void reset();

  const TrackerParams & params() const {return params_;}

private:
  void addSighting(TrackedModule & t, const LocalizedModule & s, int64_t stamp_ns) const;
  void refresh(TrackedModule & t) const;

  TrackerParams params_;
  std::vector<TrackedModule> tracks_;
  uint32_t next_id_ = 1;
};

}  // namespace pv_perception

#endif  // PV_PERCEPTION__MODULE_TRACKER_HPP_
