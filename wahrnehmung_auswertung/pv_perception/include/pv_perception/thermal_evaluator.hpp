// Project frozen panel geometry into the thermal image and assess valid pixels.
#pragma once

// Step E: thermal evaluation of the frozen module map (no ROS inside).
//
// For every thermal image:
//   1. project each frozen module into the image (pose + size from the map),
//   2. check: completely in the image? seen from the front at a usable angle?
//      covered by another module? enough valid temperature pixels?
//   3. accepted: mean and maximum temperature of the module's inner area,
//      both from THIS image, and the hotspot rule (max - mean >= hotspot_delta_k).
//
// The results follow the rules of docs/ARCHITEKTUR.md (ModuleMeasurement):
//   - one entry per frozen module, also for modules without a measurement,
//   - without an accepted measurement: UNOBSERVED / REJECTED, temperatures NaN, 0 pixels,
//   - a valid measurement stays when a later image is rejected,
//   - an older (late) image never overwrites a newer measurement.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace pv_perception
{

// Same numbers as the constants in pv_interfaces/msg/ModuleMeasurement.msg
enum class ThermalState : uint8_t
{
  UNOBSERVED = 0,
  REJECTED = 1,
  VALID_NORMAL = 2,
  VALID_HOTSPOT = 3
};

struct ThermalParams
{
  int min_valid_pixels = 30;          // contract parameter min_valid_thermal_pixels
  double hotspot_delta_k = 10.0;      // hotspot if (max - mean) >= this many Kelvin
  double inner_margin = 0.10;         // ignore the outer 10 % on every side (frame, edge pixels)
  double max_view_angle_deg = 60.0;   // steeper views give wrong temperatures (reflection)
  int border_margin_px = 2;           // module must be this far inside the image
  double max_occluded_fraction = 0.05;   // at most 5 % of the inner area covered by another module
};

// One module of the frozen map. Convention: local x = width, local y = height,
// local z = normal out of the roof (same as in the module map).
struct ThermalModule
{
  uint32_t id{0};
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  double width_m{0.0};
  double height_m{0.0};
};

// The current result for one module (one entry of the ThermalReport)
struct ThermalMeasurement
{
  uint32_t module_id{0};
  ThermalState state{ThermalState::UNOBSERVED};
  int64_t image_stamp_ns{0};           // time of the accepted image (0 = none)
  float mean_c{std::numeric_limits<float>::quiet_NaN()};
  float max_c{std::numeric_limits<float>::quiet_NaN()};
  uint32_t valid_pixels{0};
  std::string reason{"not observed yet"};
};

// Point in the camera's optical frame (z forward) -> pixel.
// Returns false if the point cannot be projected (e.g. behind the camera).
using ProjectFn = std::function<bool(const Eigen::Vector3d & p_cam, cv::Point2d & pixel)>;

// What happened with one image (for diagnostics)
struct ThermalImageResult
{
  std::size_t modules_in_view{0};
  std::size_t accepted{0};
  std::size_t rejected{0};
  std::string last_reject_reason;
};

class ThermalEvaluator
{
public:
  explicit ThermalEvaluator(const ThermalParams & params = ThermalParams());

  // After the freeze: one UNOBSERVED entry per module (sorted by id)
  void setModules(const std::vector<ThermalModule> & modules);

  // New mission: forget everything
  void reset();

  // temps_c: CV_32FC1, one temperature in degrees C per pixel, NaN = invalid.
  // map_T_cam: pose of the thermal camera's optical frame in 'map' at the image time.
  // Returns true if the report changed.
  bool evaluate(
    const cv::Mat & temps_c, const Eigen::Isometry3d & map_T_cam,
    const ProjectFn & project, int64_t stamp_ns, ThermalImageResult * result = nullptr);

  const std::vector<ThermalMeasurement> & measurements() const {return measurements_;}
  bool hasModules() const {return !modules_.empty();}
  std::size_t validCount() const;
  std::size_t hotspotCount() const;
  const ThermalParams & params() const {return params_;}

private:
  ThermalParams params_;
  std::vector<ThermalModule> modules_;            // sorted by id
  std::vector<ThermalMeasurement> measurements_;  // same order as modules_
};

}  // namespace pv_perception
