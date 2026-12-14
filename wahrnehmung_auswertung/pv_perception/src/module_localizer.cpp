// Fit the supporting plane and intersect calibrated corner rays in map coordinates.
#include "pv_perception/module_localizer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>

#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>

namespace pv_perception
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

double deg2rad(double deg) {return deg * kPi / 180.0;}

std::string fmt(double v)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.2f", v);
  return std::string(buf);
}

}  // namespace

ModuleLocalizer::ModuleLocalizer(const LocalizerParams & params)
: params_(params)
{
}

std::optional<Plane> ModuleLocalizer::fitPlane(
  const pcl::PointCloud<pcl::PointXYZ> & points, std::string & why) const
{
  if (points.size() < static_cast<std::size_t>(params_.min_plane_points)) {
    why = "only " + std::to_string(points.size()) + " LiDAR point(s) on the module, need " +
      std::to_string(params_.min_plane_points);
    return std::nullopt;
  }

  // RANSAC: repeatedly pick 3 random points, build a plane, count how many points
  // lie within plane_distance_m of it. The plane with the most supporters wins.
  // Outliers (e.g. a chimney edge or a stray ground point) simply don't count.
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>(points);
  pcl::SACSegmentation<pcl::PointXYZ> seg;
  seg.setOptimizeCoefficients(true);         // refine the winner with all its inliers
  seg.setModelType(pcl::SACMODEL_PLANE);
  seg.setMethodType(pcl::SAC_RANSAC);
  seg.setDistanceThreshold(params_.plane_distance_m);
  seg.setMaxIterations(200);
  seg.setInputCloud(cloud);

  pcl::PointIndices inliers;
  pcl::ModelCoefficients coeffs;
  seg.segment(inliers, coeffs);

  if (inliers.indices.empty() || coeffs.values.size() != 4) {
    why = "no plane found in the LiDAR points";
    return std::nullopt;
  }

  // Plane a*x + b*y + c*z + d = 0, normalised so that the normal has length 1
  Eigen::Vector3d n(coeffs.values[0], coeffs.values[1], coeffs.values[2]);
  double d = coeffs.values[3];
  const double len = n.norm();
  if (!(len > 1e-9)) {
    why = "degenerate plane";
    return std::nullopt;
  }
  n /= len;
  d /= len;

  // Contract: local z = normal OUT of the roof, i.e. pointing up
  if (n.z() < 0.0) {
    n = -n;
    d = -d;
  }

  // A roof is never steeper than max_tilt_deg; anything steeper is a wall
  const double tilt_deg = std::acos(std::clamp(n.z(), -1.0, 1.0)) * 180.0 / kPi;
  if (tilt_deg > params_.max_tilt_deg) {
    why = "plane is " + fmt(tilt_deg) + " deg steep (wall, not a roof)";
    return std::nullopt;
  }

  const double ratio = static_cast<double>(inliers.indices.size()) / points.size();
  if (ratio < params_.min_inlier_ratio) {
    why = "only " + fmt(100.0 * ratio) + " % of the LiDAR points lie on one plane";
    return std::nullopt;
  }

  // How well do the inliers fit? (root mean square distance)
  double sum_sq = 0.0;
  for (const int idx : inliers.indices) {
    const auto & p = points[static_cast<std::size_t>(idx)];
    const double dist = n.dot(Eigen::Vector3d(p.x, p.y, p.z)) + d;
    sum_sq += dist * dist;
  }

  Plane plane;
  plane.normal = n;
  plane.d = d;
  plane.rms_m = std::sqrt(sum_sq / inliers.indices.size());
  plane.inliers = inliers.indices.size();
  plane.total = points.size();
  return plane;
}

std::optional<Eigen::Vector3d> ModuleLocalizer::intersect(
  const Eigen::Vector3d & origin, const Eigen::Vector3d & direction, const Plane & plane)
{
  // Point on the ray: x = origin + t * direction
  // On the plane:     n . x + d = 0
  // => t = -(n . origin + d) / (n . direction)
  const double denom = plane.normal.dot(direction);
  if (std::abs(denom) < 1e-9) {
    return std::nullopt;   // ray runs parallel to the plane
  }
  const double t = -(plane.normal.dot(origin) + plane.d) / denom;
  if (!(t > 0.0) || !std::isfinite(t)) {
    return std::nullopt;   // plane is behind the camera
  }
  return origin + t * direction;
}

std::optional<LocalizedModule> ModuleLocalizer::localize(
  const ModuleRays & rays, const pcl::PointCloud<pcl::PointXYZ> & module_points,
  std::string & why) const
{
  // 1) Which plane does the module lie on?
  const auto plane = fitPlane(module_points, why);
  if (!plane) {
    return std::nullopt;
  }

  // 2) Shoot the 4 corner rays onto that plane -> 4 corners in 3D
  LocalizedModule m;
  m.plane = *plane;
  for (std::size_t i = 0; i < 4; ++i) {
    const auto hit = intersect(rays.origin, rays.directions[i], *plane);
    if (!hit) {
      why = "corner ray " + std::to_string(i) + " does not hit the module plane";
      return std::nullopt;
    }
    m.corners[i] = *hit;
  }

  // 3) Do the 4 corners form a rectangle?
  std::array<Eigen::Vector3d, 4> edge;
  for (std::size_t i = 0; i < 4; ++i) {
    edge[i] = m.corners[(i + 1) % 4] - m.corners[i];
  }
  for (std::size_t i = 0; i < 4; ++i) {
    const Eigen::Vector3d & a = edge[i];
    const Eigen::Vector3d & b = edge[(i + 1) % 4];
    const double cos_angle = std::abs(a.dot(b)) / (a.norm() * b.norm());
    const double angle_from_right_deg = std::asin(std::clamp(cos_angle, 0.0, 1.0)) * 180.0 / kPi;
    if (!(angle_from_right_deg <= params_.max_corner_angle_dev_deg)) {
      why = "corners are not a rectangle (corner " + std::to_string((i + 1) % 4) + " is " +
        fmt(angle_from_right_deg) + " deg off 90)";
      return std::nullopt;
    }
  }

  // 4) Real size in metres: average the two opposite edges
  const double side_a = 0.5 * (edge[0].norm() + edge[2].norm());
  const double side_b = 0.5 * (edge[1].norm() + edge[3].norm());
  m.width_m = std::min(side_a, side_b);    // contract: width = short side = local x
  m.height_m = std::max(side_a, side_b);   // height = long side = local y

  const double w_err = std::abs(m.width_m - params_.expected_width_m) / params_.expected_width_m;
  const double h_err = std::abs(m.height_m - params_.expected_height_m) / params_.expected_height_m;
  if (w_err > params_.size_tolerance || h_err > params_.size_tolerance) {
    why = "size " + fmt(m.width_m) + " x " + fmt(m.height_m) + " m does not match a module (" +
      fmt(params_.expected_width_m) + " x " + fmt(params_.expected_height_m) + " m)";
    return std::nullopt;
  }

  // 5) Centre = mean of the 4 corners
  m.center = 0.25 * (m.corners[0] + m.corners[1] + m.corners[2] + m.corners[3]);

  // 6) Orientation: local z = roof normal, local y = long edge, local x = y cross z
  const Eigen::Vector3d z_axis = plane->normal;
  Eigen::Vector3d y_axis = (side_a >= side_b) ? Eigen::Vector3d(edge[0] - edge[2]) :
    Eigen::Vector3d(edge[1] - edge[3]);            // both long edges, pointing the same way
  y_axis -= y_axis.dot(z_axis) * z_axis;          // make sure it lies exactly in the plane
  y_axis.normalize();
  // A rectangle looks the same rotated by 180 deg. Pick one fixed direction, so the same
  // module gets the same orientation in every image: the larger of the x/y components
  // must be positive. (Deciding by x alone flips randomly for modules whose long side
  // points north-south, where x is only measurement noise.)
  const bool x_dominant = std::abs(y_axis.x()) >= std::abs(y_axis.y());
  if ((x_dominant && y_axis.x() < 0.0) || (!x_dominant && y_axis.y() < 0.0)) {
    y_axis = -y_axis;
  }
  const Eigen::Vector3d x_axis = y_axis.cross(z_axis).normalized();

  Eigen::Matrix3d rot;
  rot.col(0) = x_axis;
  rot.col(1) = y_axis;
  rot.col(2) = z_axis;
  m.orientation = Eigen::Quaterniond(rot).normalized();

  // 7) Uncertainty (simple model): one pixel at distance r is r / f metres on the roof,
  //    plus how noisy the plane fit was. Never zero (contract).
  m.range_m = (m.center - rays.origin).norm();
  const double sigma_lateral =
    rays.focal_px > 0.0 ? m.range_m * params_.pixel_sigma_px / rays.focal_px : 0.1;
  const double sigma = std::max(
    std::sqrt(sigma_lateral * sigma_lateral + plane->rms_m * plane->rms_m),
    params_.min_position_sigma_m);
  m.position_variance_m2 = sigma * sigma;
  const double sigma_rot = std::max(sigma / m.width_m, deg2rad(1.0));
  m.rotation_variance_rad2 = sigma_rot * sigma_rot;

  return m;
}

}  // namespace pv_perception
