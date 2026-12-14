// Regression tests for module localizer. Fixtures use synthetic inputs to isolate the algorithm.
// Unit tests for ModuleLocalizer with synthetic 3D scenes (no ROS, no Gazebo).
//
// Each test builds a module with known position, size and tilt, a camera above it,
// the 4 corner rays and LiDAR points on the module. Then it checks that the
// localizer gets the known values back.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <random>
#include <string>

#include "pv_perception/module_localizer.hpp"

using pv_perception::LocalizedModule;
using pv_perception::ModuleLocalizer;
using pv_perception::ModuleRays;
using pv_perception::Plane;

namespace
{

constexpr double kPi = 3.14159265358979323846;
double deg(double d) {return d * kPi / 180.0;}

struct Scene
{
  Eigen::Vector3d center;
  Eigen::Matrix3d axes;                     // columns: local x (width), y (height), z (normal)
  double width;
  double height;
  std::array<Eigen::Vector3d, 4> corners;
  ModuleRays rays;
  pcl::PointCloud<pcl::PointXYZ> points;
};

// Module at `center`, roof tilted by `tilt_deg` around the map x axis,
// module turned by `yaw_deg` inside the roof plane, camera at `camera`.
Scene makeScene(
  const Eigen::Vector3d & center, double tilt_deg, double yaw_deg,
  const Eigen::Vector3d & camera, double width = 1.0, double height = 1.7,
  int grid = 6, double noise_m = 0.005, unsigned seed = 1)
{
  Scene s;
  s.center = center;
  s.width = width;
  s.height = height;
  const Eigen::Matrix3d r =
    (Eigen::AngleAxisd(deg(tilt_deg), Eigen::Vector3d::UnitX()) *
    Eigen::AngleAxisd(deg(yaw_deg), Eigen::Vector3d::UnitZ())).toRotationMatrix();
  s.axes = r;
  const Eigen::Vector3d x = r.col(0);
  const Eigen::Vector3d y = r.col(1);

  s.corners[0] = center - 0.5 * width * x - 0.5 * height * y;
  s.corners[1] = center + 0.5 * width * x - 0.5 * height * y;
  s.corners[2] = center + 0.5 * width * x + 0.5 * height * y;
  s.corners[3] = center - 0.5 * width * x + 0.5 * height * y;

  s.rays.origin = camera;
  s.rays.focal_px = 277.0;
  for (int i = 0; i < 4; ++i) {
    s.rays.directions[i] = (s.corners[i] - camera).normalized();
  }

  // LiDAR points on the module surface, with a little measurement noise
  std::mt19937 rng(seed);
  std::normal_distribution<double> n(0.0, noise_m);
  const Eigen::Vector3d z = r.col(2);
  for (int i = 0; i < grid; ++i) {
    for (int j = 0; j < grid; ++j) {
      const double u = (i + 0.5) / grid - 0.5;
      const double v = (j + 0.5) / grid - 0.5;
      const Eigen::Vector3d p = center + u * width * x + v * height * y + n(rng) * z;
      s.points.push_back(pcl::PointXYZ(
        static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())));
    }
  }
  return s;
}

LocalizedModule localizeOk(const Scene & s, const ModuleLocalizer & loc = ModuleLocalizer())
{
  std::string why;
  const auto m = loc.localize(s.rays, s.points, why);
  EXPECT_TRUE(m.has_value()) << "rejected: " << why;
  return m.value_or(LocalizedModule());
}

void expectMatches(const LocalizedModule & m, const Scene & s, double pos_tol = 0.02)
{
  EXPECT_NEAR((m.center - s.center).norm(), 0.0, pos_tol);
  EXPECT_NEAR(m.width_m, s.width, 0.03);
  EXPECT_NEAR(m.height_m, s.height, 0.03);

  const Eigen::Matrix3d r = m.orientation.toRotationMatrix();
  // normal (local z) must match the roof normal within 2 deg
  EXPECT_GT(r.col(2).dot(s.axes.col(2)), std::cos(deg(2.0)));
  // long axis (local y) must be parallel to the true long axis (sign may differ)
  EXPECT_GT(std::abs(r.col(1).dot(s.axes.col(1))), std::cos(deg(2.0)));
  // right-handed frame
  EXPECT_NEAR(r.determinant(), 1.0, 1e-6);
}

}  // namespace

TEST(ModuleLocalizer, IntersectsRayWithPlane)
{
  Plane flat;                               // z = 6  ->  0*x + 0*y + 1*z - 6 = 0
  flat.normal = Eigen::Vector3d::UnitZ();
  flat.d = -6.0;
  const auto hit = ModuleLocalizer::intersect(
    Eigen::Vector3d(0, 0, 16), Eigen::Vector3d(0, 0, -1), flat);
  ASSERT_TRUE(hit.has_value());
  EXPECT_NEAR(hit->z(), 6.0, 1e-9);

  // looking up: plane is behind the camera
  EXPECT_FALSE(ModuleLocalizer::intersect(
    Eigen::Vector3d(0, 0, 16), Eigen::Vector3d(0, 0, 1), flat).has_value());
  // looking sideways: parallel, never hits
  EXPECT_FALSE(ModuleLocalizer::intersect(
    Eigen::Vector3d(0, 0, 16), Eigen::Vector3d(1, 0, 0), flat).has_value());
}

TEST(ModuleLocalizer, FlatRoofModule)
{
  const Scene s = makeScene({5.0, 2.0, 6.0}, 0.0, 0.0, {4.0, 1.0, 16.0});
  const auto m = localizeOk(s);
  expectMatches(m, s);
  EXPECT_NEAR(m.range_m, (s.center - s.rays.origin).norm(), 0.02);
}

TEST(ModuleLocalizer, TiltedRoof30Degrees)
{
  const Scene s = makeScene({5.0, 2.0, 6.0}, 30.0, 0.0, {5.0, -3.0, 15.0});
  expectMatches(localizeOk(s), s);
}

TEST(ModuleLocalizer, TiltedRoofAndTurnedModule)
{
  const Scene s = makeScene({-3.0, 4.0, 7.5}, 35.0, 40.0, {-2.0, 0.0, 17.0});
  expectMatches(localizeOk(s), s);
}

TEST(ModuleLocalizer, NormalPointsOutOfTheRoof)
{
  const Scene s = makeScene({5.0, 2.0, 6.0}, 30.0, 0.0, {5.0, -3.0, 15.0});
  const auto m = localizeOk(s);
  EXPECT_GT(m.orientation.toRotationMatrix().col(2).z(), 0.0);
}

TEST(ModuleLocalizer, SameOrientationWhateverTheCornerOrder)
{
  Scene s = makeScene({5.0, 2.0, 6.0}, 25.0, 15.0, {4.0, 0.0, 16.0});
  const auto a = localizeOk(s);

  // the detector may start at any corner: rotate the order by 2 (= module turned 180 deg)
  std::array<Eigen::Vector3d, 4> d = s.rays.directions;
  for (int i = 0; i < 4; ++i) {
    s.rays.directions[i] = d[(i + 2) % 4];
  }
  const auto b = localizeOk(s);

  EXPECT_NEAR(a.orientation.angularDistance(b.orientation), 0.0, 1e-6);
}

TEST(ModuleLocalizer, IgnoresOutlierPoints)
{
  Scene s = makeScene({5.0, 2.0, 6.0}, 20.0, 0.0, {5.0, 0.0, 16.0}, 1.0, 1.7, 7);
  // 10 stray points (e.g. a cable, a bird, the gutter) far away from the plane
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(-0.5, 0.5);
  for (int i = 0; i < 10; ++i) {
    s.points.push_back(pcl::PointXYZ(
      static_cast<float>(5.0 + u(rng)), static_cast<float>(2.0 + u(rng)),
      static_cast<float>(6.8 + u(rng))));
  }
  expectMatches(localizeOk(s), s);
}

TEST(ModuleLocalizer, RejectsTooFewLidarPoints)
{
  const Scene s = makeScene({5.0, 2.0, 6.0}, 0.0, 0.0, {4.0, 1.0, 16.0}, 1.0, 1.7, 2);   // 4 points
  std::string why;
  EXPECT_FALSE(ModuleLocalizer().localize(s.rays, s.points, why).has_value());
  EXPECT_NE(why.find("LiDAR point"), std::string::npos) << why;
}

TEST(ModuleLocalizer, RejectsWall)
{
  const Scene s = makeScene({5.0, 2.0, 6.0}, 85.0, 0.0, {5.0, -10.0, 8.0});
  std::string why;
  EXPECT_FALSE(ModuleLocalizer().localize(s.rays, s.points, why).has_value());
  EXPECT_NE(why.find("wall"), std::string::npos) << why;
}

TEST(ModuleLocalizer, RejectsWrongSize)
{
  // a dark blue rectangle that is much too small to be a module (e.g. a roof window)
  const Scene s = makeScene({5.0, 2.0, 6.0}, 0.0, 0.0, {4.0, 1.0, 16.0}, 0.5, 0.8);
  std::string why;
  EXPECT_FALSE(ModuleLocalizer().localize(s.rays, s.points, why).has_value());
  EXPECT_NE(why.find("does not match a module"), std::string::npos) << why;
}

TEST(ModuleLocalizer, RejectsNonRectangle)
{
  Scene s = makeScene({5.0, 2.0, 6.0}, 0.0, 0.0, {4.0, 1.0, 16.0});
  // move one corner far sideways: the shape becomes a trapezoid
  const Eigen::Vector3d bad = s.corners[2] + Eigen::Vector3d(0.6, 0.0, 0.0);
  s.rays.directions[2] = (bad - s.rays.origin).normalized();
  std::string why;
  EXPECT_FALSE(ModuleLocalizer().localize(s.rays, s.points, why).has_value());
  EXPECT_NE(why.find("rectangle"), std::string::npos) << why;
}

TEST(ModuleLocalizer, UncertaintyIsNeverZeroAndGrowsWithDistance)
{
  const Scene near = makeScene({5.0, 2.0, 6.0}, 0.0, 0.0, {5.0, 2.0, 11.0});
  const Scene far = makeScene({5.0, 2.0, 6.0}, 0.0, 0.0, {5.0, 2.0, 36.0});
  const auto a = localizeOk(near);
  const auto b = localizeOk(far);
  EXPECT_GT(a.position_variance_m2, 0.0);
  EXPECT_GT(a.rotation_variance_rad2, 0.0);
  EXPECT_GT(b.position_variance_m2, a.position_variance_m2);
}
