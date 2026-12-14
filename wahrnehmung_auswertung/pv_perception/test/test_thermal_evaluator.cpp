// Regression tests for thermal evaluator. Fixtures use synthetic inputs to isolate the algorithm.
// Unit tests for the thermal evaluation (step E). No ROS, no simulation:
// the tests paint artificial thermal images (degrees C per pixel) with modules
// and hot spots, seen from a camera that looks straight down.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "pv_perception/thermal_evaluator.hpp"

using pv_perception::ThermalEvaluator;
using pv_perception::ThermalImageResult;
using pv_perception::ThermalModule;
using pv_perception::ThermalParams;
using pv_perception::ThermalState;

namespace
{

// Thermal camera like in the simulation: 320 x 240, 60 deg horizontal field of view
constexpr int kW = 320;
constexpr int kH = 240;
constexpr double kFx = 277.0;
constexpr double kCx = 160.0;
constexpr double kCy = 120.0;
constexpr int64_t kSecond = 1000000000LL;

bool project(const Eigen::Vector3d & p, cv::Point2d & px)
{
  if (p.z() <= 0.0) {
    return false;
  }
  px = cv::Point2d(kFx * p.x() / p.z() + kCx, kFx * p.y() / p.z() + kCy);
  return true;
}

// Camera at 'pos', looking straight down (optical frame: z down, image right = map -y)
Eigen::Isometry3d cameraAbove(const Eigen::Vector3d & pos)
{
  Eigen::Matrix3d r;
  r.col(0) = Eigen::Vector3d(0, -1, 0);
  r.col(1) = Eigen::Vector3d(-1, 0, 0);
  r.col(2) = Eigen::Vector3d(0, 0, -1);
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = r;
  t.translation() = pos;
  return t;
}

// A module of house_01 (1.02 x 1.82 m), tilted around the x axis
ThermalModule makeModule(uint32_t id, double x, double y, double z, double tilt_deg = 14.3)
{
  ThermalModule m;
  m.id = id;
  m.center = Eigen::Vector3d(x, y, z);
  m.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(tilt_deg * M_PI / 180.0,
    Eigen::Vector3d::UnitX()));
  m.width_m = 1.02;
  m.height_m = 1.82;
  return m;
}

// Paints a rectangle on a module (u, v = position on the module in meters,
// size_u x size_v) with temperature 'temp_c'
void paintOnModule(
  cv::Mat & img, const Eigen::Isometry3d & map_T_cam, const ThermalModule & m,
  double u, double v, double size_u, double size_v, float temp_c)
{
  const Eigen::Matrix3d r = m.orientation.toRotationMatrix();
  const Eigen::Isometry3d cam_T_map = map_T_cam.inverse();
  std::vector<cv::Point> poly;
  for (const auto & s : {Eigen::Vector2d(-1, -1), Eigen::Vector2d(1, -1),
      Eigen::Vector2d(1, 1), Eigen::Vector2d(-1, 1)})
  {
    const Eigen::Vector3d p = m.center + r * Eigen::Vector3d(
      u + 0.5 * s.x() * size_u, v + 0.5 * s.y() * size_v, 0.0);
    cv::Point2d px;
    project(cam_T_map * p, px);
    poly.emplace_back(cvRound(px.x), cvRound(px.y));
  }
  cv::fillConvexPoly(img, poly, cv::Scalar(temp_c));
}

void paintModule(cv::Mat & img, const Eigen::Isometry3d & cam, const ThermalModule & m, float t)
{
  paintOnModule(img, cam, m, 0.0, 0.0, m.width_m, m.height_m, t);
}

cv::Mat ground(float temp_c = 15.0F)
{
  return cv::Mat(kH, kW, CV_32FC1, cv::Scalar(temp_c));
}

}  // namespace

TEST(ThermalEvaluator, AfterFreezeEveryModuleIsUnobserved)
{
  ThermalEvaluator ev;
  ev.setModules({makeModule(3, 0, 0, 6.6), makeModule(1, 2, 0, 6.6)});

  ASSERT_EQ(ev.measurements().size(), 2u);
  EXPECT_EQ(ev.measurements()[0].module_id, 1u);   // sorted by id
  EXPECT_EQ(ev.measurements()[1].module_id, 3u);
  for (const auto & m : ev.measurements()) {
    EXPECT_EQ(m.state, ThermalState::UNOBSERVED);
    EXPECT_TRUE(std::isnan(m.mean_c));             // contract: never 0 degrees
    EXPECT_TRUE(std::isnan(m.max_c));
    EXPECT_EQ(m.valid_pixels, 0u);
    EXPECT_EQ(m.image_stamp_ns, 0);
    EXPECT_FALSE(m.reason.empty());
  }
}

TEST(ThermalEvaluator, NormalModuleGivesMeanAndMaxFromThisImage)
{
  ThermalEvaluator ev;
  const auto mod = makeModule(1, 10, 0, 6.6);
  ev.setModules({mod});
  const auto cam = cameraAbove({10, 0, 11.6});   // 5 m above the module

  cv::Mat img = ground();
  paintModule(img, cam, mod, 25.0F);
  paintOnModule(img, cam, mod, 0.2, 0.3, 0.25, 0.25, 28.0F);   // a bit warmer, no hotspot

  ThermalImageResult res;
  EXPECT_TRUE(ev.evaluate(img, cam, project, 7 * kSecond, &res));
  EXPECT_EQ(res.modules_in_view, 1u);
  EXPECT_EQ(res.accepted, 1u);

  const auto & m = ev.measurements()[0];
  EXPECT_EQ(m.state, ThermalState::VALID_NORMAL);
  EXPECT_EQ(m.image_stamp_ns, 7 * kSecond);
  EXPECT_NEAR(m.max_c, 28.0F, 1e-4);
  EXPECT_GT(m.mean_c, 25.0F);
  EXPECT_LT(m.mean_c, 25.5F);
  EXPECT_GE(m.valid_pixels, 30u);
  EXPECT_EQ(ev.validCount(), 1u);
  EXPECT_EQ(ev.hotspotCount(), 0u);
}

TEST(ThermalEvaluator, HotSpotLikeInHouse01IsFound)
{
  // house_01: modules at 25 C, hot spot boxes 0.25 x 0.25 m at 70 C
  ThermalEvaluator ev;
  const auto hot = makeModule(1, 10.22, 0.03, 6.62);
  const auto normal = makeModule(2, 8.92, 0.03, 6.62);
  ev.setModules({hot, normal});
  const auto cam = cameraAbove({9.6, 0.0, 11.6});

  cv::Mat img = ground();
  paintModule(img, cam, hot, 25.0F);
  paintModule(img, cam, normal, 25.0F);
  paintOnModule(img, cam, hot, -0.2, 0.0, 0.25, 0.25, 70.0F);

  ev.evaluate(img, cam, project, 1 * kSecond);
  EXPECT_EQ(ev.measurements()[0].state, ThermalState::VALID_HOTSPOT);
  EXPECT_NEAR(ev.measurements()[0].max_c, 70.0F, 1e-4);
  EXPECT_EQ(ev.measurements()[1].state, ThermalState::VALID_NORMAL);
  EXPECT_EQ(ev.hotspotCount(), 1u);
}

TEST(ThermalEvaluator, ModuleOutsideTheImageStaysUnobserved)
{
  ThermalEvaluator ev;
  ev.setModules({makeModule(1, 30, 0, 6.6)});   // 20 m away
  ThermalImageResult res;
  EXPECT_FALSE(ev.evaluate(ground(), cameraAbove({10, 0, 11.6}), project, kSecond, &res));
  EXPECT_EQ(res.modules_in_view, 0u);
  EXPECT_EQ(ev.measurements()[0].state, ThermalState::UNOBSERVED);
}

TEST(ThermalEvaluator, ModuleAtTheImageBorderIsRejected)
{
  ThermalEvaluator ev;
  const auto mod = makeModule(1, 10, 2.8, 6.6);   // half outside the image
  ev.setModules({mod});
  const auto cam = cameraAbove({10, 0, 11.6});
  cv::Mat img = ground();
  paintModule(img, cam, mod, 25.0F);

  ev.evaluate(img, cam, project, kSecond);
  const auto & m = ev.measurements()[0];
  EXPECT_EQ(m.state, ThermalState::REJECTED);
  EXPECT_NE(m.reason.find("border"), std::string::npos);
  EXPECT_TRUE(std::isnan(m.mean_c));
  EXPECT_EQ(m.valid_pixels, 0u);
}

TEST(ThermalEvaluator, TooFewPixelsWhenFarAway)
{
  ThermalParams p;
  p.min_valid_pixels = 30;
  ThermalEvaluator ev(p);
  const auto mod = makeModule(1, 10, 0, 6.6);
  ev.setModules({mod});
  const auto cam = cameraAbove({10, 0, 86.6});   // 80 m above: inner area only ~15 pixels
  cv::Mat img = ground();
  paintModule(img, cam, mod, 25.0F);

  ev.evaluate(img, cam, project, kSecond);
  EXPECT_EQ(ev.measurements()[0].state, ThermalState::REJECTED);
}

TEST(ThermalEvaluator, InvalidTemperaturePixelsDoNotCount)
{
  ThermalEvaluator ev;
  const auto mod = makeModule(1, 10, 0, 6.6);
  ev.setModules({mod});
  const auto cam = cameraAbove({10, 0, 11.6});

  cv::Mat img = ground();
  paintModule(img, cam, mod, std::numeric_limits<float>::quiet_NaN());   // all invalid
  ev.evaluate(img, cam, project, kSecond);
  EXPECT_EQ(ev.measurements()[0].state, ThermalState::REJECTED);
  EXPECT_NE(ev.measurements()[0].reason.find("valid temperature"), std::string::npos);

  // half invalid: accepted, NaN pixels are simply left out of mean and max
  img = ground();
  paintModule(img, cam, mod, 25.0F);
  paintOnModule(img, cam, mod, 0.0, -0.45, 1.02, 0.91, std::numeric_limits<float>::quiet_NaN());
  ev.evaluate(img, cam, project, 2 * kSecond);
  EXPECT_EQ(ev.measurements()[0].state, ThermalState::VALID_NORMAL);
  EXPECT_NEAR(ev.measurements()[0].mean_c, 25.0F, 1e-4);
}

TEST(ThermalEvaluator, ValidMeasurementSurvivesALaterRejectedImage)
{
  ThermalEvaluator ev;
  const auto mod = makeModule(1, 10, 0, 6.6);
  ev.setModules({mod});

  const auto cam_good = cameraAbove({10, 0, 11.6});
  cv::Mat img = ground();
  paintModule(img, cam_good, mod, 25.0F);
  ev.evaluate(img, cam_good, project, 1 * kSecond);
  ASSERT_EQ(ev.measurements()[0].state, ThermalState::VALID_NORMAL);

  // later image: module at the border -> rejected, but the old result stays
  const auto cam_border = cameraAbove({10, -2.8, 11.6});
  img = ground();
  paintModule(img, cam_border, mod, 25.0F);
  ThermalImageResult res;
  EXPECT_FALSE(ev.evaluate(img, cam_border, project, 2 * kSecond, &res));
  EXPECT_EQ(res.rejected, 1u);                         // diagnostics sees the failure
  EXPECT_EQ(ev.measurements()[0].state, ThermalState::VALID_NORMAL);
  EXPECT_EQ(ev.measurements()[0].image_stamp_ns, 1 * kSecond);   // time unchanged
}

TEST(ThermalEvaluator, LateOlderImageDoesNotOverwriteNewerMeasurement)
{
  ThermalEvaluator ev;
  const auto mod = makeModule(1, 10, 0, 6.6);
  ev.setModules({mod});
  const auto cam = cameraAbove({10, 0, 11.6});

  cv::Mat normal = ground();
  paintModule(normal, cam, mod, 25.0F);
  ev.evaluate(normal, cam, project, 5 * kSecond);

  cv::Mat hot = ground();
  paintModule(hot, cam, mod, 25.0F);
  paintOnModule(hot, cam, mod, 0.0, 0.0, 0.25, 0.25, 70.0F);
  EXPECT_FALSE(ev.evaluate(hot, cam, project, 4 * kSecond));   // arrives late
  EXPECT_EQ(ev.measurements()[0].state, ThermalState::VALID_NORMAL);
  EXPECT_EQ(ev.measurements()[0].image_stamp_ns, 5 * kSecond);

  EXPECT_TRUE(ev.evaluate(hot, cam, project, 6 * kSecond));    // newer: replaces it
  EXPECT_EQ(ev.measurements()[0].state, ThermalState::VALID_HOTSPOT);
}

TEST(ThermalEvaluator, ModuleCoveredByAnotherIsRejected)
{
  ThermalEvaluator ev;
  const auto low = makeModule(1, 10, 0, 6.6, 0.0);
  const auto high = makeModule(2, 10.4, 0, 8.6, 0.0);   // 2 m higher, half on top of 'low'
  ev.setModules({low, high});
  const auto cam = cameraAbove({10.2, 0, 13.6});

  cv::Mat img = ground();
  paintModule(img, cam, low, 25.0F);
  paintModule(img, cam, high, 30.0F);   // painted last = in front

  ev.evaluate(img, cam, project, kSecond);
  EXPECT_EQ(ev.measurements()[0].state, ThermalState::REJECTED);
  EXPECT_NE(ev.measurements()[0].reason.find("covered"), std::string::npos);
  EXPECT_EQ(ev.measurements()[1].state, ThermalState::VALID_NORMAL);
  EXPECT_NEAR(ev.measurements()[1].mean_c, 30.0F, 1e-4);   // no pixels of the module behind
}

TEST(ThermalEvaluator, SteepViewingAngleIsRejected)
{
  ThermalEvaluator ev;
  const auto mod = makeModule(1, 10, 0, 6.6, 70.0);   // 70 deg tilted, camera straight above
  ev.setModules({mod});
  const auto cam = cameraAbove({10, 0, 11.6});
  cv::Mat img = ground();
  paintModule(img, cam, mod, 25.0F);

  ev.evaluate(img, cam, project, kSecond);
  EXPECT_EQ(ev.measurements()[0].state, ThermalState::REJECTED);
  EXPECT_NE(ev.measurements()[0].reason.find("viewing angle"), std::string::npos);
}

TEST(ThermalEvaluator, ResetForgetsTheModules)
{
  ThermalEvaluator ev;
  ev.setModules({makeModule(1, 10, 0, 6.6)});
  ev.reset();
  EXPECT_FALSE(ev.hasModules());
  EXPECT_TRUE(ev.measurements().empty());
  EXPECT_FALSE(ev.evaluate(ground(), cameraAbove({10, 0, 11.6}), project, kSecond));
}
