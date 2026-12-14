// Regression tests for module detector. Fixtures use synthetic inputs to isolate the algorithm.
// Unit tests for ModuleDetector with synthetic images (no ROS, no Gazebo needed).

#include <gtest/gtest.h>

#include <stdexcept>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "pv_perception/module_detector.hpp"

using pv_perception::ModuleDetector;

namespace
{

const cv::Scalar kRoof(150, 110, 90);     // brownish roof, RGB
const cv::Scalar kModule(30, 50, 120);    // dark blue module, RGB

cv::Mat makeRoof(int width = 320, int height = 240)
{
  return cv::Mat(height, width, CV_8UC3, kRoof);
}

void drawModule(
  cv::Mat & img, cv::Point2f centre, cv::Size2f size, float angle_deg,
  const cv::Scalar & colour = kModule)
{
  cv::Point2f pts[4];
  cv::RotatedRect(centre, size, angle_deg).points(pts);
  std::vector<cv::Point> poly(pts, pts + 4);
  cv::fillConvexPoly(img, poly, colour);
}

}  // namespace

TEST(ModuleDetector, FindsSingleModule)
{
  cv::Mat img = makeRoof();
  drawModule(img, {160.0F, 120.0F}, {60.0F, 100.0F}, 0.0F);

  const auto dets = ModuleDetector().detect(img);

  ASSERT_EQ(dets.size(), 1u);
  EXPECT_NEAR(dets[0].rect.center.x, 160.0, 2.0);
  EXPECT_NEAR(dets[0].rect.center.y, 120.0, 2.0);
  EXPECT_NEAR(dets[0].aspect, 100.0 / 60.0, 0.1);
  EXPECT_GT(dets[0].rectangularity, 0.9);
}

TEST(ModuleDetector, FindsRotatedModule)
{
  cv::Mat img = makeRoof();
  drawModule(img, {160.0F, 120.0F}, {50.0F, 85.0F}, 30.0F);

  const auto dets = ModuleDetector().detect(img);

  ASSERT_EQ(dets.size(), 1u);
  EXPECT_NEAR(dets[0].rect.center.x, 160.0, 2.0);
  EXPECT_NEAR(dets[0].rect.center.y, 120.0, 2.0);
}

TEST(ModuleDetector, FindsSeveralSeparateModules)
{
  cv::Mat img = makeRoof();
  drawModule(img, {70.0F, 120.0F}, {40.0F, 68.0F}, 0.0F);
  drawModule(img, {160.0F, 120.0F}, {40.0F, 68.0F}, 0.0F);
  drawModule(img, {250.0F, 120.0F}, {40.0F, 68.0F}, 0.0F);

  EXPECT_EQ(ModuleDetector().detect(img).size(), 3u);
}

TEST(ModuleDetector, SeparatesNeighboursWithVisibleGap)
{
  cv::Mat img = makeRoof();
  drawModule(img, {130.0F, 120.0F}, {40.0F, 68.0F}, 0.0F);   // right edge at x=150
  drawModule(img, {178.0F, 120.0F}, {40.0F, 68.0F}, 0.0F);   // left edge at x=158 -> 8 px gap

  EXPECT_EQ(ModuleDetector().detect(img).size(), 2u);
}

TEST(ModuleDetector, RejectsModuleCutOffByImageBorder)
{
  cv::Mat img = makeRoof();
  drawModule(img, {15.0F, 120.0F}, {60.0F, 100.0F}, 0.0F);   // left part outside the image

  EXPECT_TRUE(ModuleDetector().detect(img).empty());
}

TEST(ModuleDetector, RejectsSquareBlueArea)
{
  cv::Mat img = makeRoof();
  drawModule(img, {160.0F, 120.0F}, {80.0F, 80.0F}, 0.0F);   // aspect 1.0, e.g. a window

  EXPECT_TRUE(ModuleDetector().detect(img).empty());
}

TEST(ModuleDetector, RejectsSmallNoise)
{
  cv::Mat img = makeRoof();
  drawModule(img, {100.0F, 100.0F}, {6.0F, 10.0F}, 0.0F);
  drawModule(img, {200.0F, 150.0F}, {5.0F, 9.0F}, 0.0F);

  EXPECT_TRUE(ModuleDetector().detect(img).empty());
}

TEST(ModuleDetector, RejectsWrongColour)
{
  cv::Mat img = makeRoof();
  drawModule(img, {160.0F, 120.0F}, {60.0F, 100.0F}, 0.0F, cv::Scalar(200, 40, 40));   // red

  EXPECT_TRUE(ModuleDetector().detect(img).empty());
}

TEST(ModuleDetector, RejectsNonRectangularBlob)
{
  cv::Mat img = makeRoof();
  // L-shape: two blue bars that touch
  cv::rectangle(img, cv::Rect(120, 60, 30, 120), kModule, cv::FILLED);
  cv::rectangle(img, cv::Rect(120, 150, 90, 30), kModule, cv::FILLED);

  EXPECT_TRUE(ModuleDetector().detect(img).empty());
}

TEST(ModuleDetector, RejectsInvalidInput)
{
  const ModuleDetector detector;
  EXPECT_THROW(detector.detect(cv::Mat()), std::invalid_argument);
  EXPECT_THROW(detector.detect(cv::Mat(240, 320, CV_8UC1, cv::Scalar(0))), std::invalid_argument);
}
