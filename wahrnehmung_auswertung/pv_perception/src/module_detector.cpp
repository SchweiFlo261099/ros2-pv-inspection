// Segment the RGB image and test candidate panel contours before geometric localisation.
#include "pv_perception/module_detector.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace pv_perception
{

ModuleDetector::ModuleDetector(const DetectorParams & params)
: params_(params)
{
}

cv::Mat ModuleDetector::makeMask(const cv::Mat & rgb_image) const
{
  if (rgb_image.empty() || rgb_image.type() != CV_8UC3) {
    throw std::invalid_argument("ModuleDetector expects a non-empty 8-bit RGB image (CV_8UC3)");
  }

  // Step 1: RGB -> HSV. In HSV the colour (H) is separated from brightness (V),
  // so a module stays "blue" even when it is in shadow or in sunlight.
  // Our ROS images are RGB, therefore COLOR_RGB2HSV (not BGR2HSV!).
  cv::Mat hsv;
  cv::cvtColor(rgb_image, hsv, cv::COLOR_RGB2HSV);

  // Step 2: keep only pixels inside the colour range -> white (255), all others black (0).
  cv::Mat mask;
  cv::inRange(
    hsv,
    cv::Scalar(params_.h_min, params_.s_min, params_.v_min),
    cv::Scalar(params_.h_max, params_.s_max, params_.v_max),
    mask);

  // Step 3: clean the mask.
  // "Open" removes small white noise dots, "close" fills small black gaps
  // inside a module (for example the thin lines between solar cells).
  if (params_.open_kernel_px > 1) {
    const cv::Mat kernel = cv::getStructuringElement(
      cv::MORPH_RECT, cv::Size(params_.open_kernel_px, params_.open_kernel_px));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
  }
  if (params_.close_kernel_px > 1) {
    const cv::Mat kernel = cv::getStructuringElement(
      cv::MORPH_RECT, cv::Size(params_.close_kernel_px, params_.close_kernel_px));
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
  }
  return mask;
}

std::vector<ModuleDetection> ModuleDetector::detect(const cv::Mat & rgb_image) const
{
  const cv::Mat mask = makeMask(rgb_image);

  // Step 4: find the outline of every white region in the mask.
  // RETR_EXTERNAL = only outer outlines (no holes inside a region).
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  const double image_area = static_cast<double>(rgb_image.cols) * rgb_image.rows;
  const int m = params_.border_margin_px;

  std::vector<ModuleDetection> detections;

  // Step 5: check every region. Each "continue" means "this is not a module".
  for (const auto & contour : contours) {
    // 5a: size
    const double area = cv::contourArea(contour);
    if (area < params_.min_area_px || area > params_.max_area_fraction * image_area) {
      continue;
    }

    // 5b: touching the image border -> module is only partly visible -> its size is wrong
    const cv::Rect box = cv::boundingRect(contour);
    if (box.x <= m || box.y <= m ||
      box.x + box.width >= rgb_image.cols - m ||
      box.y + box.height >= rgb_image.rows - m)
    {
      continue;
    }

    // 5c: smallest rotated rectangle around the region (works for any rotation)
    const cv::RotatedRect rect = cv::minAreaRect(contour);
    const double long_side = std::max(rect.size.width, rect.size.height);
    const double short_side = std::min(rect.size.width, rect.size.height);
    if (short_side <= 0.0) {
      continue;
    }

    // 5d: shape: long side / short side must fit a module
    const double aspect = long_side / short_side;
    if (aspect < params_.min_aspect || aspect > params_.max_aspect) {
      continue;
    }

    // 5e: rectangularity: does the region fill its rectangle?
    // A real module ~0.9-1.0, an L-shape or a blob ~0.5-0.7.
    const double rectangularity = area / (long_side * short_side);
    if (rectangularity < params_.min_rectangularity) {
      continue;
    }

    // Passed all checks -> it is a module candidate.
    ModuleDetection det;
    det.rect = rect;
    rect.points(det.corners.data());
    det.area_px = area;
    det.aspect = aspect;
    det.rectangularity = rectangularity;
    detections.push_back(det);
  }

  return detections;
}

void ModuleDetector::drawDetections(
  cv::Mat & image, const std::vector<ModuleDetection> & detections)
{
  const cv::Scalar green(0, 255, 0);   // green is (0,255,0) in RGB and in BGR
  const cv::Scalar white(255, 255, 255);

  for (std::size_t i = 0; i < detections.size(); ++i) {
    const auto & c = detections[i].corners;
    for (int k = 0; k < 4; ++k) {
      cv::line(image, c[k], c[(k + 1) % 4], green, 2);
    }
    cv::circle(image, detections[i].rect.center, 3, green, -1);
    cv::putText(
      image, std::to_string(i), detections[i].rect.center + cv::Point2f(5.0F, -5.0F),
      cv::FONT_HERSHEY_SIMPLEX, 0.5, white, 1);
  }
}

}  // namespace pv_perception
