// Run the RGB detector on an image file without a running Gazebo or ROS graph.
// Small command line tool to try the ModuleDetector on an image file, without ROS.
//
// Usage:  ros2 run pv_perception detector_tool <image.png> [output_prefix]
// Writes: <output_prefix>_mask.png        (what the colour filter sees)
//         <output_prefix>_detections.png  (detected modules drawn in green)

#include <cstdio>
#include <string>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "pv_perception/module_detector.hpp"

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::printf("Usage: %s <image> [output_prefix]\n", argv[0]);
    return 1;
  }
  const std::string input = argv[1];
  const std::string prefix = (argc >= 3) ? argv[2] : "detector";

  // imread loads files as BGR (OpenCV's default order) ...
  const cv::Mat bgr = cv::imread(input, cv::IMREAD_COLOR);
  if (bgr.empty()) {
    std::printf("Could not read image '%s'\n", input.c_str());
    return 1;
  }
  // ... but the detector expects RGB, like the images from ROS.
  cv::Mat rgb;
  cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);

  const pv_perception::ModuleDetector detector;
  const auto detections = detector.detect(rgb);

  std::printf("Image %dx%d: %zu module(s) detected\n", rgb.cols, rgb.rows, detections.size());
  for (std::size_t i = 0; i < detections.size(); ++i) {
    const auto & d = detections[i];
    std::printf(
      "  #%zu centre=(%.1f, %.1f) size=%.1fx%.1f angle=%.1f deg area=%.0f px "
      "aspect=%.2f rectangularity=%.2f\n",
      i, d.rect.center.x, d.rect.center.y, d.rect.size.width, d.rect.size.height,
      d.rect.angle, d.area_px, d.aspect, d.rectangularity);
  }

  cv::imwrite(prefix + "_mask.png", detector.makeMask(rgb));
  cv::Mat annotated = bgr.clone();
  pv_perception::ModuleDetector::drawDetections(annotated, detections);
  cv::imwrite(prefix + "_detections.png", annotated);
  std::printf("Wrote %s_mask.png and %s_detections.png\n", prefix.c_str(), prefix.c_str());
  return 0;
}
