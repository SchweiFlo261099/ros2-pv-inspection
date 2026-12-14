// Segment the RGB image and test candidate panel contours before geometric localisation.
#ifndef PV_PERCEPTION__MODULE_DETECTOR_HPP_
#define PV_PERCEPTION__MODULE_DETECTOR_HPP_

#include <array>
#include <vector>

#include <opencv2/core.hpp>

namespace pv_perception
{

// All tuning values of the detector in one place.
// The defaults are starting values for dark blue modules and MUST be
// checked against images of the real Gazebo world.
struct DetectorParams
{
  // Colour range in HSV (OpenCV scale: H 0..179, S 0..255, V 0..255)
  int h_min = 90;    // blue starts around 90 ...
  int h_max = 140;   // ... and ends around 140
  int s_min = 60;    // ignore grey/white (low saturation)
  int s_max = 255;
  int v_min = 20;    // ignore pure black shadows
  int v_max = 220;   // ignore bright reflections

  // Cleaning the mask
  int open_kernel_px = 3;    // removes small noise dots
  int close_kernel_px = 3;   // fills small gaps (e.g. cell grid lines)

  // Which blobs count as a module
  double min_area_px = 150.0;          // too small = noise or too far away
  double max_area_fraction = 0.25;     // bigger than 25 % of the image = not one module
  double min_aspect = 1.2;             // long side / short side
  double max_aspect = 2.5;             // a 1.0 m x 1.7 m module has 1.7
  double min_rectangularity = 0.80;    // how well the blob fills its rectangle (1.0 = perfect)
  int border_margin_px = 2;            // blobs touching the image edge are cut off -> reject
};

// One detected module, everything in pixel coordinates of the input image.
struct ModuleDetection
{
  cv::RotatedRect rect;                 // centre, size (w, h) and angle in degrees
  std::array<cv::Point2f, 4> corners;   // the 4 corner points
  double area_px = 0.0;                 // area of the blob
  double aspect = 0.0;                  // long side / short side
  double rectangularity = 0.0;          // blob area / rectangle area (0..1)
};

// Finds rectangular, module-coloured regions in an RGB image.
// Contains no ROS code, so it can be tested with plain image files.
class ModuleDetector
{
public:
  explicit ModuleDetector(const DetectorParams & params = DetectorParams());

  // Main function: RGB image in (CV_8UC3, channel order R,G,B), detections out.
  std::vector<ModuleDetection> detect(const cv::Mat & rgb_image) const;

  // Step 1+2 on its own: black/white mask of "module-coloured" pixels.
  // Public so you can look at it while tuning the colour range.
  cv::Mat makeMask(const cv::Mat & rgb_image) const;

  // Draws the detections into an image (for debugging and screenshots).
  static void drawDetections(cv::Mat & image, const std::vector<ModuleDetection> & detections);

  const DetectorParams & params() const {return params_;}

private:
  DetectorParams params_;
};

}  // namespace pv_perception

#endif  // PV_PERCEPTION__MODULE_DETECTOR_HPP_
