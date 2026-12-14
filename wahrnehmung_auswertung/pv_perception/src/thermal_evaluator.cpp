// Project frozen panel geometry into the thermal image and assess valid pixels.
#include "pv_perception/thermal_evaluator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

#include <opencv2/imgproc.hpp>

namespace pv_perception
{

namespace
{

// The 4 corners of a rectangle on the module, in 'map'.
// shrink = 0 gives the outer corners, 0.1 the corners of the inner area.
std::array<Eigen::Vector3d, 4> moduleCorners(const ThermalModule & m, double shrink)
{
  const double hw = (0.5 - shrink) * m.width_m;
  const double hh = (0.5 - shrink) * m.height_m;
  const Eigen::Matrix3d r = m.orientation.toRotationMatrix();
  return {
    m.center + r * Eigen::Vector3d(-hw, -hh, 0.0),
    m.center + r * Eigen::Vector3d(hw, -hh, 0.0),
    m.center + r * Eigen::Vector3d(hw, hh, 0.0),
    m.center + r * Eigen::Vector3d(-hw, hh, 0.0)};
}

std::string formatNumber(const char * fmt, double value)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), fmt, value);
  return std::string(buf);
}

// What we know about one module in this image
struct InView
{
  std::size_t index{0};               // index into modules_
  double depth_m{0.0};                // distance along the viewing direction
  std::vector<cv::Point> outer;       // projected outer corners (pixels)
  std::vector<cv::Point> inner;       // projected inner area (pixels)
  std::string reject_reason;          // empty = still OK
};

}  // namespace

ThermalEvaluator::ThermalEvaluator(const ThermalParams & params)
: params_(params) {}

void ThermalEvaluator::setModules(const std::vector<ThermalModule> & modules)
{
  modules_ = modules;
  std::sort(modules_.begin(), modules_.end(),
    [](const ThermalModule & a, const ThermalModule & b) {return a.id < b.id;});

  measurements_.clear();
  for (const auto & m : modules_) {
    ThermalMeasurement meas;
    meas.module_id = m.id;
    measurements_.push_back(meas);
  }
}

void ThermalEvaluator::reset()
{
  modules_.clear();
  measurements_.clear();
}

std::size_t ThermalEvaluator::validCount() const
{
  return static_cast<std::size_t>(std::count_if(measurements_.begin(), measurements_.end(),
    [](const ThermalMeasurement & m) {
      return m.state == ThermalState::VALID_NORMAL || m.state == ThermalState::VALID_HOTSPOT;
    }));
}

std::size_t ThermalEvaluator::hotspotCount() const
{
  return static_cast<std::size_t>(std::count_if(measurements_.begin(), measurements_.end(),
    [](const ThermalMeasurement & m) {return m.state == ThermalState::VALID_HOTSPOT;}));
}

bool ThermalEvaluator::evaluate(
  const cv::Mat & temps_c, const Eigen::Isometry3d & map_T_cam,
  const ProjectFn & project, int64_t stamp_ns, ThermalImageResult * result)
{
  ThermalImageResult local_result;
  ThermalImageResult & res = result ? *result : local_result;
  res = ThermalImageResult();

  if (modules_.empty() || temps_c.empty() || temps_c.type() != CV_32FC1) {
    return false;
  }

  const int w = temps_c.cols;
  const int h = temps_c.rows;
  const int margin = params_.border_margin_px;
  const Eigen::Isometry3d cam_T_map = map_T_cam.inverse();
  const Eigen::Vector3d cam_pos = map_T_cam.translation();
  const double max_view_cos = std::cos(params_.max_view_angle_deg * M_PI / 180.0);

  // Projects 4 map points into the image. False if one is behind the camera.
  auto projectCorners = [&](const std::array<Eigen::Vector3d, 4> & corners,
      std::vector<cv::Point> & pixels, bool & fully_inside) {
      pixels.clear();
      fully_inside = true;
      for (const auto & c_map : corners) {
        const Eigen::Vector3d c_cam = cam_T_map * c_map;
        cv::Point2d px;
        if (c_cam.z() <= 0.05 || !project(c_cam, px) || !std::isfinite(px.x) ||
          !std::isfinite(px.y))
        {
          return false;
        }
        if (px.x < margin || px.y < margin || px.x > w - 1 - margin || px.y > h - 1 - margin) {
          fully_inside = false;
        }
        pixels.emplace_back(cvRound(px.x), cvRound(px.y));
      }
      return true;
    };

  // --- 1. Which modules are in this image, and are they usable? ---
  std::vector<InView> in_view;
  for (std::size_t i = 0; i < modules_.size(); ++i) {
    const ThermalModule & m = modules_[i];
    InView v;
    v.index = i;

    bool outer_inside = false;
    if (!projectCorners(moduleCorners(m, 0.0), v.outer, outer_inside)) {
      continue;   // (partly) behind the camera: not in this image
    }
    const cv::Rect box = cv::boundingRect(v.outer);
    if (box.x + box.width < 0 || box.y + box.height < 0 || box.x >= w || box.y >= h) {
      continue;   // completely outside the image: not in this image
    }
    v.depth_m = (cam_T_map * m.center).z();

    bool inner_inside = false;
    projectCorners(moduleCorners(m, params_.inner_margin), v.inner, inner_inside);

    // Checks in the order of the contract: image border, viewing angle
    if (!outer_inside) {
      v.reject_reason = "module not completely in the image (image border)";
    } else {
      const Eigen::Vector3d normal = m.orientation.toRotationMatrix().col(2);
      const Eigen::Vector3d to_cam = (cam_pos - m.center).normalized();
      const double cos_angle = normal.dot(to_cam);
      if (cos_angle <= 0.0) {
        v.reject_reason = "back side of the module is seen";
      } else if (cos_angle < max_view_cos) {
        v.reject_reason = "viewing angle " +
          formatNumber("%.0f", std::acos(cos_angle) * 180.0 / M_PI) +
          " deg is steeper than " + formatNumber("%.0f", params_.max_view_angle_deg) + " deg";
      }
    }
    in_view.push_back(std::move(v));
  }

  // --- 2. Who is in front? Paint modules from far to near ("painter's algorithm"):
  //        afterwards every pixel holds the number of the nearest module there. ---
  cv::Mat owner(h, w, CV_16UC1, cv::Scalar(0));
  std::vector<std::size_t> order(in_view.size());
  for (std::size_t k = 0; k < order.size(); ++k) {
    order[k] = k;
  }
  std::sort(order.begin(), order.end(),
    [&](std::size_t a, std::size_t b) {return in_view[a].depth_m > in_view[b].depth_m;});
  for (std::size_t k : order) {
    cv::fillConvexPoly(owner, in_view[k].outer, cv::Scalar(static_cast<double>(k + 1)));
  }

  // --- 3. Temperatures of the inner area ---
  bool changed = false;
  res.modules_in_view = in_view.size();

  for (std::size_t k = 0; k < in_view.size(); ++k) {
    InView & v = in_view[k];
    ThermalMeasurement & meas = measurements_[v.index];

    float mean_c = 0.0F;
    float max_c = -std::numeric_limits<float>::infinity();
    uint32_t valid = 0;

    if (v.reject_reason.empty()) {
      cv::Mat inner_mask(h, w, CV_8UC1, cv::Scalar(0));
      cv::fillConvexPoly(inner_mask, v.inner, cv::Scalar(255));

      std::size_t total = 0;
      std::size_t covered = 0;
      double sum = 0.0;
      for (int y = 0; y < h; ++y) {
        const uint8_t * mrow = inner_mask.ptr<uint8_t>(y);
        const uint16_t * orow = owner.ptr<uint16_t>(y);
        const float * trow = temps_c.ptr<float>(y);
        for (int x = 0; x < w; ++x) {
          if (mrow[x] == 0) {
            continue;
          }
          ++total;
          if (orow[x] != k + 1) {
            ++covered;          // another module is in front here
            continue;
          }
          const float t = trow[x];
          if (!std::isfinite(t)) {
            continue;           // invalid temperature (NaN from the converter)
          }
          ++valid;
          sum += t;
          max_c = std::max(max_c, t);
        }
      }

      if (total == 0) {
        v.reject_reason = "module too small in the image";
      } else if (static_cast<double>(covered) / static_cast<double>(total) >
        params_.max_occluded_fraction)
      {
        v.reject_reason = "covered by another module (" +
          formatNumber("%.0f", 100.0 * static_cast<double>(covered) / static_cast<double>(total)) +
          " %)";
      } else if (valid < static_cast<uint32_t>(params_.min_valid_pixels)) {
        v.reject_reason = "too few valid temperature pixels (" + std::to_string(valid) +
          " < " + std::to_string(params_.min_valid_pixels) + ")";
      } else {
        mean_c = static_cast<float>(sum / static_cast<double>(valid));
      }
    }

    // --- 4. Update the stored result of this module ---
    const bool is_valid = meas.state == ThermalState::VALID_NORMAL ||
      meas.state == ThermalState::VALID_HOTSPOT;

    if (v.reject_reason.empty()) {
      ++res.accepted;
      if (is_valid && stamp_ns <= meas.image_stamp_ns) {
        continue;   // late, older image: never overwrite a newer measurement
      }
      meas.state = (max_c - mean_c >= params_.hotspot_delta_k) ?
        ThermalState::VALID_HOTSPOT : ThermalState::VALID_NORMAL;
      meas.image_stamp_ns = stamp_ns;   // mean and max come from this one image
      meas.mean_c = mean_c;
      meas.max_c = max_c;
      meas.valid_pixels = valid;
      meas.reason = meas.state == ThermalState::VALID_HOTSPOT ?
        "hotspot: max is " + formatNumber("%.1f", max_c - mean_c) + " K above the mean" : "ok";
      changed = true;
    } else {
      ++res.rejected;
      res.last_reject_reason = "module " + std::to_string(modules_[v.index].id) + ": " +
        v.reject_reason;
      if (is_valid) {
        continue;   // keep the earlier valid measurement (diagnostics reports the failure)
      }
      if (meas.state != ThermalState::REJECTED || meas.reason != v.reject_reason) {
        meas.state = ThermalState::REJECTED;
        meas.image_stamp_ns = 0;
        meas.mean_c = std::numeric_limits<float>::quiet_NaN();
        meas.max_c = std::numeric_limits<float>::quiet_NaN();
        meas.valid_pixels = 0;
        meas.reason = v.reject_reason;
        changed = true;
      }
    }
  }
  return changed;
}

}  // namespace pv_perception
