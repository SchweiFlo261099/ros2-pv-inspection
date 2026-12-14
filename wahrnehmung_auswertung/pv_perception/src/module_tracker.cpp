// Associate repeated detections while preserving module identity throughout one mission.
#include "pv_perception/module_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace pv_perception
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
double deg2rad(double deg) {return deg * kPi / 180.0;}
}  // namespace

ModuleTracker::ModuleTracker(const TrackerParams & params)
: params_(params)
{
}

void ModuleTracker::reset()
{
  tracks_.clear();
  next_id_ = 1;
}

std::size_t ModuleTracker::confirmedCount() const
{
  return static_cast<std::size_t>(
    std::count_if(tracks_.begin(), tracks_.end(), [](const TrackedModule & t) {return t.confirmed;}));
}

std::size_t ModuleTracker::tentativeCount() const
{
  return tracks_.size() - confirmedCount();
}

std::vector<TrackedModule> ModuleTracker::confirmed() const
{
  std::vector<TrackedModule> out;
  for (const auto & t : tracks_) {
    if (t.confirmed) {
      out.push_back(t);
    }
  }
  std::sort(out.begin(), out.end(),
    [](const TrackedModule & a, const TrackedModule & b) {return a.id < b.id;});
  return out;
}

bool ModuleTracker::update(const std::vector<LocalizedModule> & sightings, int64_t stamp_ns)
{
  bool changed = false;
  const double cos_max_angle = std::cos(deg2rad(params_.max_normal_angle_deg));

  // Same module? Close enough AND the roof normals point the same way.
  // (Two surfaces on both sides of a roof ridge can be close, but face differently.)
  auto sameModule = [&](const LocalizedModule & s, const TrackedModule & t) {
      if ((s.center - t.center).norm() > params_.gate_m) {
        return false;
      }
      const Eigen::Vector3d ns = s.orientation * Eigen::Vector3d::UnitZ();
      const Eigen::Vector3d nt = t.orientation * Eigen::Vector3d::UnitZ();
      return ns.dot(nt) >= cos_max_angle;
    };

  // 1) Which sighting could belong to which known module?
  struct Pair
  {
    double dist;
    std::size_t s;
    std::size_t t;
  };
  std::vector<Pair> pairs;
  for (std::size_t s = 0; s < sightings.size(); ++s) {
    for (std::size_t t = 0; t < tracks_.size(); ++t) {
      if (sameModule(sightings[s], tracks_[t])) {
        pairs.push_back({(sightings[s].center - tracks_[t].center).norm(), s, t});
      }
    }
  }

  // 2) Closest pairs first; each sighting and each module is used at most once per image
  //    (one image cannot see the same module twice).
  std::sort(pairs.begin(), pairs.end(), [](const Pair & a, const Pair & b) {return a.dist < b.dist;});
  std::vector<bool> sighting_used(sightings.size(), false);
  std::vector<bool> track_used(tracks_.size(), false);
  for (const auto & p : pairs) {
    if (sighting_used[p.s] || track_used[p.t]) {
      continue;
    }
    sighting_used[p.s] = true;
    track_used[p.t] = true;
    addSighting(tracks_[p.t], sightings[p.s], stamp_ns);
    if (tracks_[p.t].confirmed) {
      changed = true;   // a module in the map got a better estimate
    }
  }

  // 3) Sightings that match nothing: start a new candidate, unless it sits right on
  //    top of a module that was already matched in this image (a double detection).
  for (std::size_t s = 0; s < sightings.size(); ++s) {
    if (sighting_used[s]) {
      continue;
    }
    bool double_detection = false;
    for (const auto & t : tracks_) {
      if (sameModule(sightings[s], t)) {
        double_detection = true;
        break;
      }
    }
    if (double_detection) {
      continue;
    }
    TrackedModule t;
    addSighting(t, sightings[s], stamp_ns);
    tracks_.push_back(t);
  }

  // 4) Candidates that were seen often and consistently enough become real modules.
  //    The ID is given only now, so IDs have no gaps, and it is never given again.
  for (auto & t : tracks_) {
    if (!t.confirmed &&
      static_cast<int>(t.observations) >= params_.min_observations &&
      std::sqrt(t.position_variance_m2) <= params_.max_position_sigma_m &&
      t.confidence >= params_.min_confidence)
    {
      t.confirmed = true;
      t.id = next_id_++;
      changed = true;
    }
  }

  // 5) Forget candidates that were seen once or twice and then never again
  //    (false detections). Confirmed modules are never removed.
  const auto timeout_ns = static_cast<int64_t>(params_.tentative_timeout_s * 1e9);
  tracks_.erase(
    std::remove_if(tracks_.begin(), tracks_.end(), [&](const TrackedModule & t) {
      return !t.confirmed && stamp_ns - t.last_seen_ns > timeout_ns;
    }),
    tracks_.end());

  return changed;
}

void ModuleTracker::addSighting(
  TrackedModule & t, const LocalizedModule & s, int64_t stamp_ns) const
{
  // Precise sightings (close to the camera) count more than imprecise ones
  const double min_var = params_.min_position_sigma_m * params_.min_position_sigma_m;
  const double w = 1.0 / std::max(s.position_variance_m2, min_var);
  t.weight_sum += w;
  t.weighted_pos_sum += w * s.center;

  // A rectangle turned by 180 deg around its normal looks the same, so a sighting may come
  // with its in-plane axes pointing the other way. Turn it to match the module first,
  // otherwise the average of "0 deg" and "180 deg" would end up somewhere in between.
  Eigen::Quaterniond so = s.orientation;
  if (t.observations > 0) {
    const Eigen::Vector3d y_new = so * Eigen::Vector3d::UnitY();
    const Eigen::Vector3d y_module = t.orientation * Eigen::Vector3d::UnitY();
    if (y_new.dot(y_module) < 0.0) {
      so = so * Eigen::Quaterniond(Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitZ()));
    }
  }

  // Averaging rotations: q and -q are the same rotation, so flip to the same side first
  Eigen::Vector4d q(so.w(), so.x(), so.y(), so.z());
  if (t.observations > 0 && t.quat_sum.dot(q) < 0.0) {
    q = -q;
  }
  t.quat_sum += q;

  t.width_sum += s.width_m;
  t.height_sum += s.height_m;
  t.rot_var_sum += s.rotation_variance_rad2;

  // Spread of the sightings (Welford's method): how much do they disagree?
  ++t.observations;
  const Eigen::Vector3d delta = s.center - t.mean_pos;
  t.mean_pos += delta / static_cast<double>(t.observations);
  t.spread_m2 += delta.dot(s.center - t.mean_pos);

  t.last_seen_ns = std::max(t.last_seen_ns, stamp_ns);
  refresh(t);
}

void ModuleTracker::refresh(TrackedModule & t) const
{
  const double n = static_cast<double>(t.observations);

  t.center = t.weighted_pos_sum / t.weight_sum;
  const Eigen::Vector4d q = t.quat_sum.normalized();
  t.orientation = Eigen::Quaterniond(q[0], q[1], q[2], q[3]);
  t.width_m = t.width_sum / n;
  t.height_m = t.height_sum / n;

  // Uncertainty of the average: the larger of
  //  - what the single sightings promise (inverse-variance weighting),
  //  - how much they actually disagree,
  //  - a floor (systematic errors don't average away).
  const double spread_var = t.observations > 1 ? t.spread_m2 / (3.0 * (n - 1.0)) : 0.0;  // per axis
  const double min_var = params_.min_position_sigma_m * params_.min_position_sigma_m;
  t.position_variance_m2 = std::max({1.0 / t.weight_sum, spread_var / n, min_var});
  t.rotation_variance_rad2 = std::max((t.rot_var_sum / n) / n, deg2rad(1.0) * deg2rad(1.0));

  // Confidence (0..1): grows with the number of sightings, drops if they disagree
  const double consistency_scale = params_.gate_m / 3.0;
  const double consistency = std::exp(-spread_var / (consistency_scale * consistency_scale));
  t.confidence = std::clamp((n / (n + 2.0)) * consistency, 0.0, 1.0);
}

}  // namespace pv_perception
