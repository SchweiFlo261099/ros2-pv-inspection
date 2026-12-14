// Regression tests for module tracker. Fixtures use synthetic inputs to isolate the algorithm.
// Unit tests for ModuleTracker (no ROS, no Gazebo).
// The "sightings" are what step C produces per image; here they are made up
// with known true positions plus noise.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <random>
#include <set>
#include <vector>

#include "pv_perception/module_tracker.hpp"

using pv_perception::LocalizedModule;
using pv_perception::ModuleTracker;
using pv_perception::TrackedModule;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr int64_t kSecond = 1000000000LL;

LocalizedModule sighting(
  const Eigen::Vector3d & c, double tilt_deg = 14.3, double sigma = 0.02,
  double width = 1.02, double height = 1.82)
{
  LocalizedModule m;
  m.center = c;
  m.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(tilt_deg * kPi / 180.0, Eigen::Vector3d::UnitX()));
  m.width_m = width;
  m.height_m = height;
  m.position_variance_m2 = sigma * sigma;
  m.rotation_variance_rad2 = 0.01 * 0.01;
  return m;
}

// The 16 module centres of house_01 (measured from the house mesh)
std::vector<Eigen::Vector3d> house01Modules()
{
  std::vector<Eigen::Vector3d> v;
  for (double y : {0.03, 2.43}) {
    for (int i = 0; i < 7; ++i) {
      v.emplace_back(6.32 + 1.30 * i, y, 6.62);
    }
  }
  v.emplace_back(6.32, 4.83, 6.62);
  v.emplace_back(7.62, 4.83, 6.62);
  return v;
}

}  // namespace

TEST(ModuleTracker, ConfirmsAfterThreeSightings)
{
  ModuleTracker tracker;
  const Eigen::Vector3d c(6.32, 0.03, 6.62);

  EXPECT_FALSE(tracker.update({sighting(c)}, 1 * kSecond));
  EXPECT_FALSE(tracker.update({sighting(c)}, 2 * kSecond));
  EXPECT_EQ(tracker.confirmedCount(), 0u);

  EXPECT_TRUE(tracker.update({sighting(c)}, 3 * kSecond));   // third sighting: confirmed
  ASSERT_EQ(tracker.confirmedCount(), 1u);
  const auto m = tracker.confirmed()[0];
  EXPECT_EQ(m.id, 1u);
  EXPECT_EQ(m.observations, 3u);
  EXPECT_EQ(m.last_seen_ns, 3 * kSecond);
}

TEST(ModuleTracker, House01SixteenModulesWithStableIds)
{
  ModuleTracker tracker;
  const auto truth = house01Modules();
  std::mt19937 rng(42);
  std::normal_distribution<double> noise(0.0, 0.03);

  std::map<uint32_t, Eigen::Vector3d> ids_after_5;
  for (int image = 1; image <= 12; ++image) {
    std::vector<LocalizedModule> sightings;
    for (const auto & c : truth) {
      sightings.push_back(sighting(c + Eigen::Vector3d(noise(rng), noise(rng), noise(rng))));
    }
    std::shuffle(sightings.begin(), sightings.end(), rng);   // the detector's order is random
    tracker.update(sightings, image * kSecond / 5);
    if (image == 5) {
      for (const auto & m : tracker.confirmed()) {
        ids_after_5[m.id] = m.center;
      }
    }
  }

  const auto mods = tracker.confirmed();
  ASSERT_EQ(mods.size(), 16u);
  EXPECT_EQ(tracker.tentativeCount(), 0u);

  std::set<uint32_t> ids;
  for (const auto & m : mods) {
    ids.insert(m.id);
    double best = 1e9;
    for (const auto & c : truth) {
      best = std::min(best, (m.center - c).norm());
    }
    EXPECT_LT(best, 0.03) << "module " << m.id;        // averaged: better than one sighting
    EXPECT_EQ(m.observations, 12u);
    EXPECT_GE(m.confidence, 0.5);
    EXPECT_LE(m.confidence, 1.0);
  }
  EXPECT_EQ(ids.size(), 16u);
  EXPECT_EQ(*ids.begin(), 1u);
  EXPECT_EQ(*ids.rbegin(), 16u);                         // IDs 1..16 without gaps

  // the same ID still means the same module later on
  for (const auto & m : mods) {
    ASSERT_TRUE(ids_after_5.count(m.id));
    EXPECT_LT((m.center - ids_after_5[m.id]).norm(), 0.05) << "module " << m.id;
  }
}

TEST(ModuleTracker, AveragingReducesNoise)
{
  ModuleTracker tracker;
  const Eigen::Vector3d c(10.22, 2.43, 6.62);
  std::mt19937 rng(3);
  std::normal_distribution<double> noise(0.0, 0.04);
  for (int i = 1; i <= 40; ++i) {
    tracker.update({sighting(c + Eigen::Vector3d(noise(rng), noise(rng), noise(rng)), 14.3, 0.04)},
      i * kSecond / 5);
  }
  ASSERT_EQ(tracker.confirmedCount(), 1u);
  EXPECT_LT((tracker.confirmed()[0].center - c).norm(), 0.025);
}

TEST(ModuleTracker, NeighboursAreNotMerged)
{
  ModuleTracker tracker;
  for (int i = 1; i <= 3; ++i) {
    tracker.update({sighting({6.32, 0.03, 6.62}), sighting({7.62, 0.03, 6.62})}, i * kSecond);
  }
  EXPECT_EQ(tracker.confirmedCount(), 2u);
}

TEST(ModuleTracker, DoubleDetectionInOneImageIsIgnored)
{
  ModuleTracker tracker;
  for (int i = 1; i <= 3; ++i) {
    tracker.update({sighting({6.32, 0.03, 6.62}), sighting({6.37, 0.05, 6.62})}, i * kSecond);
  }
  EXPECT_EQ(tracker.confirmedCount(), 1u);
  EXPECT_EQ(tracker.tentativeCount(), 0u);
}

TEST(ModuleTracker, DifferentRoofSideIsNotMerged)
{
  ModuleTracker tracker;
  for (int i = 1; i <= 3; ++i) {
    // same spot, but one surface tilted 14 deg, the other -30 deg (other side of a ridge)
    tracker.update({sighting({5.0, 0.0, 6.0}, 14.0)}, (2 * i) * kSecond);
    tracker.update({sighting({5.1, 0.0, 6.0}, -30.0)}, (2 * i + 1) * kSecond);
  }
  EXPECT_EQ(tracker.confirmedCount(), 2u);
}

TEST(ModuleTracker, OneOffFalseDetectionIsForgottenAndUsesNoId)
{
  ModuleTracker tracker;
  tracker.update({sighting({20.0, 20.0, 6.0})}, 1 * kSecond);   // seen once, never again
  EXPECT_EQ(tracker.tentativeCount(), 1u);

  const Eigen::Vector3d real(6.32, 0.03, 6.62);
  for (int i = 0; i < 3; ++i) {
    tracker.update({sighting(real)}, (8 + i) * kSecond);        // more than 5 s later
  }
  EXPECT_EQ(tracker.tentativeCount(), 0u);                      // the false one is gone
  ASSERT_EQ(tracker.confirmedCount(), 1u);
  EXPECT_EQ(tracker.confirmed()[0].id, 1u);                     // and it did not use up ID 1
}

TEST(ModuleTracker, ResetStartsAgainAtIdOne)
{
  ModuleTracker tracker;
  for (int i = 1; i <= 3; ++i) {
    tracker.update({sighting({6.32, 0.03, 6.62}), sighting({7.62, 0.03, 6.62})}, i * kSecond);
  }
  ASSERT_EQ(tracker.confirmedCount(), 2u);
  tracker.reset();
  EXPECT_EQ(tracker.confirmedCount(), 0u);
  for (int i = 1; i <= 3; ++i) {
    tracker.update({sighting({7.62, 0.03, 6.62})}, i * kSecond);
  }
  EXPECT_EQ(tracker.confirmed()[0].id, 1u);
}

TEST(ModuleTracker, OrientationAverageHandlesSignFlips)
{
  ModuleTracker tracker;
  const Eigen::Vector3d c(6.32, 0.03, 6.62);
  for (int i = 1; i <= 4; ++i) {
    auto s = sighting(c, 14.3);
    if (i % 2 == 0) {
      s.orientation.coeffs() *= -1.0;   // same rotation, opposite sign
    }
    tracker.update({s}, i * kSecond);
  }
  const auto m = tracker.confirmed()[0];
  EXPECT_NEAR(m.orientation.norm(), 1.0, 1e-9);
  EXPECT_NEAR(m.orientation.angularDistance(sighting(c, 14.3).orientation), 0.0, 1e-6);
}

// Regression (new house_01, 12.12.2026): the long side points north-south, so the
// localizer sometimes delivered the axes turned by 180 deg. The average of 0 and 180 deg
// put the modules 10-40 deg crooked into the map.
TEST(ModuleTracker, HalfTurnedSightingsKeepTheModuleStraight)
{
  ModuleTracker tracker;
  const Eigen::Vector3d c(9.97, 2.40, 6.62);
  const Eigen::Quaterniond half_turn(Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitZ()));
  for (int i = 1; i <= 6; ++i) {
    auto s = sighting(c, 14.3);
    const double noise_rad = (i % 3 - 1) * 0.5 * kPi / 180.0;   // -0.5, 0, +0.5 deg
    s.orientation = s.orientation * Eigen::Quaterniond(
      Eigen::AngleAxisd(noise_rad, Eigen::Vector3d::UnitZ()));
    if (i % 2 == 0) {
      s.orientation = s.orientation * half_turn;   // same rectangle, axes the other way
    }
    tracker.update({s}, i * kSecond);
  }
  ASSERT_EQ(tracker.confirmedCount(), 1u);
  const auto m = tracker.confirmed()[0];

  // The long side (local y) must still point north-south, at most 1 deg off
  Eigen::Vector3d y_axis = m.orientation * Eigen::Vector3d::UnitY();
  y_axis.z() = 0.0;
  y_axis.normalize();
  EXPECT_GT(std::abs(y_axis.y()), std::cos(1.0 * kPi / 180.0));
  // ... and the tilt is unchanged
  const Eigen::Vector3d normal = m.orientation * Eigen::Vector3d::UnitZ();
  EXPECT_NEAR(std::acos(normal.z()) * 180.0 / kPi, 14.3, 0.5);
}

TEST(ModuleTracker, UncertaintyShrinksButNeverBelowTheFloor)
{
  ModuleTracker tracker;
  const Eigen::Vector3d c(6.32, 0.03, 6.62);
  tracker.update({sighting(c, 14.3, 0.10)}, 1 * kSecond);
  tracker.update({sighting(c, 14.3, 0.10)}, 2 * kSecond);
  tracker.update({sighting(c, 14.3, 0.10)}, 3 * kSecond);
  const double after_3 = tracker.confirmed()[0].position_variance_m2;
  for (int i = 4; i <= 200; ++i) {
    tracker.update({sighting(c, 14.3, 0.10)}, i * kSecond / 10);
  }
  const double after_200 = tracker.confirmed()[0].position_variance_m2;
  EXPECT_LT(after_200, after_3);
  EXPECT_GE(after_200, 0.02 * 0.02 - 1e-12);                    // 2 cm floor
}
