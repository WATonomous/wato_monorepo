// Copyright (c) 2025-present WATonomous. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Plugin-level tests of EuclideanDistanceLoopClosureFactor: the job, worker and delivery path
// (latchFactor -> onOptimizationComplete -> produceFactor), session resets, flush() and parameter
// re-declaration, on a real MapManager filled with synthetic two-lap clouds.

#include <gtest/gtest.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <small_gicp/points/point_cloud.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/euclidean_distance_loop_closure_factor.hpp"
#include "eidos/utils/lock_free_pose.hpp"

using eidos::EuclideanDistanceLoopClosureFactor;
using eidos::SlamState;

namespace
{

constexpr const char * kName = "lc";
constexpr const char * kCloudKey = "test/gicp_cloud";
constexpr int kPerLap = 19;  // keyframes per lap of the 6 m circle, about 2 m apart
constexpr double kRadius = 6.0;
constexpr double kRange = 15.0;

gtsam::Key X(size_t i)
{
  return gtsam::Symbol('x', i);
}

/// A 30 x 30 m room, 3 m walls, floor, and five pillars that break its symmetry.
std::vector<Eigen::Vector3d> world()
{
  std::vector<Eigen::Vector3d> pts;
  auto wall = [&](const Eigen::Vector2d & a, const Eigen::Vector2d & b, double step) {
    const double len = (b - a).norm();
    for (double s = 0.0; s <= len; s += step) {
      const Eigen::Vector2d p = a + (b - a) * (s / len);
      for (double z = 0.0; z <= 3.0; z += 0.2) pts.emplace_back(p.x(), p.y(), z);
    }
  };
  const double h = 15.0;
  wall({-h, -h}, {h, -h}, 0.2);
  wall({h, -h}, {h, h}, 0.2);
  wall({h, h}, {-h, h}, 0.2);
  wall({-h, h}, {-h, -h}, 0.2);
  for (double x = -h; x <= h; x += 0.5) {
    for (double y = -h; y <= h; y += 0.5) pts.emplace_back(x, y, 0.0);
  }
  const std::vector<Eigen::Vector2d> pillars{{4, 3}, {-5, 6}, {2, -9}, {-9, -4}, {10, -2}};
  for (const auto & c : pillars) {
    const Eigen::Vector2d a = c + Eigen::Vector2d(-0.5, -0.5), b = c + Eigen::Vector2d(0.5, -0.5);
    const Eigen::Vector2d d = c + Eigen::Vector2d(0.5, 0.5), e = c + Eigen::Vector2d(-0.5, 0.5);
    wall(a, b, 0.2);
    wall(b, d, 0.2);
    wall(d, e, 0.2);
    wall(e, a, 0.2);
  }
  return pts;
}

struct Keyframe
{
  gtsam::Key key;
  double time;
  gtsam::Pose3 truth;  ///< where the cloud was taken
  gtsam::Pose3 estimate;  ///< what the graph believes (lap 2 has drifted)
  small_gicp::PointCloud::Ptr cloud;  ///< body frame
};

/// Lap 1 and the first `lap2` keyframes of lap 2 on a circle, 1 s apart. Lap 2 runs half a step
/// out of phase with lap 1 and its estimates carry a drift of (0.3, -0.2) m and 1 deg of yaw.
std::vector<Keyframe> twoLaps(int lap2)
{
  static const std::vector<Eigen::Vector3d> pts = world();
  const double step = 2.0 * M_PI / kPerLap;
  const gtsam::Pose3 drift(gtsam::Rot3::Yaw(1.0 * M_PI / 180.0), gtsam::Point3(0.3, -0.2, 0.0));
  std::vector<Keyframe> out;
  for (int k = 0; k < kPerLap + lap2; ++k) {
    const bool second = k >= kPerLap;
    const double a = k * step + (second ? 0.5 * step : 0.0);
    Keyframe kf;
    kf.key = X(k);
    kf.time = static_cast<double>(k);
    kf.truth =
      gtsam::Pose3(gtsam::Rot3::Yaw(a + M_PI / 2.0), gtsam::Point3(kRadius * std::cos(a), kRadius * std::sin(a), 1.0));
    kf.estimate = second ? drift * kf.truth : kf.truth;
    kf.cloud = std::make_shared<small_gicp::PointCloud>();
    const gtsam::Pose3 inv = kf.truth.inverse();
    for (const auto & p : pts) {
      const gtsam::Point3 b = inv.transformFrom(gtsam::Point3(p));
      if (b.norm() <= kRange) kf.cloud->points.emplace_back(b.x(), b.y(), b.z(), 1.0);
    }
    out.push_back(kf);
  }
  return out;
}

struct Delivered
{
  gtsam::Key from = 0;
  gtsam::Key to = 0;
  gtsam::Pose3 measured;
  bool loop_closure = false;
  double sigma_x = 0.0;  ///< translation sigma of the factor's noise model (m)
};

/// Translation sigma (x) of a loop-closure noise model, under its robust kernel.
double translationSigma(const gtsam::SharedNoiseModel & model)
{
  gtsam::SharedNoiseModel base = model;
  if (auto robust = boost::dynamic_pointer_cast<gtsam::noiseModel::Robust>(model)) base = robust->noise();
  // Diagonal (loop_closure_cov) or, for a scan-pair closure with a weak direction, a full covariance.
  auto gaussian = boost::dynamic_pointer_cast<gtsam::noiseModel::Gaussian>(base);
  if (!gaussian) {
    ADD_FAILURE() << "loop closure noise is not Gaussian";
    return 0.0;
  }
  return std::sqrt(gaussian->covariance()(3, 3));  // Pose3 tangent order [rot, trans]
}

std::vector<Delivered> collect(const eidos::StampedFactorResult & r)
{
  std::vector<Delivered> out;
  EXPECT_FALSE(r.timestamp.has_value());  // standalone: never creates a state
  for (const auto & f : r.factors) {
    auto between = boost::dynamic_pointer_cast<gtsam::BetweenFactor<gtsam::Pose3>>(f);
    if (!between) {
      ADD_FAILURE() << "loop closure factor is not a BetweenFactor<Pose3>";
      continue;
    }
    out.push_back(
      {between->key1(), between->key2(), between->measured(), r.loop_closure, translationSigma(between->noiseModel())});
  }
  return out;
}

class LoopClosurePluginTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  static rclcpp_lifecycle::LifecycleNode::SharedPtr makeNode(
    const std::string & node_name, bool deterministic, std::vector<rclcpp::Parameter> extra = {})
  {
    const std::string p = std::string(kName) + ".";
    std::vector<rclcpp::Parameter> overrides{
      {p + "gicp_pointcloud_from", std::string(kCloudKey)},
      {p + "deterministic", deterministic},
      {p + "search_radius", 3.0},
      {p + "search_time_diff", 10.0},
      {p + "submap_radius", 6.0},
      {p + "search_num", 5},
      {p + "submap_leaf_size", 0.4},
      {p + "max_correspondence_distance", 1.0},
      {p + "num_threads", 1},
    };
    for (auto & e : extra) overrides.push_back(std::move(e));
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    return std::make_shared<rclcpp_lifecycle::LifecycleNode>(node_name, options);
  }

  std::unique_ptr<EuclideanDistanceLoopClosureFactor> makePlugin(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
  {
    auto plugin = std::make_unique<EuclideanDistanceLoopClosureFactor>();
    plugin->initialize(kName, node, nullptr, nullptr, &map_manager, &estimator_pose, &state);
    return plugin;
  }

  /// One SLAM tick that creates keyframe kf: store, latch, optimise (EidosNode's order).
  void addKeyframe(EuclideanDistanceLoopClosureFactor & plugin, const Keyframe & kf)
  {
    eidos::PoseType pose{};
    pose.x = static_cast<float>(kf.estimate.x());
    pose.y = static_cast<float>(kf.estimate.y());
    pose.z = static_cast<float>(kf.estimate.z());
    pose.time = kf.time;
    map_manager.store(kf.key, kCloudKey, kf.cloud);
    values.insert(kf.key, kf.estimate);
    plugin.latchFactor(kf.key, kf.time);
    map_manager.addKeyframe(kf.key, pose, "test_creator");
    plugin.onOptimizationComplete(values, false);
  }

  /// Check a delivered closure against the true relative pose of its keyframes.
  static void expectTrueRelativePose(const Delivered & d, const std::vector<Keyframe> & kfs)
  {
    const size_t from = gtsam::Symbol(d.from).index(), to = gtsam::Symbol(d.to).index();
    ASSERT_LT(from, kfs.size());
    ASSERT_LT(to, kfs.size());
    EXPECT_GT(from, to) << "the source is the newer keyframe";
    EXPECT_GE(kfs[from].time - kfs[to].time, 10.0) << "search_time_diff";
    const gtsam::Pose3 truth = kfs[from].truth.between(kfs[to].truth);
    const gtsam::Pose3 error = truth.between(d.measured);
    EXPECT_LT(error.translation().norm(), 0.05) << "closure x" << from << " -> x" << to;
    EXPECT_LT(gtsam::Rot3::Logmap(error.rotation()).norm() * 180.0 / M_PI, 0.5) << "closure x" << from;
  }

  eidos::MapManager map_manager;
  eidos::LockFreePose estimator_pose;
  std::atomic<SlamState> state{SlamState::TRACKING};
  gtsam::Values values;
};

}  // namespace

TEST_F(LoopClosurePluginTest, DeterministicClosureIsDeliveredOnTheNextTick)
{
  auto node = makeNode("lc_deterministic", true);
  auto plugin = makePlugin(node);
  plugin->activate();

  const auto kfs = twoLaps(8);
  std::vector<Delivered> delivered;
  for (size_t k = 0; k < kfs.size(); ++k) {
    // The tick after keyframe k-1: whatever it closed is delivered now, before keyframe k exists.
    for (const auto & d : collect(plugin->produceFactor(0, kfs[k].time))) {
      EXPECT_EQ(d.from, kfs[k - 1].key) << "delivered one tick late";
      delivered.push_back(d);
    }
    addKeyframe(*plugin, kfs[k]);
  }
  for (const auto & d : collect(plugin->produceFactor(0, kfs.back().time + 1.0))) {
    EXPECT_EQ(d.from, kfs.back().key);
    delivered.push_back(d);
  }

  size_t lap2 = 0;
  for (const auto & d : delivered) {
    expectTrueRelativePose(d, kfs);
    // Lap 2 closures remove ~0.3 m / 1 deg of drift: significant, so the optimiser iterates more.
    // The end of lap 1 also closes onto its start, where the estimate is already right: not flagged.
    const bool on_lap2 = gtsam::Symbol(d.from).index() >= static_cast<size_t>(kPerLap);
    EXPECT_EQ(d.loop_closure, on_lap2) << "closure from x" << gtsam::Symbol(d.from).index();
    lap2 += on_lap2;
  }
  EXPECT_GE(lap2, 4u);
  // Defaults: every keyframe with a candidate is registered (min_closure_spacing 0) and every
  // closure gets loop_closure_cov (correlated_noise_inflation off): 0.2 m.
  size_t consecutive = 0;
  for (size_t i = 0; i < delivered.size(); ++i) {
    EXPECT_NEAR(delivered[i].sigma_x, 0.2, 1e-9);
    if (i > 0) {
      consecutive += gtsam::Symbol(delivered[i].from).index() == gtsam::Symbol(delivered[i - 1].from).index() + 1;
    }
  }
  EXPECT_GE(consecutive, 3u);
  plugin->deactivate();
  plugin->onCleanup();
}

TEST_F(LoopClosurePluginTest, SpacingAndCorrelatedNoiseInflationAreOptIn)
{
  const std::string p = std::string(kName) + ".";
  auto node = makeNode(
    "lc_spacing_inflation", true, {{p + "min_closure_spacing", -1.0}, {p + "correlated_noise_inflation", true}});
  auto plugin = makePlugin(node);
  plugin->activate();

  const auto kfs = twoLaps(8);
  std::vector<Delivered> delivered;
  for (const auto & kf : kfs) {
    for (const auto & d : collect(plugin->produceFactor(0, kf.time))) delivered.push_back(d);
    addKeyframe(*plugin, kf);
  }
  for (const auto & d : collect(plugin->produceFactor(0, kfs.back().time + 1.0))) delivered.push_back(d);

  size_t lap2 = 0, inflated = 0;
  for (size_t i = 0; i < delivered.size(); ++i) {
    expectTrueRelativePose(delivered[i], kfs);
    lap2 += gtsam::Symbol(delivered[i].from).index() >= static_cast<size_t>(kPerLap);
    // min_closure_spacing -1 = search_radius (3 m): no two closures from consecutive keyframes.
    if (i > 0) {
      EXPECT_GE(gtsam::Symbol(delivered[i].from).index() - gtsam::Symbol(delivered[i - 1].from).index(), 2u);
    }
    // The first closure is independent; later ones share target keyframes with the one before and
    // get loop_closure_cov x (1 + rho) / (1 - rho), at most x 19.
    EXPECT_GE(delivered[i].sigma_x, 0.2 - 1e-9);
    EXPECT_LE(delivered[i].sigma_x, 0.2 * std::sqrt(19.0) + 1e-9);
    if (i == 0) {
      EXPECT_NEAR(delivered[i].sigma_x, 0.2, 1e-9);
    }
    inflated += delivered[i].sigma_x > 0.2 + 1e-6;
  }
  EXPECT_GE(lap2, 2u);
  EXPECT_GE(inflated, 1u);
  plugin->deactivate();
  plugin->onCleanup();
}

TEST_F(LoopClosurePluginTest, OnlyTrackingDeliversAndANewSessionDropsResults)
{
  auto node = makeNode("lc_session", true);
  const auto kfs = twoLaps(4);

  // Results wait while the node is not TRACKING (InitSequencer calls produceFactor then).
  {
    auto plugin = makePlugin(node);
    plugin->activate();
    for (const auto & kf : kfs) addKeyframe(*plugin, kf);
    state = SlamState::RELOCALIZING;
    EXPECT_TRUE(plugin->produceFactor(0, 100.0).factors.empty());
    state = SlamState::TRACKING;
    const auto delivered = collect(plugin->produceFactor(0, 100.0));
    ASSERT_FALSE(delivered.empty());
    for (const auto & d : delivered) expectTrueRelativePose(d, kfs);
    EXPECT_TRUE(plugin->produceFactor(0, 101.0).factors.empty());  // delivered once
    plugin->deactivate();
    plugin->onCleanup();
  }

  // Same node, plugin created again (lifecycle cleanup -> configure): a new tracking session drops
  // the results of the old one.
  values.clear();
  map_manager.reset();
  {
    auto plugin = makePlugin(node);
    plugin->activate();
    for (const auto & kf : kfs) addKeyframe(*plugin, kf);
    plugin->onTrackingBegin(gtsam::Pose3());
    EXPECT_TRUE(plugin->produceFactor(0, 100.0).factors.empty());
    plugin->deactivate();
    plugin->onCleanup();
  }

  // A MapManager generation change (clearSession, loadMap, reset) also invalidates them.
  values.clear();
  map_manager.reset();
  {
    auto plugin = makePlugin(node);
    plugin->activate();
    for (const auto & kf : kfs) addKeyframe(*plugin, kf);
    EXPECT_GT(map_manager.clearSession(), 0u);
    EXPECT_TRUE(plugin->produceFactor(0, 100.0).factors.empty());
    plugin->deactivate();
    plugin->onCleanup();
  }

  // Results of a deactivated session are not delivered after the next activation.
  values.clear();
  map_manager.reset();
  {
    auto plugin = makePlugin(node);
    plugin->activate();
    for (const auto & kf : kfs) addKeyframe(*plugin, kf);
    plugin->deactivate();
    plugin->activate();
    EXPECT_TRUE(plugin->produceFactor(0, 100.0).factors.empty());
    plugin->deactivate();
    plugin->onCleanup();
  }
}

TEST_F(LoopClosurePluginTest, FlushWaitsForTheWorkerAndMatchesDeterministicMode)
{
  const auto kfs = twoLaps(8);

  auto run = [&](bool deterministic, const std::string & node_name) {
    values.clear();
    map_manager.reset();
    auto node = makeNode(node_name, deterministic);
    auto plugin = makePlugin(node);
    plugin->activate();
    for (const auto & kf : kfs) addKeyframe(*plugin, kf);
    plugin->flush();  // EidosNode before save_map / deactivate: wait for queued registrations
    auto delivered = collect(plugin->produceFactor(0, 100.0));
    plugin->deactivate();
    plugin->onCleanup();  // joins the worker
    std::set<std::pair<gtsam::Key, gtsam::Key>> pairs;
    for (const auto & d : delivered) {
      expectTrueRelativePose(d, kfs);
      pairs.emplace(d.from, d.to);
    }
    return pairs;
  };

  const auto inline_pairs = run(true, "lc_flush_inline");
  const auto worker_pairs = run(false, "lc_flush_worker");
  ASSERT_GE(inline_pairs.size(), 2u);
  // FIFO order and the spacing check on the worker make the result independent of timing.
  EXPECT_EQ(worker_pairs, inline_pairs);
}

TEST_F(LoopClosurePluginTest, WithAMemoryBudgetEvictedCloudsAreReadBackForTheRegistration)
{
  const auto kfs = twoLaps(8);
  // Budget of one byte: every cloud is evicted as soon as the spill thread has copied it to disk,
  // so the revisit targets (and the source) are read back from the spill file by the job.
  map_manager.registerKeyframeFormat(kCloudKey, "small_gicp_binary");
  map_manager.setMemoryBudget(1);
  auto all_on_disk = [&] {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline) {
      const auto s = map_manager.memoryStats();
      if (s.pending_spill == 0 && s.evicted_entries == s.data_entries) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
  };

  auto run = [&](bool deterministic, const std::string & node_name) {
    values.clear();
    map_manager.reset();
    auto node = makeNode(node_name, deterministic);
    auto plugin = makePlugin(node);
    plugin->activate();
    const uint64_t reads_before = map_manager.memoryStats().disk_reads;
    for (const auto & kf : kfs) {
      EXPECT_TRUE(all_on_disk()) << "x" << gtsam::Symbol(kf.key).index();
      addKeyframe(*plugin, kf);
    }
    plugin->flush();
    auto delivered = collect(plugin->produceFactor(0, 100.0));
    plugin->deactivate();
    plugin->onCleanup();
    EXPECT_GT(map_manager.memoryStats().disk_reads, reads_before + 10u) << node_name;
    std::set<std::pair<gtsam::Key, gtsam::Key>> pairs;
    for (const auto & d : delivered) {
      expectTrueRelativePose(d, kfs);
      pairs.emplace(d.from, d.to);
    }
    return pairs;
  };

  const auto inline_pairs = run(true, "lc_budget_inline");
  const auto worker_pairs = run(false, "lc_budget_worker");
  ASSERT_GE(inline_pairs.size(), 2u);
  // The worker reads the clouds when it takes the job (not the SLAM tick at dispatch); the stored
  // clouds never change, so it registers exactly what the inline mode registers.
  EXPECT_EQ(worker_pairs, inline_pairs);
}

TEST_F(LoopClosurePluginTest, ParametersSurviveRecreationAndNoiseIsValidated)
{
  auto node = makeNode("lc_params", false, {{std::string(kName) + ".min_inliers", 40}});
  for (int i = 0; i < 2; ++i) {
    auto plugin = std::make_unique<EuclideanDistanceLoopClosureFactor>();
    EXPECT_NO_THROW(plugin->initialize(kName, node, nullptr, nullptr, &map_manager, &estimator_pose, &state));
    plugin->activate();
    plugin->deactivate();
    plugin->onCleanup();
  }
  EXPECT_EQ(node->get_parameter(std::string(kName) + ".min_inliers").as_int(), 40);
  EXPECT_FALSE(node->has_parameter(std::string(kName) + ".frequency"));

  auto bad = makeNode(
    "lc_bad_noise", false, {{std::string(kName) + ".loop_closure_cov", std::vector<double>{0.04, 0.04, 0.04}}});
  EuclideanDistanceLoopClosureFactor plugin;
  EXPECT_THROW(
    plugin.initialize(kName, bad, nullptr, nullptr, &map_manager, &estimator_pose, &state), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// Flat 2D-scan clouds go through scan-pair verification
// ---------------------------------------------------------------------------

namespace
{

/// Office corridor along x (walls y = +-1) with 1 m doorways into rooms of different sizes at
/// irregular places (the world of test_loop_closure.cpp's scan-pair tests).
std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> office()
{
  const std::vector<double> upper{-3.0, 1.0, 4.5, 9.0, 11.5, 16.0, 21.5, 25.0, 30.5, 36.0, 41.0};
  const std::vector<double> lower{-1.0, 2.5, 7.0, 13.5, 19.0, 23.5, 28.0, 33.0, 38.5, 43.0};
  const double half_widths[] = {1.0, 0.8, 1.2, 0.9, 1.1}, depths[] = {3.0, 2.0, 3.5, 2.5, 4.0};
  const double x0 = -6.0, x1 = 46.0;
  std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> w{{{x0, -1}, {x0, 1}}, {{x1, -1}, {x1, 1}}};
  for (double side : {1.0, -1.0}) {
    double x = x0;
    const auto & doors = side > 0 ? upper : lower;
    for (size_t i = 0; i < doors.size(); ++i) {
      const double c = doors[i], h = half_widths[i % 5], y = side * (1.0 + depths[i % 5]);
      w.push_back({{x, side}, {c - 0.5, side}});
      w.push_back({{c - h, side}, {c - h, y}});
      w.push_back({{c + h, side}, {c + h, y}});
      w.push_back({{c - h, y}, {c + h, y}});
      x = c + 0.5;
    }
    w.push_back({{x, side}, {x1, side}});
  }
  return w;
}

/// Flat laser scan (z = 0, sensor frame) from (x, y, yaw): 0.5 deg beams over +-113 deg, 10 m range.
small_gicp::PointCloud::Ptr laser(double x, double y, double yaw, unsigned seed)
{
  static const auto world = office();
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, 0.01);
  auto cross = [](const Eigen::Vector2d & a, const Eigen::Vector2d & b) { return a.x() * b.y() - a.y() * b.x(); };
  auto cloud = std::make_shared<small_gicp::PointCloud>();
  for (double deg = -113.0; deg <= 113.0 + 1e-9; deg += 0.5) {
    const double a = deg * M_PI / 180.0;
    const Eigen::Vector2d o(x, y), d(std::cos(yaw + a), std::sin(yaw + a));
    double hit = std::numeric_limits<double>::infinity();
    for (const auto & [p, q] : world) {
      const Eigen::Vector2d e = q - p, w = p - o;
      const double den = cross(d, e);
      if (std::abs(den) < 1e-12) continue;
      const double t = cross(w, e) / den, u = cross(w, d) / den;
      if (t > 0.01 && u >= 0.0 && u <= 1.0) hit = std::min(hit, t);
    }
    if (hit > 10.0) continue;
    const double r = hit + noise(rng);
    cloud->points.emplace_back(r * std::cos(a), r * std::sin(a), 0.0, 1.0);
  }
  return cloud;
}

}  // namespace

TEST_F(LoopClosurePluginTest, FlatScansCloseOnTheTrueKeyframeDespiteMetresOfOdometryError)
{
  // Lap 1 along the corridor, keyframes at x = 0..20 every 1 m. Lap 2 drives it again from x = 2.3,
  // but its odometry has slid 2.5 m back, too far for GICP to converge from the guess. The heading
  // gate is off: the test teleports back instead of turning.
  const std::string p = std::string(kName) + ".";
  auto node = makeNode(
    "lc_scan_pair",
    true,
    {{p + "submap_leaf_size", 0.1},
     {p + "max_correspondence_distance", 0.5},
     {p + "submap_radius", 10.0},
     {p + "search_num", 15},
     {p + "min_heading_span", 0.0}});
  auto plugin = makePlugin(node);
  plugin->activate();

  std::vector<Keyframe> kfs;
  for (int k = 0; k <= 20; ++k) {
    Keyframe kf;
    kf.key = X(k);
    kf.time = k;
    kf.truth = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(k, 0.0, 0.0));
    kf.estimate = kf.truth;
    kf.cloud = laser(k, 0.0, 0.0, 300 + k);
    kfs.push_back(kf);
  }
  for (int j = 0; j <= 10; ++j) {
    Keyframe kf;
    kf.key = X(21 + j);
    kf.time = 40.0 + j;
    const double x = 2.3 + j, y = 0.1, yaw = 1.0 * M_PI / 180.0;
    kf.truth = gtsam::Pose3(gtsam::Rot3::Yaw(yaw), gtsam::Point3(x, y, 0.0));
    kf.estimate = gtsam::Pose3(gtsam::Rot3::Yaw(yaw), gtsam::Point3(x - 2.5, y, 0.0));
    kf.cloud = laser(x, y, yaw, 400 + j);
    kfs.push_back(kf);
  }

  std::vector<Delivered> delivered;
  for (const auto & kf : kfs) {
    for (const auto & d : collect(plugin->produceFactor(0, kf.time))) delivered.push_back(d);
    addKeyframe(*plugin, kf);
  }
  for (const auto & d : collect(plugin->produceFactor(0, 100.0))) delivered.push_back(d);

  std::set<gtsam::Key> sources;
  for (const auto & d : delivered) {
    const size_t from = gtsam::Symbol(d.from).index(), to = gtsam::Symbol(d.to).index();
    std::cout << "closure x" << from << " -> x" << to << " sigma_x " << d.sigma_x << std::endl;
    ASSERT_GE(from, 21u);
    // The factor goes to the keyframe the source was really next to (truth x = 2.3 + j -> x(2 + j)),
    // not to the candidate the drifted odometry found (2.5 m back).
    EXPECT_EQ(to, from - 21 + 2) << "closure x" << from;
    const gtsam::Pose3 error = kfs[from].truth.between(kfs[to].truth).between(d.measured);
    EXPECT_LT(error.translation().norm(), 0.05) << "closure x" << from;
    EXPECT_LT(gtsam::Rot3::Logmap(error.rotation()).norm() * 180.0 / M_PI, 0.5) << "closure x" << from;
    EXPECT_TRUE(d.loop_closure);  // 2.5 m correction: significant
    EXPECT_GE(d.sigma_x, 0.2 - 1e-9);  // loop_closure_cov, or wider along a weak direction
    sources.insert(d.from);
  }
  EXPECT_GE(sources.size(), 6u);
  EXPECT_EQ(sources.size(), delivered.size());  // one closure per source
  plugin->deactivate();
  plugin->onCleanup();
}
