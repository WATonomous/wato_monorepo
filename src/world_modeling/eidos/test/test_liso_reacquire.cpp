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

// The real LISO plugin in the real SLAM loop, over scripted scans with a gap: which matches after the
// gap may tie the graph together.

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "eidos/core/eidos_node.hpp"
#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/liso_factor.hpp"
#include "eidos/plugins/plugin_registry.hpp"

namespace eidos
{

/// The SLAM loop without its timer, and the plugin list.
struct EidosNodeTestPeer
{
  EidosNode & node;

  std::vector<std::shared_ptr<FactorPlugin>> & plugins()
  {
    return node.registry_.factor_plugins;
  }

  void begin()
  {
    node.beginTracking(gtsam::Pose3());
  }

  void tick(double timestamp)
  {
    node.handleTracking(timestamp);
  }

  MapManager & map()
  {
    return node.map_manager_;
  }

  GraphOptimizer & graph()
  {
    return node.graph_optimizer_;
  }

  const std::atomic<SlamState> & state() const
  {
    return node.state_;
  }
};

/// Scans without a subscription.
struct LisoFactorTestPeer
{
  LisoFactor & liso;

  void scan(const sensor_msgs::msg::PointCloud2::SharedPtr & msg)
  {
    liso.lidarCallback(msg);
  }

  std::size_t reacquisitions() const
  {
    return liso.reacquisitions_;
  }

  /// The states whose clouds would make up the submap at the newest of `keys`.
  std::vector<gtsam::Key> submapStates(const std::vector<gtsam::Key> & keys)
  {
    return liso.collectRecentStates(keys.back(), 40.0);
  }
};

namespace
{

constexpr double kStart = 1000.0;  // stamps are not near zero
constexpr double kSpeed = 10.0;  // m/s
constexpr double kPeriod = 20.0;  // m, the street looks the same again after this

/// A street along x with a building corner and a post on each side of every block, seen from x = `at`.
sensor_msgs::msg::PointCloud2::SharedPtr scanFrom(double at, double t)
{
  pcl::PointCloud<pcl::PointXYZ> cloud;
  const double range = 45.0;
  auto add = [&](double x, double y, double z) {
    if (std::abs(x - at) < range) {
      cloud.emplace_back(static_cast<float>(x - at), static_cast<float>(y), static_cast<float>(z));
    }
  };
  const int first = static_cast<int>(std::floor((at - range) / kPeriod));
  for (int block = first; block <= first + 6; ++block) {
    const double x0 = block * kPeriod;
    for (double x = 0.0; x < kPeriod; x += 0.6) {
      for (double y = -8.0; y <= 8.0; y += 0.8) add(x0 + x, y, -1.8);  // road
      const double wall = x < 9.0 ? 8.0 : 12.0;
      for (double z = -1.8; z < 4.0; z += 0.6) {
        add(x0 + x, wall, z);
        add(x0 + x, -wall - 1.0, z);
      }
    }
    for (double y = 8.0; y <= 12.0; y += 0.5) {  // walls across the street direction
      for (double z = -1.8; z < 4.0; z += 0.6) {
        add(x0 + 9.0, y, z);
        add(x0 + 9.0, -y - 1.0, z);
      }
    }
  }
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  msg->header.frame_id = "lidar";
  msg->header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)));
  return msg;
}

/// Where the car is: `gap` seconds without scans from gapStart() on, during which it covers `gap_distance`.
struct Drive
{
  double gap;
  double gap_distance;
  bool parked = false;  ///< instead: 2 s at rest, 4 m/s^2 up to kSpeed, which it also keeps in the gap

  double gapStart() const
  {
    return parked ? 7.0 : 3.0;
  }

  double x(double t) const
  {
    if (parked) {
      if (t < 2.0) return 0.0;
      if (t < 4.5) return 2.0 * (t - 2.0) * (t - 2.0);
      return 12.5 + kSpeed * (t - 4.5);
    }
    if (t <= 3.0) return kSpeed * t;
    if (t < 3.0 + gap) return 3.0 * kSpeed + gap_distance * (t - 3.0) / gap;
    return 3.0 * kSpeed + gap_distance + kSpeed * (t - 3.0 - gap);
  }
};

/// An absolute position with every state (GPS-like). With a `shift` it is exact, and says from 6 s on
/// that the street is that much further left.
class Position : public FactorPlugin
{
public:
  Position(const Drive & drive, double shift)
  : drive_(drive)
  , shift_(shift)
  {
    name_ = "position";
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}

  StampedFactorResult latchFactor(gtsam::Key key, double t) override
  {
    StampedFactorResult result;
    const auto noise = gtsam::noiseModel::Isotropic::Sigma(6, shift_ > 0.0 ? 0.02 : 1.0);
    const double y = t - kStart > 6.0 ? shift_ : 0.0;
    result.factors.push_back(gtsam::make_shared<gtsam::PriorFactor<gtsam::Pose3>>(
      key, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(drive_.x(t - kStart), y, 0)), noise));
    result.correction = shift_ > 0.0;
    return result;
  }

private:
  Drive drive_;
  double shift_;
};

/// Another plugin's states: many, and without a LiDAR cloud.
class Cloudless : public FactorPlugin
{
public:
  explicit Cloudless(const Drive & drive)
  : drive_(drive)
  {
    name_ = "cloudless";
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}

  StampedFactorResult produceFactor(gtsam::Key key, double now) override
  {
    StampedFactorResult result;
    result.timestamp = now - 0.01;
    result.values.insert(key, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(drive_.x(now - 0.01 - kStart), 0, 0)));
    return result;
  }

private:
  Drive drive_;
};

/// LISO, keeping what its factors say.
class RecordedLiso : public LisoFactor
{
public:
  StampedFactorResult produceFactor(gtsam::Key key, double timestamp) override
  {
    auto result = LisoFactor::produceFactor(key, timestamp);
    for (const auto & factor : result.factors) {
      if (const auto * between = dynamic_cast<const gtsam::BetweenFactor<gtsam::Pose3> *>(factor.get())) {
        worst_sideways_motion = std::max(worst_sideways_motion, std::abs(between->measured().y()));
      }
    }
    return result;
  }

  double worst_sideways_motion = 0.0;
};

struct Options
{
  double max_match_gap = 0.0;
  double reacquire_gap = 1.0;
  double delay = 0.0;  ///< state_reorder_delay
  double shift = 0.0;  ///< of Position
  bool cloudless = false;  ///< a second plugin creates states
};

struct Outcome
{
  std::vector<double> t, x;  ///< states: stamp since the start, optimized position along the street
  std::vector<double> error;  ///< x minus the true one
  std::size_t reacquisitions = 0;
  std::vector<double> y;
  double worst_sideways_motion = 0.0;  ///< in LISO's BetweenFactors; the car drives straight on
  std::size_t submap_states = 0;  ///< at the end
  std::size_t submap_clouds = 0;  ///< those of them that have a cloud

  double worst() const
  {
    double worst = 0.0;
    for (const double e : error) worst = std::max(worst, std::abs(e));
    return worst;
  }
};

/// Scans at 10 Hz for 3 s (parked: 7 s), a gap, then 2 s (3 s) more.
Outcome run(const Drive & drive, const Options & setup)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("liso_factor.lidar_frame", "lidar");
  options.append_parameter_override("liso_factor.num_threads", 1);
  options.append_parameter_override("liso_factor.submap_radius", 40.0);
  options.append_parameter_override("liso_factor.reacquire.gap", setup.reacquire_gap);
  options.append_parameter_override("liso_factor.reacquire.max_match_gap", setup.max_match_gap);
  options.append_parameter_override("liso_factor.max_submap_states", 4);
  options.append_parameter_override("state_reorder_delay", setup.delay);
  auto node = std::make_shared<EidosNode>(options);
  node->configure();
  EidosNodeTestPeer peer{*node};

  tf2_ros::Buffer tf(node->get_clock());
  geometry_msgs::msg::TransformStamped mount;
  mount.header.frame_id = "base_footprint";
  node->get_parameter("frames.base_link", mount.header.frame_id);
  mount.child_frame_id = "lidar";
  mount.transform.rotation.w = 1.0;
  tf.setTransform(mount, "test", true);

  LockFreePose estimate;
  auto liso = std::make_shared<RecordedLiso>();
  liso->initialize(
    "liso_factor",
    node,
    &tf,
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive),
    &peer.map(),
    &estimate,
    &peer.state());
  liso->activate();
  peer.plugins() = {liso, std::make_shared<Position>(drive, setup.shift)};
  if (setup.cloudless) peer.plugins().push_back(std::make_shared<Cloudless>(drive));
  peer.begin();

  LisoFactorTestPeer scans{*liso};
  for (int i = 0; 0.1 * i <= (drive.parked ? 10.0 : 5.0) + drive.gap + 1e-6; ++i) {
    const double start = drive.gapStart();
    const double t = 0.1 * i;
    if (t < start + 1e-6 || t > start + drive.gap - 1e-6) scans.scan(scanFrom(drive.x(t), kStart + t));
    peer.tick(kStart + t);
  }

  Outcome out;
  out.reacquisitions = scans.reacquisitions();
  out.worst_sideways_motion = liso->worst_sideways_motion;
  const auto poses = peer.map().getKeyPoses6D();
  const auto keys = peer.map().getKeyList();
  for (const auto key : scans.submapStates({keys.begin(), keys.end()})) {
    ++out.submap_states;
    out.submap_clouds += peer.map().getOwnerPlugin(key) == "liso_factor";
  }
  for (const auto key : keys) {
    if (peer.map().getOwnerPlugin(key) != "liso_factor") continue;
    out.t.push_back(poses->points[peer.map().getCloudIndex(key)].time - kStart);
    out.x.push_back(peer.graph().getPose(key).x());
    out.y.push_back(peer.graph().getPose(key).y());
    out.error.push_back(out.x.back() - drive.x(out.t.back()));
  }
  liso->deactivate();
  peer.plugins().clear();
  return out;
}

class LisoReacquire : public ::testing::Test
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
};

TEST_F(LisoReacquire, WrongMatchAfterALongGapIsNotUsed)
{
  // LISO dead-reckons 60 m, the car drove 40 m: one block less, where the street looks the same.
  const Drive drive{6.0, 40.0};
  const auto off = run(drive, {}), on = run(drive, {5.0});
  ASSERT_GT(off.t.size(), 8u);
  ASSERT_GT(on.t.size(), 8u);
  std::cout << "worst state error: " << off.worst() << " m without max_match_gap, " << on.worst() << " m with it\n";
  // The scene does what it is for: the wrong match is accepted, and bends the graph
  EXPECT_EQ(off.reacquisitions, 0u);
  EXPECT_GT(off.worst(), 4.0);

  EXPECT_EQ(on.reacquisitions, 1u);
  EXPECT_LT(on.worst(), 2.0);
}

TEST_F(LisoReacquire, WorksWithoutReacquireGap)
{
  const auto on = run({6.0, 40.0}, {5.0, 0.0});
  EXPECT_EQ(on.reacquisitions, 1u);
  EXPECT_LT(on.worst(), 2.0);
}

TEST_F(LisoReacquire, GapsUnderTheThresholdMatchAsBefore)
{
  for (const double gap : {0.5, 2.0, 4.8}) {
    const Drive drive{gap, kSpeed * gap};
    const auto off = run(drive, {}), on = run(drive, {5.0});
    ASSERT_GT(off.t.size(), 8u);
    EXPECT_EQ(on.reacquisitions, 0u) << gap;
    EXPECT_EQ(off.reacquisitions, 0u) << gap;
    ASSERT_EQ(off.t, on.t) << gap;
    for (std::size_t i = 0; i < off.x.size(); ++i) EXPECT_NEAR(off.x[i], on.x[i], 1e-9) << gap << " s, state " << i;
    EXPECT_LT(on.worst(), 0.5) << gap;
  }
}

TEST_F(LisoReacquire, CorrectionsReachLisoWhileItsNewestStateWaits)
{
  // The graph moves the states 1.5 m to the side. LISO's next match is in the moved street, so its own last
  // pose has to move too; with the delay its newest state is never in the graph yet when that happens.
  const Drive drive{0.0, 0.0, true};
  for (const double delay : {0.0, 0.5, 1.0}) {
    Options setup;
    setup.delay = delay;
    setup.shift = 1.5;
    const auto out = run(drive, setup);
    ASSERT_GT(out.t.size(), 6u) << delay;
    EXPECT_EQ(out.reacquisitions, 0u) << delay;
    std::cout << "delay " << delay << ": " << out.t.size() << " states, worst " << out.worst()
              << " m along the street, last " << out.y.back() << " m to the side at " << out.t.back()
              << " s, sideways motion measured " << out.worst_sideways_motion << " m\n";
    EXPECT_LT(out.worst(), 0.3) << delay;
    EXPECT_NEAR(out.y.back(), 1.5, 0.1) << delay;
    // LISO measures the motion of the car, never the graph's correction
    EXPECT_LT(out.worst_sideways_motion, 0.1) << delay;
  }
}

TEST_F(LisoReacquire, ComesBackWhileAnotherPluginMakesStatesAndTheGraphIsCorrected)
{
  // In the gap the other plugin goes on making states, and GNSS corrects the graph with every one of them. The newest
  // state is then never LISO's. Its submap radius is 40 m: the gaps end near the last LiDAR state and far from it.
  // The car starts at rest, so that with the delay LISO has a submap before it drives.
  for (const double gap : {2.0, 6.0, 15.0}) {
    for (const double max_match_gap : {0.0, 5.0}) {
      for (const double delay : {0.0, 0.5}) {
        Options setup;
        setup.max_match_gap = max_match_gap;
        setup.delay = delay;
        setup.cloudless = true;
        setup.shift = 1e-3;  // corrections, but none that matters
        const Drive drive{gap, kSpeed * gap, true};
        const auto out = run(drive, setup);
        const auto back =
          std::count_if(out.t.begin(), out.t.end(), [&](double t) { return t > drive.gapStart() + gap - 1e-6; });
        std::cout << "gap " << gap << " s, max_match_gap " << max_match_gap << ", delay " << delay << ": " << back
                  << " LISO states after it, " << out.reacquisitions << " restarts, worst " << out.worst() << " m\n";
        EXPECT_GE(back, 4) << gap << " " << max_match_gap << " " << delay;
        // It starts over when max_match_gap says so, and after 150 m in any case: no scan reaches the old submap
        const bool starts_over = gap > 10.0 || (max_match_gap > 0.0 && gap > max_match_gap);
        EXPECT_EQ(out.reacquisitions, starts_over ? 1u : 0u) << gap << " " << max_match_gap << " " << delay;
        EXPECT_LT(out.worst(), 0.5) << gap << " " << max_match_gap << " " << delay;
      }
    }
  }
}

TEST_F(LisoReacquire, OtherPluginsStatesDoNotUseUpTheSubmap)
{
  Options setup;
  setup.cloudless = true;
  const auto out = run({0.05, 0.05 * kSpeed}, setup);
  EXPECT_EQ(out.submap_states, 4u);  // max_submap_states
  EXPECT_EQ(out.submap_clouds, 4u);
  EXPECT_LT(out.worst(), 0.5);
}

}  // namespace
}  // namespace eidos
