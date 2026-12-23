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

/// Where the car is: `gap` seconds without scans from 3 s on, during which it covers `gap_distance`.
struct Drive
{
  double gap;
  double gap_distance;

  double x(double t) const
  {
    if (t <= 3.0) return kSpeed * t;
    if (t < 3.0 + gap) return 3.0 * kSpeed + gap_distance * (t - 3.0) / gap;
    return 3.0 * kSpeed + gap_distance + kSpeed * (t - 3.0 - gap);
  }
};

/// An absolute position with every state (GPS-like).
class Position : public FactorPlugin
{
public:
  explicit Position(const Drive & drive)
  : drive_(drive)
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
    const auto noise = gtsam::noiseModel::Isotropic::Sigma(6, 1.0);
    result.factors.push_back(gtsam::make_shared<gtsam::PriorFactor<gtsam::Pose3>>(
      key, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(drive_.x(t - kStart), 0, 0)), noise));
    return result;
  }

private:
  Drive drive_;
};

struct Outcome
{
  std::vector<double> t, x;  ///< states: stamp since the start, optimized position along the street
  std::vector<double> error;  ///< x minus the true one
  std::size_t reacquisitions = 0;

  double worst() const
  {
    double worst = 0.0;
    for (const double e : error) worst = std::max(worst, std::abs(e));
    return worst;
  }
};

/// Scans at 10 Hz for 3 s, a gap, then 2 s more.
Outcome run(const Drive & drive, double max_match_gap, double reacquire_gap = 1.0)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("liso_factor.lidar_frame", "lidar");
  options.append_parameter_override("liso_factor.num_threads", 1);
  options.append_parameter_override("liso_factor.submap_radius", 40.0);
  options.append_parameter_override("liso_factor.reacquire.gap", reacquire_gap);
  options.append_parameter_override("liso_factor.reacquire.max_match_gap", max_match_gap);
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
  auto liso = std::make_shared<LisoFactor>();
  liso->initialize(
    "liso_factor",
    node,
    &tf,
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive),
    &peer.map(),
    &estimate,
    &peer.state());
  liso->activate();
  peer.plugins() = {liso, std::make_shared<Position>(drive)};
  peer.begin();

  LisoFactorTestPeer scans{*liso};
  for (int i = 0; 0.1 * i <= 5.0 + drive.gap + 1e-6; ++i) {
    const double t = 0.1 * i;
    if (t < 3.0 + 1e-6 || t > 3.0 + drive.gap - 1e-6) scans.scan(scanFrom(drive.x(t), kStart + t));
    peer.tick(kStart + t);
  }

  Outcome out;
  out.reacquisitions = scans.reacquisitions();
  const auto poses = peer.map().getKeyPoses6D();
  for (const auto key : peer.map().getKeyList()) {
    out.t.push_back(poses->points[peer.map().getCloudIndex(key)].time - kStart);
    out.x.push_back(peer.graph().getPose(key).x());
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
  const auto off = run(drive, 0.0), on = run(drive, 5.0);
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
  const auto on = run({6.0, 40.0}, 5.0, 0.0);
  EXPECT_EQ(on.reacquisitions, 1u);
  EXPECT_LT(on.worst(), 2.0);
}

TEST_F(LisoReacquire, GapsUnderTheThresholdMatchAsBefore)
{
  for (const double gap : {0.5, 2.0, 4.8}) {
    const Drive drive{gap, kSpeed * gap};
    const auto off = run(drive, 0.0), on = run(drive, 5.0);
    ASSERT_GT(off.t.size(), 8u);
    EXPECT_EQ(on.reacquisitions, 0u) << gap;
    EXPECT_EQ(off.reacquisitions, 0u) << gap;
    ASSERT_EQ(off.t, on.t) << gap;
    for (std::size_t i = 0; i < off.x.size(); ++i) EXPECT_NEAR(off.x[i], on.x[i], 1e-9) << gap << " s, state " << i;
    EXPECT_LT(on.worst(), 0.5) << gap;
  }
}

}  // namespace
}  // namespace eidos
