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

// The LISO plugin in the SLAM loop when another plugin makes the states during a LiDAR outage, as the camera
// does: LISO has to come back when the scans do.

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <cmath>
#include <memory>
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

  small_gicp::PointCloud::Ptr submap() const
  {
    return liso.cached_submap_;
  }

  void localizeAt(double x)
  {
    liso.rebuildSubmapAtPosition(Eigen::Vector3f(static_cast<float>(x), 0.0f, 0.0f));
  }
};

namespace
{

constexpr double kStart = 1000.0;  // stamps are not near zero
constexpr double kSpeed = 10.0;  // m/s
constexpr double kPeriod = 20.0;  // m, the street looks the same again after this
constexpr double kOutage = 3.0;  // s since the start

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

/// GNSS-like: a position with every state, reported as a correction of the graph.
class Gnss : public FactorPlugin
{
public:
  Gnss()
  {
    name_ = "gnss";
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
    result.factors.push_back(gtsam::make_shared<gtsam::PriorFactor<gtsam::Pose3>>(
      key,
      gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(kSpeed * (t - kStart), 0, 0)),
      gtsam::noiseModel::Isotropic::Sigma(6, 0.1)));
    result.correction = true;
    return result;
  }
};

/// Camera-like: makes the states, without a LiDAR cloud, while the LiDAR is out.
class Camera : public FactorPlugin
{
public:
  explicit Camera(double outage)
  : outage_(outage)
  {
    name_ = "camera";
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
    const double t = now - kStart;
    if (t < kOutage + 0.5 || t > kOutage + outage_ - 0.05 || now - last_ < 0.45) return result;
    last_ = now;
    result.timestamp = now;
    result.values.insert(key, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(kSpeed * t, 0, 0)));
    return result;
  }

private:
  double outage_;
  double last_ = 0.0;
};

struct Outcome
{
  int camera = 0;  ///< states made by the camera
  int liso_after = 0;  ///< states made by LISO after the outage
  double worst = 0.0;  ///< position error of those, along the street
  std::size_t reacquisitions = 0;
  bool submap_followed = false;  ///< the submap was rebuilt while only the camera made states
  bool localized = false;  ///< a submap was built for a place where the nearest states are the camera's
};

/// Scans at 10 Hz for 3 s, `outage` s without, then 3 s more. `lose_clouds`: LISO's clouds are empty by then.
Outcome run(double outage, bool lose_clouds = false)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("liso_factor.lidar_frame", "lidar");
  options.append_parameter_override("liso_factor.num_threads", 1);
  options.append_parameter_override("liso_factor.reacquire.gap", 1.0);
  options.append_parameter_override("liso_factor.max_submap_states", 3);
  options.append_parameter_override("liso_factor.submap_radius", 10.0);
  auto node = std::make_shared<EidosNode>(options);
  node->configure();
  EidosNodeTestPeer peer{*node};

  tf2_ros::Buffer tf(node->get_clock());
  geometry_msgs::msg::TransformStamped mount;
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
  peer.plugins() = {liso, std::make_shared<Camera>(outage), std::make_shared<Gnss>()};
  peer.begin();

  Outcome out;
  LisoFactorTestPeer scans{*liso};
  small_gicp::PointCloud::Ptr before;
  const double end = kOutage + outage;
  for (int i = 0; 0.1 * i <= end + 3.0; ++i) {
    const double t = 0.1 * i;
    const bool out_now = t > kOutage + 0.05 && t < end - 0.05;
    if (!out_now) scans.scan(scanFrom(kSpeed * t, kStart + t));
    if (lose_clouds && std::abs(t - kOutage - 0.2) < 0.01) {
      for (const auto key : peer.map().getKeyList()) {
        peer.map().store(key, "liso_factor/gicp_cloud", std::make_shared<small_gicp::PointCloud>());
      }
    }
    peer.tick(kStart + t);
    // From here on no LiDAR state is within submap_radius of the car
    if (std::abs(t - kOutage - 1.2) < 0.01) before = scans.submap();
    if (std::abs(t - end + 0.1) < 0.01) out.submap_followed = scans.submap() != before;
  }
  out.reacquisitions = scans.reacquisitions();

  const auto poses = peer.map().getKeyPoses6D();
  for (const auto key : peer.map().getKeyList()) {
    const double t = poses->points[peer.map().getCloudIndex(key)].time - kStart;
    out.camera += peer.map().getOwnerPlugin(key) == "camera";
    if (peer.map().getOwnerPlugin(key) != "liso_factor" || t < end - 0.05) continue;
    ++out.liso_after;
    out.worst = std::max(out.worst, std::abs(peer.graph().getPose(key).x() - kSpeed * t));
  }
  before = scans.submap();
  scans.localizeAt(kSpeed * kOutage + 8.0);
  out.localized = scans.submap() != before;
  liso->deactivate();
  peer.plugins().clear();
  return out;
}

class LisoSubmap : public ::testing::Test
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

TEST_F(LisoSubmap, NearTheLastLidarStateLisoMatchesItAgain)
{
  const auto out = run(2.0);  // 20 m
  EXPECT_GT(out.camera, 2);
  EXPECT_TRUE(out.submap_followed);
  EXPECT_GT(out.liso_after, 3);
  EXPECT_EQ(out.reacquisitions, 0u);
  EXPECT_LT(out.worst, 0.5);
}

TEST_F(LisoSubmap, FarFromTheLastLidarStateLisoStartsOver)
{
  const auto out = run(12.0);  // 120 m: nothing in the scan is in the submap, but the street looks the same
  EXPECT_GT(out.camera, 20);
  EXPECT_TRUE(out.submap_followed);
  EXPECT_GT(out.liso_after, 3);
  EXPECT_EQ(out.reacquisitions, 1u);
  EXPECT_LT(out.worst, 0.5);
}

TEST_F(LisoSubmap, ARebuildWithoutCloudsDoesNotBlockLiso)
{
  for (const double outage : {2.0, 12.0}) {
    const auto out = run(outage, true);
    EXPECT_FALSE(out.submap_followed) << outage;  // there was nothing to rebuild it from
    EXPECT_GT(out.liso_after, 3) << outage;
    EXPECT_EQ(out.reacquisitions, outage > 5.0 ? 1u : 0u) << outage;
    EXPECT_LT(out.worst, 0.5) << outage;
  }
}

TEST_F(LisoSubmap, LocalizingUsesTheNearestStatesWithACloud)
{
  EXPECT_TRUE(run(12.0).localized);
}

}  // namespace
}  // namespace eidos
