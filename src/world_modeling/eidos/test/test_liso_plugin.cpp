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

// Plugin-level test of LisoFactor's lifecycle: a LiDAR callback still running when EidosNode deactivates
// and cleans up the plugin (the callback is waited for only after onCleanup()).

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <rcutils/logging.h>
#include <tf2_ros/buffer.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "eidos/core/step_scheduler.hpp"
#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/liso_factor.hpp"
#include "eidos/utils/lock_free_pose.hpp"
#include "eidos/utils/small_gicp_ros.hpp"

namespace
{

using Clock = std::chrono::steady_clock;

bool waitUntil(const std::function<bool()> & done, double seconds)
{
  const auto deadline = Clock::now() + std::chrono::duration<double>(seconds);
  while (Clock::now() < deadline) {
    if (done()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return done();
}

geometry_msgs::msg::TransformStamped identity(const std::string & child)
{
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = "base_link";
  tf.child_frame_id = child;
  tf.transform.rotation.w = 1.0;
  return tf;
}

/// The map-frame points @p pts seen by a vehicle at (@p x0, @p y0) with attitude @p R.
sensor_msgs::msg::PointCloud2 toScan(
  const std::vector<std::array<float, 3>> & pts,
  const builtin_interfaces::msg::Time & stamp,
  double x0 = 0.0,
  double y0 = 0.0,
  const gtsam::Rot3 & R = gtsam::Rot3())
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = "lidar";
  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(pts.size());
  sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
  for (const auto & p : pts) {
    const gtsam::Point3 q = R.unrotate(gtsam::Point3(p[0] - x0, p[1] - y0, p[2]));
    *x = static_cast<float>(q.x());
    *y = static_cast<float>(q.y());
    *z = static_cast<float>(q.z());
    ++x;
    ++y;
    ++z;
  }
  return msg;
}

/// A 20 m x 20 m box of walls around the map origin, seen by a vehicle at (@p x0, @p y0) with attitude @p R.
sensor_msgs::msg::PointCloud2 boxScan(
  const builtin_interfaces::msg::Time & stamp, double x0 = 0.0, double y0 = 0.0, const gtsam::Rot3 & R = gtsam::Rot3())
{
  std::vector<std::array<float, 3>> pts;
  for (float a = -10.0f; a <= 10.0f; a += 0.5f) {
    for (float z = 0.0f; z <= 3.0f; z += 0.5f) {
      pts.push_back({a, -10.0f, z});
      pts.push_back({a, 10.0f, z});
      pts.push_back({-10.0f, a, z});
      pts.push_back({10.0f, a, z});
    }
  }
  return toScan(pts, stamp, x0, y0, R);
}

/// A 40 m long diamond of walls with a floor, seen from (@p x0, 0). Its walls lie at 20 deg to x, so a scan up to
/// about 5 m off along x still finds them within 2 m, and every direction is constrained.
/// @param clutter_z not 0: also a flat 20 m x 12 m surface at height |clutter_z|, over 2 m from everything else: fewer
///        inliers, the rest fits. < 0: and two surfaces |clutter_z| / 8 above and below the floor: a bad fit too.
sensor_msgs::msg::PointCloud2 diamondScan(
  const builtin_interfaces::msg::Time & stamp, double x0 = 0.0, float clutter_z = 0.0f)
{
  std::vector<std::array<float, 3>> pts;
  for (float x = -20.0f; x <= 20.0f; x += 0.5f) {
    const float wall = 10.0f - 0.36f * std::abs(x);
    for (float z = 0.5f; z <= 3.0f; z += 0.5f) {
      pts.push_back({x, -wall, z});
      pts.push_back({x, wall, z});
    }
    for (float y = 0.0f; y < wall; y += 1.0f) {
      pts.push_back({x, y, 0.0f});
      if (y > 0.0f) pts.push_back({x, -y, 0.0f});
    }
  }
  if (clutter_z != 0.0f) {
    for (float x = -10.0f; x <= 10.0f; x += 0.5f) {
      for (float y = -6.0f; y <= 6.0f; y += 0.5f) {
        pts.push_back({x, y, std::abs(clutter_z)});
        if (clutter_z > 0.0f || std::abs(y) > 3.0f) continue;
        pts.push_back({x, y, clutter_z / 8.0f});
        pts.push_back({x, y, -clutter_z / 8.0f});
      }
    }
  }
  return toScan(pts, stamp, x0);
}

/// A street of equal bays, one every 8 m, as far as @p range along x from a vehicle at (@p x0, 0).
sensor_msgs::msg::PointCloud2 bayScan(const builtin_interfaces::msg::Time & stamp, double x0, double range)
{
  std::vector<std::array<float, 3>> pts;
  for (float x = -60.0f; x <= 60.0f; x += 0.5f) {
    if (std::abs(x - x0) > range) continue;
    const float phase = std::abs(std::remainder(x, 8.0f));  // 0 at the middle of a bay, 4 between two
    const float wall = 6.0f - 0.5f * phase;
    for (float z = 0.5f; z <= 3.0f; z += 0.5f) {
      pts.push_back({x, -wall, z});
      pts.push_back({x, wall, z});
    }
    for (float y = -3.5f; y <= 3.5f; y += 1.0f) pts.push_back({x, y, 0.0f});
  }
  return toScan(pts, stamp, x0);
}

}  // namespace

class LisoPluginTest : public ::testing::Test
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

// tick_mode on_data: a scan whose IMU sample has not arrived yet waits for it. EidosNode deactivates and cleans up
// the plugins while such a callback runs and then waits only callback_wait for it before it destroys them. The wait
// must end with deactivate(), and the callback must return without matching the scan or touching what onCleanup()
// released.
TEST_F(LisoPluginTest, DeactivateAndCleanupEndAnOnDataWaitAtOnce)
{
  const std::string id = std::to_string(getpid());
  const std::string lidar_topic = "/liso_test_" + id + "/points";
  const std::string imu_topic = "/liso_test_" + id + "/imu";
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    {"liso.lidar_topic", lidar_topic},
    {"liso.imu_topic", imu_topic},
    {"liso.odom_topic", "/liso_test_" + id + "/odometry"},
    {"liso.odometry_incremental_topic", "/liso_test_" + id + "/odometry_incremental"},
    {"liso.lidar_qos", std::string("reliable")},
    {"liso.imu_qos", std::string("reliable")},
    {"liso.num_threads", 1},
  });
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("liso_cleanup_test_" + id, options);

  tf2_ros::Buffer tf_buffer(node->get_clock());
  tf_buffer.setTransform(identity("lidar"), "test", true);
  tf_buffer.setTransform(identity("imu_link"), "test", true);

  eidos::MapManager map_manager;
  eidos::LockFreePose estimator_pose;
  std::atomic<eidos::SlamState> state{eidos::SlamState::TRACKING};
  eidos::StepScheduler scheduler;
  scheduler.setEnabled(true);  // tick_mode on_data (not started: requests get ticket 0)
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  auto plugin = std::make_shared<eidos::LisoFactor>();
  plugin->setStepScheduler(&scheduler);
  plugin->initialize("liso", node, &tf_buffer, group, &map_manager, &estimator_pose, &state);
  plugin->activate();

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node->get_node_base_interface());
  std::thread spinner([&executor] { executor.spin(); });
  // cancel() before spin() has started is lost, and join() then waits forever
  while (!executor.is_spinning()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  auto stop = [&] {
    executor.cancel();
    if (spinner.joinable()) spinner.join();
  };

  auto sender = std::make_shared<rclcpp::Node>("liso_cleanup_test_sender_" + id);
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
  auto imu_pub = sender->create_publisher<sensor_msgs::msg::Imu>(imu_topic, qos);
  auto scan_pub = sender->create_publisher<sensor_msgs::msg::PointCloud2>(lidar_topic, qos);
  if (!waitUntil([&] { return imu_pub->get_subscription_count() > 0 && scan_pub->get_subscription_count() > 0; }, 10.0))
  {
    plugin->deactivate();
    plugin->onCleanup();
    stop();
    GTEST_SKIP() << "no DDS discovery in this environment";
  }

  // ROS time is the system time here: the scan is 100 s ahead of it, so ROS time never passes it and only the
  // wall cap would end the wait. Its IMU sample comes 50 ms before it (the IMU is live) and none at or after it.
  const double scan_time = node->now().seconds() + 100.0;
  auto stamp = [](double t) { return rclcpp::Time(static_cast<int64_t>(t * 1e9)); };
  sensor_msgs::msg::Imu imu;
  imu.header.stamp = stamp(scan_time - 0.05);
  imu.header.frame_id = "imu_link";
  imu.orientation_covariance[0] = -1.0;
  imu.linear_acceleration.z = 9.81;
  imu_pub->publish(imu);
  ASSERT_TRUE(waitUntil(
    [&] {
      const std::string reason = plugin->notReadyReason();
      return reason.rfind("no IMU message received", 0) != 0 && reason.find("dropped") == std::string::npos;
    },
    5.0))
    << "IMU sample not buffered: " << plugin->notReadyReason();

  scan_pub->publish(boxScan(stamp(scan_time)));
  auto busy = [&] { return !group->can_be_taken_from().load(); };
  ASSERT_TRUE(waitUntil(busy, 5.0)) << "the LiDAR callback never ran";
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  ASSERT_TRUE(busy()) << "the LiDAR callback did not wait for the IMU sample";

  // EidosNode's order: deactivate, then (on_cleanup) each plugin's onCleanup(), then wait for the callbacks.
  const auto t0 = Clock::now();
  plugin->deactivate();
  plugin->onCleanup();
  ASSERT_TRUE(waitUntil([&] { return !busy(); }, 5.0)) << "the LiDAR callback never returned";
  const double ended_after = std::chrono::duration<double>(Clock::now() - t0).count();
  EXPECT_LT(ended_after, 0.5) << "the callback kept waiting after deactivate() (wall cap 2 s)";

  plugin.reset();  // destroyed only after its callback returned, as PluginRegistry::clear() does
  stop();
}

namespace
{

/// A LisoFactor (SLAM defaults) on its own node and executor, with publishers for its LiDAR and IMU topics.
struct LisoUnderTest
{
  explicit LisoUnderTest(const std::string & tag, std::vector<rclcpp::Parameter> extra = {})
  : id(std::to_string(getpid()) + "_" + tag)
  {
    lidar_topic = "/liso_test_" + id + "/points";
    imu_topic = "/liso_test_" + id + "/imu";
    std::vector<rclcpp::Parameter> params{
      {"liso.lidar_topic", lidar_topic},
      {"liso.imu_topic", imu_topic},
      {"liso.odom_topic", "/liso_test_" + id + "/odometry"},
      {"liso.odometry_incremental_topic", "/liso_test_" + id + "/odometry_incremental"},
      {"liso.lidar_qos", std::string("reliable")},
      {"liso.imu_qos", std::string("reliable")},
      {"liso.num_threads", 1},
    };
    params.insert(params.end(), extra.begin(), extra.end());
    rclcpp::NodeOptions options;
    options.parameter_overrides(params);
    node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("liso_test_" + id, options);
    tf_buffer = std::make_unique<tf2_ros::Buffer>(node->get_clock());
    tf_buffer->setTransform(identity("lidar"), "test", true);
    tf_buffer->setTransform(identity("imu_link"), "test", true);
    group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    plugin = std::make_shared<eidos::LisoFactor>();
    plugin->initialize("liso", node, tf_buffer.get(), group, &map_manager, &estimator_pose, &state);
    plugin->activate();
    executor = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
    executor->add_node(node->get_node_base_interface());
    spinner = std::thread([this] { executor->spin(); });
    // cancel() before spin() has started is lost, and join() then waits forever
    while (!executor->is_spinning()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    sender = std::make_shared<rclcpp::Node>("liso_test_sender_" + id);
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(50)).reliable();
    imu_pub = sender->create_publisher<sensor_msgs::msg::Imu>(imu_topic, qos);
    scan_pub = sender->create_publisher<sensor_msgs::msg::PointCloud2>(lidar_topic, qos);
    connected =
      waitUntil([&] { return imu_pub->get_subscription_count() > 0 && scan_pub->get_subscription_count() > 0; }, 10.0);
  }

  ~LisoUnderTest()
  {
    plugin->deactivate();
    plugin->onCleanup();
    executor->cancel();
    if (spinner.joinable()) spinner.join();
    plugin.reset();
  }

  /// Gravity-free IMU samples every 50 ms over (@p t0, @p t1], accelerating along x by @p acceleration; returns once
  /// LISO has taken them.
  void publishAcceleration(double t0, double t1, double acceleration)
  {
    const int n = static_cast<int>(std::lround((t1 - t0) / 0.05));
    for (int i = 1; i <= n; ++i) {
      sensor_msgs::msg::Imu imu;
      imu.header.stamp = rclcpp::Time(static_cast<int64_t>((t0 + (t1 - t0) * i / n) * 1e9));
      imu.header.frame_id = "imu_link";
      imu.orientation.w = 1.0;
      imu.linear_acceleration.x = acceleration;
      imu_pub->publish(imu);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));  // within the publisher's queue
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  /// A still IMU sample at @p t, reporting orientation roll @p roll.
  void publishImu(double t, double roll)
  {
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = rclcpp::Time(static_cast<int64_t>(t * 1e9));
    imu.header.frame_id = "imu_link";
    const Eigen::Quaterniond q(Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
    imu.orientation.w = q.w();
    imu.orientation.x = q.x();
    imu.orientation.y = q.y();
    imu.orientation.z = q.z();
    imu.orientation_covariance[0] = 1e-4;
    imu.linear_acceleration.z = 9.81;
    imu_pub->publish(imu);
  }

  std::string id;
  std::string lidar_topic;
  std::string imu_topic;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer;
  eidos::MapManager map_manager;
  eidos::LockFreePose estimator_pose;
  std::atomic<eidos::SlamState> state{eidos::SlamState::TRACKING};
  rclcpp::CallbackGroup::SharedPtr group;
  std::shared_ptr<eidos::LisoFactor> plugin;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
  std::thread spinner;
  rclcpp::Node::SharedPtr sender;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr scan_pub;
  bool connected = false;
};

}  // namespace

// While relocalizing, InitSequencer calls produceFactor(0, t) to keep the plugins warm. A cached scan must not be
// taken then (its clouds would be stored under key 0, no keyframe); the next call while tracking gets it.
TEST_F(LisoPluginTest, ProduceFactorIgnoresTheRelocalizingCall)
{
  LisoUnderTest liso("reloc");
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  eidos::TrackingStart start;
  start.source = eidos::InitSource::NO_PRIOR_MAP;
  liso.plugin->onTrackingBegin(start);

  const double t0 = liso.node->now().seconds();
  const gtsam::Key key = gtsam::Symbol('x', 1);
  bool produced = false;
  for (int attempt = 0; attempt < 50 && !produced; ++attempt) {
    liso.state = eidos::SlamState::TRACKING;
    liso.scan_pub->publish(boxScan(rclcpp::Time(static_cast<int64_t>((t0 + 0.1 * attempt) * 1e9))));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));  // the first scan is cached as the first state
    liso.state = eidos::SlamState::RELOCALIZING;
    const auto warm = liso.plugin->produceFactor(0, t0);
    EXPECT_FALSE(warm.timestamp.has_value()) << "the relocalizing call took the cached scan";
    EXPECT_TRUE(warm.values.empty());
    liso.state = eidos::SlamState::TRACKING;
    produced = liso.plugin->produceFactor(key, t0).timestamp.has_value();
  }
  EXPECT_TRUE(produced) << "no scan was cached";
  EXPECT_FALSE(liso.map_manager.hasKeyframeData(0, "liso_factor/cloud"));
  EXPECT_FALSE(liso.map_manager.hasKeyframeData(0, "liso_factor/gicp_cloud"));
  EXPECT_TRUE(liso.map_manager.hasKeyframeData(key, "liso_factor/gicp_cloud"));
}

// The first state takes roll and pitch from the IMU's orientation at the first scan: no window of samples is needed,
// and an earlier attitude (the vehicle has driven onto a ramp since) is not used.
TEST_F(LisoPluginTest, TheFirstStateTakesTheImuOrientationAtItsScan)
{
  LisoUnderTest liso("attitude");
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  EXPECT_FALSE(liso.plugin->isReady());
  double t = liso.node->now().seconds();
  liso.publishImu(t, 0.0);
  ASSERT_TRUE(waitUntil([&] { return liso.plugin->isReady(); }, 5.0)) << liso.plugin->notReadyReason();

  std::uint64_t index = 0;
  for (const double roll : {0.1, -0.06}) {
    for (int i = 0; i < 5; ++i) liso.publishImu(t += 0.01, roll);
    const double scan_time = t + 0.001;
    liso.publishImu(t += 0.01, roll + 0.2);  // after the scan
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    eidos::FactorPlugin & plugin = *liso.plugin;
    eidos::TrackingStart start;
    start.source = eidos::InitSource::NO_PRIOR_MAP;
    plugin.onTrackingBegin(start);
    liso.scan_pub->publish(boxScan(rclcpp::Time(static_cast<int64_t>(scan_time * 1e9))));
    const gtsam::Key key = gtsam::Symbol('x', index++);
    eidos::StampedFactorResult state;
    ASSERT_TRUE(waitUntil(
      [&] {
        state = plugin.produceFactor(key, t);
        return state.timestamp.has_value();
      },
      5.0));
    EXPECT_NEAR(state.values.at<gtsam::Pose3>(key).rotation().roll(), roll, 1e-6);
    plugin.deactivate();
    plugin.activate();
    EXPECT_TRUE(plugin.isReady());
  }
}

// Localization starts from a given pose: it neither reads the warm-up's result nor waits for it.
TEST_F(LisoPluginTest, LocalizationIsReadyWithoutAnImu)
{
  LisoUnderTest liso("ready", {{"liso.submap_source", std::string("prior_map")}, {"liso.add_factors", false}});
  EXPECT_TRUE(liso.plugin->isReady());
  EXPECT_EQ(liso.plugin->notReadyReason(), "");
}

// An IMU without orientation output fills the warm-up window first. Later windows follow: the state after a
// re-activation has the roll of the last still one, not of the first.
TEST_F(LisoPluginTest, WithoutImuOrientationTheLastStillWindowGivesTheAttitude)
{
  LisoUnderTest liso("window", {{"liso.initialization.warmup_samples", 20}});
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  double t = liso.node->now().seconds();
  const auto publish = [&](double roll) {
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = rclcpp::Time(static_cast<int64_t>((t += 0.01) * 1e9));
    imu.header.frame_id = "imu_link";
    imu.orientation_covariance[0] = -1.0;
    imu.linear_acceleration.y = 9.81 * std::sin(roll);
    imu.linear_acceleration.z = 9.81 * std::cos(roll);
    liso.imu_pub->publish(imu);
  };
  for (int i = 0; i < 10; ++i) publish(0.0);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_FALSE(liso.plugin->isReady()) << "ready before the 20-sample window was full";
  for (int i = 0; i < 10; ++i) publish(0.0);
  ASSERT_TRUE(waitUntil([&] { return liso.plugin->isReady(); }, 5.0)) << liso.plugin->notReadyReason();

  liso.plugin->deactivate();
  liso.plugin->activate();
  for (int i = 0; i < 20; ++i) publish(0.1);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  eidos::FactorPlugin & plugin = *liso.plugin;
  eidos::TrackingStart start;
  start.source = eidos::InitSource::NO_PRIOR_MAP;
  plugin.onTrackingBegin(start);
  liso.scan_pub->publish(boxScan(rclcpp::Time(static_cast<int64_t>((t + 0.01) * 1e9))));
  const gtsam::Key key = gtsam::Symbol('x', 0);
  eidos::StampedFactorResult state;
  ASSERT_TRUE(waitUntil(
    [&] {
      state = plugin.produceFactor(key, t);
      return state.timestamp.has_value();
    },
    5.0));
  EXPECT_NEAR(state.values.at<gtsam::Pose3>(key).rotation().roll(), 0.1, 1e-6);
}

namespace
{

using Odometry = nav_msgs::msg::Odometry;

/// Localization against a map of the box scene (one keyframe at the map origin), with the published odometry.
struct LocalizingLiso : LisoUnderTest
{
  explicit LocalizingLiso(
    const std::string & tag,
    std::vector<rclcpp::Parameter> extra = {},
    const sensor_msgs::msg::PointCloud2 & map = boxScan(rclcpp::Time(0)))
  : LisoUnderTest(tag, withLocalization(std::move(extra)))
  {
    t = t0 = node->now().seconds();
    addKeyframe(0, 0.0, map);
    odom_sub = sender->create_subscription<Odometry>(
      "/liso_test_" + id + "/odometry", 50, [this](const Odometry::SharedPtr m) { keep(odom, *m); });
    inc_sub = sender->create_subscription<Odometry>(
      "/liso_test_" + id + "/odometry_incremental", 50, [this](const Odometry::SharedPtr m) { keep(incremental, *m); });
    executor->add_node(sender);
    connected = connected && waitUntil(
                               [this] {
                                 return node->count_subscribers("/liso_test_" + id + "/odometry") > 0 &&
                                        node->count_subscribers("/liso_test_" + id + "/odometry_incremental") > 0 &&
                                        odom_sub->get_publisher_count() > 0 && inc_sub->get_publisher_count() > 0;
                               },
                               10.0);
  }

  static std::vector<rclcpp::Parameter> withLocalization(std::vector<rclcpp::Parameter> extra)
  {
    extra.emplace_back("liso.submap_source", std::string("prior_map"));
    extra.emplace_back("liso.add_factors", false);
    return extra;
  }

  void addKeyframe(std::uint64_t index, double x, const sensor_msgs::msg::PointCloud2 & scan)
  {
    const gtsam::Key key = gtsam::Symbol('x', index);
    eidos::PoseType pose{};
    pose.x = static_cast<float>(x);
    pose.time = static_cast<double>(index);
    map_manager.addKeyframe(key, pose, "liso");
    map_manager.store(key, "liso_factor/gicp_cloud", eidos::fromRosMsg(scan));
  }

  void keep(std::vector<Odometry> & to, const Odometry & m)
  {
    std::lock_guard<std::mutex> lock(mtx);
    to.push_back(m);
  }

  std::vector<Odometry> messages(const std::vector<Odometry> & of)
  {
    std::lock_guard<std::mutex> lock(mtx);
    return of;
  }

  void begin(double x, std::optional<double> stamp = std::nullopt, const gtsam::Rot3 & R = gtsam::Rot3())
  {
    eidos::TrackingStart start;
    start.pose = gtsam::Pose3(R, gtsam::Point3(x, 0.0, 0.0));
    start.pose_stamp = stamp;
    start.source = eidos::InitSource::RELOCALIZED;
    static_cast<eidos::FactorPlugin &>(*plugin).onTrackingBegin(start);
  }

  void publishScan(double x)
  {
    scan_pub->publish(boxScan(rclcpp::Time(static_cast<int64_t>(t * 1e9)), x));
  }

  /// A scan dt after the last one, seen from @p x; true once both of its odometry messages arrived.
  bool scanMatches(double x, double dt = 0.1, double timeout = 5.0)
  {
    t += dt;
    return matches(boxScan(rclcpp::Time(static_cast<int64_t>(t * 1e9)), x), timeout);
  }

  /// scanMatches() in the diamond scene (with clutter: diamondScan()).
  bool diamondMatches(double x, double dt = 0.1, float clutter_z = 0.0f, double timeout = 5.0)
  {
    t += dt;
    return matches(diamondScan(rclcpp::Time(static_cast<int64_t>(t * 1e9)), x, clutter_z), timeout);
  }

  bool matches(const sensor_msgs::msg::PointCloud2 & scan, double timeout)
  {
    const std::size_t n = messages(incremental).size();
    const std::size_t m = messages(odom).size();
    scan_pub->publish(scan);
    return waitUntil([&] { return messages(incremental).size() > n && messages(odom).size() > m; }, timeout);
  }

  double t0 = 0.0;
  double t = 0.0;  ///< stamp of the last scan
  std::mutex mtx;
  std::vector<Odometry> odom;
  std::vector<Odometry> incremental;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub;
  rclcpp::Subscription<Odometry>::SharedPtr inc_sub;
};

/// All-zero twist with twist.covariance[0] = @p code.
bool withoutTwist(const Odometry & m, double code)
{
  const auto & w = m.twist.twist.angular;
  const auto & v = m.twist.twist.linear;
  return m.twist.covariance[0] == code && v.x == 0.0 && v.y == 0.0 && v.z == 0.0 && w.x == 0.0 && w.y == 0.0 &&
         w.z == 0.0;
}

/// The message's pose starts a new segment: it is not connected to the previous message's.
bool marked(const Odometry & m)
{
  return withoutTwist(m, -2.0);
}

/// No twist in the message, but its pose goes on from the previous one's.
bool connectedWithoutTwist(const Odometry & m)
{
  return withoutTwist(m, -1.0);
}

}  // namespace

// A session's first message carries no twist and covariance[0] = -2 (new segment). A match after a gap in the same
// session has no twist either, but -1: its pose is connected to the previous one. A later session's first incremental
// pose is at the last session's last position, wherever the relocalization put the vehicle.
TEST_F(LisoPluginTest, FirstMessageOfASegmentIsMarkedAndTheIncrementalPoseGoesOn)
{
  LocalizingLiso liso("marker");
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  liso.begin(0.1);
  ASSERT_TRUE(liso.scanMatches(0.0));
  ASSERT_TRUE(liso.scanMatches(0.1));
  ASSERT_TRUE(liso.scanMatches(0.2));
  ASSERT_TRUE(liso.scanMatches(0.7, 0.6));  // after a gap: more than 0.52 s since the last match
  ASSERT_TRUE(liso.scanMatches(0.8));
  for (const auto & msgs : {liso.messages(liso.incremental), liso.messages(liso.odom)}) {
    ASSERT_EQ(msgs.size(), 5u);
    EXPECT_TRUE(marked(msgs[0]));
    EXPECT_GT(msgs[1].twist.covariance[0], 0.0);
    EXPECT_NEAR(msgs[2].twist.twist.linear.x, 1.0, 0.3);
    EXPECT_TRUE(connectedWithoutTwist(msgs[3])) << msgs[3].twist.covariance[0];
    EXPECT_NEAR(msgs[3].pose.pose.position.x - msgs[2].pose.pose.position.x, 0.5, 0.05);
    EXPECT_FALSE(marked(msgs[4]));
    EXPECT_GT(msgs[0].pose.covariance[0], 0.0);
  }

  liso.begin(3.1);
  ASSERT_TRUE(liso.scanMatches(3.0));
  ASSERT_TRUE(liso.scanMatches(3.1));
  const auto inc = liso.messages(liso.incremental);
  ASSERT_EQ(inc.size(), 7u);
  EXPECT_TRUE(marked(inc[5]));
  EXPECT_EQ(inc[5].pose.pose.position.x, inc[4].pose.pose.position.x);
  EXPECT_EQ(inc[5].pose.pose.position.y, inc[4].pose.pose.position.y);
  EXPECT_NEAR(inc[5].pose.pose.orientation.z, inc[4].pose.pose.orientation.z, 1e-6);  // its yaw; tilt: next test
  EXPECT_FALSE(marked(inc[6]));
  EXPECT_NEAR(inc[6].pose.pose.position.x - inc[5].pose.pose.position.x, 0.1, 0.05);
  EXPECT_NEAR(liso.messages(liso.odom)[5].pose.pose.position.x, 3.0, 0.1);
}

// After the LiDAR's clock went back the interval since the last match is unknown (after a bag loop the vehicle is not
// even where it was): a new segment.
TEST_F(LisoPluginTest, TheFirstMatchAfterTheScanClockWentBackStartsASegment)
{
  LocalizingLiso liso("segment_clock");
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  liso.begin(0.0);
  ASSERT_TRUE(liso.scanMatches(0.0));
  ASSERT_TRUE(liso.scanMatches(0.1));
  liso.t -= 100.0;
  ASSERT_TRUE(liso.scanMatches(0.2));
  ASSERT_TRUE(liso.scanMatches(0.3));
  for (const auto & msgs : {liso.messages(liso.incremental), liso.messages(liso.odom)}) {
    ASSERT_EQ(msgs.size(), 4u);
    EXPECT_TRUE(marked(msgs[2])) << msgs[2].twist.covariance[0];
    EXPECT_GT(msgs[3].twist.covariance[0], 0.0);
  }

  // Back before a session's first match: that match starts the segment, the next one is an ordinary one
  liso.begin(0.0);
  liso.t += 0.1;
  liso.publishScan(500.0);  // matches nothing
  liso.t -= 100.0;
  ASSERT_TRUE(liso.scanMatches(0.0));
  ASSERT_TRUE(liso.scanMatches(0.1));
  const auto msgs = liso.messages(liso.odom);
  ASSERT_EQ(msgs.size(), 6u);
  EXPECT_TRUE(marked(msgs[4]));
  EXPECT_GT(msgs[5].twist.covariance[0], 0.0) << msgs[5].twist.covariance[0];
}

// The next session's first incremental pose keeps the last position and yaw, but has the roll and pitch of the new
// match: the vehicle may have been lost on the level and found on a grade.
TEST_F(LisoPluginTest, ALaterSessionTakesTheNewRollAndPitch)
{
  LocalizingLiso liso("tilt");
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  liso.begin(0.0);
  ASSERT_TRUE(liso.scanMatches(0.0));
  ASSERT_TRUE(liso.scanMatches(0.1));

  const double deg = M_PI / 180.0;
  const gtsam::Rot3 grade = gtsam::Rot3::RzRyRx(3.0 * deg, -8.0 * deg, 20.0 * deg);
  liso.begin(1.0, std::nullopt, grade);
  liso.t += 0.1;
  liso.scan_pub->publish(boxScan(rclcpp::Time(static_cast<int64_t>(liso.t * 1e9)), 1.0, 0.0, grade));
  ASSERT_TRUE(waitUntil([&] { return liso.messages(liso.incremental).size() == 3u; }, 5.0));
  const auto inc = liso.messages(liso.incremental);
  const auto attitude = [](const Odometry & m) {
    const auto & q = m.pose.pose.orientation;
    return gtsam::Rot3::Quaternion(q.w, q.x, q.y, q.z);
  };
  EXPECT_TRUE(marked(inc[2]));
  EXPECT_NEAR(attitude(inc[2]).roll(), 3.0 * deg, 0.5 * deg);
  EXPECT_NEAR(attitude(inc[2]).pitch(), -8.0 * deg, 0.5 * deg);
  EXPECT_NEAR(attitude(inc[2]).yaw(), attitude(inc[1]).yaw(), 1e-6);
  EXPECT_EQ(inc[2].pose.pose.position.x, inc[1].pose.pose.position.x);
  EXPECT_EQ(inc[2].pose.pose.position.z, inc[1].pose.pose.position.z);
}

// Localization that starts where the map has no keyframe retries its submap where the vehicle is predicted to be:
// driving into the map is enough to be localized.
TEST_F(LisoPluginTest, LocalizationStartedOutsideTheMapMatchesOnceItDroveIn)
{
  LocalizingLiso liso("outside", {{"liso.submap_radius", 12.0}});
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  // 10 m/s from 45 m before the only keyframe; the retry 5 s after the first one is at about x = 5
  const double dt = 0.1;
  double x = -45.0;
  liso.begin(x);
  for (int i = 0; i < 65 && liso.messages(liso.odom).empty(); ++i) {
    liso.t += dt;
    liso.publishScan(x);
    x += 10.0 * dt;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  ASSERT_TRUE(waitUntil([&] { return !liso.messages(liso.odom).empty(); }, 5.0)) << "never localized";
  const auto first = liso.messages(liso.odom).front();
  const double expected = -45.0 + 10.0 * (rclcpp::Time(first.header.stamp).seconds() - (liso.t0 + dt));
  EXPECT_NEAR(first.pose.pose.position.x, expected, 0.2);
}

// The LiDAR's clock goes back while the scans stop matching: the time since the last match must not go negative, or
// nothing is predicted or re-acquired until the clock has caught up.
TEST_F(LisoPluginTest, ReacquiresAfterTheScanClockWentBack)
{
  LisoUnderTest liso("clock_back");
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  eidos::FactorPlugin & plugin = *liso.plugin;
  eidos::TrackingStart start;
  start.source = eidos::InitSource::NO_PRIOR_MAP;
  plugin.onTrackingBegin(start);
  double t = liso.node->now().seconds();
  auto publish = [&](double x) { liso.scan_pub->publish(boxScan(rclcpp::Time(static_cast<int64_t>(t * 1e9)), x)); };

  // The first scan is the first state; its submap is built from it
  const gtsam::Key first = gtsam::Symbol('x', 0);
  eidos::StampedFactorResult state;
  publish(0.0);
  ASSERT_TRUE(waitUntil(
    [&] {
      state = plugin.produceFactor(first, t);
      return state.timestamp.has_value();
    },
    5.0));
  eidos::PoseType pose{};
  pose.time = t;
  liso.map_manager.addKeyframe(first, pose, "liso");
  gtsam::Values values;
  values.insert(first, gtsam::Pose3());
  plugin.onOptimizationComplete(values, false);

  // 100 s back, and nothing matches any more (the walls are 200 m away)
  t -= 100.0;
  const gtsam::Key second = gtsam::Symbol('x', 1);
  eidos::StampedFactorResult reacquired;
  for (int i = 0; i < 20 && !reacquired.timestamp; ++i) {
    publish(200.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    reacquired = plugin.produceFactor(second, t);
    t += 0.1;
  }
  ASSERT_TRUE(waitUntil(
    [&] {
      if (!reacquired.timestamp) reacquired = plugin.produceFactor(second, t);
      return reacquired.timestamp.has_value();
    },
    5.0))
    << "no re-acquired state within 2 s of scan time";
  EXPECT_LT(*reacquired.timestamp, *state.timestamp);
}

// A re-acquired state is placed at a predicted pose, so the step to the first match after it is not a measured
// motion: a new segment.
TEST_F(LisoPluginTest, TheFirstMatchAfterAReacquiredStateStartsASegment)
{
  LisoUnderTest liso("segment_reacquired");
  std::mutex mtx;
  std::vector<Odometry> received;
  const auto sub = liso.sender->create_subscription<Odometry>(
    "/liso_test_" + liso.id + "/odometry_incremental", 50, [&](const Odometry::SharedPtr m) {
      std::lock_guard<std::mutex> lock(mtx);
      received.push_back(*m);
    });
  liso.executor->add_node(liso.sender);
  const auto messages = [&] {
    std::lock_guard<std::mutex> lock(mtx);
    return received;
  };
  if (!liso.connected || !waitUntil([&] { return sub->get_publisher_count() > 0; }, 10.0)) {
    GTEST_SKIP() << "no DDS discovery in this environment";
  }
  eidos::FactorPlugin & plugin = *liso.plugin;
  eidos::TrackingStart start;
  start.source = eidos::InitSource::NO_PRIOR_MAP;
  plugin.onTrackingBegin(start);
  double t = liso.node->now().seconds();
  auto publish = [&](double x) {
    liso.scan_pub->publish(boxScan(rclcpp::Time(static_cast<int64_t>((t += 0.1) * 1e9)), x));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  };
  gtsam::Values values;
  // The state @p key out of the cached scan, optimised where it is: the submap is built from it
  auto commit = [&](std::uint64_t index, const eidos::StampedFactorResult & result) {
    const gtsam::Key key = gtsam::Symbol('x', index);
    const auto p = result.values.at<gtsam::Pose3>(key);
    eidos::PoseType pose{};
    pose.x = static_cast<float>(p.x());
    pose.y = static_cast<float>(p.y());
    pose.z = static_cast<float>(p.z());
    pose.time = *result.timestamp;
    liso.map_manager.addKeyframe(key, pose, "liso");
    values.insert(key, p);
    plugin.onOptimizationComplete(values, false);
  };
  eidos::StampedFactorResult result;
  publish(0.0);
  ASSERT_TRUE(waitUntil(
    [&] {
      result = plugin.produceFactor(gtsam::Symbol('x', 0), t);
      return result.timestamp.has_value();
    },
    5.0));
  EXPECT_EQ(result.loose_link_variance, 0.0);
  commit(0, result);
  for (int i = 0; i < 50 && messages().size() < 2u; ++i) publish(0.0);
  ASSERT_GE(messages().size(), 2u);
  EXPECT_GT(messages().back().twist.covariance[0], 0.0);
  const std::size_t matched = messages().size();

  // Nothing matches (the walls are 200 m away) until LISO re-acquires
  result = eidos::StampedFactorResult();
  for (int i = 0; i < 50 && !result.timestamp; ++i) {
    publish(200.0);
    result = plugin.produceFactor(gtsam::Symbol('x', 1), t);
  }
  ASSERT_TRUE(result.timestamp.has_value()) << "not re-acquired";
  // Marked as a guess, with the BetweenFactor's variance: reacquire.sigma 1 m + 1 m/s of a gap of at least 1 s
  EXPECT_GT(result.loose_link_variance, 3.9);
  ASSERT_EQ(messages().size(), matched) << "a scan matched meanwhile";
  commit(1, result);
  for (int i = 0; i < 50 && messages().size() < matched + 2u; ++i) publish(200.0);
  const auto after = messages();
  ASSERT_GE(after.size(), matched + 2u);
  EXPECT_TRUE(marked(after[matched])) << after[matched].twist.covariance[0];
  EXPECT_GT(after[matched + 1].twist.covariance[0], 0.0);
}

// SLAM on a prior map: a first scan that does not match the map around the start pose must not become the first state
// at the predicted pose; the next scan that matches is the first state.
TEST_F(LisoPluginTest, FirstScanOnAPriorMapIsOnlyPlacedByAMatch)
{
  LisoUnderTest liso("place_first");
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  eidos::PoseType pose{};
  pose.time = 1.0;
  liso.map_manager.addKeyframe(gtsam::Symbol('x', 0), pose, "liso");
  liso.map_manager.store(gtsam::Symbol('x', 0), "liso_factor/gicp_cloud", eidos::fromRosMsg(boxScan(rclcpp::Time(0))));
  const double t = liso.node->now().seconds();
  auto publish = [&](double stamp, double x) {
    liso.scan_pub->publish(boxScan(rclcpp::Time(static_cast<int64_t>(stamp * 1e9)), x));
  };
  eidos::FactorPlugin & plugin = *liso.plugin;
  eidos::TrackingStart start;
  start.pose = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.3, 0.0, 0.0));
  start.pose_stamp = t;
  start.source = eidos::InitSource::RELOCALIZED;
  plugin.onTrackingBegin(start);

  const gtsam::Key key = gtsam::Symbol('x', 1);
  publish(t + 0.1, 100.0);  // the walls are nowhere near
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  EXPECT_FALSE(plugin.produceFactor(key, t).timestamp.has_value()) << "placed at the bare prediction";
  EXPECT_FALSE(plugin.getMapPose().has_value());

  publish(t + 0.5, 0.0);
  eidos::StampedFactorResult state;
  ASSERT_TRUE(waitUntil(
    [&] {
      state = plugin.produceFactor(key, t);
      return state.timestamp.has_value();
    },
    5.0));
  EXPECT_NEAR(state.values.at<gtsam::Pose3>(key).x(), 0.0, 0.05);
  ASSERT_TRUE(plugin.getMapPoseStamped().has_value());
  EXPECT_NEAR(*plugin.getMapPoseStamped()->stamp, t + 0.5, 1e-6);
}

namespace
{

/// Can stop the LiDAR callback where it logs "match quality" (DEBUG). Other log lines are printed as usual.
class LogHook
{
public:
  LogHook()
  : previous_(rcutils_logging_get_output_handler())
  , level_(rcutils_logging_get_default_logger_level())
  {
    {
      std::lock_guard<std::mutex> lock(mtx_);
      hold_ = held_ = false;
    }
    rcutils_logging_set_output_handler(handle);
    rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_DEBUG);
  }

  ~LogHook()
  {
    release();
    rcutils_logging_set_default_logger_level(level_);
    rcutils_logging_set_output_handler(previous_);
  }

  LogHook(const LogHook &) = delete;
  LogHook & operator=(const LogHook &) = delete;

  static void hold()
  {
    std::lock_guard<std::mutex> lock(mtx_);
    hold_ = true;
  }

  static bool held()
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return held_;
  }

  static void release()
  {
    {
      std::lock_guard<std::mutex> lock(mtx_);
      hold_ = false;
    }
    cv_.notify_all();
  }

private:
  static void handle(
    const rcutils_log_location_t * location,
    int severity,
    const char * name,
    rcutils_time_point_value_t timestamp,
    const char * format,
    va_list * args)
  {
    if (severity > RCUTILS_LOG_SEVERITY_DEBUG) {
      rcutils_logging_console_output_handler(location, severity, name, timestamp, format, args);
      return;
    }
    char text[1024];
    std::vsnprintf(text, sizeof(text), format, *args);
    if (std::string(text).find("match quality") == std::string::npos) return;
    std::unique_lock<std::mutex> lock(mtx_);
    if (!hold_) return;
    held_ = true;
    cv_.wait_for(lock, std::chrono::seconds(10), [] { return !hold_; });
  }

  rcutils_logging_output_handler_t previous_;
  int level_;
  inline static std::mutex mtx_;
  inline static std::condition_variable cv_;
  inline static bool hold_ = false;
  inline static bool held_ = false;
};

constexpr double kRefusedWait = 1.0;  ///< s without an odometry message after which a scan counts as refused
}  // namespace

// 2 m/s, then 3 s without scans in which the vehicle brakes to a stop after 1.5 m. Constant velocity puts the guess
// 4.5 m too far, where the right match is refused as slid; with the IMU's acceleration the guess is there.
TEST_F(LisoPluginTest, TheGuessFollowsTheAccelerationThroughAGap)
{
  for (const bool on : {true, false}) {
    SCOPED_TRACE(on ? "gravity_free" : "none");
    LocalizingLiso liso(
      on ? "gap_on" : "gap_off",
      {{"liso.guess.imu_acceleration", std::string(on ? "gravity_free" : "none")}},
      diamondScan(rclcpp::Time(0)));
    if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
    liso.begin(0.0);
    double x = 0.0;
    for (int i = 0; i < 12; ++i) ASSERT_TRUE(liso.diamondMatches(x = 0.2 * i));
    liso.publishAcceleration(liso.t, liso.t + 1.5, -2.0 / 1.5);
    liso.publishAcceleration(liso.t + 1.5, liso.t + 3.0, 0.0);
    ASSERT_EQ(liso.diamondMatches(x += 1.5, 3.0, 0.0f, on ? 5.0 : kRefusedWait), on);
    if (!on) continue;
    EXPECT_NEAR(liso.messages(liso.odom).back().pose.pose.position.x, x, 0.1);
    EXPECT_TRUE(connectedWithoutTwist(liso.messages(liso.odom).back()));
    // The velocity after the gap is the one at the scan: 2 s later the vehicle is still at the same place
    ASSERT_TRUE(liso.diamondMatches(x, 2.0));
  }
}

// After guess.max_gap no match is accepted, not even one exactly at the guess.
TEST_F(LisoPluginTest, NoMatchIsAcceptedAfterTheLongestGap)
{
  LocalizingLiso liso("max_gap", {{"liso.guess.max_gap", 2.0}}, diamondScan(rclcpp::Time(0)));
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  liso.begin(0.0);
  // Until the velocity comes from two matches (a session that starts late) it does not apply
  ASSERT_TRUE(liso.diamondMatches(0.0));
  ASSERT_TRUE(liso.diamondMatches(0.0, 3.0));
  for (int i = 0; i < 5; ++i) ASSERT_TRUE(liso.diamondMatches(0.0));
  ASSERT_TRUE(liso.diamondMatches(0.0, 1.9));
  ASSERT_FALSE(liso.diamondMatches(0.0, 2.1, 0.0f, kRefusedWait));
  ASSERT_FALSE(liso.diamondMatches(0.0, 0.1, 0.0f, kRefusedWait));
  liso.begin(0.0);  // relocalized
  ASSERT_TRUE(liso.diamondMatches(0.0));
}

// After a gap a match that fits much worse than the ones before is refused (a false optimum: fewer inliers, with
// larger errors), although it is at the guess. Within the normal scan interval it is accepted.
TEST_F(LisoPluginTest, AfterAGapAMatchMustFitAboutAsWellAsTheLastOnes)
{
  LocalizingLiso liso("level", {}, diamondScan(rclcpp::Time(0)));
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  liso.begin(0.0);
  for (int i = 0; i < 12; ++i) ASSERT_TRUE(liso.diamondMatches(0.0));
  ASSERT_TRUE(liso.diamondMatches(0.0, 0.1, -8.0f)) << "refused within the normal scan interval";
  ASSERT_TRUE(liso.diamondMatches(0.0));
  ASSERT_FALSE(liso.diamondMatches(0.0, 0.5, -8.0f, kRefusedWait));
  ASSERT_TRUE(liso.diamondMatches(0.0)) << "a right match after the refused one";
}

// 1 m/s, then a 0.5 s gap in which the vehicle stops after 0.25 m beside something new (a third of the scan is not in
// the map). Refusing that match would let the guess run off for good.
TEST_F(LisoPluginTest, AfterAGapAnOccludedScanThatFitsIsAccepted)
{
  LocalizingLiso liso("truck", {}, diamondScan(rclcpp::Time(0)));
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  liso.begin(0.0);
  double x = 0.0;
  for (int i = 0; i < 12; ++i) ASSERT_TRUE(liso.diamondMatches(x = 0.1 * i));
  ASSERT_TRUE(liso.diamondMatches(x += 0.25, 0.5, 8.0f));
  EXPECT_NEAR(liso.messages(liso.odom).back().pose.pose.position.x, x, 0.1);
}

// Equal bays 8 m apart, and a gap in which the vehicle brakes or speeds up by up to 3.2 m. The match must be the
// right one, not a bay off.
TEST_F(LisoPluginTest, AfterAGapARightMatchInRepeatedStructureIsAccepted)
{
  struct Case
  {
    std::string tag;
    double gap;  ///< s without scans, at 3 m/s before it
    double moved;  ///< m during the gap, at a constant acceleration
  };

  for (const Case & c : {Case{"bays_stop", 1.4, 1.0}, Case{"bays_slow", 2.2, 4.4}, Case{"bays_fast", 2.0, 8.125}}) {
    SCOPED_TRACE(c.tag);
    LocalizingLiso liso(
      c.tag, {{"liso.guess.imu_acceleration", std::string("gravity_free")}}, bayScan(rclcpp::Time(0), 0.0, 45.0));
    if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
    const auto scan_matches = [&](double x, double dt) {
      liso.t += dt;
      return liso.matches(bayScan(rclcpp::Time(static_cast<int64_t>(liso.t * 1e9)), x, 20.0), 5.0);
    };
    liso.begin(0.0);
    double x = 0.0;
    for (int i = 0; i < 12; ++i) ASSERT_TRUE(scan_matches(x = 0.3 * i, 0.1));
    liso.publishAcceleration(liso.t, liso.t + c.gap, 2.0 * (c.moved - 3.0 * c.gap) / (c.gap * c.gap));
    ASSERT_TRUE(scan_matches(x += c.moved, c.gap));
    EXPECT_NEAR(liso.messages(liso.odom).back().pose.pose.position.x, x, 0.1);
  }
}

// eidos_transform takes the twist of the incremental odometry and the pose of the map-frame one, so the twist goes
// first.
TEST_F(LisoPluginTest, TheIncrementalOdometryIsPublishedBeforeTheMapFrameOne)
{
  LocalizingLiso liso("order");
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  std::mutex mtx;
  std::vector<std::int64_t> sent_inc, sent_map;  // when each message was published
  const auto record = [&mtx](std::vector<std::int64_t> & to) {
    return [&mtx, &to](const Odometry::ConstSharedPtr &, const rclcpp::MessageInfo & info) {
      std::lock_guard<std::mutex> lock(mtx);
      to.push_back(info.get_rmw_message_info().source_timestamp);
    };
  };
  const std::string prefix = "/liso_test_" + liso.id;
  const auto inc = liso.sender->create_subscription<Odometry>(prefix + "/odometry_incremental", 50, record(sent_inc));
  const auto map = liso.sender->create_subscription<Odometry>(prefix + "/odometry", 50, record(sent_map));
  ASSERT_TRUE(waitUntil([&] { return inc->get_publisher_count() > 0 && map->get_publisher_count() > 0; }, 10.0));
  liso.begin(0.0);
  constexpr std::size_t kScans = 5;
  for (std::size_t i = 0; i < kScans; ++i) ASSERT_TRUE(liso.scanMatches(0.0));
  ASSERT_TRUE(waitUntil(
    [&] {
      std::lock_guard<std::mutex> lock(mtx);
      return sent_inc.size() == kScans && sent_map.size() == kScans;
    },
    5.0));
  for (std::size_t i = 0; i < kScans; ++i) EXPECT_LT(sent_inc[i], sent_map[i]) << "scan " << i;
}

// A scan still being matched when LISO is deactivated must publish nothing, even if LISO is activated again before
// the match ends: consumers have started over by then.
TEST_F(LisoPluginTest, AScanFromBeforeAReactivationPublishesNothing)
{
  const LogHook log;
  LocalizingLiso liso("old_scan", {}, diamondScan(rclcpp::Time(0)));
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  liso.begin(0.0);
  for (int i = 0; i < 3; ++i) ASSERT_TRUE(liso.diamondMatches(0.0));

  LogHook::hold();  // the next match stops where it logs its quality, before it publishes
  liso.t += 0.1;
  const std::size_t n = liso.messages(liso.incremental).size();
  const std::size_t m = liso.messages(liso.odom).size();
  liso.scan_pub->publish(diamondScan(rclcpp::Time(static_cast<int64_t>(liso.t * 1e9))));
  const bool held = waitUntil([] { return LogHook::held(); }, 5.0);
  liso.plugin->deactivate();
  liso.plugin->activate();
  LogHook::release();
  ASSERT_TRUE(held) << "the scan was not matched";
  ASSERT_TRUE(waitUntil([&] { return liso.group->can_be_taken_from().load(); }, 5.0));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_EQ(liso.messages(liso.incremental).size(), n);
  EXPECT_EQ(liso.messages(liso.odom).size(), m);

  liso.begin(0.0);
  ASSERT_TRUE(liso.diamondMatches(0.0) || liso.diamondMatches(0.0)) << "the new session does not publish";
}

// After the scan clock went back (a bag loop) the scene is another one; matches after a gap there are not compared
// with the fit of the ones before the jump.
TEST_F(LisoPluginTest, TheLevelStartsOverAfterTheScanClockWentBack)
{
  LocalizingLiso liso("level_clock", {}, diamondScan(rclcpp::Time(0)));
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  liso.begin(0.0);
  for (int i = 0; i < 12; ++i) ASSERT_TRUE(liso.diamondMatches(0.0));
  ASSERT_TRUE(liso.diamondMatches(0.0, -100.0));
  ASSERT_TRUE(liso.diamondMatches(0.0));
  ASSERT_TRUE(liso.diamondMatches(0.0));
  EXPECT_TRUE(liso.diamondMatches(0.0, 0.5, -8.0f, 2.0));
}

// A LiDAR driver that repeats its last stamp (here with unusable clouds) is no live LiDAR: the repeated messages must
// not count as received scans.
TEST_F(LisoPluginTest, ARepeatedScanStampDoesNotKeepTrackingAlive)
{
  LocalizingLiso liso("repeated", {{"liso.tracking_lost.timeout", 0.5}});
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  liso.begin(0.0);
  ASSERT_TRUE(liso.scanMatches(0.0));
  ASSERT_TRUE(liso.scanMatches(0.0));
  EXPECT_FALSE(liso.plugin->trackingLost().has_value());
  for (int i = 0; i < 16; ++i) {
    liso.scan_pub->publish(toScan({}, rclcpp::Time(static_cast<int64_t>(liso.t * 1e9))));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  const auto lost = liso.plugin->trackingLost();
  ASSERT_TRUE(lost.has_value());
  EXPECT_NE(lost->find("no LiDAR scan"), std::string::npos) << *lost;
  EXPECT_TRUE(liso.scanMatches(0.0)) << "a new stamp is used again";
}

// A re-acquired state that never reached the graph is tried again with the next scan. Its BetweenFactor spans the
// first gap too, so its rotation is as uncertain as the IMU samples missing in all of it make it.
TEST_F(LisoPluginTest, ARetriedReacquisitionKeepsTheTimeWithoutImuSamples)
{
  LisoUnderTest liso("retry");
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  eidos::FactorPlugin & plugin = *liso.plugin;
  eidos::TrackingStart start;
  start.source = eidos::InitSource::NO_PRIOR_MAP;
  plugin.onTrackingBegin(start);
  double t = liso.node->now().seconds();
  const auto next_state = [&](std::uint64_t index, double x) {
    eidos::StampedFactorResult result;
    for (int i = 0; i < 50 && !result.timestamp; ++i) {
      liso.scan_pub->publish(boxScan(rclcpp::Time(static_cast<int64_t>((t += 0.1) * 1e9)), x));
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      result = plugin.produceFactor(gtsam::Symbol('x', index), t);
    }
    return result;
  };
  const auto rotation_sigma = [](const eidos::StampedFactorResult & result) {
    const auto * factor = dynamic_cast<const gtsam::NoiseModelFactor *>(result.factors.front().get());
    return factor->noiseModel()->sigmas()(0);
  };
  const auto first = next_state(0, 0.0);
  ASSERT_TRUE(first.timestamp.has_value());
  eidos::PoseType pose{};
  pose.time = *first.timestamp;
  liso.map_manager.addKeyframe(gtsam::Symbol('x', 0), pose, "liso");
  gtsam::Values values;
  values.insert(gtsam::Symbol('x', 0), gtsam::Pose3());
  plugin.onOptimizationComplete(values, false);

  const auto lost = next_state(1, 200.0);  // nothing matches: re-acquired, and no optimization follows
  ASSERT_EQ(lost.factors.size(), 1u);
  const auto retried = next_state(1, 200.0);
  ASSERT_EQ(retried.factors.size(), 1u);
  // 0.02 rad, 0.01 rad/s of gap and 0.3 rad/s without IMU samples; no sample was sent at all
  EXPECT_GT(rotation_sigma(lost), 0.3);
  EXPECT_GT(rotation_sigma(retried), rotation_sigma(lost));
}

// A scan with fewer points than min_inliers can never match. It must neither become a session's first state nor,
// after a gap, a re-acquired one that replaces the submap.
TEST_F(LisoPluginTest, AScanWithTooFewPointsStartsNothing)
{
  LisoUnderTest liso("sparse");
  if (!liso.connected) GTEST_SKIP() << "no DDS discovery in this environment";
  eidos::FactorPlugin & plugin = *liso.plugin;
  eidos::TrackingStart start;
  start.source = eidos::InitSource::NO_PRIOR_MAP;
  plugin.onTrackingBegin(start);
  std::vector<std::array<float, 3>> few;
  for (int i = 0; i < 30; ++i) few.push_back({5.0f + static_cast<float>(i), 3.0f, 1.0f});
  double t = liso.node->now().seconds();
  const auto stamp = [&] { return rclcpp::Time(static_cast<int64_t>((t += 0.1) * 1e9)); };
  const auto produced = [&](std::uint64_t index) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    return plugin.produceFactor(gtsam::Symbol('x', index), t);
  };
  for (int i = 0; i < 5; ++i) {
    liso.scan_pub->publish(toScan(few, stamp()));
    ASSERT_FALSE(produced(0).timestamp.has_value()) << "30 points became the first state";
  }
  eidos::StampedFactorResult first;
  for (int i = 0; i < 50 && !first.timestamp; ++i) {
    liso.scan_pub->publish(boxScan(stamp()));
    first = produced(0);
  }
  ASSERT_TRUE(first.timestamp.has_value());
  eidos::PoseType pose{};
  pose.time = *first.timestamp;
  liso.map_manager.addKeyframe(gtsam::Symbol('x', 0), pose, "liso");
  gtsam::Values values;
  values.insert(gtsam::Symbol('x', 0), gtsam::Pose3());
  plugin.onOptimizationComplete(values, false);
  for (int i = 0; i < 15; ++i) {  // 1.5 s, reacquire.gap is 1 s
    liso.scan_pub->publish(toScan(few, stamp()));
    ASSERT_FALSE(produced(1).timestamp.has_value()) << "30 points were re-acquired";
  }
}

// A misfit after a gap becomes no keyframe in SLAM; LISO re-acquires after reacquire.gap as for any failed match. The
// submap starts over there, so the old level must not judge its matches, or every scan after a gap would be refused
// against it.
TEST_F(LisoPluginTest, AMisfitAfterAGapIsReacquiredAndTheLevelStartsOver)
{
  LisoUnderTest liso("level_slam");
  std::mutex mtx;
  std::size_t received = 0;
  const auto sub = liso.sender->create_subscription<Odometry>(
    "/liso_test_" + liso.id + "/odometry", 50, [&](const Odometry::SharedPtr) {
      std::lock_guard<std::mutex> lock(mtx);
      ++received;
    });
  liso.executor->add_node(liso.sender);
  const auto count = [&] {
    std::lock_guard<std::mutex> lock(mtx);
    return received;
  };
  if (!liso.connected || !waitUntil([&] { return sub->get_publisher_count() > 0; }, 10.0)) {
    GTEST_SKIP() << "no DDS discovery in this environment";
  }
  eidos::FactorPlugin & plugin = *liso.plugin;
  eidos::TrackingStart start;
  start.source = eidos::InitSource::NO_PRIOR_MAP;
  plugin.onTrackingBegin(start);
  double t = liso.node->now().seconds();
  auto publish = [&](double dt, float clutter_z) {
    t += dt;
    liso.scan_pub->publish(diamondScan(rclcpp::Time(static_cast<int64_t>(t * 1e9)), 0.0, clutter_z));
  };
  auto scan_matches = [&](double dt, float clutter_z, double timeout) {
    const std::size_t n = count();
    publish(dt, clutter_z);
    return waitUntil([&] { return count() > n; }, timeout);
  };
  gtsam::Values values;
  auto commit_state = [&](std::uint64_t index) {
    const gtsam::Key key = gtsam::Symbol('x', index);
    eidos::StampedFactorResult result;
    if (!waitUntil(
          [&] {
            result = plugin.produceFactor(key, t);
            return result.timestamp.has_value();
          },
          5.0))
      return false;
    eidos::PoseType pose{};
    pose.time = *result.timestamp;
    liso.map_manager.addKeyframe(key, pose, "liso");
    values.insert(key, result.values.at<gtsam::Pose3>(key));
    plugin.onOptimizationComplete(values, false);
    return true;
  };
  publish(0.1, 0.0f);
  ASSERT_TRUE(commit_state(0));
  for (int i = 0; i < 10; ++i) ASSERT_TRUE(scan_matches(0.1, 0.0f, 5.0));

  ASSERT_FALSE(scan_matches(0.5, -8.0f, kRefusedWait));
  EXPECT_FALSE(plugin.produceFactor(gtsam::Symbol('x', 1), t).timestamp.has_value()) << "the misfit became a state";
  ASSERT_FALSE(scan_matches(0.6, -8.0f, kRefusedWait));
  ASSERT_TRUE(commit_state(1)) << "not re-acquired";

  EXPECT_TRUE(scan_matches(0.4, -14.0f, 2.0)) << "judged by the level of the submap before";
}
