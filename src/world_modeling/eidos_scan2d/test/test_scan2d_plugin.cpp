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

// Plugin-level tests of Scan2DFactor: session start, time going back, odometry outage, scans without readings.

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <tf2_ros/buffer.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos_scan2d/scan2d_factor.hpp"

namespace
{

class Scan2DUnderTest : public eidos::Scan2DFactor
{
public:
  using eidos::FactorPlugin::setMapPose;
};

/// A tracking Scan2DFactor fed over its topics: a laser at the base, driving along x in a 40 m x 12 m hall.
class Rig
{
public:
  /// No back end returns optimised poses here, so each scan after the first waits graph_sync_timeout.
  explicit Rig(double tracking_lost_timeout, double graph_sync_timeout = 0.0, bool tf_mode = false)
  : tf_mode_(tf_mode)
  {
    static int count = 0;
    const std::string ns = "/scan2d_test_" + std::to_string(getpid()) + "_" + std::to_string(count++);
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      {"scan2d.scan_topic", ns + "/scan"},
      {"scan2d.odom_topic", tf_mode ? std::string() : ns + "/odom"},
      {"scan2d.graph_sync_timeout", graph_sync_timeout},
      {"scan2d.do_loop_closing", false},
      {"scan2d.tracking_lost.timeout", tracking_lost_timeout},
    });
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(ns.substr(1), options);
    tf_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    geometry_msgs::msg::TransformStamped laser;
    laser.header.frame_id = "base_link";
    laser.child_frame_id = "laser";
    laser.transform.rotation.w = 1.0;
    tf_->setTransform(laser, "test", true);
    scan_pub_ = node_->create_publisher<sensor_msgs::msg::LaserScan>(ns + "/scan", 50);
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(ns + "/odom", 200);
    scan_pub_->on_activate();
    odom_pub_->on_activate();
    auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    plugin_.initialize("scan2d", node_, tf_.get(), group, &map_manager_, &estimator_pose_, &state_);
    executor_.add_node(node_->get_node_base_interface());
    spinner_ = std::thread([this] { executor_.spin(); });
    // cancel() before spin() has started is lost, and join() then waits forever
    while (!executor_.is_spinning()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    plugin_.activate();
    base().onTrackingBegin(eidos::TrackingStart());
    EXPECT_TRUE(waitUntil(
      [this] {
        return scan_pub_->get_subscription_count() == 1 && (tf_mode_ || odom_pub_->get_subscription_count() == 1);
      },
      10.0));
  }

  ~Rig()
  {
    plugin_.deactivate();
    executor_.cancel();
    spinner_.join();
    plugin_.onCleanup();
  }

  static bool waitUntil(const std::function<bool()> & done, double seconds)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < deadline) {
      if (done()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return done();
  }

  void odometry(double t, double x)
  {
    if (tf_mode_) {
      geometry_msgs::msg::TransformStamped m;
      m.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)));
      m.header.frame_id = "odom";
      m.child_frame_id = "base_link";
      m.transform.translation.x = x;
      m.transform.rotation.w = 1.0;
      tf_->setTransform(m, "test", false);
      return;
    }
    nav_msgs::msg::Odometry m;
    m.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)));
    m.pose.pose.position.x = x;
    m.pose.pose.orientation.w = 1.0;
    odom_pub_->publish(m);
  }

  /// @param readings Number of readings with a return, from the rear counter-clockwise; the others are infinite.
  void scan(double t, double x, int readings = 360)
  {
    sensor_msgs::msg::LaserScan m;
    m.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)));
    m.header.frame_id = "laser";
    m.angle_min = static_cast<float>(-M_PI);
    m.angle_increment = static_cast<float>(M_PI / 180.0);
    m.range_min = 0.1f;
    m.range_max = 50.0f;
    for (int i = 0; i < 360; ++i) {
      const double a = -M_PI + i * M_PI / 180.0;
      const double rx = (std::cos(a) > 0.0 ? 25.0 - x : 15.0 + x) / std::max(std::abs(std::cos(a)), 1e-6);
      const double ry = (std::sin(a) > 0.0 ? 7.0 : 5.0) / std::max(std::abs(std::sin(a)), 1e-6);
      m.ranges.push_back(i < readings ? static_cast<float>(std::min(rx, ry)) : std::numeric_limits<float>::infinity());
    }
    scan_pub_->publish(m);
  }

  /// Odometry up to and the scan at t, then up to `wait` s for the scan's pose. @return True if it was placed.
  bool step(double t, double odom_x, double true_x, double wait = 0.03)
  {
    odometry(t, odom_x);
    scan(t, true_x);
    const bool placed = waitUntil([this, t] { return std::abs(newestStamp() - t) < 1e-6; }, wait);
    takeKeyframes();
    return placed;
  }

  double newestStamp() const
  {
    const auto pose = plugin_.getMapPoseStamped();
    return pose && pose->stamp ? *pose->stamp : -1.0;
  }

  /// What the SLAM thread does: take every finished keyframe.
  void takeKeyframes()
  {
    while (true) {
      const auto key = gtsam::Symbol('x', keyframes.size()).key();
      const auto result = base().produceFactor(key, 0.0);
      if (!result.timestamp) return;
      keyframes.push_back({*result.timestamp, result.values.at<gtsam::Pose3>(key).x()});
    }
  }

  eidos::FactorPlugin & base()
  {
    return plugin_;
  }

  struct Keyframe
  {
    double time;
    double x;
  };

  std::vector<Keyframe> keyframes;

private:
  const bool tf_mode_;
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  eidos::MapManager map_manager_;
  eidos::LockFreePose estimator_pose_;
  std::atomic<eidos::SlamState> state_{eidos::SlamState::TRACKING};
  Scan2DUnderTest plugin_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spinner_;
};

class Scan2DPlugin : public ::testing::Test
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

/// The looped bag: 4 s at 1 m/s, then parked, so that its last keyframe is well over 1 s before its end.
double bagX(double t)
{
  return std::min(t, 4.0);
}

}  // namespace

// The last session's newest pose (in another graph's frame, with an old stamp) is no output of
// the next session: nothing until a scan of it has been matched.
// The same loader as in PluginRegistry: the plugin lives in another package than its base class.
TEST_F(Scan2DPlugin, EidosFindsThePluginByItsName)
{
  pluginlib::ClassLoader<eidos::FactorPlugin> loader("eidos", "eidos::FactorPlugin");
  EXPECT_EQ(loader.getClassPackage("eidos::Scan2DFactor"), "eidos_scan2d");
  EXPECT_NE(loader.createSharedInstance("eidos::Scan2DFactor"), nullptr);
}

TEST_F(Scan2DPlugin, ANewSessionHasNoMapPoseUntilAScanWasMatched)
{
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("scan2d_test_" + std::to_string(getpid()));
    tf2_ros::Buffer tf(node->get_clock());
    eidos::MapManager map_manager;
    eidos::LockFreePose estimator_pose;
    std::atomic<eidos::SlamState> state{eidos::SlamState::TRACKING};
    auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    Scan2DUnderTest plugin;
    plugin.initialize("scan2d", node, &tf, group, &map_manager, &estimator_pose, &state);
    eidos::FactorPlugin & base = plugin;
    plugin.activate();
    base.onTrackingBegin(eidos::TrackingStart());
    plugin.setMapPose(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(12.5, -4.3, 0.0)), 500.0);
    ASSERT_TRUE(base.getMapPoseStamped().has_value());
    plugin.deactivate();
    plugin.activate();
    base.onTrackingBegin(eidos::TrackingStart());
    EXPECT_FALSE(base.getMapPoseStamped().has_value());
    plugin.deactivate();
    plugin.onCleanup();
  }
}

// A bag that plays in a loop adds nothing to the map after its first pass. The odometry jumps
// back to its start with the stamps; that jump must not be in the pose of the scans at the end of a later pass.
TEST_F(Scan2DPlugin, ALoopedBagAddsNothingAfterTheFirstPass)
{
  Rig rig(0.0);
  std::size_t first_pass = 0;
  for (int pass = 0; pass < 3; ++pass) {
    // Other scans in the later passes, as a recorder's start decides; their last five are newer than any used one.
    const int scans = pass == 0 ? 80 : 85;
    for (int i = 0; i < scans; ++i) {
      const double t = 0.1 * i + (pass == 0 ? 0.0 : 0.05);
      const bool placed = rig.step(100.0 + t, bagX(t), bagX(t), pass == 0 ? 2.0 : 0.03);
      EXPECT_EQ(placed, pass == 0) << "pass " << pass << ", t " << t;
    }
    if (pass == 0) first_pass = rig.keyframes.size();
  }
  EXPECT_GE(first_pass, 5u);
  EXPECT_EQ(rig.keyframes.size(), first_pass);
  for (const auto & kf : rig.keyframes) EXPECT_NEAR(kf.x, bagX(kf.time - 100.0), 0.1) << kf.time;
}

// The clock is set back 3 s while the vehicle drives on: skipped until the stamps pass the newest scan's, then mapping
// goes on at the right place.
TEST_F(Scan2DPlugin, AClockSetBackResumesWhereTheVehicleIs)
{
  Rig rig(0.0);
  for (double x = 0.0; x < 4.0; x += 0.1) EXPECT_TRUE(rig.step(100.0 + x, x, x, 2.0)) << x;
  const std::size_t before = rig.keyframes.size();
  for (double x = 4.0; x < 6.85; x += 0.1) EXPECT_FALSE(rig.step(97.0 + x, x, x)) << x;
  EXPECT_EQ(rig.keyframes.size(), before);
  for (double x = 7.0; x < 9.0; x += 0.1) EXPECT_TRUE(rig.step(97.0 + x, x, x, 2.0)) << x;
  EXPECT_GE(rig.keyframes.size(), before + 2);
  for (std::size_t i = before; i < rig.keyframes.size(); ++i) {
    EXPECT_NEAR(rig.keyframes[i].x, rig.keyframes[i].time - 97.0, 0.1);
  }
}

// Without odometry the worker places a few old scans at a slow pace (transform_timeout each).
// They do not put off tracking lost, which then holds until the backlog is worked off.
TEST_F(Scan2DPlugin, AnOdometryOutageIsReportedInTimeAndUntilTheOutputIsCurrent)
{
  constexpr double kTimeout = 1.0;
  Rig rig(kTimeout);
  const auto start = std::chrono::steady_clock::now();
  const auto now = [&start] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(); };
  double lost_at = -1.0;
  double recovered_at = -1.0;
  double age_at_recovery = -1.0;
  for (int i = 0; i < 250 && recovered_at < 0.0; ++i) {  // 40 Hz; no odometry from 1 to 3 s
    const double t = 0.025 * i;
    Rig::waitUntil([&] { return now() >= t; }, 1.0);
    if (t <= 1.0 || t >= 3.0) rig.odometry(100.0 + t, 0.0);
    rig.scan(100.0 + t, 0.0);
    const bool lost = rig.base().trackingLost().has_value();
    if (lost && lost_at < 0.0) lost_at = t;
    if (!lost && lost_at >= 0.0) {
      recovered_at = t;
      age_at_recovery = 100.0 + t - rig.newestStamp();
    }
    rig.takeKeyframes();
  }
  EXPECT_GE(lost_at, 1.0 + kTimeout - 0.1);
  EXPECT_LE(lost_at, 1.0 + kTimeout + 0.4);
  EXPECT_GE(recovered_at, 3.0);
  EXPECT_LE(age_at_recovery, 0.6);
}

// Once mapping went on after a step back in time, an odometry reset is unrelated to it and must not end
// the session at the next step back.
TEST_F(Scan2DPlugin, AnOdometryResetAfterTheRecoveryDoesNotLockTheNextOne)
{
  Rig rig(0.0);
  double x = 0.0;  // 1 m/s: also the true time
  const auto drive = [&](double until, double clock, double odom_start, bool placed) {
    for (; x < until - 1e-6; x += 0.1) {
      EXPECT_EQ(rig.step(clock + x, x - odom_start, x, placed ? 2.0 : 0.03), placed) << x;
    }
  };
  drive(2.95, 100.05, 0.0, true);
  drive(4.45, 98.5, 0.0, false);  // set back 1.55 s
  drive(6.0, 98.5, 0.0, true);
  drive(8.0, 98.5, 6.0, true);  // the odometry restarts at its origin
  drive(9.5, 96.95, 6.0, false);  // set back 1.55 s again
  const std::size_t before = rig.keyframes.size();
  drive(11.5, 96.95, 6.0, true);
  EXPECT_GE(rig.keyframes.size(), before + 2);
  if (!rig.keyframes.empty()) {
    EXPECT_NEAR(rig.keyframes.back().x, rig.keyframes.back().time - 96.95, 0.15);
  }
}

// Tracking lost ends with the first new pose, not when its scan starts waiting for the graph.
TEST_F(Scan2DPlugin, TrackingRecoversWithTheNewPose)
{
  Rig rig(1.0, 0.5);
  rig.step(100.0, 0.0, 0.0, 2.0);
  ASSERT_NEAR(rig.newestStamp(), 100.0, 1e-6);
  ASSERT_TRUE(Rig::waitUntil([&] { return rig.base().trackingLost().has_value(); }, 3.0));
  rig.odometry(101.5, 0.0);
  rig.scan(101.5, 0.0);
  ASSERT_TRUE(Rig::waitUntil([&] { return !rig.base().trackingLost().has_value(); }, 0.95));
  EXPECT_NEAR(rig.newestStamp(), 101.5, 1e-6);
}

// The clock of a live car is set back while it drives and the odometry source restarts at its origin
// because of that. It looks like a looped bag, but the stamps are those of the system clock: mapping must go on.
TEST_F(Scan2DPlugin, ALiveCarRecoversFromAClockStepWithAnOdometryReset)
{
  Rig rig(0.0);
  const double start = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() - 1.0;
  for (int i = 0; i < 30; ++i) {
    EXPECT_TRUE(rig.step(start + 0.1 * i, 0.1 * i, 0.1 * i, 2.0)) << i;
  }
  const std::size_t before = rig.keyframes.size();
  const double clock = start - 1.55;
  for (int i = 30; i < 45; ++i) EXPECT_FALSE(rig.step(clock + 0.1 * i, 0.1 * (i - 30), 0.1 * i)) << i;
  EXPECT_EQ(rig.keyframes.size(), before);
  for (int i = 45; i < 65; ++i) EXPECT_TRUE(rig.step(clock + 0.1 * i, 0.1 * (i - 30), 0.1 * i, 2.0)) << i;
  EXPECT_GE(rig.keyframes.size(), before + 2);
  for (std::size_t i = before; i < rig.keyframes.size(); ++i) {
    EXPECT_NEAR(rig.keyframes[i].x, rig.keyframes[i].time - clock, 0.1);
  }
}

// Odometry from TF. The second pass goes on past the end of the first one, but its odometry started
// elsewhere, which nothing can tell from the TF buffer: no scan of it may be used.
TEST_F(Scan2DPlugin, ALoopedBagAddsNothingWithOdometryFromTf)
{
  Rig rig(0.0, 0.0, true);
  for (int i = 0; i < 30; ++i) EXPECT_TRUE(rig.step(100.0 + 0.1 * i, 0.1 * i, 0.1 * i, 2.0)) << i;
  const std::size_t before = rig.keyframes.size();
  EXPECT_GE(before, 3u);
  for (int i = 0; i < 60; ++i) EXPECT_FALSE(rig.step(100.05 + 0.1 * i, 8.0 + 0.1 * i, 0.1 * i)) << i;
  EXPECT_EQ(rig.keyframes.size(), before);
}

// One scan that arrives 1.5 s late is no step back in time: it is skipped, and the next one is used.
TEST_F(Scan2DPlugin, OneLateScanDoesNotStopMapping)
{
  for (const bool tf_mode : {true, false}) {
    SCOPED_TRACE(tf_mode ? "TF" : "topic");
    Rig rig(0.0, 0.0, tf_mode);
    for (int i = 0; i < 60; ++i) {
      if (i == 30 || i == 40) {
        rig.scan(98.55 + 0.1 * i, 0.1 * i - 1.45);
        EXPECT_FALSE(Rig::waitUntil([&] { return rig.newestStamp() < 99.95 + 0.1 * i - 0.1; }, 0.03));
      }
      EXPECT_TRUE(rig.step(100.0 + 0.1 * i, 0.1 * i, 0.1 * i, 2.0)) << i;
      if (HasFailure()) return;
    }
    EXPECT_GE(rig.keyframes.size(), 8u);
    for (const auto & kf : rig.keyframes) EXPECT_NEAR(kf.x, kf.time - 100.0, 0.1) << kf.time;
  }
}

// Scans without enough usable readings (a covered or broken lidar) place nothing, however well the
// odometry runs: no keyframe, no pose, and tracking lost after the timeout. Mapping then goes on where the vehicle is.
TEST_F(Scan2DPlugin, ScansWithoutReadingsAreNotUsed)
{
  for (const int readings : {0, 10}) {
    SCOPED_TRACE(readings);
    Rig rig(0.5);
    for (int i = 0; i < 20; ++i) EXPECT_TRUE(rig.step(100.0 + 0.1 * i, 0.1 * i, 0.1 * i, 2.0)) << i;
    const std::size_t before = rig.keyframes.size();
    for (int i = 20; i < 40; ++i) {
      const double t = 100.0 + 0.1 * i;
      rig.odometry(t, 0.1 * i);
      rig.scan(t, 0.1 * i, readings);
      EXPECT_FALSE(Rig::waitUntil([&] { return rig.newestStamp() > 101.95; }, 0.04)) << i;
    }
    rig.takeKeyframes();
    EXPECT_EQ(rig.keyframes.size(), before);
    const auto lost = rig.base().trackingLost();
    ASSERT_TRUE(lost.has_value());
    EXPECT_NE(lost->find("too few usable readings"), std::string::npos) << *lost;
    for (int i = 40; i < 60; ++i) EXPECT_TRUE(rig.step(100.0 + 0.1 * i, 0.1 * i, 0.1 * i, 2.0)) << i;
    EXPECT_FALSE(rig.base().trackingLost().has_value());
    EXPECT_GE(rig.keyframes.size(), before + 2);
    // Wider tolerance because of the 2 m hole in the buffer the scans are matched against.
    for (const auto & kf : rig.keyframes) EXPECT_NEAR(kf.x, kf.time - 100.0, 0.2) << kf.time;
  }
}

// The odometry stops for 0.6 s while the vehicle sets off. Where it was in between is unknown, so a scan
// from the gap is not used; its motion over the gap is real, and mapping goes on at the right place.
TEST_F(Scan2DPlugin, AnOdometryGapIsNeitherInterpolatedNorAJump)
{
  Rig rig(0.0);
  for (int i = 0; i <= 10; ++i) EXPECT_TRUE(rig.step(100.0 + 0.1 * i, 0.0, 0.0, 2.0)) << i;
  const auto x = [](int i) { return i <= 10 ? 0.0 : 0.15 * (i - 10); };
  rig.scan(101.35, 0.5);  // waits for odometry (transform_timeout), which then arrives
  rig.odometry(101.6, x(16));
  EXPECT_FALSE(Rig::waitUntil([&] { return rig.newestStamp() > 101.3; }, 0.3));
  rig.scan(101.6, x(16));
  EXPECT_TRUE(Rig::waitUntil([&] { return rig.newestStamp() > 101.5; }, 2.0));
  for (int i = 17; i <= 30; ++i) EXPECT_TRUE(rig.step(100.0 + 0.1 * i, x(i), x(i), 2.0)) << i;
  EXPECT_GE(rig.keyframes.size(), 4u);
  for (const auto & kf : rig.keyframes) {
    EXPECT_NEAR(kf.x, x(static_cast<int>(std::lround((kf.time - 100.0) * 10.0))), 0.1) << kf.time;
  }
}

// The odometry is late: its newest sample is 0.1 s older than the scan when the wait (transform_timeout) ends. The
// vehicle has moved on since that sample, so the scan is skipped, not placed with the older pose.
TEST_F(Scan2DPlugin, AScanAheadOfTheOdometryIsNotPlacedWithAnOlderSample)
{
  Rig rig(0.0);
  for (int i = 0; i <= 10; ++i) EXPECT_TRUE(rig.step(100.0 + 0.1 * i, 0.1 * i, 0.1 * i, 2.0)) << i;
  rig.scan(101.1, 1.1);  // newest odometry: 101.0
  EXPECT_FALSE(Rig::waitUntil([&] { return rig.newestStamp() > 101.05; }, 0.6));
  EXPECT_NEAR(rig.newestStamp(), 101.0, 1e-6);
  // Once the odometry covers the scans again they are used, at the right place.
  for (int i = 12; i <= 30; ++i) EXPECT_TRUE(rig.step(100.0 + 0.1 * i, 0.1 * i, 0.1 * i, 2.0)) << i;
  EXPECT_GE(rig.keyframes.size(), 4u);
  for (const auto & kf : rig.keyframes) EXPECT_NEAR(kf.x, kf.time - 100.0, 0.1) << kf.time;
}

// The clock is set back by less than 1 s while the vehicle drives on. No scan is matched until the stamps
// pass the newest used one, and the motion in between is not taken for a jump of the odometry.
TEST_F(Scan2DPlugin, ASmallClockStepBackLosesNoMotion)
{
  for (const double back : {0.25, 0.55, 0.95}) {
    SCOPED_TRACE(back);
    Rig rig(0.0);
    for (int i = 0; i < 30; ++i) EXPECT_TRUE(rig.step(100.0 + 0.1 * i, 0.1 * i, 0.1 * i, 2.0)) << i;
    const std::size_t before = rig.keyframes.size();
    const double clock = 100.0 - back;
    for (int i = 30; i < 60; ++i) {
      const double t = clock + 0.1 * i;
      const bool newer = t > 102.9;
      EXPECT_EQ(rig.step(t, 0.1 * i, 0.1 * i, newer ? 2.0 : 0.03), newer) << i;
    }
    EXPECT_GE(rig.keyframes.size(), before + 3);
    for (std::size_t i = before; i < rig.keyframes.size(); ++i) {
      EXPECT_NEAR(rig.keyframes[i].x, rig.keyframes[i].time - clock, 0.1);
    }
  }
}

// A skipped scan is no used one, so a good scan from before it is still placed.
TEST_F(Scan2DPlugin, ASkippedScanDoesNotDiscardAnOlderGoodOne)
{
  Rig rig(0.0);
  EXPECT_TRUE(rig.step(100.0, 0.0, 0.0, 2.0));
  rig.odometry(100.1, 0.1);
  rig.odometry(100.2, 0.2);
  rig.scan(100.2, 0.2, 10);
  rig.scan(100.1, 0.1);
  EXPECT_TRUE(Rig::waitUntil([&] { return std::abs(rig.newestStamp() - 100.1) < 1e-6; }, 2.0));
}
