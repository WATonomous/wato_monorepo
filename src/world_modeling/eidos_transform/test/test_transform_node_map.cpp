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

// EidosTransformNode: map->odom, the global EKF and utm->map.

#include <gtest/gtest.h>
#include <tf2/buffer_core.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "test/transform_node_fixture.hpp"

namespace eidos_transform
{

// The global EKF's velocity hold survives the rewind-replay that every (late) IMU message triggers, and a late twist
// ends it at its stamp.
TEST_F(TransformNodeTest, GlobalVelocityHoldSurvivesReplays)
{
  // map->odom stays broadcast through the outage, so the global EKF can be watched
  start({{"map_sources", std::vector<std::string>{"liso_map"}}, {"map_source_timeout", 30.0}});
  drive(3.0, true, true);
  ASSERT_TRUE(map_.has_value());
  ASSERT_NEAR(map_->pose.pose.position.x, truth(now()), 0.1);
  ASSERT_NEAR(map_->twist.twist.linear.x, kSpeed, 0.1);

  drive(2.1, false);  // dead_reckoning_timeout 2.0 s
  ASSERT_TRUE(map_.has_value());
  const double x_held = map_->pose.pose.position.x;
  for (int i = 0; i < 400; ++i) {
    tick();
    ASSERT_TRUE(map_.has_value());
    ASSERT_NEAR(map_->twist.twist.linear.x, 0.0, 0.01) << "tick " << i << " of the hold";
  }
  EXPECT_NEAR(map_->pose.pose.position.x, x_held, 0.05);

  drive(0.1, true, true);
  EXPECT_NEAR(map_->twist.twist.linear.x, kSpeed, 0.3);
  drive(1.0, true, true);
  EXPECT_NEAR(map_->twist.twist.linear.x, kSpeed, 0.1);
  EXPECT_NEAR(map_->pose.pose.position.x, truth(now()), 0.1);
}

// Matches 0.67 s apart (LISO under load) carry no twist: the local EKF follows their poses, the global one skips them.
// Once its velocity is stale it has to go on at the local EKF's, or map->base_link stands still, 6.7 m per match. Also
// with map poses that stop coming.
TEST_F(TransformNodeTest, ConnectedMatchesWithoutATwistKeepTheMapMoving)
{
  for (const bool map_goes_on : {true, false}) {
    SCOPED_TRACE(testing::Message() << "map poses go on " << map_goes_on);
    TearDown();
    start({{"map_sources", std::vector<std::string>{"liso_map"}}, {"map_source_timeout", 30.0}});
    drive(3.0, true, true);
    double largest = 0.0;
    for (int match = 0; match < 8; ++match) {
      const auto m = connected(measurement(now() - kLatency));
      if (map_goes_on) sendMap(m);
      sendOdom(m);
      for (int i = 0; i < 134; ++i) {
        tick();
        if (HasFatalFailure()) return;
        ASSERT_TRUE(map_.has_value());
        largest = std::max(largest, std::abs(map_->pose.pose.position.x - truth(now())));
      }
    }
    EXPECT_LT(largest, 0.5);
    EXPECT_NEAR(map_->twist.twist.linear.x, kSpeed, 0.5);
  }
}

// The IMU's pitch differs from the map poses' by 0.6 deg (a mounting or matching offset): map->base_link keeps the
// map's between the poses. An IMU whose gravity the node removes with the global attitude is still fused there.
TEST_F(TransformNodeTest, ImuTiltDoesNotSwingTheMap)
{
  for (const bool gravity_compensated : {true, false}) {
    SCOPED_TRACE(testing::Message() << "gravity compensated " << gravity_compensated);
    TearDown();
    imu_pitch_ = 0.01;
    imu_gravity_ = gravity_compensated ? 0.0 : 9.80511;
    start(
      {{"map_sources", std::vector<std::string>{"liso_map"}}, {"imu_raw.gravity_compensated", gravity_compensated}});
    drive(2.0, true, true);
    if (HasFatalFailure()) return;
    double largest = 0.0;
    for (int i = 0; i < 200; ++i) {
      if (i % 20 == 0) {
        sendOdom(measurement(now() - kLatency));
        sendMap(measurement(now() - kLatency));
      }
      tick();
      if (HasFatalFailure()) return;
      ASSERT_TRUE(map_.has_value());
      const auto & q = map_->pose.pose.orientation;
      largest = std::max(largest, std::abs(2.0 * std::atan2(q.y, q.w)));
    }
    if (gravity_compensated) {
      EXPECT_LT(largest, 5e-4);
    } else {
      EXPECT_GT(largest, 2e-3);
    }
  }
}

// A node (re)started while the source already publishes: the first messages are stamped before its first tick. They
// must initialise the global EKF, and map->odom must not be broadcast from the initial identity pose.
TEST_F(TransformNodeTest, FirstMapPoseStampedBeforeTheFirstTickIsFused)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}});
  src_x_ = 300.0;
  src_y_ = 40.0;
  bool published = false;
  for (int i = 0; i < 200; ++i) {
    if (i % 20 == 0) {
      sendOdom(measurement(now() - kLatency));
      sendMap(measurement(now() - kLatency));
    }
    tick();
    if (HasFatalFailure()) return;
    if (!map_) continue;
    published = true;
    ASSERT_NEAR(map_->pose.pose.position.x, 300.0 + truth(now()), 0.2) << "tick " << i;
    ASSERT_NEAR(map_->pose.pose.position.y, 40.0, 0.2) << "tick " << i;
  }
  EXPECT_TRUE(published);
}

// Started while driving, the source's first message carries no twist: map->odom waits for the velocity, or
// map->base_link would stand still until the next message.
TEST_F(TransformNodeTest, FirstMapPoseWithoutVelocityIsNotPublished)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}});
  src_x_ = 300.0;
  const auto run = [&](int ticks, bool expect_map) {
    for (int i = 0; i < ticks; ++i) {
      tick();
      if (HasFatalFailure()) return;
      ASSERT_EQ(map_.has_value(), expect_map) << "tick " << i;
      if (!map_) continue;
      ASSERT_NEAR(map_->pose.pose.position.x, 300.0 + truth(now()), 0.2) << "tick " << i;
    }
  };
  sendOdom(marked(measurement(now() - kLatency)));
  sendMap(marked(measurement(now() - kLatency)));
  run(20, false);
  sendOdom(measurement(now() - kLatency));
  sendMap(measurement(now() - kLatency));
  run(20, true);
}

// No source ever observes the velocity: the second map pose is published all the same.
TEST_F(TransformNodeTest, MapPosesWithoutAnyTwistArePublished)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}});
  for (int i = 0; i < 2; ++i) {
    sendMap(measurement(now() - kLatency));
    for (int k = 0; k < 20; ++k) {
      tick();
      if (HasFatalFailure()) return;
      ASSERT_EQ(map_.has_value(), i > 0) << "pose " << i << " tick " << k;
    }
  }
}

// A twist too old for the global EKF's history is dropped there: it must not start map->odom.
TEST_F(TransformNodeTest, DroppedTwistDoesNotStartTheMap)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}});
  sendOdom(measurement(now() - 6.0));
  sendMap(measurement(now() - kLatency));
  expectMap(20, false);
  sendOdom(measurement(now() - kLatency));
  sendMap(measurement(now() - kLatency));
  expectMap(20, true);
}

// The map source's own twist observes the velocity: its first pose starts map->odom.
TEST_F(TransformNodeTest, MapSourceTwistStartsTheMap)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}, {"liso_map.twist_mask", std::vector<bool>(6, true)}});
  sendMap(measurement(now() - kLatency));
  expectMap(20, true);
}

// A corrected re-publication replaces the pose with its stamp: still one pose.
TEST_F(TransformNodeTest, CorrectedMapPoseIsNotASecondPose)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}});
  nav_msgs::msg::Odometry m = measurement(now() - kLatency);
  sendMap(m);
  expectMap(10, false);
  m.pose.pose.position.x += 1.0;
  sendMap(m);
  expectMap(10, false);
  sendMap(measurement(now() - kLatency));
  expectMap(10, true);
}

// The first map pose arrives on the very tick on which the velocity goes stale.
TEST_F(TransformNodeTest, VelocityGoingStaleDoesNotStartTheMap)
{
  imu_on_ = false;
  start({{"map_sources", std::vector<std::string>{"liso_map"}}, {"odom_source_timeout", 0.5025}});
  sendOdom(measurement(now() - kLatency));
  expectMap(101, false);  // fused on the first tick, 0.5 s old on the last
  sendMap(measurement(now() - kLatency));
  expectMap(10, false);
  sendMap(measurement(now() - kLatency));
  expectMap(10, true);
}

// No twist at all, driving: the second pose starts map->odom, and is taken in full. Gated against a zero velocity it
// would be left behind by (10 - 5) m/s x the interval.
TEST_F(TransformNodeTest, SecondMapPoseBeforeTheStartIsNotGated)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}});
  sendMap(measurement(now() - kLatency));
  expectMap(100, false);
  sendMap(measurement(now() - kLatency));
  expectMap(1, true);
  ASSERT_TRUE(map_.has_value());
  EXPECT_NEAR(map_->pose.pose.position.x, truth(now()), 0.1);
}

// A wrong second pose starts map->odom at the wrong place (nothing tells which of the two is wrong), but the gate is
// back after the start: the right poses after it take over with outlier_accept_after (3).
TEST_F(TransformNodeTest, WrongSecondMapPoseIsCorrectedAfterTheStart)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}});
  sendMap(measurement(now() - kLatency));
  expectMap(20, false);
  src_x_ = 20.0;
  sendMap(measurement(now() - kLatency));
  expectMap(20, true);
  src_x_ = 0.0;
  drive(0.3, true, true);
  ASSERT_TRUE(map_.has_value());
  EXPECT_NEAR(map_->pose.pose.position.x, truth(now()), 0.3);
}

// Three wrong map poses in a row, +1, +1 and -5 m to the side, are no jump; three that agree are.
TEST_F(TransformNodeTest, ContradictingMapOutliersAreNotTakenAsAJump)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}});
  const auto worst = [&](const std::vector<double> & offsets) {
    double largest = 0.0;
    for (const double offset : offsets) {
      nav_msgs::msg::Odometry m = measurement(now() - kLatency);
      sendOdom(m);
      m.pose.pose.position.y += offset;
      sendMap(m);
      for (int i = 0; i < 20 && !HasFatalFailure(); ++i) {
        tick();
        if (map_) largest = std::max(largest, std::abs(map_->pose.pose.position.y));
      }
    }
    return largest;
  };
  drive(2.0, true, true);
  ASSERT_TRUE(map_.has_value());
  EXPECT_LT(worst({1.0, 1.0, -5.0, 0.0, 0.0}), 0.5);
  drive(1.0, true, true);
  EXPECT_NEAR(worst({2.0, 2.0, 2.0}), 2.0, 0.1);
}

// Poses slower than map_source_timeout and no twist: every one of them follows an outage with the velocity unknown, so
// none starts map->odom at once after an outage, but it does start (with two poses).
TEST_F(TransformNodeTest, UnknownVelocityDoesNotCountAsKnownAfterAnOutage)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}, {"map_source_timeout", 0.3}});
  std::vector<bool> published;
  for (int i = 0; i < 8; ++i) {
    sendMap(measurement(now() - kLatency));
    tick();
    if (HasFatalFailure()) return;
    published.push_back(map_.has_value());
    drive(0.495, false);
  }
  for (size_t i = 1; i < published.size(); ++i) EXPECT_FALSE(published[i - 1] && published[i]) << "pose " << i;
  EXPECT_GE(std::count(published.begin(), published.end(), true), 2);
}

// A record too old for the global EKF's history is dropped before it ends a recorded hold.
TEST_F(TransformNodeTest, TooOldRecordDoesNotEndTheGlobalHold)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}, {"map_source_timeout", 30.0}});
  drive(7.0, true, true);
  drive(2.5, false);
  sendOdom(measurement(now() - 6.0));
  for (int i = 0; i < 300; ++i) {
    tick();
    if (HasFatalFailure()) return;
    ASSERT_TRUE(map_.has_value());
    ASSERT_NEAR(map_->twist.twist.linear.x, 0.0, 0.01) << "tick " << i;
  }
}

// Ticks stall for 3 s (map->odom was on) and the first map pose after it arrives before the next tick: the outage is
// judged by the last pose before it, so a pose without a known velocity does not resume map->odom.
TEST_F(TransformNodeTest, TickStallIsAnOutageOfTheMap)
{
  for (const bool twist : {false, true}) {
    SCOPED_TRACE(testing::Message() << "twist " << twist);
    TearDown();
    start({{"map_sources", std::vector<std::string>{"liso_map"}}});
    drive(1.0, true, true);
    ASSERT_TRUE(map_.has_value());
    step_ += 600;
    setTime(step_);
    for (int i = 0; i < 20; ++i) spinOnce();  // the skipped tick: no output
    const auto m = measurement(now() - kLatency);
    sendOdom(twist ? m : marked(m));
    sendMap(m);
    expectMap(20, twist);
    if (HasFatalFailure()) return;
    sendOdom(measurement(now() - kLatency));
    sendMap(measurement(now() - kLatency));
    expectMap(20, true);
    EXPECT_NEAR(map_->pose.pose.position.x, truth(now()), 0.3);
  }
}

// Ticks stall for 1.5 s, less than map_source_timeout: nothing is predicted over it, so map->base_link would be 15 m
// behind. map->odom waits for a map pose from after the stall, not for one that was under way.
TEST_F(TransformNodeTest, ShortTickStallWithholdsTheMap)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}});
  drive(1.0, true, true);
  ASSERT_TRUE(map_.has_value());
  step_ += 300;
  setTime(step_);
  for (int i = 0; i < 20; ++i) spinOnce();  // the skipped tick: no output
  expectMap(10, false);
  sendMap(measurement(now() - 1.3));
  expectMap(10, false);
  if (HasFatalFailure()) return;
  sendOdom(measurement(now() - kLatency));
  sendMap(measurement(now() - kLatency));
  for (int i = 0; i < 20; ++i) {
    expectMap(1, true);
    if (HasFatalFailure()) return;
    EXPECT_NEAR(map_->pose.pose.position.x, truth(now()), 0.3) << "tick " << i;
  }
}

// Ticks stall for 0.95 s, which is predicted over, and the first map pose after it is 1.13 s old. No wrong pose may go
// out: map->odom waits for a pose and a twist from after the stall.
TEST_F(TransformNodeTest, TickStallUnderOneSecondWithholdsTheMap)
{
  for (const bool twist : {false, true}) {
    SCOPED_TRACE(testing::Message() << "twist " << twist);
    TearDown();
    start({{"map_sources", std::vector<std::string>{"liso_map"}}});
    drive(1.0, true, true);
    ASSERT_TRUE(map_.has_value());
    if (twist) sendOdom(measurement(now() - 0.18));
    sendMap(measurement(now() - 0.18));
    step_ += 190;
    setTime(step_);
    expectMap(10, false);
    if (HasFatalFailure()) return;
    sendOdom(measurement(now() - kLatency));
    sendMap(measurement(now() - kLatency));
    for (int i = 0; i < 20; ++i) {
      expectMap(1, true);
      if (HasFatalFailure()) return;
      EXPECT_NEAR(map_->pose.pose.position.x, truth(now()), 0.3) << "tick " << i;
    }
  }
}

// A twist delivered 3 s late is inside the history but older than dead_reckoning_timeout: it does not tell the velocity
// map->odom starts with. Arriving after a fresh one it does not make that one unknown either.
TEST_F(TransformNodeTest, LateTwistDoesNotStartTheMap)
{
  for (const bool fresh : {false, true}) {
    SCOPED_TRACE(testing::Message() << "fresh twist before it " << fresh);
    TearDown();
    start({{"map_sources", std::vector<std::string>{"liso_map"}}});
    drive(4.0, false);
    if (fresh) {
      sendOdom(measurement(now() - kLatency));
      expectMap(1, false);
    }
    sendOdom(measurement(now() - 3.0));
    sendMap(measurement(now() - kLatency));
    expectMap(20, fresh);
    if (HasFatalFailure()) return;
    sendOdom(measurement(now() - kLatency));
    sendMap(measurement(now() - kLatency));
    expectMap(20, true);
  }
}

// Two map poses and no twist: map->odom starts with the second, at the speed the two poses say. Standing still it
// would be speed x latency behind at once and fall further back until the third pose.
TEST_F(TransformNodeTest, TwoMapPosesWithoutATwistGiveTheStartAVelocity)
{
  for (const bool imu : {true, false}) {
    for (const int interval : {20, 120}) {  // ticks; the longer one is past odom_source_timeout
      SCOPED_TRACE(testing::Message() << "imu " << imu << ", interval " << interval * kTick);
      TearDown();
      imu_on_ = imu;
      start({{"map_sources", std::vector<std::string>{"liso_map"}}});
      sendMap(connected(measurement(now() - kLatency)));
      expectMap(interval, false);
      sendMap(connected(measurement(now() - kLatency)));
      for (int i = 0; i < 20; ++i) {
        expectMap(1, true);
        if (HasFatalFailure()) return;
        EXPECT_NEAR(map_->pose.pose.position.x, truth(now()), 0.1) << "tick " << i;
        EXPECT_NEAR(map_->twist.twist.linear.x, kSpeed, 0.3) << "tick " << i;
      }
    }
  }
}

// A tick between a match's map pose and its twist, for the second match after a start or an outage: the map pose alone
// must not start map->odom standing still.
TEST_F(TransformNodeTest, MapPoseReadBeforeItsTwistStartsAtTheRightSpeed)
{
  for (const bool outage : {false, true}) {
    SCOPED_TRACE(testing::Message() << "outage " << outage);
    TearDown();
    start({{"map_sources", std::vector<std::string>{"liso_map"}}});
    if (outage) {
      drive(1.0, true, true);
      drive(3.0, false);
    }
    const auto m1 = marked(measurement(now() - kLatency));
    sendMap(m1);
    expectMap(1, false);
    sendOdom(m1);
    expectMap(19, false);
    const auto m2 = measurement(now() - kLatency);
    sendMap(m2);
    for (int i = 0; i < 20; ++i) {
      expectMap(1, true);
      if (HasFatalFailure()) return;
      EXPECT_NEAR(map_->pose.pose.position.x, truth(now()), 0.1) << "tick " << i;
      EXPECT_NEAR(map_->twist.twist.linear.x, kSpeed, 0.3) << "tick " << i;
      if (i == 0) sendOdom(m2);
    }
  }
}

// A twist delivered a second late between two map poses says nothing about the velocity now: the poses give it.
TEST_F(TransformNodeTest, LateTwistBetweenMapPosesDoesNotStopTheirVelocity)
{
  imu_on_ = false;
  start({{"map_sources", std::vector<std::string>{"liso_map"}}});
  expectMap(300, false);
  sendMap(connected(measurement(now() - kLatency)));
  expectMap(10, false);
  sendOdom(measurement(now() - 1.05));
  expectMap(10, false);
  sendMap(connected(measurement(now() - kLatency)));
  for (int i = 0; i < 20; ++i) {
    expectMap(1, true);
    if (HasFatalFailure()) return;
    EXPECT_NEAR(map_->pose.pose.position.x, truth(now()), 0.1) << "tick " << i;
    EXPECT_NEAR(map_->twist.twist.linear.x, kSpeed, 0.3) << "tick " << i;
  }
}

// The map frame changes by 3 m between two poses, told by a marked message that the next one replaces before a tick
// reads it, or by a new publisher: no motion of 30 m/s.
TEST_F(TransformNodeTest, MapPosesAcrossANewSegmentGiveNoVelocity)
{
  for (const bool new_publisher : {false, true}) {
    SCOPED_TRACE(testing::Message() << "new publisher " << new_publisher);
    TearDown();
    useDds();  // in-process messages carry no publisher id
    src_y_ = 0.0;
    start({{"map_sources", std::vector<std::string>{"liso_map"}}});
    recreateMapPublisher();
    sendMap(connected(measurement(now() - kLatency)));
    expectMap(20, false);
    src_y_ = 3.0;
    if (new_publisher) {
      recreateMapPublisher();
    } else {
      sendMap(marked(measurement(now() - kLatency - 0.01)));
    }
    sendMap(connected(measurement(now() - kLatency)));
    for (int i = 0; i < 20; ++i) {
      expectMap(1, true);
      if (HasFatalFailure()) return;
      EXPECT_NEAR(map_->twist.twist.linear.y, 0.0, 0.5) << "tick " << i;
      EXPECT_NEAR(map_->pose.pose.position.y, 3.0, 0.1) << "tick " << i;
    }
  }
}

// A TF listener that outlives a cleanup and configure of the node and holds the old utm->map must lose it on
// GpsFactor's marker, although the reconfigured node has sent nothing itself.
TEST_F(TransformNodeTest, TheUtmMarkerWithdrawsTheAnchorSentBeforeAReset)
{
  start({{"topics.utm_to_map", "test/utm_to_map"}, {"frames.utm", "utm_test"}, {"frames.map", "utm_test_map"}});

  // The listener: /tf_static into a buffer, as tf2_ros::TransformListener does, for the test's own frames only
  tf2::BufferCore buffer;
  std::vector<std::string> parents;
  rclcpp::SubscriptionOptions sub_options;
  sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  const auto listener = io_->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf_static",
    rclcpp::QoS(100).transient_local(),
    [&](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
      for (const auto & tf : msg->transforms) {
        if (tf.child_frame_id != "utm_test_map") continue;
        buffer.setTransform(tf, "test", true);
        parents.push_back(tf.header.frame_id);
      }
    },
    sub_options);
  // GpsFactor's latched topic; a reset of eidos_node re-creates the publisher
  rclcpp::PublisherOptions pub_options;
  pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr utm_pub;
  const auto recreate = [&]() {
    utm_pub.reset();
    utm_pub = io_->create_publisher<geometry_msgs::msg::TransformStamped>(
      "test/utm_to_map", rclcpp::QoS(1).transient_local(), pub_options);
  };
  const auto send = [&](bool anchor) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "utm_test";
    tf.child_frame_id = anchor ? "utm_test_map" : "";
    tf.transform.translation.x = anchor ? 100.0 : std::nan("");
    tf.transform.rotation.w = anchor ? 1.0 : std::nan("");
    utm_pub->publish(tf);
  };
  // Spins until the listener got n transforms in all (5 s at most), then 0.2 s more for any extra one.
  const auto received = [&](size_t n) {
    for (int i = 0; i < 5000 && parents.size() < n; ++i) {
      spinOnce();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    for (int i = 0; i < 200; ++i) {
      spinOnce();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return parents.size();
  };
  const auto anchored = [&]() { return buffer.canTransform("utm_test", "utm_test_map", tf2::TimePointZero); };

  // Cold start: the marker gives map an unconnected parent, once; the anchor then replaces it
  recreate();
  send(false);
  ASSERT_EQ(received(1), 1u);
  EXPECT_EQ(parents.back(), "utm_test_unanchored");
  EXPECT_FALSE(anchored());
  send(false);
  EXPECT_EQ(received(1), 1u) << "a second marker was passed on";
  send(true);
  ASSERT_EQ(received(2), 2u);
  EXPECT_TRUE(anchored());

  // Manager reset
  node_->deactivate();
  node_->cleanup();
  recreate();
  ASSERT_EQ(node_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node_->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_TRUE(anchored());  // the listener still has the old one
  send(false);
  ASSERT_EQ(received(3), 3u) << "the marker after the reset was ignored";
  EXPECT_EQ(parents.back(), "utm_test_unanchored");
  EXPECT_FALSE(anchored());
  send(true);
  ASSERT_EQ(received(4), 4u);
  EXPECT_TRUE(anchored());
}

}  // namespace eidos_transform
