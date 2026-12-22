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

// Ticks stall while map->odom is on. For 3 s: the first map pose after it arrives before the next tick, and the outage
// is judged by the last pose before it, so a pose without a known velocity does not resume map->odom. For 1.5 s, less
// than map_source_timeout: nothing is predicted over it, so map->base_link would be 15 m behind; map->odom waits for a
// map pose from after the stall, not for one that was under way. For 0.95 s, which is predicted over, with the first
// map pose after it 1.13 s old: no wrong pose may go out, map->odom waits for a pose and a twist from after the stall.
TEST_F(TransformNodeTest, TickStallIsAnOutageOfTheMap)
{
  struct Case
  {
    int stall;  ///< ticks
    bool twist;
  };

  for (const Case c : {Case{600, false}, Case{600, true}, Case{300, false}, Case{190, false}, Case{190, true}}) {
    SCOPED_TRACE(testing::Message() << "stall " << c.stall * kTick << " s, twist " << c.twist);
    TearDown();
    start({{"map_sources", std::vector<std::string>{"liso_map"}}});
    drive(1.0, true, true);
    ASSERT_TRUE(map_.has_value());
    if (c.stall == 190) {
      if (c.twist) sendOdom(measurement(now() - 0.18));
      sendMap(measurement(now() - 0.18));
    }
    step_ += c.stall;
    setTime(step_);
    if (c.stall != 190) {
      for (int i = 0; i < 20; ++i) spinOnce();  // the skipped tick: no output
    }
    if (c.stall == 600) {
      const auto m = measurement(now() - kLatency);
      sendOdom(c.twist ? m : marked(m));
      sendMap(m);
      expectMap(20, c.twist);
    } else {
      expectMap(10, false);
      if (c.stall == 300) {
        sendMap(measurement(now() - 1.3));
        expectMap(10, false);
      }
    }
    if (HasFatalFailure()) return;
    sendOdom(measurement(now() - kLatency));
    sendMap(measurement(now() - kLatency));
    for (int i = 0; i < 20; ++i) {
      expectMap(1, true);
      if (HasFatalFailure()) return;
      if (c.stall != 600 || i == 19) {  // after the 3 s outage, once settled
        EXPECT_NEAR(map_->pose.pose.position.x, truth(now()), 0.3) << "tick " << i;
      }
    }
  }
}

// A twist delivered 3 s late is inside the history but older than dead_reckoning_timeout: it does not tell the velocity
// map->odom starts with. Arriving after a fresh one it does not make that one unknown either. One 6 s late is too old
// for the global EKF's history and dropped there: it must not start map->odom either.
TEST_F(TransformNodeTest, LateTwistDoesNotStartTheMap)
{
  for (const double late : {3.0, 6.0}) {
    for (const bool fresh : {false, true}) {
      SCOPED_TRACE(testing::Message() << "twist " << late << " s late, fresh twist before it " << fresh);
      TearDown();
      start({{"map_sources", std::vector<std::string>{"liso_map"}}});
      drive(4.0, false);
      if (fresh) {
        sendOdom(measurement(now() - kLatency));
        expectMap(1, false);
      }
      sendOdom(measurement(now() - late));
      sendMap(measurement(now() - kLatency));
      expectMap(20, fresh);
      if (HasFatalFailure()) return;
      sendOdom(measurement(now() - kLatency));
      sendMap(measurement(now() - kLatency));
      expectMap(20, true);
    }
  }
}

// Two map poses and no twist: map->odom starts with the second, at the speed the two poses say. Standing still it
// would be speed x latency behind at once and fall further back until the third pose. A twist delivered a second late
// between the two poses says nothing about the velocity now either: the poses give it. Then the first match without a
// twist and the second with one.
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

  {
    SCOPED_TRACE("late twist between the poses");
    TearDown();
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

  // Started while driving, the first match carries no twist: map->odom waits for the velocity, or map->base_link would
  // stand still until the next match. The second match's map pose is read a tick before its twist, after a start or an
  // outage, and must not start map->odom standing still; or both arrive together, from a source 300 m off.
  enum Delivery
  {
    kStaggered,
    kStaggeredAfterAnOutage,
    kTogether
  };

  for (const Delivery d : {kStaggered, kStaggeredAfterAnOutage, kTogether}) {
    SCOPED_TRACE(testing::Message() << "delivery " << d);
    TearDown();
    imu_on_ = true;
    src_x_ = d == kTogether ? 300.0 : 0.0;
    start({{"map_sources", std::vector<std::string>{"liso_map"}}});
    if (d == kStaggeredAfterAnOutage) {
      drive(1.0, true, true);
      drive(3.0, false);
    }
    const auto m1 = marked(measurement(now() - kLatency));
    if (d == kTogether) {
      sendOdom(m1);
      sendMap(m1);
      expectMap(20, false);
    } else {
      sendMap(m1);
      expectMap(1, false);
      sendOdom(m1);
      expectMap(19, false);
    }
    const auto m2 = measurement(now() - kLatency);
    if (d == kTogether) sendOdom(m2);
    sendMap(m2);
    for (int i = 0; i < 20; ++i) {
      expectMap(1, true);
      if (HasFatalFailure()) return;
      EXPECT_NEAR(map_->pose.pose.position.x, src_x_ + truth(now()), d == kTogether ? 0.2 : 0.1) << "tick " << i;
      if (d == kTogether) continue;
      EXPECT_NEAR(map_->twist.twist.linear.x, kSpeed, 0.3) << "tick " << i;
      if (i == 0) sendOdom(m2);
    }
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
