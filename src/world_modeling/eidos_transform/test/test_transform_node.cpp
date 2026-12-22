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

// EidosTransformNode: odom->base_link, the local EKF and the predict service.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <vector>

#include <eidos_msgs/srv/predict_relative_transform.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "test/transform_node_fixture.hpp"

namespace eidos_transform
{

// The source is lost for 10 s and relocalises 15 m to the side: the local EKF dead-reckons 2 s and holds.
// odom->base_link must go on from where it stopped, not step to the source.
TEST_F(TransformNodeTest, ResumeAfterALongGapDoesNotStepOdom)
{
  start();
  drive(3.0, true);
  ASSERT_NEAR(x(), truth(now()), 0.1);
  resetStats();

  drive(10.0, false);
  EXPECT_NEAR(vx(), 0.0, 1e-6);  // held
  const double x_held = x();

  src_y_ = 15.0;
  sendOdom(marked(measurement(now() - kLatency)));
  drive(0.1, false);
  EXPECT_NEAR(x(), x_held, 0.02);
  sendOdom(measurement(now() - kLatency));
  tick();
  tick();
  EXPECT_NEAR(vx(), kSpeed, 0.3);
  drive(0.09, false);
  const double x0 = x(), t0 = now();
  drive(3.0, true);
  EXPECT_NEAR(x() - x0, kSpeed * (now() - t0), 0.05);
  EXPECT_NEAR(y(), 0.0, 0.05);
  EXPECT_LT(max_step_, kMotionStep);
}

// The same, with the second match about 0.3 s after the marked one and a twist in it.
TEST_F(TransformNodeTest, SecondMatchOfASegmentWithATwistDoesNotStepOdom)
{
  start();
  drive(3.0, true);
  drive(10.0, false);
  const double x_held = x();
  resetStats();
  src_y_ = 15.0;
  sendOdom(marked(measurement(now() - kLatency)));
  drive(0.305, false);
  EXPECT_NEAR(x(), x_held, 0.02);
  sendOdom(measurement(now() - kLatency));
  tick();
  tick();
  EXPECT_NEAR(vx(), kSpeed, 0.3);
  drive(0.09, false);
  drive(1.0, true);
  EXPECT_NEAR(y(), 0.0, 0.05);
  EXPECT_LT(max_step_, 0.05 + kMotionStep);
}

// A relocalisation 0.45 s after the loss (the EKF is not held) corrects a lock 9 m and 10 deg off.
TEST_F(TransformNodeTest, RelocalisationAfterAShortGapDoesNotStepOdom)
{
  start();
  drive(3.0, true);
  resetStats();
  drive(0.45, false);
  src_y_ = 9.0;
  src_yaw_ = 10.0 * M_PI / 180.0;
  sendOdom(marked(measurement(now() - kLatency)));
  drive(0.1, false);
  drive(3.0, true);
  EXPECT_NEAR(x(), truth(now()), 0.1);
  EXPECT_NEAR(y(), 0.0, 0.05);
  EXPECT_NEAR(yaw(), 0.0, 0.01);
  EXPECT_NEAR(vx(), kSpeed, 0.1);
  EXPECT_LT(max_step_, kMotionStep);
}

// The same, with the next message replacing the marked one before a tick reads it.
TEST_F(TransformNodeTest, MarkedMessageReplacedBeforeATickStillReferences)
{
  start();
  drive(3.0, true);
  resetStats();
  drive(0.45, false);
  src_y_ = 9.0;
  sendOdom(marked(measurement(now() - kLatency - 0.1)));
  drive(3.0, true);
  EXPECT_NEAR(x(), truth(now()), 0.1);
  EXPECT_NEAR(y(), 0.0, 0.05);
  EXPECT_LT(max_step_, kMotionStep);
}

// A node started while the vehicle moves: the first pose is taken, its missing twist is not read as 0 m/s.
TEST_F(TransformNodeTest, FreshStartWhileMovingTakesThePoseAndNoZeroTwist)
{
  start();
  drive(0.5, false);
  src_x_ = 50.0;
  src_y_ = 20.0;
  const double stamp = now() - kLatency;
  sendOdom(marked(measurement(stamp)));
  tick();
  EXPECT_NEAR(x(), 50.0 + truth(stamp), 0.02);
  EXPECT_NEAR(y(), 20.0, 0.02);
  drive(0.095, false);
  resetStats();
  sendOdom(measurement(now() - kLatency));
  tick();
  tick();
  EXPECT_NEAR(vx(), kSpeed, 0.3);
  drive(0.09, false);
  drive(2.0, true);
  EXPECT_LT(max_vx_, kSpeed + 0.5);
  EXPECT_LT(max_step_, kMotionStep);
}

// The marked message is lost in transport after a short gap (the source resumes at its last pose, as LISO does): the
// fallback is the gated fusion. odom->base_link goes back by at most speed x gap, not further, and then follows.
TEST_F(TransformNodeTest, LostMarkerAfterAShortGapIsBounded)
{
  start();
  drive(3.0, true);
  drive(0.45, false);
  const double missed = kSpeed * 0.55;  // last stamp before the gap to the first one of the new session
  src_x_ = -missed;  // its first (lost) message repeats the last pose
  drive(0.1, false);
  double worst = 0.0;
  for (int i = 0; i < 800; ++i) {
    if (i % 20 == 0) sendOdom(measurement(now() - kLatency));
    tick();
    if (HasFatalFailure()) return;
    worst = std::max(worst, std::abs(x() - truth(now())));
  }
  EXPECT_LT(worst, missed + 0.5);
  EXPECT_NEAR(x(), truth(now()) - missed, 0.1);
  EXPECT_NEAR(y(), 0.0, 0.05);
  EXPECT_NEAR(vx(), kSpeed, 0.3);
}

// Lost marker after a long gap: the hold alone makes the node reference the source again.
TEST_F(TransformNodeTest, LostMarkerAfterALongGapDoesNotStepOdom)
{
  start();
  drive(3.0, true);
  resetStats();
  drive(5.0, false);
  src_y_ = 15.0;
  drive(3.0, true);
  EXPECT_NEAR(vx(), kSpeed, 0.1);
  EXPECT_NEAR(y(), 0.0, 0.05);
  EXPECT_LT(max_step_, kMotionStep);
}

// A source without a twist is live again with its first pose after a hold; the hold must not last for ever.
TEST_F(TransformNodeTest, PoseOnlySourceResumesAfterAHold)
{
  start({{"liso_odom.twist_mask", std::vector<bool>(6, false)}, {"liso_odom.outlier_threshold", 0.0}});
  drive(3.0, true);
  drive(5.0, false);
  EXPECT_NEAR(vx(), 0.0, 1e-6);
  drive(3.0, true);
  EXPECT_NEAR(vx(), kSpeed, 0.3);
}

// The source falls silent, the velocity is held and the car stops. A twist from the time it still drove is delivered
// 3 s late: odom must stay where it is. A fresh one then starts the velocity again.
TEST_F(TransformNodeTest, LateTwistAfterAHoldDoesNotMoveOdom)
{
  start();
  drive(3.0, true);
  const double last = now() - 0.1 - kLatency;  // about the stamp of the last message
  drive(3.0, false);
  ASSERT_NEAR(vx(), 0.0, 1e-6);
  const double x_held = x();
  resetStats();
  for (const double after : {0.1, 0.2}) {  // at the source's period
    sendOdom(measurement(last + after));
    drive(1.0, false);
  }
  EXPECT_NEAR(x(), x_held, 0.02);
  EXPECT_LT(max_vx_, 0.1);

  sendOdom(measurement(now() - kLatency));
  tick();
  tick();
  EXPECT_NEAR(vx(), kSpeed, 0.3);
  drive(0.09, false);
  const double x0 = x(), t0 = now();
  drive(2.0, true);
  EXPECT_NEAR(x() - x0, kSpeed * (now() - t0), 0.05);
  EXPECT_LT(max_step_, kMotionStep);
}

// An IMU whose yaw is not fused leaves the yaw variance alone: the map source's yaw is followed at its own noise, not
// outvoted by the EKF's yaw fed back at the IMU rate.
TEST_F(TransformNodeTest, ImuWithoutAbsoluteYawDoesNotHoldTheYaw)
{
  start(
    {{"map_sources", std::vector<std::string>{"liso_map"}},
     {"liso_map.outlier_threshold", 0.0},
     {"liso_map.pose_noise", std::vector<double>{0.03, 0.03, 0.03, 1e-3, 1e-3, 1e-3}}});
  drive(3.0, true, true);
  const double step = 0.05;  // rad, as from a graph correction
  for (int i = 0; i < 400; ++i) {
    if (i % 20 == 0) {
      nav_msgs::msg::Odometry m = measurement(now() - kLatency);
      sendOdom(m);
      m.pose.pose.orientation.w = std::cos(0.5 * step);
      m.pose.pose.orientation.z = std::sin(0.5 * step);
      sendMap(m);
    }
    tick();
    if (HasFatalFailure()) return;
  }
  ASSERT_TRUE(map_.has_value());
  const auto & q = map_->pose.pose.orientation;
  EXPECT_NEAR(2.0 * std::atan2(q.z, q.w), step, 0.005);
}

// odom->base_link is not broadcast from the identity of a reset when a source will set the pose: the first one may be
// hundreds of metres away. With twists alone identity is the start of odom, broadcast at once.
TEST_F(TransformNodeTest, OdomTfStartsWithTheFirstPose)
{
  for (const bool twist_only : {false, true}) {
    SCOPED_TRACE(testing::Message() << "twist only " << twist_only);
    TearDown();
    start(
      {{"frames.odom", "odom_tf_test"},
       {"frames.base_link", "base_link"},
       {"liso_odom.pose_mask", std::vector<bool>(6, twist_only ? false : true)}});
    std::vector<double> tf_x;
    const auto listener = io_->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(100), [&](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
        for (const auto & tf : msg->transforms) {
          if (tf.header.frame_id == "odom_tf_test") tf_x.push_back(tf.transform.translation.x);
        }
      });
    for (int i = 0; i < 2000 && listener->get_publisher_count() < 1; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    // Ticks with time for the transforms to arrive
    const auto ticks = [&](int n) {
      for (int i = 0; i < n && !HasFatalFailure(); ++i) {
        tick();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        spinOnce();
      }
    };
    ticks(50);
    if (HasFatalFailure()) return;
    if (twist_only) {
      ASSERT_FALSE(tf_x.empty());
      EXPECT_NEAR(tf_x.back(), 0.0, 1e-6);
      sendOdom(measurement(now() - kLatency));
      ticks(50);
      EXPECT_NEAR(tf_x.back(), kSpeed * 50 * kTick, 0.3);
      continue;
    }
    EXPECT_TRUE(tf_x.empty());
    src_x_ = 800.0;
    sendOdom(marked(measurement(now() - kLatency)));
    ticks(5);
    ASSERT_FALSE(tf_x.empty());
    EXPECT_NEAR(tf_x.front(), 800.0 + truth(now()), 1.0);

    // A new activation starts the same way
    reactivate([]() {});
    tf_x.clear();
    ticks(50);
    EXPECT_TRUE(tf_x.empty());
    sendOdom(marked(measurement(now() - kLatency)));
    ticks(5);
    ASSERT_FALSE(tf_x.empty());
    EXPECT_NEAR(tf_x.front(), 800.0 + truth(now()), 1.0);
    src_x_ = 0.0;
  }
}

// Deactivated and activated again without cleanup is a new start: no bias, pose or message from before.
TEST_F(TransformNodeTest, ReactivationStartsAfresh)
{
  start({{"map_sources", std::vector<std::string>{"liso_map"}}});
  imu_accel_ = 2.0;
  drive(5.0, true, true);
  ASSERT_TRUE(map_.has_value());
  const auto old = measurement(now() - kLatency);
  reactivate([&]() {
    sendOdom(old);
    sendMap(old);
  });
  imu_accel_ = 0.0;
  expectMap(20, false);
  EXPECT_NEAR(x(), 0.0, 1e-3);
  const double first = truth(now() - kLatency);
  sendOdom(marked(measurement(now() - kLatency)));
  drive(0.1, false);
  EXPECT_NEAR(x(), first, 0.01);  // taken as it is
  sendOdom(measurement(now() - kLatency));
  tick();
  EXPECT_NEAR(vx(), kSpeed, 0.15);
  drive(1.0, false);
  EXPECT_NEAR(vx(), kSpeed, 0.5);
}

// The producer restarts within the dead-reckoning time (its frame starts at its origin again) and its marked first
// message is lost: the new publisher alone tells that the pose is not connected to the last one.
TEST_F(TransformNodeTest, RestartedProducerWithALostMarkerDoesNotStepOdom)
{
  useDds();  // in-process messages carry no publisher id
  start();
  drive(3.0, true);
  ASSERT_NEAR(x(), truth(now()), 0.1);
  resetStats();
  drive(0.5, false);
  recreateOdomPublisher();
  src_x_ = -truth(now());
  src_y_ = 5.0;
  drive(3.0, true);
  EXPECT_NEAR(x(), truth(now()), 0.1);
  EXPECT_NEAR(y(), 0.0, 0.05);
  EXPECT_LT(max_step_, kMotionStep);
}

// A wheel odometry that starts again at its origin: the pose jumps, the twist goes on, no marker, the same publisher.
// With and without the outlier gate.
TEST_F(TransformNodeTest, OdometryResetIsNotMotion)
{
  imu_on_ = false;
  for (const double threshold : {0.0, 5.0}) {
    for (const double outage : {0.0, 0.3}) {
      SCOPED_TRACE(testing::Message() << "outlier_threshold " << threshold << ", outage " << outage);
      TearDown();
      src_x_ = src_y_ = src_yaw_ = 0.0;
      start({{"liso_odom.outlier_threshold", threshold}, {"liso_odom.twist_interval_mean", false}});
      drive(3.0, true);
      resetStats();
      drive(outage, false);
      src_yaw_ = 2.65;
      src_x_ = -std::cos(src_yaw_) * truth(now());  // the origin, here and now
      src_y_ = -std::sin(src_yaw_) * truth(now());
      drive(3.0, true);
      if (HasFatalFailure()) return;
      EXPECT_LT(max_step_, kMotionStep);
      EXPECT_LT(max_vx_, kSpeed + 0.3);
      EXPECT_GT(min_vx_, kSpeed - 0.3);
      EXPECT_NEAR(x(), truth(now()), 0.15);
      EXPECT_NEAR(y(), 0.0, 0.05);
      EXPECT_NEAR(yaw(), 0.0, 0.01);
    }
  }
}

// A pose-only source slower than odom_source_timeout, no IMU: the velocity is held between any two poses, and only
// the poses can move odom.
TEST_F(TransformNodeTest, SlowPoseOnlySourceMovesOdom)
{
  imu_on_ = false;
  start({{"liso_odom.twist_mask", std::vector<bool>(6, false)}, {"liso_odom.outlier_threshold", 0.0}});
  for (int i = 0; i < 10; ++i) {
    const double stamp = now() - kLatency;
    sendOdom(measurement(stamp));
    tick();
    EXPECT_NEAR(x(), truth(stamp), 0.1) << "pose " << i;
    drive(0.995, false);
    if (HasFatalFailure()) return;
  }
}

// A message with a twist no vehicle drives is dropped: it neither initialises pose or velocity at the start nor moves
// odom while tracking.
TEST_F(TransformNodeTest, ImplausibleTwistIsNotFused)
{
  start();
  drive(0.5, false);
  src_x_ = 50.0;
  nav_msgs::msg::Odometry m = measurement(now() - kLatency);
  m.twist.twist.linear.x = 298.0;
  sendOdom(m);
  tick();
  EXPECT_NEAR(x(), 0.0, 1e-3);
  drive(0.095, false);
  // The next one gives the pose
  sendOdom(measurement(now() - kLatency));
  tick();
  EXPECT_NEAR(x(), 50.0 + truth(now() - kLatency), 0.1);
  drive(0.095, false);
  drive(2.0, true);
  EXPECT_LT(max_vx_, kSpeed + 0.5);

  resetStats();
  m = measurement(now() - kLatency);
  m.twist.twist.linear.x = 298.0;
  sendOdom(m);
  drive(0.1, false);
  drive(1.0, true);
  EXPECT_LT(max_vx_, kSpeed + 0.5);
  EXPECT_LT(max_step_, kMotionStep);
}

// A scan-matcher slip: one match 8 m to the side at 157 m/s, the next one back on the path, its twist the way back
// (42 m/s). Neither may stay in odom, also if both arrive between two ticks. If the source stays 8 m off, that is a new
// segment, as is a marked message the spike follows.
TEST_F(TransformNodeTest, SpikeMessageIsDroppedWhole)
{
  enum Case
  {
    kBack,
    kBothBeforeATick,
    kStaysOff,
    kMarked
  };

  for (const Case c : {kBack, kBothBeforeATick, kStaysOff, kMarked}) {
    SCOPED_TRACE(testing::Message() << "case " << c);
    TearDown();
    src_y_ = 0.0;
    start();
    drive(3.0, true);
    resetStats();
    if (c == kMarked) {
      src_y_ = 5.0;
      sendOdom(marked(measurement(now() - kLatency - 0.05)));
    }
    nav_msgs::msg::Odometry m = measurement(now() - kLatency - (c == kBothBeforeATick ? 0.05 : 0.0));
    m.pose.pose.position.y += 8.0;
    m.twist.twist.linear.y = 157.0;
    sendOdom(m);
    if (c != kBothBeforeATick) drive(0.2, false);
    if (c == kStaysOff) src_y_ = 8.0;
    m = measurement(now() - kLatency);
    if (c != kStaysOff) m.twist.twist.linear.y = -42.0;
    sendOdom(m);
    drive(0.1, false);
    drive(3.0, true);
    if (HasFatalFailure()) return;
    EXPECT_NEAR(x(), truth(now()), 0.1);
    EXPECT_NEAR(y(), 0.0, 0.05);
    EXPECT_NEAR(vx(), kSpeed, 0.1);
    EXPECT_LT(max_step_, kMotionStep);
  }
}

// LISO publishes a twist for matches up to 0.52 s apart, the velocity is held after odom_source_timeout (0.5 s) if no
// IMU is live: matches regularly that far apart still move odom by the whole distance, without a lag or jumps.
TEST_F(TransformNodeTest, RegularTwistsSlowerThanTheHoldKeepOdomMoving)
{
  for (const bool imu : {true, false}) {
    for (const double interval : {0.505, 0.52}) {
      SCOPED_TRACE(testing::Message() << "imu " << imu << ", interval " << interval);
      TearDown();
      imu_on_ = imu;
      start();
      drive(1.0, true);
      driveMatches(interval, 4);  // the first interval is a hold (nothing tells that the source slowed down)
      const double x0 = x(), t0 = now();
      resetStats();
      driveMatches(interval, 20);
      EXPECT_NEAR(x() - x0, kSpeed * (now() - t0), 0.3);
      EXPECT_LT(max_step_, kMotionStep);
      // Irregular, as under load
      const double x1 = x(), t1 = now();
      for (int i = 0; i < 10; ++i) {
        driveMatches(0.3, 1);
        driveMatches(interval, 1);
      }
      EXPECT_NEAR(x() - x1, kSpeed * (now() - t1), 0.3);
      if (HasFatalFailure()) return;
    }
  }
}

// An outage of such a source is still an outage, and so is the interval after its marked message.
TEST_F(TransformNodeTest, RegularSlowSourceIsReReferencedAfterAnOutage)
{
  imu_on_ = false;
  start();
  driveMatches(0.515, 6);
  drive(0.485, false);  // one match missing
  resetStats();
  driveMatches(0.515, 1);
  EXPECT_LT(max_step_, kMotionStep);
  driveMatches(0.515, 4);
  resetStats();
  sendOdom(marked(measurement(now() - kLatency)));
  drive(0.515, false);
  driveMatches(0.515, 1);
  EXPECT_LT(max_step_, kMotionStep);
}

// Matches without a twist (LISO: more than 0.52 s apart) stay connected: odom must keep following them, with no hold.
TEST_F(TransformNodeTest, SlowConnectedMatchesKeepOdomMoving)
{
  start();
  drive(3.0, true);
  for (const double interval : {0.5, 1.5}) {
    SCOPED_TRACE(interval);
    resetStats();
    driveConnected(interval, 8);
    EXPECT_LT(max_lag_, 0.3);
    EXPECT_GT(min_vx_, kSpeed - 1.0);
    EXPECT_LT(max_vx_, kSpeed + 1.0);
  }
}

// The same from a start while moving: the velocity has to come from the connected poses alone.
TEST_F(TransformNodeTest, SlowConnectedMatchesFromAFreshStart)
{
  for (const double interval : {0.5, 1.5}) {
    SCOPED_TRACE(interval);
    TearDown();
    start();
    sendOdom(marked(measurement(now() - kLatency)));
    drive(interval, false);
    // The first innovation is shared between the velocity and the still unknown accelerometer bias
    driveConnected(interval, 3);
    EXPECT_NEAR(vx(), kSpeed, 1.0);
    resetStats();
    driveConnected(interval, 4);
    EXPECT_LT(max_lag_, kSpeed * interval);
    EXPECT_GT(min_vx_, kSpeed - 1.0);
  }
}

// After a hold the first connected pose is re-referenced (odom does not step by the outage), the next ones move odom
// again. A second outage is an outage again, not the source's cadence.
TEST_F(TransformNodeTest, SlowConnectedMatchesRecoverAfterAHold)
{
  start();
  drive(3.0, true);
  for (int outage = 0; outage < 2; ++outage) {
    SCOPED_TRACE(outage);
    drive(10.0, false);
    EXPECT_NEAR(vx(), 0.0, 1e-6);
    resetStats();
    driveConnected(0.5, 1);
    EXPECT_LT(max_step_, kMotionStep);
    driveConnected(0.5, 3);
    EXPECT_LT(max_step_, 0.5 * kSpeed * 1.2);  // catches up one interval at a time
    EXPECT_NEAR(vx(), kSpeed, 1.0);
    const double x0 = x(), t0 = now();
    driveConnected(0.5, 6);
    EXPECT_NEAR(x() - x0, kSpeed * (now() - t0), 0.5);
    EXPECT_GT(min_vx_, -0.1);
  }
  // Back at 10 Hz with a twist
  resetStats();
  drive(2.0, true);
  EXPECT_LT(max_step_, kMotionStep + 0.05);
  EXPECT_NEAR(vx(), kSpeed, 0.1);
}

// Connected matches further apart than the hold (no IMU: 0.5 s): the hold comes back before each, odom still moves.
TEST_F(TransformNodeTest, ConnectedMatchesSlowerThanTheHoldMoveOdom)
{
  imu_on_ = false;
  start();
  drive(3.0, true);
  driveConnected(1.5, 2);
  resetStats();
  const double x0 = x(), t0 = now();
  driveConnected(1.5, 6);
  EXPECT_NEAR(x() - x0, kSpeed * (now() - t0), 1.5 * kSpeed);
}

// A pose-only source that marks every message "no twist" (-1), as a driver that does not estimate one does.
TEST_F(TransformNodeTest, PoseOnlySourceWithoutTwistEstimateMovesOdom)
{
  start({{"liso_odom.twist_mask", std::vector<bool>(6, false)}, {"liso_odom.outlier_threshold", 0.0}});
  driveConnected(0.1, 10);
  resetStats();
  driveConnected(0.1, 30);
  EXPECT_LT(max_lag_, 0.3);
  EXPECT_NEAR(vx(), kSpeed, 0.3);
}

// A wheel odometry that fills its twist covariance is replaced by one that does not (F1TENTH), or the node starts
// again: the new one's standstill is a measurement, not a missing twist.
TEST_F(TransformNodeTest, StandstillOfANewSourceWithoutCovarianceIsMeasured)
{
  for (const bool new_publisher : {true, false}) {
    SCOPED_TRACE(testing::Message() << "new publisher " << new_publisher);
    TearDown();
    useDds();
    start(
      {{"liso_odom.pose_mask", std::vector<bool>(6, false)},
       {"liso_odom.twist_interval_mean", false},
       {"liso_odom.outlier_threshold", 0.0}});
    drive(1.0, true);
    if (new_publisher) {
      recreateOdomPublisher();
    } else {
      reactivate([]() {});
    }
    for (int i = 0; i < 25; ++i) {
      nav_msgs::msg::Odometry m = measurement(now() - kLatency);
      m.twist.covariance.fill(0.0);
      if (i >= 10) m.twist.twist.linear.x = 0.0;
      sendOdom(m);
      drive(0.1, false);
      if (HasFatalFailure()) return;
      if (i < 10) {
        EXPECT_NEAR(vx(), kSpeed, 0.5) << "message " << i;
      }
    }
    // The IMU reports no braking, so the filter puts part of this stop into the accelerometer bias and overshoots by
    // 1 to 2 m/s. With the standstill ignored it goes on at 10 m/s.
    EXPECT_NEAR(vx(), 0.0, 3.0);
  }
}

// PredictRelativeTransform answers for the same time the EKF counts as observed: also between regular twists 0.51 s
// apart, but not across an outage.
TEST_F(TransformNodeTest, PredictRequestsSpanRegularSlowTwists)
{
  start();
  drive(1.0, true);
  driveMatches(0.51, 4);
  for (int i = 0; i < 6; ++i) {
    driveMatches(0.51, 1);
    if (HasFatalFailure()) return;
    const auto res = predict(now() - 1.0, now());
    ASSERT_TRUE(res);
    EXPECT_TRUE(res->success) << res->message;
    EXPECT_NEAR(res->relative_pose.position.x, kSpeed, 0.3);
  }
  drive(0.3, false);
  const auto res = predict(now() - 1.0, now());
  ASSERT_TRUE(res);
  EXPECT_FALSE(res->success);
}

// An odometry source that gives position and body twist but no orientation, driven towards -x: its steps look backwards
// against the twist, which is no reset.
TEST_F(TransformNodeTest, PositionSourceWithoutOrientationIsNotReset)
{
  imu_on_ = false;
  start(
    {{"liso_odom.pose_mask", std::vector<bool>{false, false, false, true, true, true}},
     {"liso_odom.outlier_threshold", 0.0},
     {"odom_sources", std::vector<std::string>{"liso_odom"}}});
  // The local EKF starts at yaw 0 and only its yaw rate is known: the heading itself stays wrong, but every position is
  // still taken
  for (int i = 0; i < 20; ++i) {
    nav_msgs::msg::Odometry m = measurement(now() - kLatency);
    m.pose.pose.position.x *= -1.0;
    m.pose.pose.orientation = geometry_msgs::msg::Quaternion();
    m.pose.pose.orientation.w = 0.0;
    m.twist.twist.linear.x = 8.0;
    const double stamp = now() - kLatency;
    sendOdom(m);
    tick();
    if (HasFatalFailure()) return;
    EXPECT_NEAR(x(), -truth(stamp), 2.0) << "message " << i;
    drive(0.095, false);
  }
}

}  // namespace eidos_transform
