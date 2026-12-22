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

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "eidos_transform/measurement_utils.hpp"
#include "eidos_transform/pose_history.hpp"

namespace
{

using eidos_transform::PoseHistory;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;
using Status = PoseHistory::Status;

/// 200 Hz ticks: parked at the origin until t = 50 s, then 0.25 m/s forward.
PoseHistory parkedThenDriving(double t_end)
{
  PoseHistory h(120.0, 0.25);
  for (int k = 0; k <= static_cast<int>(std::round(t_end * 200.0)); ++k) {
    const double t = k / 200.0;
    h.push(t, Pose3(Rot3(), Point3(t < 50.0 ? 0.0 : 0.25 * (t - 50.0), 0, 0)), true);
  }
  return h;
}

TEST(PoseHistory, IntegratesTheIntervalNotTheCurrentVelocity)
{
  const PoseHistory h = parkedThenDriving(60.0);
  Pose3 rel;
  ASSERT_EQ(h.relative(1.0, 58.0, rel), Status::kOk);
  EXPECT_NEAR(rel.translation().x(), 2.0, 1e-9);  // velocity*dt would give 0.25 * 57 = 14.25 m
}

TEST(PoseHistory, InterpolatesBetweenTicks)
{
  PoseHistory h(10.0, 0.25);
  h.push(0.0, Pose3(Rot3::Yaw(0.0), Point3(0, 0, 0)), true);
  h.push(0.1, Pose3(Rot3::Yaw(0.2), Point3(1, 0, 0)), true);
  h.push(0.2, Pose3(Rot3::Yaw(0.4), Point3(2, 0, 0)), true);
  Pose3 rel;
  ASSERT_EQ(h.relative(0.05, 0.15, rel), Status::kOk);
  const Pose3 expected = Pose3(Rot3::Yaw(0.1), Point3(0.5, 0, 0)).between(Pose3(Rot3::Yaw(0.3), Point3(1.5, 0, 0)));
  EXPECT_TRUE(rel.equals(expected, 1e-9));
  ASSERT_EQ(h.relative(0.1, 0.1, rel), Status::kOk);
  EXPECT_TRUE(rel.equals(Pose3(), 1e-12));
}

TEST(PoseHistory, RejectsOutsideTheWindow)
{
  const PoseHistory h = parkedThenDriving(10.0);
  Pose3 rel;
  EXPECT_EQ(h.relative(-1.0, 5.0, rel), Status::kOutOfRange);
  EXPECT_EQ(h.relative(5.0, 10.5, rel), Status::kNotYetCovered);
  EXPECT_EQ(PoseHistory(10.0, 0.25).relative(0.0, 0.0, rel), Status::kOutOfRange);
}

TEST(PoseHistory, ExtrapolatesTheLastTickUpToTheLimit)
{
  // A request for "now" is ahead of the newest sample. The last tick's motion continues up to max_extrapolation
  PoseHistory h(10.0, 0.25, 0.01);
  gtsam::Matrix6 cov = gtsam::Matrix6::Zero();
  for (int k = 0; k <= 200; ++k) {  // 1 s at 200 Hz, 2 m/s forward turning at 0.5 rad/s
    const double t = k / 200.0;
    cov += gtsam::Matrix6::Identity() * 1e-6;
    h.push(t, Pose3(Rot3::Yaw(0.5 * t), Point3(2.0 * t, 0, 0)), true, cov);
  }
  Pose3 rel;
  gtsam::Matrix6 rel_cov;
  ASSERT_EQ(h.relative(0.9, 1.004, rel, &rel_cov), Status::kOk);
  EXPECT_NEAR(rel.rotation().yaw(), 0.5 * 0.104, 1e-9);
  EXPECT_NEAR(rel_cov(0, 0), 1e-6 * 0.104 * 200.0, 1e-9);
  // Both endpoints past the newest sample
  ASSERT_EQ(h.relative(1.002, 1.006, rel), Status::kOk);
  EXPECT_NEAR(rel.rotation().yaw(), 0.5 * 0.004, 1e-9);
  // Refused beyond the limit, and by default, when no extrapolation is allowed
  EXPECT_EQ(h.relative(0.9, 1.011, rel), Status::kNotYetCovered);
  PoseHistory strict(10.0, 0.25);
  strict.push(0.0, Pose3(), true);
  strict.push(0.005, Pose3(), true);
  EXPECT_EQ(strict.relative(0.0, 0.006, rel), Status::kNotYetCovered);
  // A stale newest sample is not extrapolated either
  h.push(1.005, Pose3(), false);
  EXPECT_EQ(h.relative(0.9, 1.008, rel), Status::kStale);
}

TEST(PoseHistory, DropsSamplesOlderThanItsDuration)
{
  PoseHistory h(5.0, 0.25);
  for (int k = 0; k <= 2000; ++k) h.push(k / 200.0, Pose3(), true);
  EXPECT_NEAR(h.oldest(), 5.0, 1e-9);
  Pose3 rel;
  EXPECT_EQ(h.relative(4.0, 6.0, rel), Status::kOutOfRange);
}

TEST(PoseHistory, RejectsGapsAndStaleSamples)
{
  PoseHistory h(10.0, 0.25);
  h.push(0.0, Pose3(), true);
  h.push(0.1, Pose3(), true);
  h.push(1.0, Pose3(), true);  // node inactive for 0.9 s
  h.push(1.1, Pose3(), false);  // dead reckoning (sources stale)
  h.push(1.2, Pose3(), true);
  Pose3 rel;
  EXPECT_EQ(h.relative(0.0, 0.1, rel), Status::kOk);
  EXPECT_EQ(h.relative(0.05, 0.5, rel), Status::kGap);
  EXPECT_EQ(h.relative(1.0, 1.2, rel), Status::kStale);
}

TEST(PoseHistory, BridgesAShortStallButNotALongOne)
{
  // 0.5 s is the node's max gap. A short tick stall stays answerable. A longer one is a gap, because the prediction
  // over it at the velocity before it can be far off
  PoseHistory h(20.0, 0.5);
  double t = 0.0;
  const auto drive = [&](double until) {
    for (; t <= until + 1e-9; t += 0.005) h.push(t, Pose3(Rot3(), Point3(t, 0, 0)), true);
  };
  drive(1.0);
  t += 0.335;  // stall
  drive(5.0);
  Pose3 rel;
  ASSERT_EQ(h.relative(0.5, 4.5, rel), Status::kOk);
  EXPECT_NEAR(rel.x(), 4.0, 1e-6);
  t += 0.6;  // longer stall
  drive(8.0);
  EXPECT_EQ(h.relative(4.0, 7.5, rel), Status::kGap);
  EXPECT_EQ(h.relative(6.6, 7.5, rel), Status::kOk);
}

TEST(PoseHistory, IgnoresNonFiniteSamples)
{
  // A non-finite local EKF pose, which the node's watchdog resets, must not become an interval endpoint
  PoseHistory h(10.0, 0.25);
  h.push(0.0, Pose3(), true);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  h.push(0.1, Pose3(Rot3(), Point3(nan, 0, 0)), true);
  EXPECT_DOUBLE_EQ(h.newest(), 0.0);
  h.push(0.4, Pose3(), true);
  Pose3 rel;
  EXPECT_EQ(h.relative(0.0, 0.4, rel), Status::kGap);
}

/// 200 Hz ticks driving straight at 1 m/s from `start`, accumulating a constant per-tick body-frame motion
/// uncertainty (yaw q_yaw, translation q_t, per second) in odom-frame coordinates as the node does.
PoseHistory straightWithMotionCov(const Pose3 & start, double q_yaw, double q_t, double t_end)
{
  const double dt = 1.0 / 200.0;
  PoseHistory h(120.0, 0.25);
  gtsam::Matrix6 increment = gtsam::Matrix6::Zero();
  increment(2, 2) = q_yaw * dt;
  increment(3, 3) = increment(4, 4) = increment(5, 5) = q_t * dt;
  gtsam::Matrix6 cumulative = gtsam::Matrix6::Zero();
  for (int k = 0; k <= static_cast<int>(std::round(t_end / dt)); ++k) {
    const Pose3 pose = start.compose(Pose3(Rot3(), Point3(k * dt, 0, 0)));
    if (k > 0) {
      const gtsam::Matrix6 Ad = pose.AdjointMap();
      cumulative += Ad * increment * Ad.transpose();
    }
    h.push(k * dt, pose, true, cumulative);
  }
  return h;
}

TEST(PoseHistory, MotionCovarianceOfTheInterval)
{
  // 2 s at 1 m/s: yaw variance 2 q_yaw, along-track 2 q_t, cross-track 2 q_t plus the lever arm of the heading
  // errors made along the way, q_yaw * integral_0^2 (2 - s)^2 ds = q_yaw * 8/3. The answer is in the frame at
  // timestamp_from, so it does not depend on where in the odom frame the interval lies.
  const double q_yaw = 1e-3, q_t = 1e-4, tol = 0.01;
  for (const Pose3 & start : {Pose3(), Pose3(Rot3::Yaw(M_PI / 2), Point3(100, -50, 3))}) {
    const PoseHistory h = straightWithMotionCov(start, q_yaw, q_t, 5.0);
    Pose3 rel;
    gtsam::Matrix6 cov;
    ASSERT_EQ(h.relative(1.0, 3.0, rel, &cov), Status::kOk);
    EXPECT_TRUE(rel.equals(Pose3(Rot3(), Point3(2, 0, 0)), 1e-9));
    const auto ros = eidos_transform::leftCovarianceToRos(cov, rel);  // [x, y, z, rx, ry, rz]
    EXPECT_NEAR(ros[0], 2 * q_t, tol * 2 * q_t);
    EXPECT_NEAR(ros[7], 2 * q_t + q_yaw * 8.0 / 3.0, tol * (2 * q_t + q_yaw * 8.0 / 3.0));
    EXPECT_NEAR(ros[14], 2 * q_t, tol * 2 * q_t);
    EXPECT_NEAR(ros[35], 2 * q_yaw, tol * 2 * q_yaw);
    EXPECT_NEAR(ros[11], 2 * q_yaw, tol * 2 * q_yaw);  // cross-track / yaw correlation
    EXPECT_NEAR(ros[1], 0.0, 1e-9);
    EXPECT_NEAR(ros[21], 0.0, 1e-9);  // roll
  }

  // Interpolated endpoints split a tick's growth linearly; an empty interval has none
  const PoseHistory h = straightWithMotionCov(Pose3(), q_yaw, q_t, 5.0);
  Pose3 rel;
  gtsam::Matrix6 cov;
  ASSERT_EQ(h.relative(1.0, 1.0025, rel, &cov), Status::kOk);
  EXPECT_NEAR(cov(2, 2), q_yaw * 0.0025, 1e-12);
  ASSERT_EQ(h.relative(2.0, 2.0, rel, &cov), Status::kOk);
  EXPECT_LT(cov.norm(), 1e-15);
}

}  // namespace
