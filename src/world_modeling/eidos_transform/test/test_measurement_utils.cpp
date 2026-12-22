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

#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <random>
#include <vector>

#include "eidos_transform/measurement_utils.hpp"

namespace
{

using eidos_transform::ConsecutiveOutliers;
using eidos_transform::contradictsTwist;
using eidos_transform::invalidNoiseList;
using eidos_transform::linearMotionStale;
using eidos_transform::poseInnovationSigma;
using eidos_transform::propagatePose;
using eidos_transform::removeGravity;
using eidos_transform::startsNewSegment;
using eidos_transform::twistUnset;
using eidos_transform::withUnfusedFrom;
using eidos_transform::withYaw;
using eidos_transform::yawTranslationOffset;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;

constexpr double kG = 9.80511;

TEST(RemoveGravity, LevelAtRestGivesZero)
{
  // REP-145: a level accelerometer at rest reads +g on its up axis.
  Eigen::Vector3d acc = removeGravity(Eigen::Vector3d(0.0, 0.0, kG), Eigen::Matrix3d::Identity(), kG);
  EXPECT_LT(acc.norm(), 1e-12);
}

TEST(RemoveGravity, TiltedAtRestGivesZero)
{
  const Eigen::Matrix3d R = Rot3::Ypr(0.7, 10.0 * M_PI / 180.0, -4.0 * M_PI / 180.0).matrix();
  const Eigen::Vector3d reading = R.transpose() * Eigen::Vector3d(0.0, 0.0, kG);
  EXPECT_LT(removeGravity(reading, R, kG).norm(), 1e-12);
}

TEST(RemoveGravity, KeepsTrueAcceleration)
{
  const Eigen::Matrix3d R = Rot3::Ypr(0.0, 0.1, 0.0).matrix();
  const Eigen::Vector3d a_true(1.5, -0.3, 0.2);
  const Eigen::Vector3d reading = a_true + R.transpose() * Eigen::Vector3d(0.0, 0.0, kG);
  EXPECT_LT((removeGravity(reading, R, kG) - a_true).norm(), 1e-12);
}

TEST(WithYaw, KeepsRollPitchAndTakesReferenceYaw)
{
  // The IMU reports an ENU yaw of 1.0 rad, the odom frame has yaw 0: only roll and pitch may be fused
  const Rot3 imu = Rot3::Ypr(1.0, 0.05, -0.03);
  const Rot3 fused = withYaw(imu, 0.0);
  EXPECT_NEAR(fused.yaw(), 0.0, 1e-12);
  EXPECT_NEAR(fused.pitch(), 0.05, 1e-12);
  EXPECT_NEAR(fused.roll(), -0.03, 1e-12);
  // Its innovation against an EKF at (yaw 0, same roll/pitch) has no yaw component.
  const Rot3 ekf = Rot3::Ypr(0.0, 0.05, -0.03);
  EXPECT_LT(Rot3::Logmap(ekf.between(fused)).norm(), 1e-12);
}

TEST(PropagatePose, CarriesALatePoseForwardAlongTheTwist)
{
  // Turning at 0.4 rad/s and 10 m/s: the pose at t - 0.1 s moved forward by the body twist equals the pose at t
  gtsam::Vector6 twist;
  twist << 0, 0, 0.4, 10.0, 0, 0;
  const Pose3 at_t0(Rot3::Yaw(0.3), Point3(5, -2, 0));
  const Pose3 at_t1 = at_t0.compose(Pose3::Expmap(twist * 0.1));
  EXPECT_TRUE(propagatePose(at_t0, twist, 0.1).equals(at_t1, 1e-12));
  EXPECT_TRUE(propagatePose(at_t1, twist, -0.1).equals(at_t0, 1e-12));
  EXPECT_TRUE(propagatePose(at_t0, twist, 0.0).equals(at_t0, 1e-12));
}

TEST(InvalidNoiseList, SizeAlwaysAndValuesOnFusedAxesOnly)
{
  const std::vector<bool> xyz_only = {false, false, false, true, true, true};
  EXPECT_EQ(invalidNoiseList({1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3}, xyz_only), "");
  // Unused axes are never read
  EXPECT_EQ(invalidNoiseList({0.0, -1.0, std::nan(""), 1e-3, 1e-3, 1e-3}, xyz_only), "");
  // Wrong size
  EXPECT_NE(invalidNoiseList({1e-3, 1e-3, 1e-3}, xyz_only), "");
  EXPECT_NE(invalidNoiseList({1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3}, xyz_only), "");
  // Zero, negative or non-finite sigma on a fused axis
  EXPECT_NE(invalidNoiseList({1e-3, 1e-3, 1e-3, 0.0, 1e-3, 1e-3}, xyz_only), "");
  EXPECT_NE(invalidNoiseList({1e-3, 1e-3, 1e-3, 1e-3, -1e-3, 1e-3}, xyz_only), "");
  EXPECT_NE(invalidNoiseList({1e-3, 1e-3, 1e-3, 1e-3, 1e-3, std::nan("")}, xyz_only), "");
  EXPECT_NE(invalidNoiseList({1e-3, 1e-3, 1e-3, 1e-3, 1e-3, INFINITY}, xyz_only), "");
}

TEST(LinearMotionStale, LiveImuCarriesTheVelocityForABoundedTime)
{
  // odom_source_timeout 0.5 s, dead_reckoning_timeout 2.0 s; the last linear observation at t = 10 s
  const auto stale = [](double now, double last_imu) { return linearMotionStale(now, 10.0, last_imu, 0.5, 2.0); };
  EXPECT_TRUE(linearMotionStale(10.0, -1.0, 10.0, 0.5, 2.0));  // never observed
  EXPECT_FALSE(stale(10.4, -1.0));  // within odom_source_timeout, no IMU needed
  // A 0.8 s odometry stall with the IMU live must not zero the velocity
  EXPECT_FALSE(stale(10.8, 10.79));
  EXPECT_FALSE(stale(11.9, 11.89));
  EXPECT_TRUE(stale(12.1, 12.09));  // bounded: dead_reckoning_timeout
  // Every source stopped (IMU too): odom_source_timeout applies
  EXPECT_TRUE(stale(10.8, 10.0));
  EXPECT_TRUE(stale(10.8, -1.0));
  // dead_reckoning_timeout = odom_source_timeout: the IMU no longer extends anything
  EXPECT_TRUE(linearMotionStale(10.6, 10.0, 10.59, 0.5, 0.5));
}

TEST(PoseInnovationSigma, LargestNormalisedInnovationOverTheFusedDofs)
{
  gtsam::Matrix6 P = gtsam::Matrix6::Identity() * 1e-4;
  const gtsam::Vector6 noise = gtsam::Vector6::Constant(1e-2);
  const Pose3 state(Rot3::Yaw(0.5), Point3(10, 0, 0));
  // 5 cm forward in the body frame: 0.05 / sqrt(1e-4 + 1e-4)
  const Pose3 meas = state.compose(Pose3(Rot3(), Point3(0.05, 0, 0)));
  EXPECT_NEAR(poseInnovationSigma(state, P, meas, {true, true, true, true, true, true}, noise), 3.5355, 1e-3);
  // An unfused rotation does not count, even if the message's orientation is wrong
  const Pose3 wrong_yaw(Rot3::Yaw(2.0), meas.translation());
  EXPECT_NEAR(poseInnovationSigma(state, P, wrong_yaw, {false, false, false, true, true, true}, noise), 3.5355, 1e-3);
  EXPECT_GT(poseInnovationSigma(state, P, wrong_yaw, {true, true, true, true, true, true}, noise), 100.0);
}

TEST(ConsecutiveOutliers, TakesAJumpOnlyAfterTheGivenRun)
{
  ConsecutiveOutliers gate;
  // A single outlier, such as a +20 m pose, stays gated, and a good pose ends the run
  EXPECT_FALSE(gate.accept(true, 3));
  EXPECT_FALSE(gate.accept(false, 3));
  EXPECT_FALSE(gate.accept(true, 3));
  EXPECT_FALSE(gate.accept(true, 3));
  // The third outlier in a row is the source's jump: fused without the gate, and the run starts again
  EXPECT_TRUE(gate.accept(true, 3));
  EXPECT_FALSE(gate.accept(true, 3));
  // accept_after 0 never accepts a jump, so only the Huber update applies
  ConsecutiveOutliers never;
  for (int i = 0; i < 10; ++i) EXPECT_FALSE(never.accept(true, 0));
}

TEST(ConsecutiveOutliers, OutliersThatContradictEachOtherAreNoJump)
{
  const gtsam::Vector6 sigmas = gtsam::Vector6::Constant(1e-2);
  const auto at = [](double y) {
    gtsam::Vector6 v = gtsam::Vector6::Zero();
    v(4) = y;
    return v;
  };
  ConsecutiveOutliers gate;
  EXPECT_FALSE(gate.accept(true, 3, at(1.0), sigmas));
  EXPECT_FALSE(gate.accept(true, 3, at(1.0), sigmas));
  EXPECT_FALSE(gate.accept(true, 3, at(-5.0), sigmas));
  // It counts as the first of a new run
  EXPECT_FALSE(gate.accept(true, 3, at(-4.9), sigmas));
  EXPECT_TRUE(gate.accept(true, 3, at(-4.8), sigmas));
  // The state slides towards a real jump while it is counted
  EXPECT_FALSE(gate.accept(true, 3, at(0.30), sigmas));
  EXPECT_FALSE(gate.accept(true, 3, at(0.22), sigmas));
  EXPECT_TRUE(gate.accept(true, 3, at(0.15), sigmas));
}

TEST(TwistUnset, AllZeroTwistIsUnsetOnlyFromASourceThatFillsItsCovariance)
{
  const std::array<double, 36> zero{};
  std::array<double, 36> filled{};
  filled[0] = 1e-4;
  const gtsam::Vector6 still = gtsam::Vector6::Zero();
  gtsam::Vector6 moving = gtsam::Vector6::Zero();
  moving(3) = 9.5;
  // Twist and covariance zero-initialised, from a source that fills the covariance otherwise: fused, it would pin the
  // velocity at zero
  EXPECT_TRUE(twistUnset(still, zero, true));
  // A driver that never fills the covariance measures a standstill
  EXPECT_FALSE(twistUnset(still, zero, false));
  // Measured twists
  EXPECT_FALSE(twistUnset(still, filled, true));
  EXPECT_FALSE(twistUnset(moving, zero, true));
  EXPECT_FALSE(twistUnset(moving, filled, true));
  // "No estimate" (-1) and "new segment" (-2): unset, also in the source's first message; only -2 breaks the segment
  std::array<double, 36> connected{}, marked{};
  connected[0] = -1.0;
  marked[0] = -2.0;
  EXPECT_TRUE(twistUnset(still, connected, false));
  EXPECT_FALSE(startsNewSegment(connected));
  EXPECT_TRUE(twistUnset(still, marked, false));
  EXPECT_TRUE(twistUnset(still, marked, true));
  EXPECT_TRUE(startsNewSegment(marked));
  EXPECT_FALSE(startsNewSegment(zero));
  EXPECT_FALSE(startsNewSegment(filled));
}

TEST(YawTranslationOffset, TakesPositionAndYawFromTheStateRollAndPitchFromTheMeasurement)
{
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> yaw(-3.1, 3.1), tilt(-0.3, 0.3), pos(-200.0, 200.0);
  const auto randomPose = [&]() {
    return Pose3(Rot3::Ypr(yaw(rng), tilt(rng), tilt(rng)), Point3(pos(rng), pos(rng), 0.1 * pos(rng)));
  };
  for (int i = 0; i < 100; ++i) {
    const Pose3 state = randomPose(), meas = randomPose();
    const Pose3 T = yawTranslationOffset(state, meas);
    const Pose3 z = T.compose(meas);
    EXPECT_LT((z.translation() - state.translation()).norm(), 1e-9);
    EXPECT_NEAR(std::remainder(z.rotation().yaw() - state.rotation().yaw(), 2.0 * M_PI), 0.0, 1e-9);
    EXPECT_NEAR(z.rotation().roll(), meas.rotation().roll(), 1e-9);
    EXPECT_NEAR(z.rotation().pitch(), meas.rotation().pitch(), 1e-9);
    // The offset commutes with carrying the measurement forward by a body motion
    gtsam::Vector6 v;
    v << 0.1, -0.05, 0.4, 9.0, 0.2, -0.1;
    EXPECT_TRUE(T.compose(propagatePose(meas, v, 0.1)).equals(propagatePose(z, v, 0.1), 1e-9));
    // Yaw not fused: the source's axes are the odom frame's
    const Pose3 t = yawTranslationOffset(state, meas, false);
    EXPECT_TRUE(t.rotation().equals(Rot3(), 1e-12));
    EXPECT_LT((t.compose(meas).translation() - state.translation()).norm(), 1e-9);
  }
}

TEST(WithUnfusedFrom, PositionOnlyMeasurementTakesReferenceRotation)
{
  // GPS-like source: identity orientation in the message, only translation fused, EKF yaw 2.0 rad
  const Pose3 ekf(Rot3::Yaw(2.0), Point3(0, 0, 0));
  const Pose3 gps(Rot3(), Point3(1.0, 0, 0));
  const Pose3 m = withUnfusedFrom(gps, {false, false, false, true, true, true}, ekf);
  // The innovation is then exactly the world-frame position error expressed in the body frame
  const gtsam::Vector6 innov = Pose3::Logmap(ekf.between(m));
  EXPECT_LT(innov.head<3>().norm(), 1e-12);
  EXPECT_LT((innov.tail<3>() - ekf.rotation().unrotate(Point3(1.0, 0, 0))).norm(), 1e-12);
  // Rotation-only and full masks
  EXPECT_TRUE(withUnfusedFrom(gps, {true, true, true, false, false, false}, ekf)
                .equals(Pose3(gps.rotation(), ekf.translation()), 1e-12));
  EXPECT_TRUE(withUnfusedFrom(gps, {true, true, true, true, true, true}, ekf).equals(gps, 1e-12));
}

TEST(SigmasFromRosCovariance, ReordersRotatesAndFallsBack)
{
  // ROS [x, y, z, rx, ry, rz] variances about the parent axes, x much tighter than y as from a GPS
  std::array<double, 36> cov{};
  const double var[6] = {1e-4, 4e-2, 9e-2, 1e-6, 4e-6, 9e-6};
  for (int i = 0; i < 6; ++i) cov[static_cast<size_t>(7 * i)] = var[i];
  const gtsam::Vector6 fallback = gtsam::Vector6::Constant(0.5);
  gtsam::Vector6 s = eidos_transform::sigmasFromRosCovariance(cov, Eigen::Matrix3d::Identity(), fallback);
  EXPECT_NEAR(s(0), 1e-3, 1e-12);  // rx
  EXPECT_NEAR(s(2), 3e-3, 1e-12);  // rz
  EXPECT_NEAR(s(3), 1e-2, 1e-12);  // x
  EXPECT_NEAR(s(4), 0.2, 1e-12);  // y
  // A vehicle heading along +y sees the parent's y axis as its body x axis
  s = eidos_transform::sigmasFromRosCovariance(cov, Rot3::Yaw(M_PI / 2).matrix(), fallback);
  EXPECT_NEAR(s(3), 0.2, 1e-9);
  EXPECT_NEAR(s(4), 1e-2, 1e-9);
  EXPECT_NEAR(s(5), 0.3, 1e-9);
  // An unknown covariance keeps the configured noise, per 3x3 block. sensor_msgs marks it with zeros or -1
  std::array<double, 36> unknown{};
  unknown[21] = unknown[28] = unknown[35] = 1e-6;
  s = eidos_transform::sigmasFromRosCovariance(unknown, Eigen::Matrix3d::Identity(), fallback);
  EXPECT_NEAR(s(0), 1e-3, 1e-12);
  EXPECT_TRUE(s.tail<3>().isApprox(fallback.tail<3>()));
  unknown[0] = -1.0;
  s = eidos_transform::sigmasFromRosCovariance(unknown, Eigen::Matrix3d::Identity(), fallback);
  EXPECT_TRUE(s.tail<3>().isApprox(fallback.tail<3>()));
}

TEST(PsdPart, ClampsNegativeDirections)
{
  gtsam::Matrix6 m = gtsam::Matrix6::Zero();
  m(0, 0) = 2.0;
  m(1, 1) = -1.0;
  const gtsam::Matrix6 p = eidos_transform::psdPart(m);
  EXPECT_NEAR(p(0, 0), 2.0, 1e-12);
  EXPECT_NEAR(p(1, 1), 0.0, 1e-12);
  const gtsam::Matrix6 spd = gtsam::Matrix6::Identity() * 0.5 + gtsam::Matrix6::Constant(0.1);
  EXPECT_LT((eidos_transform::psdPart(spd) - spd).norm(), 1e-12);
}

TEST(LeftCovarianceToRos, ReordersAndMovesRotationErrorToThePosition)
{
  // Left perturbation [rot, trans] -> ROS [x, y, z, rx, ry, rz]; at the origin only the order changes
  gtsam::Matrix6 cov = gtsam::Matrix6::Zero();
  cov(2, 2) = 1e-2;  // yaw
  cov(3, 3) = 1e-4;  // x
  auto ros = eidos_transform::leftCovarianceToRos(cov, Pose3());
  EXPECT_NEAR(ros[35], 1e-2, 1e-15);
  EXPECT_NEAR(ros[0], 1e-4, 1e-15);
  EXPECT_NEAR(ros[7], 0.0, 1e-15);
  // A yaw error about the parent origin moves a pose 3 m ahead sideways: y variance 9 * 1e-2
  ros = eidos_transform::leftCovarianceToRos(cov, Pose3(Rot3(), Point3(3, 0, 0)));
  EXPECT_NEAR(ros[7], 9e-2, 1e-12);
  EXPECT_NEAR(ros[11], 3e-2, 1e-12);
  EXPECT_NEAR(ros[0], 1e-4, 1e-15);
}

TEST(InterpolateVelocity, InterpolatesInsideAndRefusesOutside)
{
  std::deque<eidos_transform::VelocitySample> h;
  gtsam::Vector6 out;
  EXPECT_FALSE(eidos_transform::interpolateVelocity(h, 0.0, out));
  gtsam::Vector6 a = gtsam::Vector6::Zero(), b = gtsam::Vector6::Zero();
  a(3) = 10.0;
  b(3) = 8.0;
  b(2) = 0.2;
  h.push_back({1.0, a});
  h.push_back({1.1, b});
  ASSERT_TRUE(eidos_transform::interpolateVelocity(h, 1.025, out));
  EXPECT_NEAR(out(3), 9.5, 1e-12);
  EXPECT_NEAR(out(2), 0.05, 1e-12);
  ASSERT_TRUE(eidos_transform::interpolateVelocity(h, 1.0, out));
  EXPECT_NEAR(out(3), 10.0, 1e-12);
  ASSERT_TRUE(eidos_transform::interpolateVelocity(h, 1.1, out));
  EXPECT_NEAR(out(3), 8.0, 1e-12);
  EXPECT_FALSE(eidos_transform::interpolateVelocity(h, 0.99, out));
  EXPECT_FALSE(eidos_transform::interpolateVelocity(h, 1.11, out));
}

TEST(MotionChange, ChangeSinceAnEarlierTimeUnlessItIsAStep)
{
  std::deque<eidos_transform::VelocitySample> h;
  gtsam::Vector6 a = gtsam::Vector6::Zero(), b = gtsam::Vector6::Zero(), now = gtsam::Vector6::Zero(), change;
  // Braking at 3 m/s^2: 10.0 at 1.0 s, 9.7 at 1.1 s, 9.55 now (1.15 s); change since 1.05 s is 9.55 - 9.85
  a(3) = 10.0;
  b(3) = 9.7;
  now(3) = 9.55;
  h.push_back({1.0, a});
  h.push_back({1.1, b});
  ASSERT_TRUE(eidos_transform::motionChange(h, 1.05, now, 3.0, change));
  EXPECT_NEAR(change(3), -0.3, 1e-12);
  EXPECT_FALSE(eidos_transform::motionChange(h, 0.9, now, 3.0, change));
  // A velocity reset from 10 m/s to 0 in between is no motion
  now(3) = 0.0;
  EXPECT_FALSE(eidos_transform::motionChange(h, 1.05, now, 3.0, change));
}

TEST(ClassifyUtmToMap, MarkerWithdrawsNonFiniteIsRefusedValidAnchors)
{
  using eidos_transform::classifyUtmToMap;
  using eidos_transform::UtmToMapMessage;
  geometry_msgs::msg::TransformStamped m;
  m.header.frame_id = "utm";
  m.child_frame_id = "map";
  m.transform.translation.x = 537000.0;
  m.transform.rotation.w = 1.0;
  EXPECT_EQ(classifyUtmToMap(m), UtmToMapMessage::kAnchor);
  // GpsFactor's marker: empty child frame, NaN transform
  geometry_msgs::msg::TransformStamped marker = m;
  marker.child_frame_id = "";
  marker.transform.translation.x = std::nan("");
  marker.transform.rotation.w = std::nan("");
  EXPECT_EQ(classifyUtmToMap(marker), UtmToMapMessage::kWithdraw);
  geometry_msgs::msg::TransformStamped bad = m;
  bad.transform.translation.y = std::numeric_limits<double>::infinity();
  EXPECT_EQ(classifyUtmToMap(bad), UtmToMapMessage::kNonFinite);
  bad = m;
  bad.transform.rotation.w = 0.0;  // all-zero quaternion
  EXPECT_EQ(classifyUtmToMap(bad), UtmToMapMessage::kNonFinite);
}

TEST(ContradictsTwist, OnlyAResetIsAJump)
{
  const std::array<bool, 6> all = {true, true, true, true, true, true};
  const auto twist = [](double wz, double vx) { return (gtsam::Vector6() << 0, 0, wz, vx, 0, 0).finished(); };
  const auto step = [](double yaw, double x, double y = 0.0) {
    return gtsam::Pose3(gtsam::Rot3::Yaw(yaw), gtsam::Point3(x, y, 0.0));
  };
  const auto jump = [&](const gtsam::Pose3 & s, const gtsam::Vector6 & a, const gtsam::Vector6 & b, double dt) {
    return contradictsTwist(s, a, b, dt, all);
  };
  // A wheel odometry that restarts at its origin at 1 m/s
  EXPECT_TRUE(jump(step(-2.65, 9.29, 37.28), twist(0.3, 1.0), twist(0.3, 1.0), 0.01));
  EXPECT_TRUE(jump(step(0.0, -0.4), twist(0.0, 1.0), twist(0.0, 1.0), 0.01));
  EXPECT_TRUE(jump(step(0.5, 0.0), twist(0.0, 0.0), twist(0.0, 0.0), 0.01));
  // Within kMaxPoseJump and kMaxYawJump
  EXPECT_FALSE(jump(step(0.3, 0.24), twist(0.0, 0.0), twist(0.0, 0.0), 0.01));
  // Fast motion, hard turning
  EXPECT_FALSE(jump(step(0.0, 2.0), twist(0.0, 40.0), twist(0.0, 40.0), 0.05));
  EXPECT_FALSE(jump(gtsam::Pose3::Expmap(twist(3.0, 5.0) * 0.5), twist(3.0, 5.0), twist(3.0, 5.0), 0.5));
  // Braking to a stop and pulling away during a gap
  EXPECT_FALSE(jump(step(0.0, 15.0), twist(0.0, 10.0), twist(0.0, 0.0), 1.5));
  EXPECT_FALSE(jump(step(0.0, 0.5), twist(0.0, 0.0), twist(0.0, 10.0), 1.5));
  // A pose-difference twist (LISO) agrees with every step, also right after another speed
  for (const double v : {10.0, 100.0}) {
    EXPECT_FALSE(jump(step(0.0, 0.05 * v), twist(0.0, 0.0), twist(0.0, v), 0.05));
    EXPECT_FALSE(jump(step(0.0, -0.05 * v), twist(0.0, 10.0), twist(0.0, -v), 0.05));
  }
  // Out of order
  EXPECT_FALSE(jump(step(0.0, -0.5), twist(0.0, 10.0), twist(0.0, 10.0), -0.05));
  // Only DOFs whose pose and twist are fused
  EXPECT_FALSE(contradictsTwist(
    step(2.0, 0.0, 5.0), twist(0.0, 0.0), twist(0.0, 0.0), 0.01, {false, false, false, true, false, false}));
  // Without an orientation: driving in any direction is motion, a step longer than the speed allows is not
  const std::array<bool, 6> position = {false, false, false, true, true, true};
  EXPECT_FALSE(contradictsTwist(step(0.0, -0.3), twist(0.0, 3.0), twist(0.0, 3.0), 0.1, position, false));
  EXPECT_FALSE(contradictsTwist(step(0.0, 0.0, -3.0), twist(0.0, 30.0), twist(0.0, 30.0), 0.1, position, false));
  EXPECT_TRUE(contradictsTwist(step(0.0, -0.6), twist(0.0, 3.0), twist(0.0, 3.0), 0.1, position, false));
}

}  // namespace
