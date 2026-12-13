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

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "eidos/plugins/factors/liso_utils.hpp"
#include "eidos/utils/small_gicp_ros.hpp"

namespace
{

// ---- Per-point times and motion compensation ----

TEST(SweepTimes, OffsetsAbsoluteStampsAndUnusableFields)
{
  eidos::liso::SweepTimes sweep;
  std::string why;
  // Offsets from the header stamp (start of the sweep)
  ASSERT_TRUE(eidos::liso::resolveSweepTimes({0.0, 0.05, 0.1}, 1000.0, 1.0, sweep, why));
  EXPECT_FALSE(sweep.absolute);
  EXPECT_NEAR(sweep.t_min, 1000.0, 1e-9);
  EXPECT_NEAR(sweep.t_ref, 1000.1, 1e-9);
  EXPECT_NEAR(sweep.t[1], 1000.05, 1e-9);
  // Negative offsets (header stamp at the end of the sweep)
  ASSERT_TRUE(eidos::liso::resolveSweepTimes({-0.1, 0.0}, 1000.0, 1.0, sweep, why));
  EXPECT_NEAR(sweep.t_ref, 1000.0, 1e-9);
  // Absolute stamps
  ASSERT_TRUE(eidos::liso::resolveSweepTimes({999.95, 1000.0}, 1000.0, 1.0, sweep, why));
  EXPECT_TRUE(sweep.absolute);
  EXPECT_NEAR(sweep.t_ref, 1000.0, 1e-9);
  // A zeroed field, nanoseconds read as seconds, a stamp from another clock
  EXPECT_FALSE(eidos::liso::resolveSweepTimes({0.0, 0.0, 0.0}, 1000.0, 1.0, sweep, why));
  EXPECT_NE(why.find("same time"), std::string::npos) << why;
  EXPECT_FALSE(eidos::liso::resolveSweepTimes({0.0, 5e7}, 1000.0, 1.0, sweep, why));
  EXPECT_NE(why.find("unit"), std::string::npos) << why;
  EXPECT_FALSE(eidos::liso::resolveSweepTimes({500.0, 500.05}, 1000.0, 1.0, sweep, why));
  EXPECT_FALSE(eidos::liso::resolveSweepTimes({0.0, NAN}, 1000.0, 1.0, sweep, why));
}

TEST(Deskew, RecoversTheSweepOfAMovingTurningSensor)
{
  // A sensor driving at 10 m/s (and 0.5 m/s sideways) while turning at 1 rad/s sweeps a 20 x 10 m room
  // in 0.1 s; each point is measured in the body frame at its own time
  const gtsam::Vector3 omega(0.0, 0.0, 1.0);
  const Eigen::Vector3d v(10.0, 0.5, 0.0);
  const gtsam::Pose3 start(gtsam::Rot3::Yaw(0.3), gtsam::Point3(-3.0, 1.0, 0.0));
  auto body = [&](double t) {  // exact constant-twist trajectory
    return start * gtsam::Pose3::Expmap((gtsam::Vector6() << omega, v).finished() * t);
  };
  const double t_ref = 0.1;
  std::vector<Eigen::Vector4d> points;
  std::vector<Eigen::Vector3d> world;
  std::vector<double> times;
  const int n = 2000;
  for (int i = 0; i < n; ++i) {
    const double t = t_ref * i / (n - 1);
    const double a = 2.0 * M_PI * i / n;  // one revolution of the beam
    // Wall point of the room [-10, 10] x [-5, 5] along the beam direction from the room centre
    const double s =
      std::min(10.0 / std::max(std::abs(std::cos(a)), 1e-9), 5.0 / std::max(std::abs(std::sin(a)), 1e-9));
    const Eigen::Vector3d w(s * std::cos(a), s * std::sin(a), 0.5 * std::sin(3.0 * a));
    world.push_back(w);
    const gtsam::Point3 p = body(t).transformTo(gtsam::Point3(w));
    points.emplace_back(p.x(), p.y(), p.z(), 1.0);
    times.push_back(t);
  }
  auto error_to_ref = [&](const std::vector<Eigen::Vector4d> & pts) {
    double worst = 0.0;
    for (int i = 0; i < n; ++i) {
      const gtsam::Point3 expected = body(t_ref).transformTo(gtsam::Point3(world[i]));
      worst = std::max(worst, (pts[i].head<3>() - Eigen::Vector3d(expected)).norm());
    }
    return worst;
  };
  EXPECT_GT(error_to_ref(points), 0.5);  // the skew deskew has to remove

  // LISO's own motion model: gyro samples at 200 Hz integrated by stamp, constant body velocity
  std::deque<eidos::liso::ImuSample> gyro;
  for (int k = -10; k <= 30; ++k) gyro.push_back({0.005 * k, omega});
  const auto motion = eidos::liso::sweepMotion(0.0, t_ref, 32, [&](double t) {
    return eidos::liso::constantVelocityMotion(eidos::liso::integrateGyro(gyro, t, t_ref, 0.2), v, t_ref - t);
  });
  auto deskewed = points;
  eidos::liso::deskew(deskewed, times, motion);
  EXPECT_LT(error_to_ref(deskewed), 5e-3);

  // Points without motion (or a single-entry table) stay where they are
  auto still = points;
  eidos::liso::deskew(still, times, eidos::liso::sweepMotion(0.0, t_ref, 4, [](double) { return gtsam::Pose3(); }));
  EXPECT_LT((still[123] - points[123]).norm(), 1e-12);
}

// ---- ImuWarmup ----

using eidos::liso::ImuWarmup;

Eigen::Quaterniond worldImu(double roll, double pitch, double yaw, const Eigen::Matrix3d & R_base_imu)
{
  // world <- imu = (world <- base) * (base <- imu)
  const Eigen::Matrix3d R_world_base = gtsam::Rot3::RzRyRx(roll, pitch, yaw).matrix();
  return Eigen::Quaterniond(R_world_base * R_base_imu);
}

TEST(ImuWarmup, AveragesOrientationOverStillWindow)
{
  const Eigen::Matrix3d R_base_imu = gtsam::Rot3::Yaw(M_PI / 2).matrix();
  ImuWarmup w;
  w.configure(200, 0.005);
  const auto q = worldImu(0.1, -0.05, 1.2, R_base_imu);
  for (int i = 0; i < 199; ++i) {
    ASSERT_FALSE(w.add(0.0, Eigen::Vector3d(0.001, 0, 0), Eigen::Vector3d::Zero(), q, R_base_imu));
  }
  EXPECT_NE(w.status().find("199/200"), std::string::npos) << w.status();
  ASSERT_TRUE(w.add(0.0, Eigen::Vector3d(0.001, 0, 0), Eigen::Vector3d::Zero(), q, R_base_imu));
  EXPECT_EQ(w.source(), ImuWarmup::Source::kOrientation);
  EXPECT_NEAR(w.orientation().roll(), 0.1, 1e-9);
  EXPECT_NEAR(w.orientation().pitch(), -0.05, 1e-9);
  EXPECT_NEAR(w.orientation().yaw(), 0.0, 1e-9);
}

TEST(ImuWarmup, SingleNoisySampleDoesNotRestartTheWait)
{
  ImuWarmup w;
  w.configure(200, 0.005);
  const Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  int completed_at = -1;
  for (int i = 0; i < 400 && completed_at < 0; ++i) {
    const double rate = i == 100 ? 0.02 : 0.001;  // one sample above the threshold
    if (w.add(0.0, Eigen::Vector3d(0, 0, rate), Eigen::Vector3d::Zero(), q, Eigen::Matrix3d::Identity()))
      completed_at = i;
  }
  EXPECT_EQ(completed_at, 199);
}

TEST(ImuWarmup, MovingImuNeverCompletesAndSaysWhy)
{
  ImuWarmup w;
  w.configure(50, 0.005);
  for (int i = 0; i < 500; ++i) {
    ASSERT_FALSE(w.add(
      0.0,
      Eigen::Vector3d(0, 0, 0.05),
      Eigen::Vector3d::Zero(),
      Eigen::Quaterniond::Identity(),
      Eigen::Matrix3d::Identity()));
  }
  EXPECT_NE(w.status().find("not still"), std::string::npos) << w.status();
}

TEST(ImuWarmup, AccelerometerFallbackWithoutOrientation)
{
  const Eigen::Matrix3d R_base_imu = gtsam::Rot3::RzRyRx(0.0, 0.0, -M_PI / 2).matrix();
  const double roll = -0.08, pitch = 0.12;
  // Specific force at rest: +g along world z, expressed in the IMU frame
  const Eigen::Matrix3d R_world_imu = gtsam::Rot3::RzRyRx(roll, pitch, 0.7).matrix() * R_base_imu;
  const Eigen::Vector3d f_imu = R_world_imu.transpose() * Eigen::Vector3d(0, 0, eidos::liso::kGravity);
  ImuWarmup w;
  w.configure(20, 0.005);
  bool done = false;
  for (int i = 0; i < 20; ++i) done = w.add(0.0, Eigen::Vector3d::Zero(), f_imu, std::nullopt, R_base_imu);
  ASSERT_TRUE(done);
  EXPECT_EQ(w.source(), ImuWarmup::Source::kAccelerometer);
  EXPECT_NEAR(w.orientation().roll(), roll, 1e-9);
  EXPECT_NEAR(w.orientation().pitch(), pitch, 1e-9);
}

TEST(ImuWarmup, GravityCompensatedWithoutOrientationIsLevel)
{
  ImuWarmup w;
  w.configure(10, 0.005);
  bool done = false;
  for (int i = 0; i < 10; ++i) {
    done =
      w.add(0.0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.01, 0, 0.02), std::nullopt, Eigen::Matrix3d::Identity());
  }
  ASSERT_TRUE(done);
  EXPECT_EQ(w.source(), ImuWarmup::Source::kLevel);
  EXPECT_NEAR(w.orientation().roll(), 0.0, 1e-12);
  EXPECT_NEAR(w.orientation().pitch(), 0.0, 1e-12);
}

TEST(ImuWarmup, MissingOrientationInPartOfTheWindowUsesAccelerometer)
{
  ImuWarmup w;
  w.configure(4, 0.005);
  const Eigen::Vector3d f(0, 0, eidos::liso::kGravity);
  w.add(
    0.0, Eigen::Vector3d::Zero(), f, Eigen::Quaterniond(gtsam::Rot3::Roll(0.3).matrix()), Eigen::Matrix3d::Identity());
  w.add(0.0, Eigen::Vector3d::Zero(), f, std::nullopt, Eigen::Matrix3d::Identity());
  w.add(0.0, Eigen::Vector3d::Zero(), f, std::nullopt, Eigen::Matrix3d::Identity());
  ASSERT_TRUE(w.add(0.0, Eigen::Vector3d::Zero(), f, std::nullopt, Eigen::Matrix3d::Identity()));
  EXPECT_EQ(w.source(), ImuWarmup::Source::kAccelerometer);
  EXPECT_NEAR(w.orientation().roll(), 0.0, 1e-12);
}

TEST(ImuWarmup, MovingWithOrientationCompletesAfterMaxStillWait)
{
  // Restarted while driving (lifecycle reset at 9.5 m/s): the gyro never gets still. With orientation
  // output, roll/pitch come from the newest sample once max_still_wait has passed.
  const Eigen::Matrix3d R_base_imu = gtsam::Rot3::Yaw(M_PI / 2).matrix();
  ImuWarmup w;
  w.configure(200, 0.005, 1.0);
  int done_at = -1;
  for (int i = 0; i < 1000 && done_at < 0; ++i) {
    const double t = 50.0 + 0.01 * i;  // 100 Hz
    const double yaw = -0.4 * (t - 50.0);  // turning at -0.4 rad/s
    const auto q = worldImu(0.02, -0.014, yaw, R_base_imu);
    if (w.add(t, Eigen::Vector3d(0, 0, -0.4), Eigen::Vector3d::Zero(), q, R_base_imu)) done_at = i;
    if (done_at < 0 && i > 200) {
      EXPECT_NE(w.status().find("max_still_wait"), std::string::npos) << w.status();
    }
  }
  // Window full at sample 199 (t = 51.99), then 1.0 s more (+-1 sample for the rounding of the stamps)
  EXPECT_NEAR(done_at, 299, 1);
  EXPECT_TRUE(w.moving());
  EXPECT_EQ(w.source(), ImuWarmup::Source::kOrientation);
  EXPECT_NEAR(w.orientation().roll(), 0.02, 1e-9);
  EXPECT_NEAR(w.orientation().pitch(), -0.014, 1e-9);
  EXPECT_NEAR(w.orientation().yaw(), 0.0, 1e-9);
}

TEST(ImuWarmup, MovingAccelerometerNeedsNearOneGAndNoTurn)
{
  const double roll = 0.03, pitch = -0.02;
  const Eigen::Matrix3d R_world_imu = gtsam::Rot3::RzRyRx(roll, pitch, 0.0).matrix();
  const Eigen::Vector3d gravity_reaction = R_world_imu.transpose() * Eigen::Vector3d(0, 0, eidos::liso::kGravity);
  // Braking at 3 m/s^2 (|a| 4.6 % above g, tilts the estimate by 17 deg) and turning: no estimate
  {
    ImuWarmup w;
    w.configure(50, 0.005, 0.2);
    const Eigen::Vector3d braking = gravity_reaction + R_world_imu.transpose() * Eigen::Vector3d(-3.0, 0, 0);
    for (int i = 0; i < 300; ++i)
      ASSERT_FALSE(w.add(0.01 * i, Eigen::Vector3d(0, 0, 0.2), braking, std::nullopt, Eigen::Matrix3d::Identity()));
    EXPECT_NE(w.status().find("turning"), std::string::npos) << w.status();
  }
  {
    ImuWarmup w;
    w.configure(50, 0.005, 0.2);
    const Eigen::Vector3d hard_braking = gravity_reaction + R_world_imu.transpose() * Eigen::Vector3d(-4.0, 0, 0);
    for (int i = 0; i < 300; ++i)
      ASSERT_FALSE(
        w.add(0.01 * i, Eigen::Vector3d(0, 0, 0.01), hard_braking, std::nullopt, Eigen::Matrix3d::Identity()));
    EXPECT_NE(w.status().find("accelerating"), std::string::npos) << w.status();
  }
  // Cruising straight with vibration above the stillness threshold: accelerometer estimate after the wait
  ImuWarmup w;
  w.configure(50, 0.005, 0.2);
  int done_at = -1;
  for (int i = 0; i < 300 && done_at < 0; ++i) {
    if (w.add(
          0.01 * i, Eigen::Vector3d(0.01, -0.01, 0.02), gravity_reaction, std::nullopt, Eigen::Matrix3d::Identity()))
    {
      done_at = i;
    }
  }
  EXPECT_NEAR(done_at, 69, 1);  // full at 49 (t 0.49), + 0.2 s
  EXPECT_TRUE(w.moving());
  EXPECT_EQ(w.source(), ImuWarmup::Source::kAccelerometer);
  EXPECT_NEAR(w.orientation().roll(), roll, 1e-9);
  EXPECT_NEAR(w.orientation().pitch(), pitch, 1e-9);
}

TEST(ImuWarmup, StillWindowIsPreferredAndNegativeWaitNeverEstimatesMoving)
{
  // A vehicle that stops within max_still_wait still gets the still (window-mean) estimate
  ImuWarmup w;
  w.configure(20, 0.005, 1.0);
  const auto q = Eigen::Quaterniond(gtsam::Rot3::Roll(0.05).matrix());
  int done_at = -1;
  for (int i = 0; i < 200 && done_at < 0; ++i) {
    const double rate = i < 40 ? 0.3 : 0.0;
    if (w.add(0.01 * i, Eigen::Vector3d(0, 0, rate), Eigen::Vector3d::Zero(), q, Eigen::Matrix3d::Identity()))
      done_at = i;
  }
  EXPECT_EQ(done_at, 59);
  EXPECT_FALSE(w.moving());
  // max_still_wait < 0: wait for stillness
  ImuWarmup never;
  never.configure(20, 0.005, -1.0);
  for (int i = 0; i < 2000; ++i) {
    ASSERT_FALSE(
      never.add(0.01 * i, Eigen::Vector3d(0, 0, 0.3), Eigen::Vector3d::Zero(), q, Eigen::Matrix3d::Identity()));
  }
}

// ---- Graph-correction hand-over ----

TEST(LeftCorrection, ReanchorsALaterScanWithItsKeyframe)
{
  using gtsam::Point3;
  using gtsam::Pose3;
  using gtsam::Rot3;
  // Keyframe K, a later scan S = K * D, and an optimization that moves K by C in K's own frame
  const Pose3 K(Rot3::Yaw(0.4), Point3(10.0, 5.0, 0.0));
  const Pose3 D(Rot3::Yaw(20.0 * M_PI / 180.0), Point3(4.0, 0.3, 0.0));
  const Pose3 C(Rot3::Yaw(3.0 * M_PI / 180.0), Point3(1.5, -0.8, 0.0));
  const Pose3 S = K * D;
  const Pose3 K_new = K * C;

  const Pose3 L = eidos::liso::leftCorrection(K, K_new);
  const Pose3 S_new = L * S;
  // The scan keeps its pose relative to the keyframe
  EXPECT_TRUE(S_new.equals(K_new * D, 1e-9));
  // The same scan matched again against the corrected submap gives a zero odometry step
  EXPECT_TRUE(S_new.between(K_new * D).equals(Pose3(), 1e-9));
  // The right-composed correction would be off by decimetres here
  EXPECT_GT((S.compose(C).translation() - (K_new * D).translation()).norm(), 0.3);
}

TEST(LeftCorrection, ComposesAcrossTwoOptimizations)
{
  using gtsam::Point3;
  using gtsam::Pose3;
  using gtsam::Rot3;
  const Pose3 K(Rot3::Ypr(0.1, 0.02, -0.01), Point3(1.0, 2.0, 0.5));
  const Pose3 K1 = Pose3(Rot3::Yaw(0.05), Point3(0.3, -0.2, 0.0)) * K;
  const Pose3 K2 = Pose3(Rot3::Yaw(-0.02), Point3(-0.1, 0.4, 0.1)) * K1;
  const Pose3 S = K * Pose3(Rot3::Yaw(0.3), Point3(2.0, 0.0, 0.0));
  // Pending corrections accumulate as L2 * L1
  const Pose3 pending = eidos::liso::leftCorrection(K1, K2) * eidos::liso::leftCorrection(K, K1);
  EXPECT_TRUE((pending * S).equals(K2 * K.between(S), 1e-9));
}

// ---- Gyro integration by stamp ----

using eidos::liso::ImuSample;
using eidos::liso::integrateGyro;

std::deque<ImuSample> gyroSamples(double t0, double t1, double rate_hz, const Eigen::Vector3d & omega)
{
  std::deque<ImuSample> out;
  for (int i = 0;; ++i) {
    const double t = t0 + i / rate_hz;
    if (t > t1 + 1e-12) break;
    out.push_back({t, omega});
  }
  return out;
}

TEST(IntegrateGyro, ConstantRateOverAnyInterval)
{
  const Eigen::Vector3d omega(0.1, -0.2, 0.5);
  const auto samples = gyroSamples(0.0, 2.0, 100.0, omega);
  // Interval boundaries between samples, and a tail past the newest sample (held for max_gap)
  for (const auto & [t0, t1] : std::vector<std::pair<double, double>>{{0.333, 1.271}, {1.0, 1.0001}, {1.9, 2.08}}) {
    const gtsam::Rot3 R = integrateGyro(samples, t0, t1, 0.2);
    EXPECT_TRUE(R.equals(gtsam::Rot3::Expmap(omega * (t1 - t0)), 1e-9)) << t0 << " " << t1;
  }
  EXPECT_TRUE(integrateGyro(samples, 1.0, 0.5, 0.2).equals(gtsam::Rot3(), 1e-12));
}

TEST(IntegrateGyro, GapsAndStaleTailCountAsZeroRate)
{
  auto samples = gyroSamples(0.0, 2.0, 100.0, Eigen::Vector3d(0, 0, 1.0));
  // Drop 0.5 s of samples: the first one after the gap covers 0.5 s > max_gap, so it is not used
  samples.erase(
    std::remove_if(
      samples.begin(), samples.end(), [](const ImuSample & s) { return s.t > 0.5 + 1e-9 && s.t < 1.0 - 1e-9; }),
    samples.end());
  EXPECT_NEAR(integrateGyro(samples, 0.2, 1.3, 0.2).yaw(), 1.1 - 0.5, 1e-9);
  // Past the newest sample (2.0) the rate is held for 0.2 s only
  EXPECT_NEAR(integrateGyro(samples, 1.8, 3.0, 0.2).yaw(), 0.2 + 0.2, 1e-9);
}

TEST(IntegrateGyro, DoesNotDependOnWhenSamplesArrived)
{
  // The rotation over (t_last_match, t_scan] only depends on the buffered stamps: integrating a scan
  // interval with samples that arrived early (a longer buffer) or late (buffer ends at the scan) gives
  // the same result, unlike accumulating per callback.
  const Eigen::Vector3d omega(0, 0, 2.0);
  const auto late = gyroSamples(0.0, 1.05, 200.0, omega);
  const auto early = gyroSamples(0.0, 1.5, 200.0, omega);
  const gtsam::Rot3 a = integrateGyro(late, 0.95, 1.05, 0.1);
  const gtsam::Rot3 b = integrateGyro(early, 0.95, 1.05, 0.1);
  EXPECT_TRUE(a.equals(b, 1e-12));
  EXPECT_NEAR(a.yaw(), 0.2, 1e-9);
}

TEST(IntegrateGyro, FallbackRateFillsUncoveredTimeAndReportsIt)
{
  const Eigen::Vector3d omega(0, 0, -0.44);  // -25 deg/s
  auto samples = gyroSamples(0.0, 2.0, 100.0, omega);
  samples.erase(
    std::remove_if(
      samples.begin(), samples.end(), [](const ImuSample & s) { return s.t > 0.5 + 1e-9 && s.t < 1.0 - 1e-9; }),
    samples.end());
  double uncovered = -1.0;
  const auto yaw = [&](const std::deque<ImuSample> & in, double t0, double t1, const Eigen::Vector3d * fallback) {
    uncovered = eidos::liso::integrateMotion(in, t0, t1, 0.2, Eigen::Vector3d::Zero(), fallback).uncovered;
    return integrateGyro(in, t0, t1, 0.2, fallback).yaw();
  };
  // Without a fallback the gap is zero rate, and reported
  EXPECT_NEAR(yaw(samples, 0.2, 1.3, nullptr), -0.44 * (1.1 - 0.5), 1e-9);
  EXPECT_NEAR(uncovered, 0.5, 1e-9);
  // With the matched angular velocity the turn continues through the gap
  EXPECT_NEAR(yaw(samples, 0.2, 1.3, &omega), -0.44 * 1.1, 1e-9);
  EXPECT_NEAR(uncovered, 0.5, 1e-9);
  // Past the newest sample: held for max_gap, then the fallback
  EXPECT_NEAR(yaw(samples, 1.8, 3.0, &omega), -0.44 * 1.2, 1e-9);
  EXPECT_NEAR(uncovered, 0.8, 1e-9);
  // No samples at all (IMU silent since start): all of it
  EXPECT_NEAR(yaw({}, 5.0, 5.5, &omega), -0.44 * 0.5, 1e-9);
  EXPECT_NEAR(uncovered, 0.5, 1e-9);
  // Fully covered: nothing uncovered
  yaw(samples, 1.2, 1.9, &omega);
  EXPECT_NEAR(uncovered, 0.0, 1e-12);
}

TEST(OdometryMotion, ScanJustAfterTheNewestSampleIsExtrapolated)
{
  // 50 Hz wheel odometry at 3 m/s while turning at 0.5 rad/s; the scan is stamped 2 ms after the newest sample
  eidos::OdometryBuffer odom(0.5, 60.0);
  const auto at = [](double t) {
    return gtsam::Pose3(
      gtsam::Rot3::Yaw(0.5 * t), gtsam::Point3(6.0 * std::sin(0.5 * t), 6.0 * (1.0 - std::cos(0.5 * t)), 0.0));
  };
  for (int i = 0; i <= 100; ++i) odom.push(0.02 * i, at(0.02 * i));
  gtsam::Pose3 rel;
  const double t0 = 1.503, t1 = 2.002;
  ASSERT_EQ(odom.relative(t0, t1, rel), eidos::OdometryBuffer::Status::kNotYetCovered);
  ASSERT_EQ(eidos::liso::odometryMotion(odom, t0, t1, 0.1, 0.1, rel), eidos::OdometryBuffer::Status::kOk);
  const gtsam::Pose3 truth = at(t0).between(at(t1));
  EXPECT_LT((rel.translation() - truth.translation()).norm(), 1e-3);
  EXPECT_LT(gtsam::Rot3::Logmap(rel.rotation().between(truth.rotation())).norm(), 1e-3);
  // Inside the buffer: the same as relative()
  gtsam::Pose3 plain;
  ASSERT_EQ(odom.relative(0.5, 1.5, plain), eidos::OdometryBuffer::Status::kOk);
  ASSERT_EQ(eidos::liso::odometryMotion(odom, 0.5, 1.5, 0.1, 0.1, rel), eidos::OdometryBuffer::Status::kOk);
  EXPECT_TRUE(rel.equals(plain, 1e-12));
  // Too far past the newest sample, or an interval that starts after it: not covered
  EXPECT_EQ(eidos::liso::odometryMotion(odom, t0, 2.2, 0.1, 0.1, rel), eidos::OdometryBuffer::Status::kNotYetCovered);
  EXPECT_EQ(
    eidos::liso::odometryMotion(odom, 2.001, 2.05, 0.1, 0.1, rel), eidos::OdometryBuffer::Status::kNotYetCovered);
}

TEST(Levelled, MapToOdomIsYawAndTranslationOnly)
{
  const gtsam::Pose3 pose(gtsam::Rot3::RzRyRx(0.05, -0.08, 2.3), gtsam::Point3(120.0, -40.0, 3.0));
  const gtsam::Pose3 odom = eidos::liso::levelled(pose);
  EXPECT_NEAR(odom.translation().norm(), 0.0, 1e-12);
  EXPECT_NEAR(odom.rotation().roll(), 0.05, 1e-12);
  EXPECT_NEAR(odom.rotation().pitch(), -0.08, 1e-12);
  EXPECT_NEAR(odom.rotation().yaw(), 0.0, 1e-12);
  const gtsam::Pose3 map_to_odom = pose * odom.inverse();
  EXPECT_NEAR(map_to_odom.rotation().roll(), 0.0, 1e-12);
  EXPECT_NEAR(map_to_odom.rotation().pitch(), 0.0, 1e-12);
  EXPECT_NEAR(map_to_odom.rotation().yaw(), 2.3, 1e-12);
}

// ---- Constant-velocity prediction ----

TEST(ConstantVelocity, BodyVelocityInvertsTheMotionModel)
{
  const gtsam::Pose3 from(gtsam::Rot3::Ypr(0.3, 0.05, -0.02), gtsam::Point3(5.0, -2.0, 0.3));
  const Eigen::Vector3d v(12.0, 0.4, -0.1);
  const gtsam::Rot3 turn = gtsam::Rot3::Expmap(Eigen::Vector3d(0.0, 0.01, 0.3) * 0.1);
  const gtsam::Pose3 motion = eidos::liso::constantVelocityMotion(turn, v, 0.1);
  EXPECT_TRUE(motion.rotation().equals(turn, 1e-12));
  const Eigen::Vector3d v_back = eidos::liso::bodyVelocity(from, from * motion, 0.1);
  EXPECT_NEAR((v_back - v).norm(), 0.0, 1e-9);
  // Straight line: plain v * dt
  const gtsam::Pose3 straight = eidos::liso::constantVelocityMotion(gtsam::Rot3(), v, 0.25);
  EXPECT_NEAR((straight.translation() - v * 0.25).norm(), 0.0, 1e-12);
}

// ---- Velocity for the guess ----

gtsam::Pose3 atX(double x)
{
  return gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0.0, 0.0));
}

TEST(VelocityFilter, NotMeasuredFromAnUnmatchedStartPose)
{
  // Localization at 40 Hz: the session starts at a seed 0.3 m ahead of the vehicle, which stands still.
  // seed -> first match would be -12 m/s, taken whole, and the guesses would run away with it.
  eidos::liso::VelocityFilter filter(0.25, 1e-3);
  filter.reset();
  EXPECT_FALSE(filter.matched(atX(0.3), atX(0.0), 0.025, 2.0));
  EXPECT_FALSE(filter.hasVelocity());
  EXPECT_TRUE(filter.matched(atX(0.0), atX(0.0), 0.025, 2.0));
  ASSERT_TRUE(filter.hasVelocity());
  EXPECT_NEAR(filter.velocity().norm(), 0.0, 1e-12);
}

TEST(VelocityFilter, FirstMatchedPairIsTakenWholeLaterOnesFiltered)
{
  eidos::liso::VelocityFilter filter(0.25, 1e-3);
  filter.reset();
  filter.matched(atX(0.0), atX(0.0), 0.1, 2.0);  // from the start pose: reference only
  EXPECT_TRUE(filter.matched(atX(0.0), atX(1.0), 0.1, 2.0));
  EXPECT_NEAR(filter.velocity().x(), 10.0, 1e-9);
  EXPECT_TRUE(filter.matched(atX(1.0), atX(2.2), 0.1, 2.0));  // 12 m/s, low-pass with tau 0.25 s
  EXPECT_NEAR(filter.velocity().x(), 10.0 + (1.0 - std::exp(-0.4)) * 2.0, 1e-9);
}

TEST(VelocityFilter, ReacquiredPredictionIsNotAMeasurement)
{
  eidos::liso::VelocityFilter filter(0.25, 1e-3);
  filter.reset();
  filter.matched(atX(0.0), atX(0.0), 0.1, 2.0);
  filter.matched(atX(0.0), atX(1.0), 0.1, 2.0);  // 10 m/s
  filter.placed(filter.velocity());  // re-acquired at a predicted pose
  EXPECT_TRUE(filter.hasVelocity());
  EXPECT_FALSE(filter.measured());
  EXPECT_FALSE(filter.matched(atX(3.0), atX(1.5), 0.1, 2.0));  // prediction -> match: not a velocity
  EXPECT_NEAR(filter.velocity().x(), 10.0, 1e-9);
  EXPECT_TRUE(filter.matched(atX(1.5), atX(2.5), 0.1, 2.0));
  EXPECT_NEAR(filter.velocity().x(), 10.0, 1e-9);
}

TEST(VelocityFilter, ImplausibleStepIsNotUsed)
{
  // A first matched pair 3 m apart in 0.1 s: farther from the (standing-still) guess than the 2 m GICP
  // can reach, so a false match, not a velocity
  eidos::liso::VelocityFilter filter(0.25, 1e-3);
  filter.reset();
  filter.matched(atX(0.0), atX(0.0), 0.1, 2.0);
  EXPECT_FALSE(filter.matched(atX(0.0), atX(3.0), 0.1, 2.0));
  EXPECT_FALSE(filter.hasVelocity());
  EXPECT_TRUE(filter.matched(atX(3.0), atX(3.1), 0.1, 2.0));
  EXPECT_NEAR(filter.velocity().x(), 1.0, 1e-9);
  // Too short an interval does not update it
  EXPECT_FALSE(filter.matched(atX(3.1), atX(3.2), 1e-4, 2.0));
}

// Started at 25 m/s without a hand-off velocity, every matched pair is 2.5 m apart at 10 Hz, beyond the 2 m gate
// around standing still: two pairs that agree are the velocity.
TEST(VelocityFilter, StartedAtSpeedTheSecondAgreeingPairIsTheVelocity)
{
  eidos::liso::VelocityFilter filter(0.25, 1e-3);
  filter.reset();
  filter.matched(atX(0.0), atX(0.0), 0.1, 2.0);
  EXPECT_FALSE(filter.matched(atX(0.0), atX(2.5), 0.1, 2.0));
  EXPECT_TRUE(filter.matched(atX(2.5), atX(5.1), 0.1, 2.0));
  EXPECT_TRUE(filter.measured());
  EXPECT_NEAR(filter.velocity().x(), 26.0, 1e-9);
  // From then on the gate is around the velocity
  EXPECT_FALSE(filter.matched(atX(5.1), atX(5.2), 0.1, 2.0));
  EXPECT_NEAR(filter.velocity().x(), 26.0, 1e-9);

  // Two false matches that do not agree, or faster than any vehicle, are no velocity
  filter.reset();
  filter.matched(atX(0.0), atX(0.0), 0.1, 2.0);
  EXPECT_FALSE(filter.matched(atX(0.0), atX(3.0), 0.1, 2.0));
  EXPECT_FALSE(filter.matched(atX(3.0), atX(0.5), 0.1, 2.0));
  filter.reset();
  filter.matched(atX(0.0), atX(0.0), 0.1, 2.0);
  EXPECT_FALSE(filter.matched(atX(0.0), atX(5.0), 0.1, 2.0));
  EXPECT_FALSE(filter.matched(atX(5.0), atX(10.0), 0.1, 2.0));
  EXPECT_FALSE(filter.hasVelocity());
}

TEST(VelocityFilter, AngularVelocityCarriesATurnThroughAnImuDropout)
{
  // The IMU stops while the car turns at -25 deg/s and 4.6 m/s; scans are matched every 0.1 s, then one arrives 0.5 s
  // later (a processing stall). The guess built from the matched angular velocity is within a degree of the truth;
  // with no rotation it would be 12.5 deg off.
  const double w_true = -25.0 * M_PI / 180.0;
  const Eigen::Vector3d v_true(4.6, 0.0, 0.0);
  eidos::liso::VelocityFilter filter(0.25, 1e-3);
  filter.reset();
  gtsam::Pose3 pose(gtsam::Rot3::Yaw(0.3), gtsam::Point3(100.0, 20.0, 1.0));
  filter.matched(pose, pose, 0.1, 2.0);  // reference
  for (int i = 0; i < 10; ++i) {
    const gtsam::Pose3 next = pose * eidos::liso::constantVelocityMotion(gtsam::Rot3::Yaw(w_true * 0.1), v_true, 0.1);
    ASSERT_TRUE(filter.matched(pose, next, 0.1, 2.0));
    pose = next;
  }
  EXPECT_NEAR(filter.angularVelocity().z(), w_true, 1e-6);
  const Eigen::Vector3d w = filter.angularVelocity();
  const gtsam::Rot3 predicted = integrateGyro({}, 0.0, 0.5, 0.2, &w);
  EXPECT_NEAR(predicted.yaw(), w_true * 0.5, 1e-3);
  const gtsam::Pose3 truth = pose * eidos::liso::constantVelocityMotion(gtsam::Rot3::Yaw(w_true * 0.5), v_true, 0.5);
  const gtsam::Pose3 guess = pose * eidos::liso::constantVelocityMotion(predicted, filter.velocity(), 0.5);
  EXPECT_LT((guess.translation() - truth.translation()).norm(), 0.01);
  EXPECT_LT(std::abs(gtsam::Rot3::Logmap(guess.rotation().between(truth.rotation())).z()), 1.0 * M_PI / 180.0);
  // reset() clears it
  filter.reset();
  EXPECT_NEAR(filter.angularVelocity().norm(), 0.0, 1e-12);
}

// ---- Tracking lost ----

TEST(TrackingMonitor, LostAfterTimeoutWithoutAMatch)
{
  eidos::liso::TrackingMonitor monitor;
  monitor.configure(2.0);
  monitor.reset(100.0);  // node time; the LiDAR clock below is unrelated to it
  EXPECT_FALSE(monitor.lost(100.0));
  monitor.scanReceived(50.0, 100.0);
  monitor.scanFailed(true);  // no submap
  monitor.scanReceived(51.0, 101.0);
  monitor.scanFailed(false);
  EXPECT_FALSE(monitor.lost(101.0));
  monitor.scanReceived(52.0, 102.0);
  monitor.scanFailed(false);
  const auto reason = monitor.lost(102.0);
  ASSERT_TRUE(reason.has_value());
  EXPECT_NE(reason->find("no scan matched for 2.0 s"), std::string::npos) << *reason;
  EXPECT_NE(reason->find("2 failed to match, 1 without a submap"), std::string::npos) << *reason;
  // Recovering is allowed
  monitor.scanReceived(52.1, 102.1);
  monitor.scanMatched(52.1);
  EXPECT_FALSE(monitor.lost(102.1));
  monitor.scanReceived(54.0, 104.0);
  monitor.scanFailed(false);
  EXPECT_FALSE(monitor.lost(104.0));
  monitor.scanReceived(54.2, 104.2);
  EXPECT_TRUE(monitor.lost(104.2).has_value());
}

TEST(TrackingMonitor, LostWhenScansStopArriving)
{
  eidos::liso::TrackingMonitor monitor;
  monitor.configure(2.0);
  monitor.reset(10.0);
  EXPECT_FALSE(monitor.lost(11.9));
  const auto never_any = monitor.lost(12.0);
  ASSERT_TRUE(never_any.has_value());
  EXPECT_NE(never_any->find("no LiDAR scan for 2.0 s"), std::string::npos) << *never_any;
  monitor.scanReceived(1e9, 12.5);
  monitor.scanMatched(1e9);
  EXPECT_FALSE(monitor.lost(14.4));
  EXPECT_TRUE(monitor.lost(14.5).has_value());
}

TEST(TrackingMonitor, DisabledOrClockJumpBack)
{
  eidos::liso::TrackingMonitor off;
  off.configure(0.0);
  off.reset(0.0);
  EXPECT_FALSE(off.lost(1000.0));

  eidos::liso::TrackingMonitor monitor;
  monitor.configure(2.0);
  monitor.reset(0.0);
  monitor.scanReceived(1000.0, 0.0);
  monitor.scanMatched(1000.0);
  monitor.scanReceived(5.0, 0.1);  // bag restarted: the time since the match restarts too
  monitor.scanFailed(false);
  monitor.scanReceived(6.0, 1.1);
  EXPECT_FALSE(monitor.lost(1.1));
  monitor.scanReceived(7.0, 2.1);
  EXPECT_TRUE(monitor.lost(2.1).has_value());
}

// ---- Match information / degeneracy ----

using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector6 = Eigen::Matrix<double, 6, 1>;

TEST(AnalyzeMatch, LoosensOnlyTheUnconstrainedTranslationAxis)
{
  const double n = 2000.0;  // inliers
  Vector6 lambda;
  lambda << 1000 * n, 1000 * n, 1000 * n, 0.5 * n, 500 * n, 500 * n;  // corridor along body x
  // Couple translation into rotation: H_tt alone looks well constrained in x, only the Schur
  // complement (rotation marginalized out) shows the corridor
  Matrix6 T = Matrix6::Identity();
  T.topRightCorner<3, 3>() << 0, 0, 0, 0, 0, 0, 0.3, 0, 0;
  const Matrix6 H = T.transpose() * lambda.asDiagonal() * T;
  ASSERT_GT(H(3, 3) / n, 10.0);

  Vector6 base;
  base << 1e-6, 1e-6, 1e-3, 0.01, 0.01, 0.005;
  const auto info = eidos::liso::analyzeMatch(H, static_cast<std::size_t>(n), base, 1.0, 2.0);
  EXPECT_EQ(info.degenerate_axes, 1);
  EXPECT_NEAR(info.min_information, 0.5, 1e-6);
  EXPECT_NEAR(std::abs(info.min_direction.x()), 1.0, 1e-6);
  EXPECT_NEAR(info.covariance(3, 3), 0.01 + 4.0, 1e-6);
  EXPECT_NEAR(info.covariance(4, 4), 0.01, 1e-9);
  EXPECT_NEAR(info.covariance(5, 5), 0.005, 1e-9);
  EXPECT_NEAR(info.covariance(2, 2), 1e-3, 1e-12);
  EXPECT_NEAR(info.covariance(3, 4), 0.0, 1e-6);
}

TEST(AnalyzeMatch, WellConstrainedOrDisabledKeepsTheBaseCovariance)
{
  Vector6 lambda;
  lambda << 5e6, 5e6, 5e6, 3e4, 2e4, 1e6;
  Vector6 base;
  base << 1e-6, 1e-6, 1e-3, 0.01, 0.01, 0.005;
  const Matrix6 base_cov = base.asDiagonal();
  auto info = eidos::liso::analyzeMatch(lambda.asDiagonal(), 10000, base, 1.0, 1.0);
  EXPECT_EQ(info.degenerate_axes, 0);
  EXPECT_TRUE(info.covariance.isApprox(base_cov, 0.0));

  lambda(3) = 100.0;  // degenerate, but the check is off
  info = eidos::liso::analyzeMatch(lambda.asDiagonal(), 10000, base, 0.0, 1.0);
  EXPECT_EQ(info.degenerate_axes, 0);
  EXPECT_NEAR(info.min_information, 0.01, 1e-12);
  EXPECT_TRUE(info.covariance.isApprox(base_cov, 0.0));
}

// ---- Hand-off velocity ----

TEST(VelocityFilter, HandoffSeedMovesTheGuessUntilTheFirstMatchedPairReplacesIt)
{
  // Localization hand-off at 13 m/s: the seed comes from two consecutive scans, the session's start pose is
  // not a match, and the first matched pair replaces the seed whole (not filtered towards it)
  eidos::liso::VelocityFilter filter(0.25, 1e-3);
  filter.reset();
  filter.seed(Eigen::Vector3d(12.5, 0.1, 0.0), Eigen::Vector3d(0.0, 0.0, 0.02));
  ASSERT_TRUE(filter.hasVelocity());
  EXPECT_FALSE(filter.measured());
  EXPECT_NEAR(filter.velocity().x(), 12.5, 1e-12);
  EXPECT_FALSE(filter.matched(atX(0.4), atX(2.0), 0.15, 2.0));  // seed pose -> first match: reference only
  EXPECT_NEAR(filter.velocity().x(), 12.5, 1e-12);
  EXPECT_TRUE(filter.matched(atX(2.0), atX(2.65), 0.05, 2.0));
  EXPECT_TRUE(filter.measured());
  EXPECT_NEAR(filter.velocity().x(), 13.0, 1e-9);
  EXPECT_NEAR(filter.velocity().y(), 0.0, 1e-9);
  filter.reset();
  EXPECT_FALSE(filter.hasVelocity());
  EXPECT_FALSE(filter.measured());
}

// 0.25 m of match noise over 5 ms is 50 m/s, and no pair shows more than a vehicle drives.
TEST(PairVelocity, OnlyAPlausiblePairIsAHandoffVelocity)
{
  using eidos::liso::usableHandoff;
  EXPECT_TRUE(usableHandoff(0.05, 13.0));
  EXPECT_TRUE(usableHandoff(0.1, 35.0));
  EXPECT_FALSE(usableHandoff(0.005, 13.0));
  EXPECT_FALSE(usableHandoff(0.05, 50.0));
  EXPECT_FALSE(usableHandoff(0.05, std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(usableHandoff(0.05, 0.3));
  EXPECT_FALSE(usableHandoff(0.3, 13.0));
}

/// Street-like 3D scene: two building fronts with recesses, poles and a ground patch, seen from (x, y, yaw).
small_gicp::PointCloud::Ptr streetSeenFrom(double x, double y, double yaw)
{
  const Eigen::Isometry3d world_T_body =
    Eigen::Translation3d(x, y, 0.0) * Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ());
  const Eigen::Isometry3d body_T_world = world_T_body.inverse();
  auto cloud = std::make_shared<small_gicp::PointCloud>();
  auto add = [&](double px, double py, double pz) {
    const Eigen::Vector3d p = body_T_world * Eigen::Vector3d(px, py, pz);
    cloud->points.emplace_back(p.x(), p.y(), p.z(), 1.0);
  };
  for (double px = -40.0; px <= 40.0; px += 0.2) {
    // Fronts at y = +-8 with 1 m deep recesses every 7 m (structure along the road)
    const double recess = std::fmod(std::abs(px), 7.0) < 2.0 ? 1.0 : 0.0;
    for (double pz = 0.0; pz <= 4.0; pz += 0.25) {
      add(px, 8.0 + recess, pz);
      add(px, -8.0 - recess, pz);
    }
    for (double py = -7.8; py <= 7.8; py += 0.6) add(px, py, -1.8 + 0.01 * std::sin(px));
  }
  // The recesses' side walls
  for (double px = -42.0; px <= 42.0; px += 7.0) {
    for (double edge : {px, px + 2.0}) {
      for (double d = 0.0; d <= 1.0; d += 0.2) {
        for (double pz = 0.0; pz <= 4.0; pz += 0.25) {
          add(edge, 8.0 + d, pz);
          add(-edge, -8.0 - d, pz);
        }
      }
    }
  }
  for (double px = -35.0; px <= 35.0; px += 9.0) {
    for (double pz = -1.8; pz <= 3.0; pz += 0.1) {
      for (double a = 0.0; a < 2.0 * M_PI; a += M_PI / 6.0) add(px + 0.15 * std::cos(a), 6.0 + 0.15 * std::sin(a), pz);
    }
  }
  return cloud;
}

TEST(PairVelocity, TwoConsecutiveScansOfAMovingVehicleGiveItsVelocity)
{
  // 13 m/s with a slight turn, scans 50 ms apart: registered from standing still turned by the gyro, as
  // seedHandoffVelocity does, the pair recovers the velocity
  const double dt = 0.05;
  const double yaw_rate = 0.2;
  auto [target, target_tree] = eidos::preprocessPoints(*streetSeenFrom(0.0, 0.0, 0.0), 0.5, 10, 2, false);
  const double yaw = yaw_rate * dt;
  const gtsam::Pose3 truth =
    eidos::liso::constantVelocityMotion(gtsam::Rot3::Yaw(yaw), Eigen::Vector3d(13.0, 0.0, 0.0), dt);
  auto [source, source_tree] = eidos::preprocessPoints(*streetSeenFrom(truth.x(), truth.y(), yaw), 0.5, 10, 2, false);
  small_gicp::RegistrationSetting setting;
  setting.type = small_gicp::RegistrationSetting::GICP;
  setting.max_correspondence_distance = 2.0;
  setting.max_iterations = 20;
  setting.num_threads = 2;
  const Eigen::Isometry3d guess(gtsam::Pose3(gtsam::Rot3::Yaw(yaw), gtsam::Point3(0, 0, 0)).matrix());
  const auto result = small_gicp::align(*target, *source, *target_tree, guess, setting);
  ASSERT_TRUE(result.converged);
  const auto info = eidos::liso::analyzeMatch(result.H, result.num_inliers, Vector6::Zero(), 1.0, 1.0);
  EXPECT_EQ(info.degenerate_axes, 0);
  const gtsam::Pose3 moved(
    gtsam::Rot3(result.T_target_source.rotation()), gtsam::Point3(result.T_target_source.translation()));
  const auto pair = eidos::liso::pairVelocity(moved, dt);
  // One pair of 0.5 m voxel clouds resolves the shift to a few cm (0.5 m/s over 50 ms): at a 0.2 s hand-off
  // age that is 0.1 m of guess, against 2.6 m without the velocity
  EXPECT_NEAR(pair.velocity.x(), 13.0, 0.6);
  EXPECT_NEAR(pair.velocity.y(), 0.0, 0.6);
  EXPECT_NEAR(pair.angular_velocity.z(), yaw_rate, 0.05);
  // No interval: nothing
  EXPECT_NEAR(eidos::liso::pairVelocity(moved, 0.0).velocity.norm(), 0.0, 1e-12);
}

// ---- Published twist ----

TEST(ScanTwist, ArcGivesTheBodyVelocityWithoutTheChordsLateralTerm)
{
  // 10 m/s on a 30 m radius, scans 0.1 s apart
  const double v = 10.0;
  const double w = v / 30.0;
  const double dt = 0.1;
  const double a = w * dt;
  const gtsam::Pose3 delta(gtsam::Rot3::Yaw(a), gtsam::Point3(30.0 * std::sin(a), 30.0 * (1.0 - std::cos(a)), 0.0));
  // The chord over dt in the previous frame: ~v * w * dt / 2 sideways
  EXPECT_NEAR(delta.translation().y() / dt, v * w * dt / 2.0, 0.01);
  const auto scan_twist = [](const gtsam::Pose3 & d, double interval) {
    return eidos::liso::scanTwist(d, interval, eidos::liso::kMinTwistDt, eidos::liso::kMaxTwistDt);
  };
  const auto twist = scan_twist(delta, dt);
  ASSERT_TRUE(twist.has_value());
  EXPECT_NEAR((*twist)(2), w, 1e-9);  // yaw rate
  EXPECT_NEAR((*twist)(3), v, 1e-9);
  EXPECT_NEAR((*twist)(4), 0.0, 1e-9);
  EXPECT_NEAR((*twist)(5), 0.0, 1e-9);
  // After a gap or over a tiny interval: unset
  EXPECT_FALSE(scan_twist(delta, 0.53).has_value());
  EXPECT_FALSE(scan_twist(delta, 0.009).has_value());
  EXPECT_FALSE(eidos::liso::scanTwist(delta, 0.0, 0.0, 0.3).has_value());
  // Six and ten periods of a 20 Hz LiDAR with jitter
  EXPECT_TRUE(scan_twist(delta, 0.3025).has_value());
  EXPECT_TRUE(scan_twist(delta, 0.504).has_value());
}

// ---- Per-point times from the azimuth ----

/// Organized sweep like a VLP-32C's at 1200 rpm: `firings` firings in time order, 32 lasers each a few degrees apart
/// in azimuth, turning by `turns` from `start` in the given direction. Returns the LiDAR-frame points in firing order
/// (some dropped like NaN returns) and each point's true offset from the sweep's end.
std::pair<std::vector<Eigen::Vector4d>, std::vector<double>> sweep(
  int firings, double turns, double start, bool clockwise, double period)
{
  std::vector<Eigen::Vector4d> points;
  std::vector<double> offsets;
  const double sign = clockwise ? -1.0 : 1.0;
  for (int f = 0; f < firings; ++f) {
    const double progress = static_cast<double>(f) / (firings - 1);  // 0 at the first firing, 1 at the last
    const double az = start + sign * progress * turns * 2.0 * M_PI;
    const double t = -(1.0 - progress) * turns * period;
    for (int l = 0; l < 32; ++l) {
      if ((f * 7 + l * 3) % 11 == 0) continue;  // no return
      const double laser_az = az + (l % 4 - 1.5) * 2.8 * M_PI / 180.0;
      const double range = 5.0 + 20.0 * ((f + l) % 13) / 13.0;
      const double z = (l - 16) * 0.05 * range;
      points.emplace_back(range * std::cos(laser_az), range * std::sin(laser_az), z, 1.0);
      offsets.push_back(t);
    }
  }
  return {points, offsets};
}

TEST(AzimuthTimes, ClockwiseSweepEndingAtTheStamp)
{
  const double period = 0.05;
  auto [points, truth] = sweep(912, 1.02, 2.9, true, period);
  // Points on the axis take their neighbour's time
  const double neighbour = truth[4999];
  points.insert(points.begin() + 5000, Eigen::Vector4d(0.01, -0.02, 3.0, 1.0));
  truth.insert(truth.begin() + 5000, neighbour);
  std::vector<double> times;
  std::string why;
  double swept = 0.0;
  ASSERT_TRUE(eidos::liso::azimuthTimes(points, period, eidos::liso::Rotation::kAuto, true, times, why, &swept)) << why;
  ASSERT_EQ(times.size(), points.size());
  EXPECT_NEAR(swept, -1.02 * 2.0 * M_PI, 0.15);
  double worst = 0.0;
  double hi = -1.0;
  double lo = 1.0;
  for (size_t i = 0; i < times.size(); ++i) {
    worst = std::max(worst, std::abs(times[i] - truth[i]));
    hi = std::max(hi, times[i]);
    lo = std::min(lo, times[i]);
  }
  // Within the lasers' azimuth spread (+-4.2 deg = +-0.6 ms at 50 ms per turn)
  EXPECT_LT(worst, 1.2e-3);
  EXPECT_LE(hi, 0.0);  // nothing after the stamp
  EXPECT_NEAR(lo, -1.02 * period, 1.5e-3);
  // Direction set explicitly: the same; set the other way: refused
  std::vector<double> again;
  EXPECT_TRUE(eidos::liso::azimuthTimes(points, period, eidos::liso::Rotation::kClockwise, true, again, why));
  EXPECT_EQ(again, times);
  EXPECT_FALSE(eidos::liso::azimuthTimes(points, period, eidos::liso::Rotation::kCounterClockwise, true, again, why));
  EXPECT_NE(why.find("clockwise"), std::string::npos);
  // Resolved as offsets, the deskew path's newest point is the stamp
  eidos::liso::SweepTimes sweep_times;
  ASSERT_TRUE(eidos::liso::resolveSweepTimes(times, 1000.0, 1.0, sweep_times, why)) << why;
  EXPECT_FALSE(sweep_times.absolute);
  EXPECT_NEAR(sweep_times.t_ref, 1000.0, 1e-9);
}

TEST(AzimuthTimes, CounterClockwiseStampAtTheStartAndUnusableInput)
{
  const double period = 0.1;
  auto [points, truth] = sweep(600, 0.97, -1.0, false, period);
  std::vector<double> times;
  std::string why;
  ASSERT_TRUE(eidos::liso::azimuthTimes(points, period, eidos::liso::Rotation::kAuto, false, times, why)) << why;
  for (size_t i = 0; i < times.size(); i += 97) {
    EXPECT_NEAR(times[i], truth[i] + 0.97 * period, 2e-3);  // offsets from the start
    EXPECT_GE(times[i], 0.0);
  }
  // No period yet
  EXPECT_FALSE(eidos::liso::azimuthTimes(points, 0.0, eidos::liso::Rotation::kAuto, true, times, why));
  EXPECT_TRUE(times.empty());
  // Ordered ring by ring (like an Ouster cloud): many turns along the order
  std::vector<Eigen::Vector4d> rings;
  for (int ring = 0; ring < 16; ++ring) {
    for (int c = 0; c < 512; ++c) {
      const double az = 2.0 * M_PI * c / 512.0;
      rings.emplace_back(10.0 * std::cos(az), 10.0 * std::sin(az), ring * 0.1, 1.0);
    }
  }
  EXPECT_FALSE(eidos::liso::azimuthTimes(rings, period, eidos::liso::Rotation::kAuto, true, times, why));
  EXPECT_NE(why.find("firing order"), std::string::npos);
  // Too few points off the axis
  std::vector<Eigen::Vector4d> axis(500, Eigen::Vector4d(0.0, 0.1, 1.0, 1.0));
  EXPECT_FALSE(eidos::liso::azimuthTimes(axis, period, eidos::liso::Rotation::kAuto, true, times, why));
}

TEST(SweepPeriod, MedianOfTheHeaderStampIntervals)
{
  eidos::liso::SweepPeriod period;
  EXPECT_EQ(period.period(), 0.0);
  double t = 100.0;
  period.add(t);
  for (int i = 0; i < 2; ++i) period.add(t += 0.05);
  EXPECT_EQ(period.period(), 0.0);  // two intervals: not yet
  period.add(t += 0.05);
  EXPECT_NEAR(period.period(), 0.05, 1e-9);
  // Dropped scans (doubled intervals), a pause and stamp jitter do not move it
  period.add(t += 0.10);
  period.add(t += 0.10);
  period.add(t += 3.0);
  for (int i = 0; i < 8; ++i) period.add(t += (i % 2 ? 0.0502 : 0.0498));
  EXPECT_NEAR(period.period(), 0.05, 3e-4);
  // Time went back: starts over
  period.add(t - 10.0);
  EXPECT_EQ(period.period(), 0.0);
}

// ---- tick_mode on_data: waiting for the sample at or after a scan ----

TEST(SampleWait, EndsInDataTimeNotWallTime)
{
  using eidos::liso::SampleWait;
  using eidos::liso::sampleWaitState;
  const double scan = 100.0;
  const double gap = 0.2;
  const double cap = 2.0;
  // The sample is there
  EXPECT_EQ(sampleWaitState(100.0, scan, 100.01, 0.0, gap, cap), SampleWait::kReady);
  EXPECT_EQ(sampleWaitState(100.004, scan, 100.01, 0.0, gap, cap), SampleWait::kReady);
  // Nothing buffered, or a dropout (newest more than the gap before the scan): no sample is coming
  EXPECT_EQ(sampleWaitState(std::nullopt, scan, 100.01, 0.0, gap, cap), SampleWait::kNotLive);
  EXPECT_EQ(sampleWaitState(99.79, scan, 100.01, 0.0, gap, cap), SampleWait::kNotLive);
  // Live, newest 18 ms before the scan: wait, however much wall time that is at a slow replay rate ...
  EXPECT_EQ(sampleWaitState(99.982, scan, 100.03, 0.06, gap, cap), SampleWait::kWait);  // 0.5x: 60 ms of wall
  EXPECT_EQ(sampleWaitState(99.982, scan, 100.03, 0.3, gap, cap), SampleWait::kWait);  // 0.1x
  // ... until the data clock is the gap past the scan (the sample was lost)
  EXPECT_EQ(sampleWaitState(99.982, scan, 100.2, 0.4, gap, cap), SampleWait::kDataDeadline);
  // ROS time standing still (paused bag): the wall cap ends it
  EXPECT_EQ(sampleWaitState(99.982, scan, 100.03, 2.0, gap, cap), SampleWait::kWallCap);
}

// With reliable QoS a 1.5 s transport stall (samples delayed, none lost) is waited through in data time, below
// tracking_lost.timeout; sensor_data keeps the short gap
TEST(SampleWait, ReliableStreamsWaitThroughAStall)
{
  using eidos::liso::SampleWait;
  using eidos::liso::sampleWaitGap;
  using eidos::liso::sampleWaitState;
  EXPECT_DOUBLE_EQ(sampleWaitGap(false, 0.2, 2.0), 0.2);
  EXPECT_DOUBLE_EQ(sampleWaitGap(true, 0.2, 2.0), 1.8);
  EXPECT_DOUBLE_EQ(sampleWaitGap(true, 0.2, 0.0), eidos::liso::kReliableSampleMaxGap);
  EXPECT_DOUBLE_EQ(sampleWaitGap(true, 0.2, 0.1), 0.2);
  const double gap = sampleWaitGap(true, 0.2, 2.0);
  // Stalled 1.5 s: the newest sample is 1.5 s before the scan, ROS time 1.6 s past it; still waiting
  EXPECT_EQ(sampleWaitState(98.5, 100.0, 101.6, 0.0, gap, 2.0), SampleWait::kWait);
  EXPECT_EQ(sampleWaitState(98.5, 100.0, 101.6, 0.0, 0.2, 2.0), SampleWait::kNotLive);
  EXPECT_EQ(sampleWaitState(100.01, 100.0, 101.6, 0.0, gap, 2.0), SampleWait::kReady);
  EXPECT_EQ(sampleWaitState(98.5, 100.0, 101.8, 0.0, gap, 2.0), SampleWait::kDataDeadline);
}

// ---- The fit after a gap ----

using eidos::liso::isOffLevel;
using eidos::liso::MatchLevel;

const std::optional<MatchLevel> kLevel = MatchLevel{0.4, 0.99};

// Up to 0.33 s after the last match, without a level or with another guess nothing is refused, however bad the fit.
TEST(OffLevel, OnlyAfterAGapWithALevelAndAVelocityGuess)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const MatchLevel misfit{4.0, 0.5};
  for (const double since : {-1.0, 0.0, 0.0504, 0.1008, 0.2521, 0.3, 0.3000003, 0.3025, 0.313, 0.33, nan}) {
    EXPECT_FALSE(isOffLevel(since, true, misfit, kLevel)) << since;
  }
  EXPECT_TRUE(isOffLevel(0.34, true, misfit, kLevel));
  EXPECT_TRUE(isOffLevel(20.0, true, misfit, kLevel));
  EXPECT_FALSE(isOffLevel(0.34, false, misfit, kLevel));
  EXPECT_FALSE(isOffLevel(0.34, true, misfit, std::nullopt));
}

// Matches recorded after gaps on a road vehicle with a 32-layer LiDAR: converged wrong ones, and the right ones
// nearest the limits (largest error, smallest inlier fraction, farthest from a constant-velocity guess).
TEST(OffLevel, SeparatesTheRecordedWrongMatchesFromTheRightOnes)
{
  struct Row
  {
    double since, offset, error, fraction, level_error, level_fraction;
  };

  const auto refused = [](const Row & r) {
    return isOffLevel(r.since, true, {r.error, r.fraction}, MatchLevel{r.level_error, r.level_fraction});
  };
  const std::vector<Row> wrong{
    {2.925, 1.518, 3.093, 0.7861, 0.335, 0.9959},
    {0.303, 0.919, 2.975, 0.7882, 0.346, 0.9957},
    {2.975, 0.660, 3.445, 0.7717, 0.408, 0.9931},
    {0.857, 0.418, 3.059, 0.7808, 0.408, 0.9923},
    {3.379, 4.720, 3.761, 0.7681, 0.338, 0.9960},
    {3.732, 2.177, 6.036, 0.6996, 0.338, 0.9960},
    {3.884, 2.441, 5.846, 0.7045, 0.338, 0.9960},
    {4.135, 3.107, 5.846, 0.7031, 0.338, 0.9960},
    {4.186, 3.163, 5.994, 0.6978, 0.338, 0.9960},
    {4.942, 1.982, 4.609, 0.6746, 0.338, 0.9960},
    {6.253, 2.635, 5.731, 0.6493, 0.338, 0.9960},
    {0.454, 1.300, 6.557, 0.5067, 0.660, 0.9663},
    {0.504, 1.371, 6.869, 0.5106, 0.660, 0.9663},
    {3.731, 0.780, 2.238, 0.6940, 0.5036, 0.9874},
    {3.026, 1.580, 2.033, 0.7370, 0.5004, 0.9887},
  };
  for (const auto & r : wrong) {
    // Up to 0.33 s after the last match it is an ordinary scan, not judged
    EXPECT_EQ(refused(r), r.since > 0.33) << r.since << " s, " << r.offset << " m";
  }
  const std::vector<Row> right{
    {2.118, 4.166, 0.669, 0.9743, 0.543, 0.9848},  {2.471, 5.076, 0.336, 0.9964, 0.335, 0.9959},
    {2.673, 5.740, 0.390, 0.9927, 0.335, 0.9959},  {0.504, 0.100, 1.536, 0.9377, 0.435, 0.9896},
    {0.807, 0.224, 0.727, 0.9096, 0.411, 0.9922},  {0.353, 0.094, 0.818, 0.9123, 0.446, 0.9906},
    {0.504, 0.041, 1.842, 0.9306, 0.461, 0.9856},  {0.353, 0.205, 1.902, 0.9289, 0.479, 0.9907},
    {0.706, 0.078, 2.251, 0.9696, 0.652, 0.9838},  {0.807, 0.093, 1.413, 0.8614, 0.709, 0.9622},
    {0.504, 0.159, 0.735, 0.8896, 0.670, 0.9879},  {10.944, 4.412, 1.963, 0.9717, 0.470, 0.9906},
    {10.994, 4.400, 1.944, 0.9690, 0.470, 0.9906}, {11.145, 4.275, 1.769, 0.9631, 0.470, 0.9906},
    {0.656, 0.193, 0.703, 0.8899, 0.542, 0.9777},  {0.303, 5.282, 0.344, 0.9974, 0.408, 0.9916},
    {1.009, 3.884, 0.339, 0.9955, 0.408, 0.9916},  {1.564, 3.240, 0.173, 0.9987, 0.338, 0.9960},
    {1.614, 3.413, 0.223, 0.9984, 0.338, 0.9960},  {1.916, 4.557, 0.303, 0.9984, 0.338, 0.9960},
    {0.807, 0.189, 1.148, 0.9031, 0.477, 0.9886},  {0.504, 0.189, 2.011, 0.9280, 0.462, 0.9893},
    {0.706, 0.230, 0.730, 0.9110, 0.400, 0.9928},  {3.530, 6.433, 0.480, 0.9954, 0.567, 0.9872},
    {3.681, 7.072, 0.497, 0.9961, 0.567, 0.9872},  {4.236, 9.640, 0.513, 0.9954, 0.567, 0.9872},
    {1.160, 0.227, 1.088, 0.8650, 0.678, 0.9574},
  };
  for (const auto & r : right) EXPECT_FALSE(refused(r)) << r.since << " s, " << r.offset << " m";
}

// Header stamps 0.3 s apart are 0.2999999 or 0.3000002 s apart as doubles. Three intervals of a 10 Hz LiDAR with 10
// ms of jitter on each stamp are ordinary, four are a gap.
TEST(OffLevel, ThreeScanIntervalsOfRealStampsAreNeverAGap)
{
  const MatchLevel misfit{4.0, 0.5};
  const auto seconds = [](std::int64_t ns) { return static_cast<double>(ns) * 1e-9; };  // rclcpp::Time::seconds()
  int above = 0;
  for (std::int64_t i = 0; i < 2000; ++i) {
    const std::int64_t start = 1780170000123456789 + i * 100000007;
    for (const std::int64_t jitter : {-20000000, 0, 20000000}) {
      const double three = seconds(start + 300000000 + jitter) - seconds(start);
      above += jitter == 0 && three > 0.3 ? 1 : 0;
      ASSERT_FALSE(isOffLevel(three, true, misfit, kLevel));
      const double four = seconds(start + 400000000 + jitter) - seconds(start);
      ASSERT_TRUE(isOffLevel(four, true, misfit, kLevel));
    }
  }
  EXPECT_GT(above, 0) << "the stamps do not show the rounding";
}

// A truck parks alongside during a gap: fewer points of the scan are in the map, but those that are fit as before.
TEST(OffLevel, AnOccludedButFittingMatchPasses)
{
  for (const MatchLevel & fit : {MatchLevel{0.5, 0.70}, MatchLevel{4.0, 0.98}}) {
    EXPECT_FALSE(isOffLevel(2.0, true, fit, kLevel));
  }
}

// In a small, clean scene the error level is tiny: a right match may have 3.6 x a level of 0.055
TEST(OffLevel, ATinyErrorLevelIsNotTakenAsAMeasure)
{
  const MatchLevel level{0.055, 0.920};
  EXPECT_FALSE(isOffLevel(1.08, true, {0.201, 0.532}, level));
  EXPECT_TRUE(isOffLevel(1.08, true, {0.31, 0.532}, level));
}

TEST(OffLevel, TheLimitsThemselvesPass)
{
  const MatchLevel level{0.5, 1.0};
  EXPECT_FALSE(isOffLevel(2.0, true, {1.5, 0.60}, level));
  EXPECT_FALSE(isOffLevel(2.0, true, {4.0, 0.85}, level));
  EXPECT_TRUE(isOffLevel(2.0, true, {1.51, 0.84}, level));
}

// 120 matches of a wrong lock must not move the medians, or the rule would see none of the following ones.
TEST(MatchLevelWindow, AWrongLockDoesNotBecomeTheLevel)
{
  eidos::liso::MatchLevelWindow window;
  double t = 1780170400.0;
  for (int i = 0; i < 20; ++i) window.add({0.50, 0.987}, t += 0.05);
  for (int i = 0; i < 120; ++i) window.add({2.1, 0.71}, t += 0.078);  // 9.4 s
  ASSERT_TRUE(window.level(t).has_value());
  EXPECT_DOUBLE_EQ(window.level(t)->error_per_inlier, 0.50);
  EXPECT_DOUBLE_EQ(window.level(t)->inlier_fraction, 0.987);
  EXPECT_TRUE(isOffLevel(0.45, true, {2.3, 0.69}, window.level(t + 0.45)));
  // One of the two worse is an ordinary change of scene: followed
  for (int i = 0; i < 20; ++i) window.add({2.1, 0.90}, t += 0.05);
  EXPECT_DOUBLE_EQ(window.level(t)->error_per_inlier, 2.1);
}

TEST(MatchLevelWindow, StartsOverWhenEveryMatchIsWorseForTenSeconds)
{
  eidos::liso::MatchLevelWindow window;
  double t = 1780170400.0;
  for (int i = 0; i < 20; ++i) window.add({0.50, 0.987}, t += 0.05);
  // A gap alone, however long, does not outdate the level
  EXPECT_TRUE(window.level(t + 60.0).has_value());
  const double last_added = t;
  while (t < last_added + 9.9) window.add({2.1, 0.71}, t += 0.05);
  EXPECT_DOUBLE_EQ(window.level(t)->error_per_inlier, 0.50);
  EXPECT_FALSE(window.level(last_added + 10.1).has_value());
  t = last_added + 10.1;
  for (int i = 0; i < 5; ++i) window.add({2.1, 0.71}, t += 0.05);
  ASSERT_TRUE(window.level(t).has_value());
  EXPECT_DOUBLE_EQ(window.level(t)->error_per_inlier, 2.1);
}

TEST(MatchLevelWindow, MedianOfTheLastTwentyFromFiveOn)
{
  eidos::liso::MatchLevelWindow window;
  for (int i = 1; i <= 4; ++i) window.add({static_cast<double>(i), 0.9}, i);
  EXPECT_FALSE(window.level(25.0).has_value());
  window.add({100.0, 0.9}, 5.0);
  ASSERT_TRUE(window.level(25.0).has_value());
  EXPECT_DOUBLE_EQ(window.level(25.0)->error_per_inlier, 3.0);
  EXPECT_DOUBLE_EQ(window.level(25.0)->inlier_fraction, 0.9);
  for (int i = 1; i <= 20; ++i) window.add({static_cast<double>(i), 0.5}, 5.0 + i);
  EXPECT_DOUBLE_EQ(window.level(25.0)->error_per_inlier, 10.5);
  EXPECT_DOUBLE_EQ(window.level(25.0)->inlier_fraction, 0.5);
  window.clear();
  EXPECT_FALSE(window.level(25.0).has_value());
}

// ---- The guess over a gap ----

using eidos::liso::ImuMotion;
using eidos::liso::integrateMotion;

/// Samples at 100 Hz over (0, @p t1] of a body with rate @p omega(t) and acceleration @p acceleration(t) (body frame).
template <typename Omega, typename Acceleration>
std::deque<ImuSample> imuSamples(double t1, Omega && omega, Acceleration && acceleration)
{
  std::deque<ImuSample> out;
  for (int i = 1; i <= std::lround(t1 * 100.0); ++i) {
    const double t = 0.01 * i;
    out.push_back({t, omega(t - 0.005), Eigen::Vector3d(acceleration(t - 0.005))});
  }
  return out;
}

TEST(IntegrateMotion, BrakingInAStraightLine)
{
  const auto samples = imuSamples(
    3.0,
    [](double) { return Eigen::Vector3d(0, 0, 0); },
    [](double t) { return Eigen::Vector3d(t < 2.0 ? -4.0 : 0.0, 0, 0); });
  const ImuMotion m = integrateMotion(samples, 0.0, 3.0, 0.2, Eigen::Vector3d(10.0, 0, 0));
  EXPECT_NEAR(m.motion.x(), 10.0 * 2.0 - 8.0 + 2.0, 1e-9);  // constant velocity: 30 m
  EXPECT_NEAR(m.velocity.x(), 2.0, 1e-9);
  EXPECT_NEAR(m.uncovered, 0.0, 1e-12);
  // The part of a sample before t0 or after t1 is left out
  EXPECT_NEAR(integrateMotion(samples, 0.003, 0.995, 0.2, Eigen::Vector3d(10.0, 0, 0)).velocity.x(), 6.032, 1e-9);
  // Not after t0: nothing moved
  const ImuMotion none = integrateMotion(samples, 1.0, 1.0, 0.2, Eigen::Vector3d(10.0, 0, 0));
  EXPECT_TRUE(none.motion.equals(gtsam::Pose3(), 1e-12));
  EXPECT_EQ(none.velocity.x(), 10.0);
}

// A steady turn: the accelerometer measures v * w to the inside. Turning the velocity with the body and adding that
// as well would count it twice; with and without the acceleration the body must stay on the same circle.
TEST(IntegrateMotion, ASteadyTurnIsNotCountedTwice)
{
  const double v = 12.0, w = 0.3, t = 4.0;
  auto samples = imuSamples(
    t, [&](double) { return Eigen::Vector3d(0, 0, w); }, [&](double) { return Eigen::Vector3d(0, v * w, 0); });
  const gtsam::Pose3 circle(
    gtsam::Rot3::Yaw(w * t), gtsam::Point3(v / w * std::sin(w * t), v / w * (1.0 - std::cos(w * t)), 0.0));
  const Eigen::Vector3d start(v, 0, 0);
  const ImuMotion with = integrateMotion(samples, 0.0, t, 0.2, start);
  EXPECT_LT((with.motion.translation() - circle.translation()).norm(), 0.01);
  EXPECT_LT((with.velocity - start).norm(), 0.01);
  for (auto & s : samples) s.acceleration.reset();
  const ImuMotion without = integrateMotion(samples, 0.0, t, 0.2, start);
  EXPECT_LT((without.motion.translation() - circle.translation()).norm(), 1e-6);
  EXPECT_LT((without.velocity - start).norm(), 1e-12);
  // Nor without any samples, at the angular velocity of the last matches
  const Eigen::Vector3d rate(0, 0, w);
  const ImuMotion held = integrateMotion({}, 0.0, t, 0.2, start, &rate);
  EXPECT_LT((held.motion.translation() - circle.translation()).norm(), 1e-6);
  EXPECT_NEAR(held.uncovered, t, 1e-12);
}

// A lane change during a 4 s gap at 12 m/s. The heading ends where it began, so the net rotation shows nothing.
TEST(IntegrateMotion, FollowsALaneChange)
{
  const double v = 12.0;
  const auto yaw_rate = [](double t) { return 2.8 / 12.0 * std::sin(0.5 * M_PI * t); };
  double x = 0.0, y = 0.0, yaw = 0.0;
  for (int i = 0; i < 40000; ++i) {
    yaw += yaw_rate((i + 0.5) * 1e-4) * 1e-4;
    x += v * std::cos(yaw) * 1e-4;
    y += v * std::sin(yaw) * 1e-4;
  }
  ASSERT_NEAR(y, 7.06, 0.05);
  auto samples = imuSamples(
    4.0,
    [&](double t) { return Eigen::Vector3d(0, 0, yaw_rate(t)); },
    [&](double t) { return Eigen::Vector3d(0, v * yaw_rate(t), 0); });
  for (const bool acceleration : {true, false}) {
    if (!acceleration) {
      for (auto & s : samples) s.acceleration.reset();
    }
    const auto m = integrateMotion(samples, 0.0, 4.0, 0.2, Eigen::Vector3d(v, 0, 0)).motion;
    EXPECT_NEAR(m.x(), x, 0.05);
    EXPECT_NEAR(m.y(), y, 0.05);
  }
}

TEST(IntegrateMotion, HoldsTheVelocityWhereSamplesAreMissing)
{
  auto samples =
    imuSamples(3.0, [](double) { return Eigen::Vector3d(0, 0, 0); }, [](double) { return Eigen::Vector3d(2.0, 0, 0); });
  samples.erase(
    std::remove_if(
      samples.begin(), samples.end(), [](const ImuSample & s) { return s.t > 1.0 + 1e-9 && s.t < 2.0 - 1e-9; }),
    samples.end());
  const ImuMotion m = integrateMotion(samples, 0.0, 3.0, 0.2, Eigen::Vector3d(5.0, 0, 0));
  EXPECT_NEAR(m.uncovered, 1.0, 1e-9);
  EXPECT_NEAR(m.velocity.x(), 9.0, 1e-9);
  EXPECT_NEAR(m.motion.x(), 6.0 + 7.0 + 8.0, 1e-9);
}

// A hand-off velocity is measured at the scan, the prediction starts earlier: seedHandoffVelocity() takes it back with
// `carried` and the change from zero.
TEST(IntegrateMotion, TheStartVelocityFollowsFromTheOneAtTheEnd)
{
  auto samples = imuSamples(
    2.0, [](double) { return Eigen::Vector3d(0, 0.02, 0.4); }, [](double) { return Eigen::Vector3d(-3.0, 2.0, 0); });
  samples.erase(samples.begin() + 50, samples.begin() + 110);
  const Eigen::Vector3d start(9.0, 0.3, -0.1);
  const ImuMotion m = integrateMotion(samples, 0.0, 2.0, 0.2, start);
  const ImuMotion change = integrateMotion(samples, 0.0, 2.0, 0.2, Eigen::Vector3d::Zero());
  EXPECT_LT((change.carried.unrotate(gtsam::Point3(m.velocity - change.velocity)) - start).norm(), 1e-9);
}

// Braking from 14 to 2 m/s in a 3 s gap: the next guess must start from 2 m/s. Without the prediction the filter
// would take the mean over the gap (8 m/s), or refuse a match that far from the constant velocity.
TEST(VelocityFilter, HoldsTheVelocityAtTheScanAfterAGap)
{
  const auto samples = imuSamples(
    3.0, [](double) { return Eigen::Vector3d(0, 0, 0); }, [](double) { return Eigen::Vector3d(-4.0, 0, 0); });
  eidos::liso::VelocityFilter filter(0.25, 1e-3);
  filter.matched(atX(0.0), atX(0.0), 0.1, 2.0);
  ASSERT_TRUE(filter.matched(atX(0.0), atX(1.4), 0.1, 2.0));
  const ImuMotion m = integrateMotion(samples, 0.0, 3.0, 0.2, filter.velocity());
  auto matched = filter;
  EXPECT_TRUE(matched.matched(atX(0.0), atX(24.3), 3.0, 2.0, &m));  // 0.3 m from the guess: 0.1 m/s
  EXPECT_NEAR(matched.velocity().x(), 2.1, 1e-3);
  // Without a measurement (too far from the guess) it is the predicted one
  matched = filter;
  EXPECT_FALSE(matched.matched(atX(0.0), atX(30.0), 3.0, 2.0, &m));
  EXPECT_NEAR(matched.velocity().x(), 2.0, 1e-9);
  EXPECT_TRUE(matched.measured());
  // Re-acquired there: a guess, which the next matched pair replaces as a whole
  filter.placed(m.velocity);
  EXPECT_NEAR(filter.velocity().x(), 2.0, 1e-9);
  EXPECT_FALSE(filter.measured());
  EXPECT_FALSE(filter.matched(atX(24.0), atX(24.5), 0.15, 2.0));
  EXPECT_TRUE(filter.matched(atX(24.5), atX(24.6), 0.1, 2.0));
  EXPECT_NEAR(filter.velocity().x(), 1.0, 1e-9);
}

}  // namespace
