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
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>

#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "eidos/utils/motion_factor_utils.hpp"

namespace
{

using eidos::PredictionCheck;
using gtsam::Pose3;

const Eigen::Vector4d kIdentityQ(1.0, 0.0, 0.0, 0.0);

TEST(CheckPredictedMotion, AcceptsAPlausibleMotion)
{
  Pose3 out;
  const Eigen::Vector4d q_yaw(std::cos(0.05), 0.0, 0.0, std::sin(0.05));  // 0.1 rad yaw
  ASSERT_EQ(eidos::checkPredictedMotion(Eigen::Vector3d(1.0, 0.1, 0.0), q_yaw, 0.5, 50.0, out), PredictionCheck::kOk);
  EXPECT_NEAR(out.x(), 1.0, 1e-12);
  EXPECT_NEAR(out.rotation().yaw(), 0.1, 1e-12);
}

TEST(CheckPredictedMotion, RejectsNonFinite)
{
  Pose3 out;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(
    eidos::checkPredictedMotion(Eigen::Vector3d(nan, 0, 0), kIdentityQ, 0.5, 50.0, out), PredictionCheck::kNonFinite);
  EXPECT_EQ(
    eidos::checkPredictedMotion(Eigen::Vector3d(0, 0, 0), Eigen::Vector4d(nan, nan, nan, nan), 0.5, 50.0, out),
    PredictionCheck::kNonFinite);
}

TEST(CheckPredictedMotion, RejectsUnnormalisedQuaternion)
{
  Pose3 out;
  EXPECT_EQ(
    eidos::checkPredictedMotion(Eigen::Vector3d(0, 0, 0), Eigen::Vector4d(0, 0, 0, 0), 0.5, 50.0, out),
    PredictionCheck::kBadQuaternion);
  EXPECT_EQ(
    eidos::checkPredictedMotion(Eigen::Vector3d(0, 0, 0), Eigen::Vector4d(1.1, 0, 0, 0), 0.5, 50.0, out),
    PredictionCheck::kBadQuaternion);
}

TEST(CheckPredictedMotion, RejectsImplausibleSpeedUnlessDisabled)
{
  // A diverged EKF (16 km/s) answered with a 4e6 m motion
  Pose3 out;
  const Eigen::Vector3d t(16122.0 * 0.5, 10734.0 * 0.5, 0.0);
  EXPECT_EQ(eidos::checkPredictedMotion(t, kIdentityQ, 0.5, 50.0, out), PredictionCheck::kTooFast);
  EXPECT_EQ(eidos::checkPredictedMotion(t, kIdentityQ, 0.5, 0.0, out), PredictionCheck::kOk);
}

/// x0 fixed at the origin, a LISO-like 1 m step (sigma 0.1 m) and a motion-model factor that claims 12.5 m (e.g.
/// wheel slip). Returns the optimised x1.
double fuseBogusMotionModel(const std::string & kernel)
{
  using gtsam::Symbol;
  gtsam::NonlinearFactorGraph graph;
  graph.addPrior(Symbol('x', 0), Pose3(), gtsam::noiseModel::Isotropic::Sigma(6, 1e-4));
  const auto liso_noise =
    gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.01, 0.01, 0.01, 0.1, 0.1, 0.1).finished());
  graph.emplace_shared<gtsam::BetweenFactor<Pose3>>(
    Symbol('x', 0), Symbol('x', 1), Pose3(gtsam::Rot3(), gtsam::Point3(1.0, 0, 0)), liso_noise);
  // The defaults give 0.05 + 0.05 * 12.5 = 0.675 m translation sigma here.
  graph.emplace_shared<gtsam::BetweenFactor<Pose3>>(
    Symbol('x', 0),
    Symbol('x', 1),
    Pose3(gtsam::Rot3(), gtsam::Point3(12.5, 0, 0)),
    eidos::motionModelNoise(eidos::DistanceNoise{}, 12.5, kernel, 1.345));
  gtsam::Values init;
  init.insert(Symbol('x', 0), Pose3());
  init.insert(Symbol('x', 1), Pose3(gtsam::Rot3(), gtsam::Point3(1.0, 0, 0)));
  return gtsam::LevenbergMarquardtOptimizer(graph, init).optimize().at<Pose3>(Symbol('x', 1)).x();
}

TEST(MotionModelNoise, RobustKernelBoundsABogusPrediction)
{
  EXPECT_GT(fuseBogusMotionModel("none"), 1.2);  // least squares: averaged in (about 1.25 m)
  EXPECT_LT(fuseBogusMotionModel("huber"), 1.05);
  EXPECT_LT(fuseBogusMotionModel("cauchy"), 1.05);
}

/// The wheels measure 0.3 m (a steady 1 m/s over 0.3 s), LISO's step jumped to 1 m (sigma 0.1 m). Wheel sigmas of a
/// small indoor car. Returns the optimised x1.
double fuseLisoJump(const std::string & kernel, double k)
{
  using gtsam::Symbol;
  gtsam::NonlinearFactorGraph graph;
  graph.addPrior(Symbol('x', 0), Pose3(), gtsam::noiseModel::Isotropic::Sigma(6, 1e-4));
  graph.emplace_shared<gtsam::BetweenFactor<Pose3>>(
    Symbol('x', 0),
    Symbol('x', 1),
    Pose3(gtsam::Rot3(), gtsam::Point3(1.0, 0, 0)),
    gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.001, 0.001, 0.03, 0.1, 0.1, 0.07).finished()));
  eidos::DistanceNoise wheel;
  wheel.rot_sigma = 0.5;
  wheel.rot_sigma_per_m = 0.0;
  wheel.trans_sigma = 0.02;
  wheel.trans_sigma_per_m = 0.08;
  graph.emplace_shared<gtsam::BetweenFactor<Pose3>>(
    Symbol('x', 0),
    Symbol('x', 1),
    Pose3(gtsam::Rot3(), gtsam::Point3(0.3, 0, 0)),
    eidos::motionModelNoise(wheel, 0.3, kernel, k));
  gtsam::Values init;
  init.insert(Symbol('x', 0), Pose3());
  init.insert(Symbol('x', 1), Pose3(gtsam::Rot3(), gtsam::Point3(1.0, 0, 0)));
  return gtsam::LevenbergMarquardtOptimizer(graph, init).optimize().at<Pose3>(Symbol('x', 1)).x();
}

TEST(MotionModelNoise, KernelHandsADisagreementToTheOtherFactor)
{
  // Least squares weighs both by their sigmas: the wheels (0.044 m) win, x1 ~ 0.41 m (2.6 wheel sigmas off). A Huber
  // kernel at k = 3.5 leaves that alone; at k = 1.345 it hands the step to LISO's jump (x1 ~ 0.69 m).
  const double none = fuseLisoJump("none", 3.5);
  EXPECT_NEAR(none, 0.41, 0.02);
  EXPECT_NEAR(fuseLisoJump("huber", 3.5), none, 0.01);
  EXPECT_GT(fuseLisoJump("huber", 1.345), 0.65);
}

TEST(MotionModelNoise, KernelThresholdIsOnTheSixDimensionalNorm)
{
  // A factor that agrees with its sigmas has a whitened 6-D error of norm ~2.3 (1 sigma per axis would be 2.45).
  const gtsam::Vector6 consistent = gtsam::Vector6::Constant(0.95);
  for (double k : {1.345, 3.5}) {
    const auto model = eidos::motionModelNoise(eidos::DistanceNoise{}, 0.0, "huber", k);
    const auto * robust = dynamic_cast<const gtsam::noiseModel::Robust *>(model.get());
    ASSERT_NE(robust, nullptr);
    const gtsam::Vector whitened = robust->noise()->whiten(
      consistent.cwiseProduct((gtsam::Vector6() << 0.01, 0.01, 0.01, 0.05, 0.05, 0.05).finished()));
    const double weight = robust->robust()->weight(whitened.norm());
    if (k < 2.0) {
      EXPECT_LT(weight, 0.6);  // 1.345 down-weights a correct factor
    } else {
      EXPECT_DOUBLE_EQ(weight, 1.0);  // 3.5 leaves it alone
    }
  }
}

TEST(MotionModelNoise, SigmasGrowWithDistanceNotTime)
{
  eidos::DistanceNoise n;
  n.rot_sigma = 0.01;
  n.rot_sigma_per_m = 0.02;
  n.trans_sigma = 0.05;
  n.trans_sigma_per_m = 0.1;
  const auto model = eidos::motionModelNoise(n, 2.0, "none", 1.345);
  const auto * diag = dynamic_cast<const gtsam::noiseModel::Diagonal *>(model.get());
  ASSERT_NE(diag, nullptr);
  EXPECT_NEAR(diag->sigma(2), 0.01 + 0.02 * 2.0, 1e-12);
  EXPECT_NEAR(diag->sigma(3), 0.05 + 0.1 * 2.0, 1e-12);

  // A parked interval (no motion, however long) gets the base sigmas.
  const auto parked = eidos::motionModelNoise(n, 0.0, "none", 1.345);
  const auto * parked_diag = dynamic_cast<const gtsam::noiseModel::Diagonal *>(parked.get());
  ASSERT_NE(parked_diag, nullptr);
  EXPECT_NEAR(parked_diag->sigma(0), 0.01, 1e-12);
  EXPECT_NEAR(parked_diag->sigma(5), 0.05, 1e-12);

  const auto robust = eidos::motionModelNoise(n, 1.0, "huber", 1.345);
  EXPECT_NE(dynamic_cast<const gtsam::noiseModel::Robust *>(robust.get()), nullptr);
}

TEST(MotionModelNoise, ValidatesTheSigmas)
{
  eidos::DistanceNoise n;
  EXPECT_EQ(eidos::validateDistanceNoise(n), "");
  n.rot_sigma_per_m = 0.0;  // heading left to the state creator: allowed
  EXPECT_EQ(eidos::validateDistanceNoise(n), "");
  n.trans_sigma = 0.0;
  EXPECT_NE(eidos::validateDistanceNoise(n), "");
  n = eidos::DistanceNoise{};
  n.rot_sigma_per_m = -1.0;
  EXPECT_NE(eidos::validateDistanceNoise(n), "");
  n = eidos::DistanceNoise{};
  n.rot_sigma = std::numeric_limits<double>::quiet_NaN();
  EXPECT_NE(eidos::validateDistanceNoise(n), "");
}

using eidos::ResponseCovariance;
using Matrix6 = Eigen::Matrix<double, 6, 6>;

/// Row-major ROS covariance from a [x, y, z, rot_x, rot_y, rot_z] diagonal.
std::array<double, 36> rosDiagonal(const std::array<double, 6> & d)
{
  std::array<double, 36> c{};
  for (int i = 0; i < 6; ++i) c[i * 6 + i] = d[i];
  return c;
}

TEST(ResponseCovariance, AllZerosMeansNotEstimated)
{
  Matrix6 out;
  EXPECT_EQ(
    eidos::relativeCovarianceToGtsam(std::array<double, 36>{}, gtsam::Rot3(), out), ResponseCovariance::kNotEstimated);
}

TEST(ResponseCovariance, PermutesRosOrderToGtsamOrder)
{
  // Distinct variances per axis: x 1, y 2, z 3 (m^2), rot_x 4, rot_y 5, rot_z 6 (rad^2), with an x-yaw correlation.
  std::array<double, 36> c = rosDiagonal({1, 2, 3, 4, 5, 6});
  c[0 * 6 + 5] = c[5 * 6 + 0] = 0.5;
  Matrix6 out;
  ASSERT_EQ(eidos::relativeCovarianceToGtsam(c, gtsam::Rot3(), out), ResponseCovariance::kOk);
  // GTSAM [rot_x, rot_y, rot_z, x, y, z]
  EXPECT_DOUBLE_EQ(out(0, 0), 4.0);
  EXPECT_DOUBLE_EQ(out(2, 2), 6.0);
  EXPECT_DOUBLE_EQ(out(3, 3), 1.0);
  EXPECT_DOUBLE_EQ(out(5, 5), 3.0);
  EXPECT_DOUBLE_EQ(out(2, 3), 0.5);  // yaw-x
  EXPECT_DOUBLE_EQ(out(3, 2), 0.5);
}

TEST(ResponseCovariance, RotatesIntoTheFrameAtTimestampTo)
{
  // Uncertain along the from-frame x axis (forward at timestamp_from); the car then turned 90 deg left, so in the
  // frame at timestamp_to that direction is -y.
  const std::array<double, 36> c = rosDiagonal({1.0, 0.01, 0.01, 1e-4, 1e-4, 1e-2});
  Matrix6 out;
  ASSERT_EQ(eidos::relativeCovarianceToGtsam(c, gtsam::Rot3::Yaw(M_PI / 2), out), ResponseCovariance::kOk);
  EXPECT_NEAR(out(3, 3), 0.01, 1e-12);
  EXPECT_NEAR(out(4, 4), 1.0, 1e-12);
  EXPECT_NEAR(out(2, 2), 1e-2, 1e-12);  // yaw is unchanged by a yaw
  EXPECT_NEAR(out(0, 0), 1e-4, 1e-12);

  // The factor built from it: a 1 m error along the from-frame x axis costs 1 sigma, along the from-frame y axis
  // 10 sigma.
  const Pose3 measured(gtsam::Rot3::Yaw(M_PI / 2), gtsam::Point3(2.0, 1.0, 0.0));
  gtsam::BetweenFactor<Pose3> f(
    gtsam::Symbol('x', 0), gtsam::Symbol('x', 1), measured, gtsam::noiseModel::Gaussian::Covariance(out));
  const Pose3 x0;
  const Pose3 along_x(measured.rotation(), measured.translation() + gtsam::Point3(1.0, 0.0, 0.0));
  const Pose3 along_y(measured.rotation(), measured.translation() + gtsam::Point3(0.0, 1.0, 0.0));
  gtsam::Values v;
  v.insert(gtsam::Symbol('x', 0), x0);
  v.insert(gtsam::Symbol('x', 1), along_x);
  EXPECT_NEAR(std::sqrt(2.0 * f.error(v)), 1.0, 1e-6);
  v.update(gtsam::Symbol('x', 1), along_y);
  EXPECT_NEAR(std::sqrt(2.0 * f.error(v)), 10.0, 1e-6);
}

TEST(ResponseCovariance, RejectsNonFiniteAndIndefinite)
{
  Matrix6 out;
  std::array<double, 36> c = rosDiagonal({1, 1, 1, 1, 1, 1});
  c[7] = std::numeric_limits<double>::infinity();
  EXPECT_EQ(eidos::relativeCovarianceToGtsam(c, gtsam::Rot3(), out), ResponseCovariance::kInvalid);
  // z not estimated (0) while the rest is: a zero variance would be an infinitely stiff constraint
  EXPECT_EQ(
    eidos::relativeCovarianceToGtsam(rosDiagonal({1, 1, 0, 1, 1, 1}), gtsam::Rot3(), out),
    ResponseCovariance::kInvalid);
}

using eidos::ImuWindowCheck;

TEST(CheckImuWindow, RejectsEmptyAndSingleSampleWindows)
{
  const Matrix6 cov = 1e-6 * Matrix6::Identity();
  EXPECT_EQ(eidos::checkImuWindow(0, 0.0, 0.3, Matrix6::Zero(), 0.1), ImuWindowCheck::kTooFewSamples);
  // One sample, 0.011 s of a 0.30 s interval
  EXPECT_EQ(eidos::checkImuWindow(1, 0.011, 0.30, cov, 0.1), ImuWindowCheck::kTooFewSamples);
}

TEST(CheckImuWindow, RejectsPartialCoverage)
{
  const Matrix6 cov = 1e-6 * Matrix6::Identity();
  // The plugin's 5000-sample buffer cap leaves 50.3 s of a 117 s interval
  EXPECT_EQ(eidos::checkImuWindow(4977, 50.3, 117.0, cov, 0.1), ImuWindowCheck::kPoorCoverage);
  EXPECT_EQ(eidos::checkImuWindow(30, 0.3, 1.0, cov, 0.1), ImuWindowCheck::kPoorCoverage);
  EXPECT_EQ(eidos::checkImuWindow(2, 0.011, 0.30, cov, 0.1), ImuWindowCheck::kPoorCoverage);
}

TEST(CheckImuWindow, AcceptsAFullWindowUpToOneMissingTail)
{
  const Matrix6 cov = 1e-6 * Matrix6::Identity();
  EXPECT_EQ(eidos::checkImuWindow(100, 0.99, 1.0, cov, 0.1), ImuWindowCheck::kOk);
  // short interval at a low IMU rate: one 50 ms step missing at the end is fine
  EXPECT_EQ(eidos::checkImuWindow(4, 0.20, 0.25, cov, 0.1), ImuWindowCheck::kOk);
}

TEST(CheckImuWindow, RejectsDegenerateCovariance)
{
  EXPECT_EQ(eidos::checkImuWindow(100, 1.0, 1.0, Matrix6::Zero(), 0.1), ImuWindowCheck::kBadCovariance);
  Matrix6 nan_cov = 1e-6 * Matrix6::Identity();
  nan_cov(3, 3) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(eidos::checkImuWindow(100, 1.0, 1.0, nan_cov, 0.1), ImuWindowCheck::kBadCovariance);
}

TEST(ImuSampleRateCheck, FlagsBurstsOfLateSamplesOnly)
{
  eidos::ImuSampleRateCheck check(1.5);
  // Unknown rate: nothing is flagged
  EXPECT_DOUBLE_EQ(check.rate(), 0.0);
  EXPECT_FALSE(check.isBurst(223, 0.807));
  // A 100 Hz IMU, 75-96 samples per window
  const std::vector<std::pair<int, double>> normal = {
    {76, 0.756}, {75, 0.756}, {76, 0.756}, {76, 0.756}, {75, 0.756}, {81, 0.807}, {86, 0.857}, {96, 0.958}};
  for (std::size_t i = 0; i < normal.size(); ++i) {
    EXPECT_FALSE(check.isBurst(normal[i].first, normal[i].second));
    check.accept(normal[i].first, normal[i].second);
  }
  EXPECT_NEAR(check.rate(), 100.0, 1.0);
  // Ordinary fluctuation (0.91-1.09 x the rate) passes
  EXPECT_FALSE(check.isBurst(55, 0.504));
  EXPECT_FALSE(check.isBurst(46, 0.504));
  EXPECT_FALSE(check.isBurst(126, 1.261));
  // Bursts of late samples (2.7-3.1 x the rate) are flagged
  EXPECT_TRUE(check.isBurst(223, 0.807));
  EXPECT_TRUE(check.isBurst(249, 0.807));
  EXPECT_TRUE(check.isBurst(242, 0.857));
  EXPECT_TRUE(check.isBurst(221, 0.807));
}

TEST(ImuSampleRateCheck, OffAndHistory)
{
  eidos::ImuSampleRateCheck off(0.0);
  for (int i = 0; i < 10; ++i) off.accept(100, 1.0);
  EXPECT_FALSE(off.isBurst(1000, 1.0));

  // The reference follows the last `history` windows (an IMU whose rate changes is re-learnt)
  eidos::ImuSampleRateCheck check(1.5, 3, 4);
  check.accept(100, 1.0);
  check.accept(100, 1.0);
  EXPECT_FALSE(check.isBurst(1000, 1.0));  // fewer than min_windows accepted
  check.accept(100, 1.0);
  EXPECT_TRUE(check.isBurst(160, 1.0));
  for (int i = 0; i < 4; ++i) check.accept(200, 1.0);
  EXPECT_NEAR(check.rate(), 200.0, 1e-9);
  EXPECT_FALSE(check.isBurst(290, 1.0));
  EXPECT_TRUE(check.isBurst(310, 1.0));
  // Unusable inputs do not enter the reference
  check.accept(0, 1.0);
  check.accept(10, 0.0);
  EXPECT_NEAR(check.rate(), 200.0, 1e-9);
}

}  // namespace
