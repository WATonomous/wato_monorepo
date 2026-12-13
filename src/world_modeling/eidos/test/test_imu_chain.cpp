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

// ImuChain (the graph side of ImuFactor) through the core's tick commit and ISAM2, with synthetic IMU streams.

#include <gtest/gtest.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "eidos/core/graph_optimizer.hpp"
#include "eidos/core/tick_commit.hpp"
#include "eidos/plugins/factors/liso_utils.hpp"
#include "eidos/utils/imu_chain.hpp"
#include "eidos/utils/motion_factor_utils.hpp"

namespace
{

using eidos::ImuChain;
using eidos::TickInput;
using eidos::TickOutcome;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;
using gtsam::Vector3;
using Role = TickInput::Role;

constexpr double kG = 9.80511;
constexpr double kImuDt = 0.005;  // 200 Hz

gtsam::Key X(int i)
{
  return gtsam::Symbol('x', i);
}

/// Ground truth of a scenario: pose and world velocity at t, body-frame IMU reading (specific force, gyro) at t.
struct Scenario
{
  std::function<Pose3(double)> pose;
  std::function<Vector3(double)> velocity;
  std::function<Vector3(double)> acc;
  std::function<Vector3(double)> gyr;
};

/// Level, straight along x: 5 m/s, then braking at 3 m/s^2 from t_brake for 1 s, then constant again.
Scenario straight(double t_brake)
{
  auto speed = [t_brake](double t) {
    if (t <= t_brake) return 5.0;
    if (t <= t_brake + 1.0) return 5.0 - 3.0 * (t - t_brake);
    return 2.0;
  };
  auto x = [t_brake](double t) {
    if (t <= t_brake) return 5.0 * t;
    const double tb = std::min(t - t_brake, 1.0);
    const double x_brake = 5.0 * t_brake + 5.0 * tb - 1.5 * tb * tb;
    return t <= t_brake + 1.0 ? x_brake : x_brake + 2.0 * (t - t_brake - 1.0);
  };
  Scenario s;
  s.pose = [x](double t) { return Pose3(Rot3(), Point3(x(t), 0, 0)); };
  s.velocity = [speed](double t) { return Vector3(speed(t), 0, 0); };
  // The reading over (t - dt, t]: braking iff that step lies inside the braking second.
  s.acc = [t_brake](double t) {
    const double mid = t - 0.5 * kImuDt;
    return Vector3((mid > t_brake && mid < t_brake + 1.0) ? -3.0 : 0.0, 0, kG);
  };
  s.gyr = [](double) { return Vector3::Zero(); };
  return s;
}

/// Level circle: 5 m/s with a 0.3 rad/s yaw rate (radius 16.7 m).
Scenario circle()
{
  static constexpr double v = 5.0;
  static constexpr double w = 0.3;
  Scenario s;
  s.pose = [](double t) {
    const double r = v / w;
    return Pose3(Rot3::Yaw(w * t), Point3(r * std::sin(w * t), r * (1.0 - std::cos(w * t)), 0));
  };
  s.velocity = [](double t) { return Vector3(v * std::cos(w * t), v * std::sin(w * t), 0); };
  s.acc = [](double) { return Vector3(0, v * w, kG); };  // centripetal, constant in the body frame
  s.gyr = [](double) { return Vector3(0, 0, w); };
  return s;
}

class ImuChainTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    opt.configure(rclcpp::get_logger("test_imu_chain"), 0.01, 1, {1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2});
    policy.anchor_noise = gtsam::noiseModel::Isotropic::Sigma(6, 1e-3);
    policy.bridge_noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 0.2, 0.2, 0.2, 1, 1, 1).finished());
    policy.update_iterations = 2;
    policy.anchor_due = true;

    // The plugin's defaults, except the accelerometer: 3e-4 (about its real noise) instead of 3e-2, so that these
    // tests see the accelerometer rows at work
    params = gtsam::PreintegrationParams::MakeSharedU(kG);
    params->accelerometerCovariance = 3e-4 * Eigen::Matrix3d::Identity();
    params->gyroscopeCovariance = 1e-6 * Eigen::Matrix3d::Identity();
    params->integrationCovariance = 1e-4 * Eigen::Matrix3d::Identity();
    chain.setParams(eidos::ImuChainParams{});
    chain.reset(gtsam::imuBias::ConstantBias());
  }

  /// IMU samples of the scenario over (t0, t1], integrated as ImuFactor::latchFactor does.
  gtsam::PreintegratedImuMeasurements integrate(const Scenario & s, double t0, double t1)
  {
    gtsam::PreintegratedImuMeasurements pim(params, chain.bias());
    const int k0 = static_cast<int>(std::lround(t0 / kImuDt));
    const int k1 = static_cast<int>(std::lround(t1 / kImuDt));
    for (int k = k0 + 1; k <= k1; ++k) pim.integrateMeasurement(s.acc(k * kImuDt), s.gyr(k * kImuDt), kImuDt);
    return pim;
  }

  /// LISO-like creator factor between consecutive states: the true relative pose, 0.1 m / 0.01 rad.
  TickInput::Factor liso(const Scenario & s, int i, double ti, double tj)
  {
    auto noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.01, 0.01, 0.01, 0.1, 0.1, 0.1).finished());
    return {
      gtsam::make_shared<gtsam::BetweenFactor<Pose3>>(X(i), X(i + 1), s.pose(ti).between(s.pose(tj)), noise),
      "liso",
      Role::CREATOR};
  }

  /**
   * @brief One SLAM tick creating state i at time t, the way EidosNode does: creator factor, latched IMU factors (or
   *        none if `with_imu` is false, as after the core's creators-only fallback), commit, onOptimizationComplete.
   * @param initial Initial estimate of the new state (the creator's).
   */
  TickOutcome tick(const Scenario & s, int i, double t, double t_prev, bool imu_usable = true, bool with_imu = true)
  {
    TickInput in;
    const Pose3 initial = s.pose(t);
    in.states.push_back({X(i), t, "liso", initial});
    if (i > 0) in.factors.push_back(liso(s, i - 1, t_prev, t));
    if (!chain.hasLast()) {
      chain.skip(X(i), initial);
    } else if (!imu_usable) {
      chain.skip(X(i), initial);
    } else {
      ImuChain::Link link = chain.link(X(i), integrate(s, t_prev, t));
      last_link_started = link.started;
      if (with_imu) {
        for (auto & f : link.factors) in.factors.push_back({f, "imu_factor", Role::LATCHED});
        for (const auto & kv : link.values) in.values.insert(kv.key, kv.value);
      }
    }
    TickOutcome out = eidos::commitTick(opt, in, policy);
    if (out.optimized) {
      if (out.anchored) policy.anchor_due = false;
      policy.last_state = X(i);
      chain.update(*out.optimized);
    }
    return out;
  }

  double spacing(const gtsam::Values & v, int i)
  {
    return (v.at<Pose3>(X(i + 1)).translation() - v.at<Pose3>(X(i)).translation()).norm();
  }

  eidos::GraphOptimizer opt;
  eidos::TickPolicy policy;
  boost::shared_ptr<gtsam::PreintegrationParams> params;
  ImuChain chain;
  bool last_link_started = false;
};

TEST_F(ImuChainTest, KeysOfAStateShareItsIndex)
{
  EXPECT_EQ(ImuChain::velocityKey(X(42)), gtsam::Symbol('v', 42).key());
  EXPECT_EQ(ImuChain::biasKey(X(42)), gtsam::Symbol('b', 42).key());
}

TEST_F(ImuChainTest, ConstantSpeedKeepsTheCreatorsSpacing)
{
  // The velocity at the start of each interval is a graph variable: the IMU must not pull the 5 m steps together
  const Scenario s = straight(1e9);
  TickOutcome out;
  for (int i = 0; i < 10; ++i) {
    out = tick(s, i, 1.0 * i, 1.0 * (i - 1));
    ASSERT_TRUE(out.optimized.has_value()) << "state " << i;
    EXPECT_EQ(out.committed, TickOutcome::Commit::ALL) << "state " << i;
    EXPECT_EQ(out.dropped.size(), 0u);
  }
  const gtsam::Values & v = *out.optimized;
  for (int i = 0; i < 9; ++i) EXPECT_NEAR(spacing(v, i), 5.0, 0.01) << "x" << i << "->x" << i + 1;
  EXPECT_NEAR(v.at<Vector3>(ImuChain::velocityKey(X(9))).x(), 5.0, 0.02);
  EXPECT_TRUE(chain.inGraph());
  EXPECT_NEAR(chain.state().v().x(), 5.0, 0.02);
}

TEST_F(ImuChainTest, IntervalStartsWithTheEstimatedVelocity)
{
  // Cruise, then brake from 5 m/s at 3 m/s^2 for 1 s: the IMU alone must predict +3.5 m (zero start velocity: -1.5 m).
  const Scenario s = straight(5.0);
  for (int i = 0; i <= 5; ++i) ASSERT_TRUE(tick(s, i, 1.0 * i, 1.0 * (i - 1)).optimized.has_value());
  const Pose3 x5 = chain.state().pose();
  const gtsam::NavState predicted = integrate(s, 5.0, 6.0).predict(chain.state(), chain.bias());
  EXPECT_NEAR(x5.between(predicted.pose()).x(), 3.5, 0.02);
  EXPECT_NEAR(predicted.v().x(), 2.0, 0.02);

  TickOutcome out = tick(s, 6, 6.0, 5.0);
  ASSERT_TRUE(out.optimized.has_value());
  out = tick(s, 7, 7.0, 6.0);
  ASSERT_TRUE(out.optimized.has_value());
  EXPECT_NEAR(spacing(*out.optimized, 5), 3.5, 0.02);
  EXPECT_NEAR(spacing(*out.optimized, 6), 2.0, 0.02);
  EXPECT_NEAR(out.optimized->at<Vector3>(ImuChain::velocityKey(X(7))).x(), 2.0, 0.02);
}

TEST_F(ImuChainTest, TurningKeepsTheTruePoses)
{
  // Gravity and the velocity are handled in the frame of each state: a constant-speed circle stays on the truth.
  const Scenario s = circle();
  TickOutcome out;
  for (int i = 0; i < 12; ++i) {
    out = tick(s, i, 0.5 * i, 0.5 * (i - 1));
    ASSERT_TRUE(out.optimized.has_value());
    EXPECT_EQ(out.committed, TickOutcome::Commit::ALL);
  }
  for (int i = 0; i < 12; ++i) {
    const Pose3 err = s.pose(0.5 * i).between(out.optimized->at<Pose3>(X(i)));
    EXPECT_LT(err.translation().norm(), 0.02) << "x" << i;
    EXPECT_LT(Rot3::Logmap(err.rotation()).norm(), 0.002) << "x" << i;
  }
  EXPECT_NEAR((out.optimized->at<Vector3>(ImuChain::velocityKey(X(11))) - s.velocity(5.5)).norm(), 0.0, 0.03);
}

TEST_F(ImuChainTest, ChainRestartsWhenItsFactorDidNotEnterTheGraph)
{
  const Scenario s = straight(1e9);
  for (int i = 0; i <= 3; ++i) ASSERT_TRUE(tick(s, i, 1.0 * i, 1.0 * (i - 1)).optimized.has_value());
  ASSERT_TRUE(chain.inGraph());

  // x4's IMU factor is lost (the core kept only the creators' factors): v4/b4 do not exist.
  TickOutcome out = tick(s, 4, 4.0, 3.0, true, false);
  ASSERT_TRUE(out.optimized.has_value());
  EXPECT_FALSE(chain.inGraph());
  EXPECT_FALSE(out.optimized->exists(ImuChain::velocityKey(X(4))));

  // x5: the chain restarts at x4 with priors; the velocity prior is the carried 5 m/s, not zero.
  out = tick(s, 5, 5.0, 4.0);
  ASSERT_TRUE(out.optimized.has_value());
  EXPECT_TRUE(last_link_started);
  EXPECT_EQ(out.committed, TickOutcome::Commit::ALL);
  EXPECT_EQ(out.dropped.size(), 0u);
  EXPECT_TRUE(chain.inGraph());
  EXPECT_NEAR(out.optimized->at<Vector3>(ImuChain::velocityKey(X(4))).x(), 5.0, 0.02);
  EXPECT_NEAR(spacing(*out.optimized, 4), 5.0, 0.01);
}

TEST_F(ImuChainTest, UnusableWindowRestartsTheChainAtTheNewState)
{
  const Scenario s = straight(1e9);
  for (int i = 0; i <= 2; ++i) ASSERT_TRUE(tick(s, i, 1.0 * i, 1.0 * (i - 1)).optimized.has_value());
  TickOutcome out = tick(s, 3, 3.0, 2.0, /*imu_usable=*/false);
  ASSERT_TRUE(out.optimized.has_value());
  EXPECT_FALSE(chain.inGraph());
  out = tick(s, 4, 4.0, 3.0);
  ASSERT_TRUE(out.optimized.has_value());
  EXPECT_TRUE(last_link_started);
  EXPECT_EQ(out.committed, TickOutcome::Commit::ALL);
  EXPECT_NEAR(spacing(*out.optimized, 3), 5.0, 0.01);
  // v2 and v3 are separate chains: nothing links them
  EXPECT_TRUE(out.optimized->exists(ImuChain::velocityKey(X(2))));
  EXPECT_TRUE(out.optimized->exists(ImuChain::velocityKey(X(3))));
}

TEST_F(ImuChainTest, BiasIsEstimatedOnline)
{
  // A 0.01 rad/s yaw-rate offset the warm-up did not see (prior: zero bias, loose): the circle's truth stays and the
  // gyro bias estimate moves to the offset.
  eidos::ImuChainParams loose_prior;
  loose_prior.gyr_bias_sigma = 0.02;
  chain.setParams(loose_prior);
  Scenario s = circle();
  const auto true_gyr = s.gyr;
  s.gyr = [true_gyr](double t) { return Vector3(true_gyr(t) + Vector3(0, 0, 0.01)); };
  TickOutcome out;
  for (int i = 0; i < 20; ++i) ASSERT_TRUE((out = tick(s, i, 0.5 * i, 0.5 * (i - 1))).optimized.has_value());
  EXPECT_NEAR(chain.bias().gyroscope().z(), 0.01, 0.003);
  const Pose3 err = s.pose(9.5).between(out.optimized->at<Pose3>(X(19)));
  EXPECT_LT(Rot3::Logmap(err.rotation()).norm(), 0.01);
}

TEST_F(ImuChainTest, BiasRandomWalkGrowsWithTheRootOfTheWindow)
{
  // Defaults 1e-3 m/s^2 and 3e-5 rad/s per sqrt(s)
  const Scenario s = straight(1e9);
  chain.skip(X(0), s.pose(0.0));
  const ImuChain::Link link = chain.link(X(1), integrate(s, 0.0, 4.0));
  const gtsam::BetweenFactor<gtsam::imuBias::ConstantBias> * walk = nullptr;
  for (const auto & f : link.factors) {
    if (auto * b = dynamic_cast<const gtsam::BetweenFactor<gtsam::imuBias::ConstantBias> *>(f.get())) walk = b;
  }
  ASSERT_NE(walk, nullptr);
  const auto * noise = dynamic_cast<const gtsam::noiseModel::Diagonal *>(walk->noiseModel().get());
  ASSERT_NE(noise, nullptr);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(noise->sigmas()(i), 1e-3 * 2.0, 1e-9) << "accelerometer axis " << i;
    EXPECT_NEAR(noise->sigmas()(3 + i), 3e-5 * 2.0, 1e-10) << "gyro axis " << i;
  }
}

TEST(ImuWindow, AcceptsThePreintegratedNineByNineCovariance)
{
  auto params = gtsam::PreintegrationParams::MakeSharedU(kG);
  params->accelerometerCovariance = 9e-6 * Eigen::Matrix3d::Identity();
  params->gyroscopeCovariance = 1e-6 * Eigen::Matrix3d::Identity();
  params->integrationCovariance = 1e-4 * Eigen::Matrix3d::Identity();
  gtsam::PreintegratedImuMeasurements pim(params, gtsam::imuBias::ConstantBias());
  for (int i = 0; i < 200; ++i) pim.integrateMeasurement(Vector3(0, 0, kG), Vector3::Zero(), kImuDt);
  EXPECT_EQ(eidos::checkImuWindow(200, pim.deltaTij(), 1.0, pim.preintMeasCov(), 0.1), eidos::ImuWindowCheck::kOk);
  EXPECT_EQ(
    eidos::checkImuWindow(200, 1.0, 1.0, Eigen::MatrixXd::Zero(9, 9), 0.1), eidos::ImuWindowCheck::kBadCovariance);
}

/// A car-like motion: heading accelerating from 0.2 rad/s (yaw acceleration 0.3 rad/s^2), body roll oscillating at
/// 1 Hz, speed 5 m/s + 1 m/s^2 along the heading. Base (body origin) truth and the readings of an IMU at `arm`.
struct LeverArmScenario
{
  static Rot3 rot(double t)
  {
    return Rot3::Yaw(0.2 * t + 0.15 * t * t) * Rot3::Roll(0.02 * std::sin(2.0 * M_PI * t));
  }

  static Vector3 velocity(double t)
  {
    const double yaw = 0.2 * t + 0.15 * t * t;
    return (5.0 + t) * Vector3(std::cos(yaw), std::sin(yaw), 0);
  }

  static Vector3 acceleration(double t)  // of the body origin, world frame
  {
    const double yaw = 0.2 * t + 0.15 * t * t;
    const double yaw_rate = 0.2 + 0.3 * t;
    return Vector3(std::cos(yaw), std::sin(yaw), 0) + (5.0 + t) * yaw_rate * Vector3(-std::sin(yaw), std::cos(yaw), 0);
  }

  static Point3 position(double t)  // trapezoid over 1e-4 s steps from the origin at t = 0
  {
    Point3 p = Point3::Zero();
    const int n = static_cast<int>(std::round(t / 1e-4));
    for (int k = 0; k < n; ++k) p += 0.5e-4 * (velocity(k * 1e-4) + velocity((k + 1) * 1e-4));
    return p;
  }

  static Vector3 gyr(double t)  // body frame, central difference
  {
    const double h = 1e-5;
    return Rot3::Logmap(rot(t - h).between(rot(t + h))) / (2.0 * h);
  }

  /// Specific force at a point `arm` (body frame) of the body, in the body frame (no gravity): the origin's
  /// acceleration plus the second derivative of R * arm, by central difference.
  static Vector3 acc(double t, const Vector3 & arm)
  {
    const double h = 1e-4;
    const Vector3 arm_acc = (rot(t + h) * arm - 2.0 * (rot(t) * arm) + rot(t - h) * arm) / (h * h);
    return rot(t).unrotate(acceleration(t) + arm_acc);
  }
};

TEST(LeverArm, MovesTheReadingsToTheBodyOrigin)
{
  // IMU 1 m behind and 0.84 m above the body origin. Integrate 1 s at 100 Hz (each reading taken mid-step, as the
  // plugin holds a sample's reading over the step before it) from the base's true state: compensated readings give
  // the same prediction as the body origin's own specific force; raw readings are off by decimetres per second.
  const Vector3 arm(-1.0, -0.15, 0.84);
  auto params = gtsam::PreintegrationParams::MakeSharedU(0.0);
  params->accelerometerCovariance = 3e-4 * Eigen::Matrix3d::Identity();
  params->gyroscopeCovariance = 1e-6 * Eigen::Matrix3d::Identity();
  params->integrationCovariance = 1e-4 * Eigen::Matrix3d::Identity();
  gtsam::PreintegratedImuMeasurements origin(params), compensated(params), raw(params);
  eidos::LeverArm lever(arm);
  const double t_i = 0.5, dt = 0.01;
  lever.compensate(t_i - 0.5 * dt, LeverArmScenario::acc(t_i - 0.5 * dt, arm), LeverArmScenario::gyr(t_i - 0.5 * dt));
  for (int k = 1; k <= 100; ++k) {
    const double t = t_i + k * dt - 0.5 * dt;
    const Vector3 w = LeverArmScenario::gyr(t);
    const Vector3 a_imu = LeverArmScenario::acc(t, arm);
    origin.integrateMeasurement(LeverArmScenario::acc(t, Vector3::Zero()), w, dt);
    compensated.integrateMeasurement(lever.compensate(t, a_imu, w), w, dt);
    raw.integrateMeasurement(a_imu, w, dt);
  }
  const gtsam::NavState start(
    Pose3(LeverArmScenario::rot(t_i), LeverArmScenario::position(t_i)), LeverArmScenario::velocity(t_i));
  const gtsam::imuBias::ConstantBias zero;
  const gtsam::NavState by_origin = origin.predict(start, zero);
  const gtsam::NavState by_compensated = compensated.predict(start, zero);
  const gtsam::NavState by_raw = raw.predict(start, zero);
  const Point3 p_true = LeverArmScenario::position(t_i + 1.0);
  const Vector3 v_true = LeverArmScenario::velocity(t_i + 1.0);
  // The integration scheme itself (rotation held over each step) is good to about 1 cm here.
  EXPECT_LT((by_origin.position() - p_true).norm(), 0.01);
  EXPECT_LT((by_origin.velocity() - v_true).norm(), 0.015);
  EXPECT_LT((by_compensated.position() - by_origin.position()).norm(), 0.002);
  EXPECT_LT((by_compensated.velocity() - by_origin.velocity()).norm(), 0.003);
  EXPECT_GT((by_raw.velocity() - v_true).norm(), 0.1);
  EXPECT_GT((by_raw.position() - p_true).norm(), 0.1);
}

TEST(LeverArm, ZeroArmAndLongStepsLeaveTheReadingAlone)
{
  eidos::LeverArm none;
  const Vector3 a(0.3, -0.2, 9.8), w(0.1, 0.2, 0.5);
  none.compensate(0.0, a, Vector3::Zero());
  EXPECT_TRUE(none.compensate(0.01, a, w).isApprox(a));
  // With an arm, a step longer than max_dt (an IMU dropout) gets no tangential term, only the centripetal one.
  eidos::LeverArm lever(Vector3(-1.0, 0, 0), 0.1);
  lever.compensate(0.0, a, Vector3::Zero());
  const Vector3 after_gap = lever.compensate(0.5, a, Vector3(0, 0, 0.5));
  EXPECT_TRUE(after_gap.isApprox(a - Vector3(0, 0, 0.5).cross(Vector3(0, 0, 0.5).cross(Vector3(-1.0, 0, 0)))));
}

/// A drive on a plane with turns, speeding up and braking (lateral acceleration up to 2 m/s^2, longitudinal 1), the
/// body rolled by a constant angle, and an IMU whose axes are yawed by `imu_yaw` from where the extrinsic puts them:
/// the readings handed out are what the plugin has after rotating with the TF, a_used = Rz(-imu_yaw) a_true.
struct DriveScenario
{
  explicit DriveScenario(double imu_yaw, double roll = 0.0)
  : misalignment(Rot3::Yaw(imu_yaw))
  , tilt(Rot3::Roll(roll))
  {
    // Positions by trapezoid over 1 ms steps
    positions.reserve(kSteps + 1);
    positions.push_back(Point3::Zero());
    for (int k = 0; k < kSteps; ++k) {
      positions.push_back(positions.back() + 0.5 * kStep * (velocity(k * kStep) + velocity((k + 1) * kStep)));
    }
  }

  static double yawRate(double t)
  {
    return 0.25 * std::sin(0.35 * t);
  }

  static double yaw(double t)
  {
    return 0.25 / 0.35 * (1.0 - std::cos(0.35 * t));
  }

  static double speed(double t)
  {
    return 6.0 + 2.0 * std::sin(0.5 * t);
  }

  static Vector3 velocity(double t)
  {
    return speed(t) * Vector3(std::cos(yaw(t)), std::sin(yaw(t)), 0);
  }

  Pose3 pose(double t) const
  {
    return Pose3(Rot3::Yaw(yaw(t)) * tilt, positions.at(static_cast<std::size_t>(std::lround(t / kStep))));
  }

  /// Specific force (with gravity) and angular rate in the true body frame
  Vector3 trueAcc(double t) const
  {
    return tilt.unrotate(Vector3(std::cos(0.5 * t), speed(t) * yawRate(t), kG));
  }

  Vector3 trueGyr(double t) const
  {
    return tilt.unrotate(Vector3(0, 0, yawRate(t)));
  }

  /// The window (t0, t1] at 200 Hz, each reading taken mid-step and rotated by `applied` (the yaw estimate) first.
  gtsam::PreintegratedImuMeasurements integrate(
    const boost::shared_ptr<gtsam::PreintegrationParams> & params,
    double t0,
    double t1,
    double applied,
    const gtsam::imuBias::ConstantBias & bias = gtsam::imuBias::ConstantBias()) const
  {
    gtsam::PreintegratedImuMeasurements pim(params, bias);
    const Rot3 used = Rot3::Yaw(applied) * misalignment.inverse();
    const int k0 = static_cast<int>(std::lround(t0 / kImuDt));
    const int k1 = static_cast<int>(std::lround(t1 / kImuDt));
    for (int k = k0 + 1; k <= k1; ++k) {
      const double t = (k - 0.5) * kImuDt;
      pim.integrateMeasurement(used.rotate(trueAcc(t)), used.rotate(trueGyr(t)), kImuDt);
    }
    return pim;
  }

  static constexpr double kStep = 1e-3;
  static constexpr int kSteps = 100000;  // 100 s
  Rot3 misalignment;
  Rot3 tilt;
  std::vector<Point3> positions;
};

boost::shared_ptr<gtsam::PreintegrationParams> pluginDefaults(double gravity)
{
  auto params = gtsam::PreintegrationParams::MakeSharedU(gravity);
  params->accelerometerCovariance = 3e-4 * Eigen::Matrix3d::Identity();
  params->gyroscopeCovariance = 1e-6 * Eigen::Matrix3d::Identity();
  params->integrationCovariance = 1e-4 * Eigen::Matrix3d::Identity();
  return params;
}

/// Feed `seconds` of the drive to a calibration in 0.8 s windows, the creator's relative positions with `noise` (m,
/// per horizontal axis). @return the yaw applied after each window.
std::vector<double> calibrateOver(
  eidos::ImuYawCalibration & calibration,
  const DriveScenario & drive,
  double seconds,
  double noise,
  double t_start = 0.0,
  unsigned seed = 7)
{
  const auto params = pluginDefaults(kG);
  std::mt19937 rng(seed);
  std::normal_distribution<double> gauss(0.0, 1.0);
  std::vector<double> applied;
  const double window = 0.8;
  for (int k = 1; k * window <= seconds + 1e-9; ++k) {
    const double t0 = t_start + (k - 1) * window, t1 = t_start + k * window;
    const auto pim = drive.integrate(params, t0, t1, calibration.applied());
    const Pose3 exact = drive.pose(t0).between(drive.pose(t1));
    const Pose3 measured(exact.rotation(), exact.translation() + noise * Vector3(gauss(rng), gauss(rng), 0));
    calibration.add(measured, pim, drive.pose(t0).rotation(), params->n_gravity);
    applied.push_back(calibration.applied());
  }
  return applied;
}

constexpr double kDeg = M_PI / 180.0;

TEST(ImuYawCalibration, FindsARotatedImuWithinOneTurn)
{
  // The IMU's axes are 3 deg from where the TF puts them, the creator's relative positions are good to 3 cm. The
  // first block (6.4 s: one turn while speeding up) gives the yaw to about half a degree, a minute to a few tenths,
  // and the creator's noise is found from the residuals.
  for (const double truth : {-3.0 * kDeg, 3.0 * kDeg, 6.0 * kDeg}) {
    const DriveScenario drive(truth);
    eidos::ImuYawCalibration calibration;
    calibration.configure(eidos::ImuYawParams{});
    EXPECT_EQ(calibration.applied(), 0.0);
    EXPECT_NEAR(calibration.sigma(), 0.05, 1e-12);  // the prior
    EXPECT_NEAR(calibration.windowSigma(), 0.05 * std::sqrt(8.0), 1e-12);  // one error shared by a block's windows
    const std::vector<double> applied = calibrateOver(calibration, drive, 80.0, 0.03);
    EXPECT_EQ(applied.at(6), 0.0) << "nothing is applied inside the first block";
    EXPECT_NEAR(applied.at(7), truth, 1.0 * kDeg) << "after the first block";
    EXPECT_NEAR(calibration.applied(), truth, 0.5 * kDeg) << "after 80 s, truth " << truth / kDeg << " deg";
    EXPECT_LT(calibration.sigma(), 0.4 * kDeg);
    EXPECT_GE(calibration.sigma(), 0.005 - 1e-12) << "never claimed better than the floor";
    EXPECT_EQ(calibration.blocks(), 12);
    EXPECT_EQ(calibration.rejectedBlocks(), 0);
    EXPECT_NEAR(calibration.poseNoise(), 0.03, 0.01);
  }
}

TEST(ImuYawCalibration, LeavesAnAlignedImuAlone)
{
  const DriveScenario drive(0.0);
  eidos::ImuYawCalibration calibration;
  calibration.configure(eidos::ImuYawParams{});
  calibrateOver(calibration, drive, 80.0, 0.03);
  EXPECT_NEAR(calibration.applied(), 0.0, 0.5 * kDeg);
  EXPECT_LT(calibration.sigma(), 0.4 * kDeg);
}

TEST(ImuYawCalibration, RemovesGravityAtTheStatesAttitude)
{
  // The body is rolled by 0.05 rad, so the accelerometer reads 0.5 m/s^2 of gravity sideways: over a block that is
  // 3 m/s, far more than the motion itself, unless the gravity of each window is taken out at the state's attitude.
  const double truth = 3.0 * kDeg;
  const DriveScenario drive(truth, 0.05);
  eidos::ImuYawCalibration calibration;
  calibration.configure(eidos::ImuYawParams{});
  calibrateOver(calibration, drive, 80.0, 0.03);
  EXPECT_NEAR(calibration.applied(), truth, 0.5 * kDeg);
  EXPECT_EQ(calibration.rejectedBlocks(), 0);
}

TEST(ImuYawCalibration, LeavesOutABlockInWhichTheCreatorJumped)
{
  const double truth = 3.0 * kDeg;
  const DriveScenario drive(truth);
  eidos::ImuYawCalibration calibration;
  calibration.configure(eidos::ImuYawParams{});
  calibrateOver(calibration, drive, 32.0, 0.03);  // 5 blocks
  ASSERT_EQ(calibration.blocks(), 5);
  const double before = calibration.applied();
  const double sigma_before = calibration.sigma();
  // One block whose third relative pose is 2 m off sideways (a wrong scan match)
  const auto params = pluginDefaults(kG);
  for (int k = 1; k <= 8; ++k) {
    const double t0 = 32.0 + (k - 1) * 0.8, t1 = 32.0 + k * 0.8;
    const Pose3 exact = drive.pose(t0).between(drive.pose(t1));
    const Pose3 measured(exact.rotation(), exact.translation() + Vector3(0, k == 3 ? 2.0 : 0.0, 0));
    calibration.add(
      measured, drive.integrate(params, t0, t1, calibration.applied()), drive.pose(t0).rotation(), params->n_gravity);
  }
  EXPECT_EQ(calibration.rejectedBlocks(), 1);
  EXPECT_EQ(calibration.blocks(), 5);
  EXPECT_EQ(calibration.applied(), before);
  EXPECT_EQ(calibration.sigma(), sigma_before);
  // A gap in the chain ends the open block: three windows are a block, two are dropped
  calibrateOver(calibration, drive, 2.4, 0.0, 40.0);
  EXPECT_TRUE(calibration.breakBlock() || calibration.blocks() == 6);
  EXPECT_EQ(calibration.blocks(), 6);
  calibrateOver(calibration, drive, 1.6, 0.0, 44.0);
  calibration.breakBlock();
  EXPECT_EQ(calibration.blocks(), 6);
}

TEST(ImuYawCalibration, KeepsThePriorWhenEstimationIsOffAndNothingWhenTheYawIsExact)
{
  const DriveScenario drive(3.0 * kDeg);
  eidos::ImuYawParams fixed;
  fixed.estimate = false;
  fixed.sigma = 0.02;
  eidos::ImuYawCalibration calibration;
  calibration.configure(fixed);
  calibrateOver(calibration, drive, 40.0, 0.03);
  EXPECT_EQ(calibration.applied(), 0.0);
  EXPECT_EQ(calibration.sigma(), 0.02);
  EXPECT_EQ(calibration.blocks(), 0);

  eidos::ImuYawParams exact;
  exact.sigma = 0.0;  // the extrinsic is trusted: nothing estimated, nothing added
  calibration.configure(exact);
  calibrateOver(calibration, drive, 40.0, 0.03);
  EXPECT_EQ(calibration.applied(), 0.0);
  EXPECT_EQ(calibration.sigma(), 0.0);
  const auto pim = drive.integrate(pluginDefaults(kG), 0.0, 0.8, 0.0);
  EXPECT_TRUE(eidos::ImuYawCalibration::withYawUncertainty(pim, 0.0).preintMeasCov().isApprox(pim.preintMeasCov()));
}

TEST(ImuYawCalibration, YawUncertaintyLoosensTheWindowAcrossItsVelocityChange)
{
  // 1 s of braking at 2 m/s^2 along x, level: dV = (-2, 0, g), dP = (-1, 0, g / 2). A yaw error d of the IMU's axes
  // moves them by d * z x (.): 2 d m/s and 1 d m sideways, nothing along x or z.
  const auto params = pluginDefaults(kG);
  gtsam::PreintegratedImuMeasurements pim(params, gtsam::imuBias::ConstantBias());
  for (int i = 0; i < 200; ++i) pim.integrateMeasurement(Vector3(-2.0, 0, kG), Vector3::Zero(), kImuDt);
  const double sigma = 0.05;
  const auto loosened = eidos::ImuYawCalibration::withYawUncertainty(pim, sigma);
  const gtsam::Matrix9 added = loosened.preintMeasCov() - pim.preintMeasCov();
  // preintMeasCov order: rotation, position, velocity
  EXPECT_NEAR(added(7, 7), sigma * sigma * 4.0, 1e-9);  // v_y
  EXPECT_NEAR(added(4, 4), sigma * sigma * 1.0, 1e-9);  // p_y
  EXPECT_NEAR(added(4, 7), sigma * sigma * 2.0, 1e-9);  // fully correlated
  EXPECT_NEAR(added(6, 6), 0.0, 1e-12);  // v_x
  EXPECT_NEAR(added(8, 8), 0.0, 1e-12);  // v_z
  EXPECT_NEAR(added(3, 3), 0.0, 1e-12);  // p_x
  const gtsam::Matrix3 added_rotation = added.block(0, 0, 3, 3);
  EXPECT_LT(added_rotation.norm(), 1e-12);  // no rotation in the window
  // The measurement itself is untouched, and the covariance is still usable
  EXPECT_TRUE(loosened.deltaVij().isApprox(pim.deltaVij()));
  EXPECT_TRUE(loosened.deltaPij().isApprox(pim.deltaPij()));
  EXPECT_EQ(loosened.deltaTij(), pim.deltaTij());
  EXPECT_EQ(
    eidos::checkImuWindow(200, loosened.deltaTij(), 1.0, loosened.preintMeasCov(), 0.1), eidos::ImuWindowCheck::kOk);
}

/// The drive through the core's tick commit and ISAM2 with a creator like LISO (exact relative poses, 0.1 m / 0.01
/// rad), the IMU's axes yawed by `imu_yaw`, with or without the yaw calibration in the loop as ImuFactor runs it.
struct RotatedImuRun
{
  double max_position_error = 0.0;  ///< of each state right after its first optimisation (m)
  double max_bias = 0.0;  ///< largest accelerometer bias estimate (m/s^2)
  double final_bias = 0.0;  ///< accelerometer bias estimate at the end (m/s^2)
  double yaw = 0.0;  ///< final yaw estimate
};

class RotatedImuTest : public ImuChainTest
{
protected:
  RotatedImuRun run(double imu_yaw, const eidos::ImuYawParams & yaw_params)
  {
    const DriveScenario drive(imu_yaw);
    eidos::ImuYawCalibration calibration;
    calibration.configure(yaw_params);
    RotatedImuRun result;
    const double window = 0.8;
    for (int i = 0; i <= 75; ++i) {
      const double t = i * window, t_prev = (i - 1) * window;
      TickInput in;
      Pose3 initial = drive.pose(t);
      if (chain.hasLast()) {
        // As LISO: the new state's initial estimate is the optimised previous pose moved by the measured step
        const Pose3 previous = chain.state().pose();
        const Pose3 step = drive.pose(t_prev).between(drive.pose(t));
        initial = previous * step;
        auto noise =
          gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.01, 0.01, 0.01, 0.1, 0.1, 0.1).finished());
        in.factors.push_back(
          {gtsam::make_shared<gtsam::BetweenFactor<Pose3>>(X(i - 1), X(i), step, noise), "liso", Role::CREATOR});
        const auto pim = drive.integrate(params, t_prev, t, calibration.applied(), chain.bias());
        ImuChain::Link link =
          chain.link(X(i), eidos::ImuYawCalibration::withYawUncertainty(pim, calibration.windowSigma()));
        calibration.add(previous.between(initial), pim, previous.rotation(), params->n_gravity);
        for (auto & f : link.factors) in.factors.push_back({f, "imu_factor", Role::LATCHED});
        for (const auto & kv : link.values) in.values.insert(kv.key, kv.value);
      } else {
        chain.skip(X(i), initial);
      }
      in.states.push_back({X(i), t, "liso", initial});
      TickOutcome out = eidos::commitTick(opt, in, policy);
      EXPECT_TRUE(out.optimized.has_value()) << "state " << i;
      if (!out.optimized) break;
      EXPECT_EQ(out.committed, TickOutcome::Commit::ALL) << "state " << i;
      if (out.anchored) policy.anchor_due = false;
      policy.last_state = X(i);
      chain.update(*out.optimized);
      const Pose3 estimate = out.optimized->at<Pose3>(X(i));
      result.max_position_error =
        std::max(result.max_position_error, (estimate.translation() - drive.pose(t).translation()).norm());
      result.max_bias = std::max(result.max_bias, chain.bias().accelerometer().norm());
    }
    result.yaw = calibration.applied();
    result.final_bias = chain.bias().accelerometer().norm();
    return result;
  }
};

TEST_F(RotatedImuTest, AnUncalibratedYawBendsTheTrajectory)
{
  // The IMU's axes 3 deg off and the factor claiming its nominal covariance. The creator alone would stay on the
  // truth (its steps are exact); the IMU chain pulls the states metres off and the accelerometer bias states absorb
  // the cross-coupled acceleration (3.4 m and 0.09 m/s^2 here).
  eidos::ImuYawParams trusted;
  trusted.sigma = 0.0;
  const RotatedImuRun r = run(3.0 * kDeg, trusted);
  EXPECT_GT(r.max_position_error, 1.0);
  EXPECT_GT(r.max_bias, 0.05);
}

TEST_F(RotatedImuTest, TheCalibratedChainStaysOnTheCreatorsTrajectory)
{
  // The same IMU with the defaults: the first block's factors are loose across the velocity change (the yaw is only
  // known to its prior), then the yaw is found and applied. What is left (0.2 m) is from the first 6 s and inside
  // what the creator's own sigmas allow over that block; the bias estimate returns to zero.
  const RotatedImuRun r = run(3.0 * kDeg, eidos::ImuYawParams{});
  EXPECT_NEAR(r.yaw, 3.0 * kDeg, 0.3 * kDeg);
  EXPECT_LT(r.max_position_error, 0.3);
  EXPECT_LT(r.max_bias, 0.04);
  EXPECT_LT(r.final_bias, 0.01);
}

TEST_F(RotatedImuTest, AnAlignedImuIsNotDisturbedByTheCalibration)
{
  // 0.06 m over the minute is what the integration scheme gives against exact creator steps, with or without it.
  const RotatedImuRun r = run(0.0, eidos::ImuYawParams{});
  EXPECT_NEAR(r.yaw, 0.0, 0.2 * kDeg);
  EXPECT_LT(r.max_position_error, 0.08);
  EXPECT_LT(r.max_bias, 0.01);
}

TEST_F(RotatedImuTest, AConfiguredCorrectionIsAsGoodAsAnAlignedImu)
{
  // extrinsic.yaw_correction: the plugin rotates the readings by it in the callback, which leaves an aligned IMU;
  // with estimation off and a small sigma nothing else changes.
  eidos::ImuYawParams known;
  known.estimate = false;
  known.sigma = 0.005;
  const RotatedImuRun r = run(0.0, known);
  EXPECT_EQ(r.yaw, 0.0);
  EXPECT_LT(r.max_position_error, 0.08);
  EXPECT_LT(r.max_bias, 0.01);
}

TEST(RelativeRotationFactor, MeasuresTheRelativeRotationOnlyAndItsJacobiansAreExact)
{
  const Pose3 a(Rot3::RzRyRx(0.02, -0.03, 0.4), Point3(1, 2, 3));
  const Rot3 step = Rot3::RzRyRx(0.01, 0.02, 0.15);
  const Pose3 b(a.rotation() * step, Point3(-4, 5, 0.5));
  const auto noise = gtsam::noiseModel::Isotropic::Sigma(3, 0.002);
  const eidos::RelativeRotationFactor exact(X(0), X(1), step, noise);
  EXPECT_LT(exact.evaluateError(a, b).norm(), 1e-12);
  // The positions do not enter
  EXPECT_LT(exact.evaluateError(Pose3(a.rotation(), Point3(9, 9, 9)), b).norm(), 1e-12);

  // Off the measurement: the error is the rotation still missing, and the Jacobians match numerical ones
  const eidos::RelativeRotationFactor off(X(0), X(1), step * Rot3::RzRyRx(0.004, -0.002, 0.03), noise);
  gtsam::Matrix H_a, H_b;
  const gtsam::Vector error = off.evaluateError(a, b, H_a, H_b);
  EXPECT_NEAR(error.norm(), Rot3::Logmap(Rot3::RzRyRx(0.004, -0.002, 0.03)).norm(), 1e-9);
  const std::function<gtsam::Vector(const Pose3 &, const Pose3 &)> f = [&off](const Pose3 & p, const Pose3 & q) {
    return off.evaluateError(p, q);
  };
  const gtsam::Matrix N_a = gtsam::numericalDerivative21<gtsam::Vector, Pose3, Pose3>(f, a, b);
  const gtsam::Matrix N_b = gtsam::numericalDerivative22<gtsam::Vector, Pose3, Pose3>(f, a, b);
  ASSERT_EQ(H_a.rows(), 3);
  ASSERT_EQ(H_a.cols(), 6);
  EXPECT_LT((H_a - N_a).norm(), 1e-6);
  EXPECT_LT((H_b - N_b).norm(), 1e-6);
  EXPECT_LT(H_a.rightCols<3>().norm(), 1e-12);
  EXPECT_EQ(off.dim(), 3u);  // below 6: the core does not count it as a link between two states
}

TEST(CreatorRotationAnchor, AnchorsWhereTheGyroConfirmsTheCreatorAndLeavesTheGyroAloneWhereItDoesNot)
{
  const DriveScenario drive(0.0);
  const auto params = pluginDefaults(kG);
  const auto pim = drive.integrate(params, 8.0, 8.8, 0.0);
  const Rot3 gyro = pim.deltaRij();
  eidos::CreatorRotationParams anchor_params;  // gate 0.05 rad
  anchor_params.sigma = 0.002;

  // The creator 1.5 mrad off the gyro in yaw: anchored on the creator's value
  const Rot3 creator = gyro * Rot3::Yaw(0.0015);
  const auto anchored = eidos::CreatorRotationAnchor::make(X(3), X(4), creator, pim, anchor_params);
  ASSERT_TRUE(anchored.factor);
  EXPECT_FALSE(anchored.gated);
  EXPECT_NEAR(anchored.disagreement, 0.0015, 1e-6);
  const auto factor = boost::dynamic_pointer_cast<eidos::RelativeRotationFactor>(anchored.factor);
  ASSERT_TRUE(factor);
  EXPECT_TRUE(factor->measured().equals(creator, 1e-12));
  EXPECT_EQ(factor->keys().size(), 2u);
  EXPECT_EQ(factor->keys()[0], X(3));
  EXPECT_EQ(factor->keys()[1], X(4));
  // The window: rotation rows loosened to 5 anchor sigmas, everything else (and the measurement) as it was
  const gtsam::Matrix9 added = anchored.pim.preintMeasCov() - pim.preintMeasCov();
  const gtsam::Matrix3 added_rotation = added.topLeftCorner<3, 3>();
  EXPECT_TRUE(added_rotation.isApprox(0.01 * 0.01 * gtsam::Matrix3::Identity(), 1e-9));
  gtsam::Matrix9 rest = added;
  rest.topLeftCorner<3, 3>().setZero();
  EXPECT_LT(rest.norm(), 1e-15);
  EXPECT_TRUE(anchored.pim.deltaRij().equals(pim.deltaRij(), 1e-12));
  EXPECT_TRUE(anchored.pim.deltaVij().isApprox(pim.deltaVij()));
  EXPECT_EQ(
    eidos::checkImuWindow(160, anchored.pim.deltaTij(), 0.8, anchored.pim.preintMeasCov(), 0.1),
    eidos::ImuWindowCheck::kOk);

  // A failed match (4 deg off the gyro): no anchor, the window untouched, reported as gated
  const auto failed = eidos::CreatorRotationAnchor::make(X(3), X(4), gyro * Rot3::Yaw(0.07), pim, anchor_params);
  EXPECT_FALSE(failed.factor);
  EXPECT_TRUE(failed.gated);
  EXPECT_NEAR(failed.disagreement, 0.07, 1e-6);
  EXPECT_TRUE(failed.pim.preintMeasCov().isApprox(pim.preintMeasCov()));

  // sigma 0: the gyro alone
  anchor_params.sigma = 0.0;
  const auto off = eidos::CreatorRotationAnchor::make(X(3), X(4), creator, pim, anchor_params);
  EXPECT_FALSE(off.factor);
  EXPECT_FALSE(off.gated);
  EXPECT_TRUE(off.pim.preintMeasCov().isApprox(pim.preintMeasCov()));
}

/// A creator that matches scans against a map, as LISO: every keyframe's position is right, its yaw carries noise
/// (here the keyframes' yaw is 4 mrad off from state 20 on, e.g. through a turn), and the BetweenFactor is the
/// relative pose of those estimates with LISO's sigmas (0.1 m, 31 mrad yaw). The IMU is exact.
struct MapCreatorRun
{
  double max_position_error = 0.0;  ///< of each state right after its first optimisation (m)
  double final_position_error = 0.0;
  double max_yaw_off_creator = 0.0;  ///< |yaw of the state - the creator's yaw| (rad), states 25 onwards
  double max_gyro_bias = 0.0;  ///< rad/s
};

class MapCreatorTest : public ImuChainTest
{
protected:
  static Pose3 creatorPose(const DriveScenario & drive, int i, double t)
  {
    const Pose3 truth = drive.pose(t);
    return Pose3(truth.rotation() * Rot3::Yaw(i >= 20 ? 0.004 : 0.0), truth.translation());
  }

  MapCreatorRun run(const eidos::CreatorRotationParams & anchor_params, double acc_cov)
  {
    params->accelerometerCovariance = acc_cov * Eigen::Matrix3d::Identity();
    const DriveScenario drive(0.0);
    MapCreatorRun result;
    const double window = 0.8;
    for (int i = 0; i <= 75; ++i) {
      const double t = i * window, t_prev = (i - 1) * window;
      TickInput in;
      Pose3 initial = creatorPose(drive, i, t);
      if (chain.hasLast()) {
        const Pose3 previous = chain.state().pose();
        const Pose3 step = creatorPose(drive, i - 1, t_prev).between(creatorPose(drive, i, t));
        initial = previous * step;
        auto noise =
          gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.001, 0.001, 0.0316, 0.1, 0.1, 0.0707).finished());
        in.factors.push_back(
          {gtsam::make_shared<gtsam::BetweenFactor<Pose3>>(X(i - 1), X(i), step, noise), "liso", Role::CREATOR});
        const auto pim = drive.integrate(params, t_prev, t, 0.0, chain.bias());
        // As ImuFactor::latchFactor: the creator's relative rotation is previous -> initial
        const auto anchor =
          eidos::CreatorRotationAnchor::make(X(i - 1), X(i), previous.between(initial).rotation(), pim, anchor_params);
        ImuChain::Link link = chain.link(X(i), anchor.pim);
        if (anchor.factor) link.factors.push_back(anchor.factor);
        EXPECT_FALSE(anchor.gated) << "state " << i;
        for (auto & f : link.factors) in.factors.push_back({f, "imu_factor", Role::LATCHED});
        for (const auto & kv : link.values) in.values.insert(kv.key, kv.value);
      } else {
        chain.skip(X(i), initial);
      }
      in.states.push_back({X(i), t, "liso", initial});
      TickOutcome out = eidos::commitTick(opt, in, policy);
      EXPECT_TRUE(out.optimized.has_value()) << "state " << i;
      if (!out.optimized) break;
      EXPECT_EQ(out.committed, TickOutcome::Commit::ALL) << "state " << i;
      if (out.anchored) policy.anchor_due = false;
      policy.last_state = X(i);
      chain.update(*out.optimized);
      const Pose3 estimate = out.optimized->at<Pose3>(X(i));
      result.final_position_error = (estimate.translation() - drive.pose(t).translation()).norm();
      result.max_position_error = std::max(result.max_position_error, result.final_position_error);
      if (i >= 25) {
        const double off = Rot3::Logmap(creatorPose(drive, i, t).rotation().between(estimate.rotation())).norm();
        result.max_yaw_off_creator = std::max(result.max_yaw_off_creator, off);
      }
      result.max_gyro_bias = std::max(result.max_gyro_bias, chain.bias().gyroscope().norm());
    }
    return result;
  }
};

TEST_F(MapCreatorTest, TheGyroAloneTurnsTheCreatorsStepsIntoAPositionError)
{
  // The gyro (0.75 mrad per window) overrules the creator's 4 mrad yaw step (declared at 31 mrad): the states keep
  // the true yaw, and every later creator step, expressed in the creator's own 4 mrad-off frame, is rotated by those
  // 4 mrad: 2 cm per 5 m step, in the same direction every time. An exact accelerometer at its own weight (acc_cov
  // 3e-4) does not hold the positions either (1.07 m).
  eidos::CreatorRotationParams gyro_alone;
  gyro_alone.sigma = 0.0;
  const MapCreatorRun r = run(gyro_alone, 3e-2);
  EXPECT_GT(r.final_position_error, 0.5);  // 0.89 m after 55 steps
  EXPECT_GT(r.max_yaw_off_creator, 0.003);
}

TEST_F(MapCreatorTest, TheAnchoredChainKeepsTheCreatorsPositions)
{
  // Defaults: the states' relative rotation is the creator's (the gyro confirms it to 4 mrad, far inside the gate),
  // its steps stay where it measured them, and the gyro bias estimate is not pushed around by the creator's noise.
  const MapCreatorRun r = run(eidos::CreatorRotationParams{}, 3e-2);
  EXPECT_LT(r.max_position_error, 0.05);
  EXPECT_LT(r.max_yaw_off_creator, 0.001);
  EXPECT_LT(r.max_gyro_bias, 1e-4);
}

TEST_F(MapCreatorTest, TheAnchorHoldsAtTheSensorsOwnAccelerometerWeightToo)
{
  // With acc_cov 3e-4 instead of the default 3e-2 the accelerometer rows outweigh the creator's steps, and with an
  // exact IMU they keep the positions as well.
  const MapCreatorRun r = run(eidos::CreatorRotationParams{}, 3e-4);
  EXPECT_LT(r.max_position_error, 0.06);
  EXPECT_LT(r.max_yaw_off_creator, 0.001);
}

TEST(GyroStill, GyroBiasPriorOnlyFromAStillWindow)
{
  std::vector<Vector3> parked(10, Vector3(0.001, -0.002, 0.001));
  std::vector<Vector3> turning(10, Vector3(0.0, 0.0, 0.2));
  EXPECT_TRUE(eidos::gyroStill(parked, 0.005));
  EXPECT_FALSE(eidos::gyroStill(turning, 0.005));
  EXPECT_FALSE(eidos::gyroStill(std::vector<Vector3>{}, 0.005));
}

}  // namespace
