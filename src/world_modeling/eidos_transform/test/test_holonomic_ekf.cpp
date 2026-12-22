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
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "eidos_transform/measurement_utils.hpp"
#include "eidos_transform/plugins/holonomic_ekf.hpp"

namespace
{

using eidos_transform::HolonomicEKF;
using eidos_transform::UpdateOptions;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;

constexpr std::array<bool, 6> kAll = {true, true, true, true, true, true};
constexpr std::array<bool, 6> kLinear = {false, false, false, true, true, true};

/// Local-EKF process noise of eidos_slam.yaml.
const std::vector<double> kProcessNoise = {
  1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-6, 1e-6, 1e-6};

class HolonomicEKFTest : public ::testing::Test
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

  void SetUp() override
  {
    createEkf({});
  }

  /// extra: parameters of the EKF instance "ekf" on top of the process noise.
  void createEkf(const std::vector<rclcpp::Parameter> & extra)
  {
    std::vector<rclcpp::Parameter> params = extra;
    params.emplace_back("ekf.process_noise", kProcessNoise);
    rclcpp::NodeOptions options;
    options.parameter_overrides(params);
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_holonomic_ekf", options);
    ekf_ = std::make_unique<HolonomicEKF>();
    ekf_->initialize("ekf", node_);
  }

  /// Body twist (angular, linear).
  static gtsam::Vector6 twist(double wz, double vx, double vy = 0.0)
  {
    gtsam::Vector6 v;
    v << 0.0, 0.0, wz, vx, vy, 0.0;
    return v;
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::unique_ptr<HolonomicEKF> ekf_;
};

TEST_F(HolonomicEKFTest, ResetVelocityStopsDeadReckoning)
{
  // Converge on 2 m/s forward, then the sources stop: the node holds the linear velocity at zero.
  for (int i = 0; i < 100; ++i) {
    ekf_->predict(0.01);
    ekf_->updateTwist(twist(0.0, 2.0), kAll, gtsam::Vector6::Constant(0.05), {});
  }
  ASSERT_NEAR(ekf_->velocity()(3), 2.0, 0.05);
  const Point3 at_stop = ekf_->pose().translation();
  for (int i = 0; i < 1000; ++i) {  // 10 s without sources
    ekf_->predict(0.01);
    ekf_->resetVelocity(kLinear);
  }
  EXPECT_LT((ekf_->pose().translation() - at_stop).norm(), 0.05);
  EXPECT_EQ(ekf_->velocity()(3), 0.0);

  // The reset DOFs are uncorrelated and uninformed: the next twist measurement takes over at once.
  ekf_->updateTwist(twist(0.0, 1.0), kLinear, gtsam::Vector6::Constant(0.05), {});
  EXPECT_NEAR(ekf_->velocity()(3), 1.0, 0.01);
}

TEST_F(HolonomicEKFTest, PredictCoversAStallAndRefusesAnImplausibleSpeed)
{
  const auto setSpeed = [&](double v) {
    ekf_->reset(Pose3());
    ekf_->updateTwist(twist(0.0, v), kAll, gtsam::Vector6::Constant(1e-6), {});
    ASSERT_NEAR(ekf_->velocity()(3), v, 1e-6);
  };
  // A 0.81 s tick stall at 9.9 m/s is a step of 8.02 m
  setSpeed(9.9);
  ekf_->predict(0.81);
  EXPECT_NEAR(ekf_->pose().x(), 8.02, 0.01);

  // A spike is not integrated, not even in a short step
  setSpeed(150.0);
  const double var_before = ekf_->poseCovariance()(3, 3);
  ekf_->predict(0.005);
  ekf_->predict(0.5);
  EXPECT_EQ(ekf_->pose().translation().norm(), 0.0);
  EXPECT_GT(ekf_->poseCovariance()(3, 3), var_before);
  // The twist that corrects it does not move the pose by it either
  ekf_->updateTwist(twist(0.0, 10.0), kAll, gtsam::Vector6::Constant(0.1), {});
  EXPECT_LT(ekf_->pose().translation().norm(), 1e-9);
}

/// Drive at 2 m/s for 1 s with pose + twist measurements so the state and covariance are settled.
static void settle(HolonomicEKF & ekf)
{
  for (int i = 1; i <= 100; ++i) {
    ekf.predict(0.01);
    ekf.updateTwist(
      (gtsam::Vector6() << 0, 0, 0, 2.0, 0, 0).finished(), kAll, gtsam::Vector6::Constant(0.05), UpdateOptions{});
    if (i % 10 == 0) {
      ekf.updatePose(Pose3(Rot3(), Point3(0.02 * i, 0, 0)), kAll, gtsam::Vector6::Constant(1e-3), UpdateOptions{});
    }
  }
}

static bool sameState(const HolonomicEKF & a, const eidos_transform::StateSnapshot & b)
{
  return a.pose().equals(b.pose, 1e-12) && (a.velocity() - b.velocity).norm() < 1e-12 &&
         (a.accelBias() - b.accel_bias).norm() < 1e-12;
}

TEST_F(HolonomicEKFTest, NonFiniteMeasurementsLeaveStateUntouched)
{
  settle(*ekf_);
  const auto before = ekf_->snapshot(0.0);
  const double nan = std::numeric_limits<double>::quiet_NaN();

  ekf_->updatePose(Pose3(Rot3(), Point3(nan, 0, 0)), kAll, gtsam::Vector6::Constant(1e-3), UpdateOptions{});
  EXPECT_TRUE(sameState(*ekf_, before));
  ekf_->updateTwist(twist(0.0, nan), kAll, gtsam::Vector6::Constant(0.05), UpdateOptions{});
  EXPECT_TRUE(sameState(*ekf_, before));
  ekf_->updateAcceleration(Eigen::Vector3d(nan, 0, 0), Eigen::Vector3d::Constant(0.1), 0.01);
  EXPECT_TRUE(sameState(*ekf_, before));
  ekf_->predict(nan);
  EXPECT_TRUE(sameState(*ekf_, before));
  EXPECT_TRUE(ekf_->snapshot(0.0).P.allFinite());

  // The filter keeps working afterwards
  ekf_->predict(0.01);
  ekf_->updateTwist(twist(0.0, 2.0), kAll, gtsam::Vector6::Constant(0.05), UpdateOptions{});
  EXPECT_TRUE(ekf_->pose().matrix().allFinite());
  EXPECT_NEAR(ekf_->velocity()(3), 2.0, 0.05);
}

TEST_F(HolonomicEKFTest, OutlierThresholdBoundsTwistOutlier)
{
  settle(*ekf_);
  UpdateOptions robust;
  robust.outlier_threshold = 5.0;
  // A lateral scan-matcher spike: a plain update would follow it, the robust one barely moves
  ekf_->updateTwist(twist(0.0, 2.0, 298.0), kAll, gtsam::Vector6::Constant(0.03), robust);
  EXPECT_LT(std::abs(ekf_->velocity()(4)), 0.5);
}

TEST_F(HolonomicEKFTest, OutlierThresholdStillAbsorbsPersistentOffset)
{
  settle(*ekf_);
  UpdateOptions robust;
  robust.outlier_threshold = 5.0;
  // A relocalisation-style 1.5 m jump that persists: bounded steps, but converges within a few seconds at 10 Hz
  const double x0 = ekf_->pose().translation().x();
  for (int i = 0; i < 50; ++i) {
    for (int k = 0; k < 10; ++k) ekf_->predict(0.01);
    const double x_true = x0 + 0.2 * (i + 1);
    ekf_->updatePose(Pose3(Rot3(), Point3(x_true + 1.5, 0, 0)), kAll, gtsam::Vector6::Constant(1e-3), robust);
    if (i == 0) {
      EXPECT_GT(x_true + 1.5 - ekf_->pose().translation().x(), 1.3);  // the first step is bounded
    }
  }
  EXPECT_NEAR(ekf_->pose().translation().x(), x0 + 0.2 * 50 + 1.5, 0.05);
}

/// Truth profile: body-frame forward speed and yaw rate as functions of time, and their rates.
struct Profile
{
  std::function<double(double)> v;  ///< forward speed (m/s)
  std::function<double(double)> a;  ///< dv/dt (m/s^2)
  std::function<double(double)> w;  ///< yaw rate (rad/s)
};

struct SimResult
{
  double max_vel_err = 0.0;  ///< max |v_est - v_true| (linear, m/s) after the first odometry update
  double max_lateral = 0.0;  ///< max |v_est_y| after settle
  double max_bias = 0.0;  ///< max |accel bias| after settle
  double final_bias = 0.0;  ///< |accel bias| at the end
};

/// Runs the node's local-EKF pipeline: 200 Hz predict, IMU (gyro twist + acceleration control input) at imu_rate,
/// LISO-like odometry (pose 1e-3, twist [5e-2 x3, twist_x, 3e-2, 3e-2]) at 10 Hz, eidos_slam process noise.
/// The filter starts at rest with an uninformed bias (sigma 1 m/s^2), so when the truth is already moving the first
/// velocity innovation briefly loads the bias; lateral and bias statistics are taken after `settle` seconds.
SimResult simulate(
  HolonomicEKF & ekf, const Profile & prof, double duration, double imu_rate, double twist_x, double settle = 3.0)
{
  const double tick = 0.005;
  const double imu_period = 1.0 / imu_rate;
  const double odom_period = 0.1;
  gtsam::Vector6 pose_noise = gtsam::Vector6::Constant(1e-3);
  gtsam::Vector6 twist_noise;
  twist_noise << 5e-2, 5e-2, 5e-2, twist_x, 3e-2, 3e-2;
  const std::array<bool, 6> ang = {true, true, true, false, false, false};

  Pose3 truth;
  double next_imu = imu_period;
  double next_odom = odom_period;
  double last_imu = 0.0;
  bool fused_odom = false;
  SimResult r;
  const int steps = static_cast<int>(std::round(duration / tick));
  for (int k = 1; k <= steps; ++k) {
    const double t = k * tick;
    for (int j = 0; j < 10; ++j) {
      const double tj = t - tick + (j + 0.5) * tick / 10.0;
      gtsam::Vector6 xi;
      xi << 0, 0, prof.w(tj), prof.v(tj), 0, 0;
      truth = truth.compose(Pose3::Expmap(xi * tick / 10.0));
    }
    ekf.predict(tick);
    if (t + 1e-9 >= next_imu) {
      next_imu += imu_period;
      const double v = prof.v(t), w = prof.w(t);
      // Gravity-free specific force in the body frame: dv/dt + omega x v = (a, w*v, 0)
      const Eigen::Vector3d acc(prof.a(t), w * v, 0.0);
      ekf.updateTwist((gtsam::Vector6() << 0, 0, w, 0, 0, 0).finished(), ang, gtsam::Vector6::Constant(1e-3), {});
      ekf.updateAcceleration(acc, Eigen::Vector3d::Constant(0.1), t - last_imu);
      last_imu = t;
    }
    if (t + 1e-9 >= next_odom) {
      next_odom += odom_period;
      ekf.updatePose(truth, kAll, pose_noise, {});
      ekf.updateTwist((gtsam::Vector6() << 0, 0, prof.w(t), prof.v(t), 0, 0).finished(), kAll, twist_noise, {});
      fused_odom = true;
    }
    if (fused_odom) {
      const gtsam::Vector6 vel = ekf.velocity();
      r.max_vel_err = std::max(r.max_vel_err, (vel.tail<3>() - Eigen::Vector3d(prof.v(t), 0, 0)).norm());
      if (t >= settle) {
        r.max_lateral = std::max(r.max_lateral, std::abs(vel(4)));
        r.max_bias = std::max(r.max_bias, ekf.accelBias().norm());
      }
    }
  }
  r.final_bias = ekf.accelBias().norm();
  return r;
}

/// A parked start under load: the first twists are scan-matching noise (0.5 m/s), then none arrives for 1.4 s.
struct NoisyStart
{
  double bias = 0.0;  ///< Largest |accel bias| (m/s^2)
  double speed = 0.0;  ///< |v| when the next twist arrives (m/s)
  double moved = 0.0;  ///< Displacement by then (m)
};

static NoisyStart noisyStart(HolonomicEKF & ekf)
{
  const gtsam::Vector6 noise = (gtsam::Vector6() << 5e-2, 5e-2, 5e-2, 1e-1, 3e-2, 3e-2).finished();
  NoisyStart r;
  for (int k = 0; k <= 300; ++k) {
    if (k > 0) {
      ekf.predict(0.005);
      ekf.updateAcceleration(Eigen::Vector3d::Zero(), Eigen::Vector3d::Constant(0.1), 0.005);
    }
    if (k == 0 || k == 10 || k == 20) {
      const double v = k == 10 ? 0.5 : 0.0;
      ekf.updateTwist((gtsam::Vector6() << 0, 0, 0, v, 0, 0).finished(), kAll, noise, {});
    }
    r.bias = std::max(r.bias, ekf.accelBias().norm());
  }
  r.speed = ekf.velocity().tail<3>().norm();
  r.moved = ekf.pose().translation().norm();
  return r;
}

TEST_F(HolonomicEKFTest, InitialBiasSigmaKeepsTwistNoiseOutOfTheBias)
{
  // The default: the bias takes up the noise (0.5 m/s in 50 ms) and runs away with the velocity
  const NoisyStart wide = noisyStart(*ekf_);
  EXPECT_GT(wide.bias, 1.0);

  const auto check = [&]() {
    const NoisyStart r = noisyStart(*ekf_);
    EXPECT_LT(r.bias, 0.15);
    EXPECT_LT(r.speed, 0.2);
    EXPECT_LT(r.moved, 0.3);
  };
  createEkf({rclcpp::Parameter("ekf.initial_bias_sigma", 0.05)});
  const Eigen::MatrixXd P = ekf_->snapshot(0.0).P;
  EXPECT_NEAR(P(12, 12), 2.5e-3, 1e-12);
  EXPECT_EQ(P(11, 11), 1.0);
  check();
  ekf_->reset(Pose3());  // the same after a reset
  check();

  // A negative sigma, or one whose square is not finite, gives the default
  for (const double sigma : {-1.0, 1e200}) {
    createEkf({rclcpp::Parameter("ekf.initial_bias_sigma", sigma)});
    EXPECT_EQ(ekf_->snapshot(0.0).P(12, 12), 1.0);
  }
}

TEST_F(HolonomicEKFTest, SmallInitialBiasSigmaStillLearnsARealBias)
{
  // Parked with a 0.04 m/s^2 bias
  createEkf({rclcpp::Parameter("ekf.initial_bias_sigma", 0.05)});
  const Eigen::Vector3d bias(0.04, -0.04, 0.0);
  for (int k = 1; k <= 4000; ++k) {
    ekf_->predict(0.005);
    ekf_->updateAcceleration(bias, Eigen::Vector3d::Constant(0.1), 0.005);
    if (k % 20 != 0) continue;
    ekf_->updatePose(Pose3(), kAll, gtsam::Vector6::Constant(1e-3), {});
    ekf_->updateTwist(gtsam::Vector6::Zero(), kAll, gtsam::Vector6::Constant(5e-2), {});
  }
  EXPECT_LT((ekf_->accelBias() - bias).norm(), 0.01);
}

TEST_F(HolonomicEKFTest, AccelerationTracksStraightLineAcceleration)
{
  // 1 m/s^2 for 3 s, then cruise
  const Profile prof{
    [](double t) { return std::min(t, 3.0); },
    [](double t) { return t < 3.0 ? 1.0 : 0.0; },
    [](double) { return 0.0; }};
  const SimResult r = simulate(*ekf_, prof, 10.0, 100.0, 0.1);
  EXPECT_LT(r.max_vel_err, 0.1);
  EXPECT_LT(r.max_bias, 0.05);

  // Parked, and cruising from a moving start, for 60 s: the bias stays small and settles to zero
  const Profile parked{[](double) { return 0.0; }, [](double) { return 0.0; }, [](double) { return 0.0; }};
  const Profile cruise{[](double) { return 10.0; }, [](double) { return 0.0; }, [](double) { return 0.0; }};
  for (double imu_rate : {100.0, 200.0}) {
    for (double twist_x : {0.1, 0.03}) {
      for (const Profile * steady : {&parked, &cruise}) {
        SetUp();
        const SimResult s = simulate(*ekf_, *steady, 60.0, imu_rate, twist_x);
        EXPECT_LT(s.max_vel_err, 0.2) << "imu " << imu_rate << " Hz, twist_x " << twist_x;
        EXPECT_LT(s.max_bias, 0.05) << "imu " << imu_rate << " Hz, twist_x " << twist_x;
        EXPECT_LT(s.final_bias, 0.01) << "imu " << imu_rate << " Hz, twist_x " << twist_x;
      }
    }
  }
}

TEST_F(HolonomicEKFTest, SteadyTurnKeepsBodyVelocityForward)
{
  // 10 m/s with yaw rate ramping 0 -> 0.5 rad/s -> 0 (entry, 20 s steady, exit). The accelerometer
  // reads the centripetal omega*v laterally; it must not leak into lateral velocity or the bias.
  const auto w = [](double t) {
    if (t < 5.0) return 0.0;
    if (t < 7.0) return 0.25 * (t - 5.0);
    if (t < 27.0) return 0.5;
    if (t < 29.0) return 0.5 - 0.25 * (t - 27.0);
    return 0.0;
  };
  const Profile prof{[](double) { return 10.0; }, [](double) { return 0.0; }, w};
  const SimResult r = simulate(*ekf_, prof, 35.0, 100.0, 0.1, 4.0);
  EXPECT_LT(r.max_lateral, 0.1);
  EXPECT_LT(r.max_vel_err, 0.15);
  EXPECT_LT(r.max_bias, 0.05);
}

TEST_F(HolonomicEKFTest, PositionOnlyUpdateConvergesDespiteYawMismatch)
{
  // A position-only source whose message carries an identity orientation while the EKF yaw is 2 rad
  ekf_->reset(Pose3(Rot3::Yaw(2.0), Point3(0, 0, 0)));
  const std::array<bool, 6> position = {false, false, false, true, true, true};
  ekf_->updatePose(Pose3(Rot3(), Point3(1.0, 0, 0)), position, gtsam::Vector6::Constant(1e-3), {});
  EXPECT_LT((ekf_->pose().translation() - Point3(1.0, 0, 0)).norm(), 0.01);
  EXPECT_NEAR(ekf_->pose().rotation().yaw(), 2.0, 1e-6);
}

TEST_F(HolonomicEKFTest, PoseOnlyUpdateDoesNotKickVelocity)
{
  // A 0.3 m map-frame correction (loop closure) must move the pose, not the velocity or the bias
  settle(*ekf_);
  const auto before = ekf_->snapshot(0.0);
  UpdateOptions pose_only;
  pose_only.pose_only = true;
  const Pose3 corrected = ekf_->pose().compose(Pose3(Rot3(), Point3(0.3, 0, 0)));
  ekf_->updatePose(corrected, kAll, gtsam::Vector6::Constant(1e-4), pose_only);
  EXPECT_LT((ekf_->pose().translation() - corrected.translation()).norm(), 0.01);
  EXPECT_LT((ekf_->velocity() - before.velocity).norm(), 1e-12);
  EXPECT_LT((ekf_->accelBias() - before.accel_bias).norm(), 1e-12);
  // Joseph form keeps the covariance symmetric positive semi-definite
  const Eigen::MatrixXd P = ekf_->snapshot(0.0).P;
  EXPECT_LT((P - P.transpose()).norm(), 1e-12);
  EXPECT_GT(Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(P).eigenvalues().minCoeff(), -1e-12);

  // The plain update does kick the velocity through the pose/velocity cross-covariance
  SetUp();
  settle(*ekf_);
  ekf_->updatePose(ekf_->pose().compose(Pose3(Rot3(), Point3(0.3, 0, 0))), kAll, gtsam::Vector6::Constant(1e-4), {});
  EXPECT_GT((ekf_->velocity() - before.velocity).norm(), 0.1);
}

/// After settle() (2 m/s, t = 1 s) the twist source dies; map poses (sigma 1e-3) keep arriving at 10 Hz for 3 s while
/// the car drives on at `speed`. The velocity is re-initialised once (the record's reset_velocity). With full gain
/// the map poses drive the velocity; pose_only updates are run as the node does when nothing observes the linear
/// motion (velocity held at zero every tick). Returns the final forward velocity and, in `worst`, the largest
/// position error over the last second.
static double mapPosesOnly(HolonomicEKF & ekf, double speed, bool full_gain, double & worst)
{
  const double tick = 0.005;
  ekf.resetVelocity(kLinear);
  UpdateOptions options;
  options.pose_only = !full_gain;
  worst = 0.0;
  for (int k = 1; k <= 600; ++k) {
    const double t = 1.0 + k * tick;
    ekf.predict(tick);
    if (!full_gain) ekf.resetVelocity(kLinear);
    const Point3 truth(2.0 + speed * (t - 1.0), 0, 0);
    if (k % 20 == 0) ekf.updatePose(Pose3(Rot3(), truth), kAll, gtsam::Vector6::Constant(1e-3), options);
    if (t > 3.0) worst = std::max(worst, (ekf.pose().translation() - truth).norm());
  }
  return ekf.velocity()(3);
}

TEST_F(HolonomicEKFTest, MapPosesDriveTheVelocityOnlyWithFullGain)
{
  // pose_only map poses do not observe the velocity, so the node holds it at zero: no extrapolation (the
  // pose steps from map pose to map pose) and no creeping after the car stops
  double worst = 0.0;
  settle(*ekf_);
  EXPECT_EQ(mapPosesOnly(*ekf_, 2.0, false, worst), 0.0);
  EXPECT_LT(worst, 0.2 + 1e-3);  // at most one map period of motion behind
  SetUp();
  settle(*ekf_);
  EXPECT_EQ(mapPosesOnly(*ekf_, 0.0, false, worst), 0.0);
  EXPECT_LT(worst, 1e-3);

  // Fused with full gain (the node's fallback while no twist/gyro is live) they drive the velocity: the pose is
  // extrapolated between map poses, and a stopped car stays put
  SetUp();
  settle(*ekf_);
  EXPECT_NEAR(mapPosesOnly(*ekf_, 2.0, true, worst), 2.0, 0.1);
  EXPECT_LT(worst, 0.05);
  SetUp();
  settle(*ekf_);
  EXPECT_NEAR(mapPosesOnly(*ekf_, 0.0, true, worst), 0.0, 0.05);
  EXPECT_LT(worst, 0.02);
}

TEST_F(HolonomicEKFTest, FirstPoseAfterAResetSnapsOnlyWhenUngated)
{
  // After a time-jump reset the state is the origin with covariance 1 and the first pose hundreds of metres away.
  // Through the gate the state would slide there, so the node fuses the first record after a reset without it
  UpdateOptions gated;
  gated.outlier_threshold = 5.0;
  const Pose3 far(Rot3::Yaw(1.0), Point3(600.0, -200.0, 3.0));
  ekf_->reset(Pose3());
  ekf_->updatePose(far, kAll, gtsam::Vector6::Constant(1e-3), gated);
  EXPECT_GT((ekf_->pose().translation() - far.translation()).norm(), 100.0);
  ekf_->reset(Pose3());
  ekf_->updatePose(far, kAll, gtsam::Vector6::Constant(1e-3), UpdateOptions{});
  EXPECT_LT((ekf_->pose().translation() - far.translation()).norm(), 0.05);
  // A settled filter re-initialised by a jump takes it in full (a plain update with P ~ 2e-5 leaves ~5 %)
  UpdateOptions jump;
  jump.pose_only = true;
  jump.reinitialize = true;
  ekf_->updatePose(far.compose(Pose3(Rot3(), Point3(3.0, 0, 0))), kAll, gtsam::Vector6::Constant(1e-3), jump);
  EXPECT_LT((ekf_->pose().translation() - far.compose(Pose3(Rot3(), Point3(3.0, 0, 0))).translation()).norm(), 1e-3);
  ekf_->updatePose(far, kAll, gtsam::Vector6::Constant(1e-3), jump);
  // The next measurement is gated again and is consistent with the new state
  ekf_->predict(0.05);
  ekf_->updatePose(far, kAll, gtsam::Vector6::Constant(1e-3), gated);
  EXPECT_LT((ekf_->pose().translation() - far.translation()).norm(), 0.05);
}

/// Local-EKF pipeline at 10 m/s with LISO-like poses (sigma 1e-3) and twists at 20 Hz, each stamped at scan time
/// and fused `latency` s later. Returns the largest |EKF - truth| position error over the last 5 s.
double lagAtSpeed(HolonomicEKF & ekf, double latency, bool compensate)
{
  const double v = 10.0, tick = 0.005, period = 0.05;
  const auto truth = [&](double t) { return Pose3(Rot3(), Point3(v * t, 0, 0)); };
  gtsam::Vector6 twist;
  twist << 0, 0, 0, v, 0, 0;
  double next_scan = 0.0;
  std::vector<double> pending;  // scan stamps waiting for their latency
  double worst = 0.0;
  for (int k = 1; k <= 2000; ++k) {
    const double now = k * tick;
    ekf.predict(tick);
    while (next_scan <= now) {
      pending.push_back(next_scan);
      next_scan += period;
    }
    while (!pending.empty() && pending.front() + latency <= now + 1e-9) {
      const double stamp = pending.front();
      pending.erase(pending.begin());
      const double L = compensate ? now - stamp : 0.0;
      ekf.updatePose(
        eidos_transform::propagatePose(truth(stamp), ekf.velocity(), L), kAll, gtsam::Vector6::Constant(1e-3), {});
      ekf.updateTwist(twist, kAll, gtsam::Vector6::Constant(0.05), {});
    }
    if (now > 5.0) worst = std::max(worst, (ekf.pose().translation() - truth(now).translation()).norm());
  }
  return worst;
}

TEST_F(HolonomicEKFTest, LatencyCompensationRemovesSpeedTimesLatencyLag)
{
  // 100 ms latency at 10 m/s: fused as current, the pose lags by about v*L = 1 m
  EXPECT_GT(lagAtSpeed(*ekf_, 0.1, false), 0.8);
  SetUp();
  EXPECT_LT(lagAtSpeed(*ekf_, 0.1, true), 0.05);
}

}  // namespace
