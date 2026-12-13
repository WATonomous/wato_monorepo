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

#include "eidos_transform/plugins/holonomic_ekf.hpp"

#include <cmath>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

#include "eidos_transform/measurement_utils.hpp"
#include "eidos_transform/parameters.hpp"

namespace eidos_transform
{

static constexpr int N = HolonomicEKF::kStateDim;  // 15

/// Seconds between summaries of down-weighted updates. Several a minute are normal, so each one is only DEBUG.
static constexpr double kOutlierSummaryPeriod = 60.0;

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

void HolonomicEKF::onInitialize()
{
  // Process noise: 15 diagonal values
  //   [0..5]   pose process noise
  //   [6..11]  velocity process noise
  //   [12..14] accel bias random walk noise
  std::vector<double> pn;
  declareParameterOnce(
    node_,
    name_ + ".process_noise",
    std::vector<double>{1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-6, 1e-6, 1e-6});
  node_->get_parameter(name_ + ".process_noise", pn);

  if (pn.size() != static_cast<size_t>(N)) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] process_noise should have %d entries, got %zu. Using defaults.",
      name_.c_str(),
      N,
      pn.size());
    pn = {1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-6, 1e-6, 1e-6};
  }

  Q_ = Eigen::Matrix<double, N, N>::Zero();
  for (int i = 0; i < N; ++i) {
    Q_(i, i) = pn[static_cast<size_t>(i)];
  }

  // Too large, the bias takes up the noise of the first twists and is then integrated into the velocity
  declareParameterOnce(node_, name_ + ".initial_bias_sigma", 1.0);
  node_->get_parameter(name_ + ".initial_bias_sigma", initial_bias_sigma_);
  if (!std::isfinite(initial_bias_sigma_ * initial_bias_sigma_) || initial_bias_sigma_ < 0.0) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] initial_bias_sigma must be >= 0 with a finite square, got %g. Using 1.0.",
      name_.c_str(),
      initial_bias_sigma_);
    initial_bias_sigma_ = 1.0;
  }

  reset(gtsam::Pose3());

  RCLCPP_INFO(node_->get_logger(), "[%s] HolonomicEKF initialized (15-state).", name_.c_str());
}

void HolonomicEKF::activate()
{
  RCLCPP_INFO(node_->get_logger(), "[%s] HolonomicEKF activated.", name_.c_str());
}

void HolonomicEKF::deactivate()
{
  RCLCPP_INFO(node_->get_logger(), "[%s] HolonomicEKF deactivated.", name_.c_str());
}

// ---------------------------------------------------------------------------
// Predict
// ---------------------------------------------------------------------------

void HolonomicEKF::predict(double dt)
{
  if (!(dt > 0.0) || !std::isfinite(dt)) return;
  const Backup before = backup();

  // Constant-velocity model:
  //   pose = pose * Expmap(velocity * dt)
  //   velocity = velocity (unchanged)
  //   bias = bias (random walk)
  if (!(velocity_.tail<3>().norm() <= kMaxLinearSpeed)) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      1000,
      "[%s] implausible linear speed %.1f m/s: pose not predicted over %.3f s",
      name_.c_str(),
      velocity_.tail<3>().norm(),
      dt);
    // The pose did not follow the velocity, so its error does not either: without the dt*I coupling below, the twist
    // that corrects the velocity does not pull the pose back by motion that was never added
    P_ += Q_ * dt;
    return;
  }
  pose_ = pose_.compose(gtsam::Pose3::Expmap(velocity_ * dt));

  // State transition Jacobian F (15x15):
  //   F = [I  dt*I  0]   (pose depends on velocity)
  //       [0    I   0]   (velocity unchanged)
  //       [0    0   I]   (bias random walk)
  Eigen::Matrix<double, N, N> F = Eigen::Matrix<double, N, N>::Identity();
  for (int i = 0; i < 6; ++i) {
    F(i, i + 6) = dt;  // pose row depends on velocity
  }

  // Covariance propagation
  P_ = F * P_ * F.transpose() + Q_ * dt;
  rollbackIfNonFinite(before, "predict");
}

// ---------------------------------------------------------------------------
// Update Pose — full Kalman gain (15x1)
// ---------------------------------------------------------------------------

void HolonomicEKF::updatePose(
  const gtsam::Pose3 & measured,
  const std::array<bool, 6> & mask,
  const gtsam::Vector6 & noise,
  const UpdateOptions & options)
{
  const Backup before = backup();
  if (options.reinitialize) {
    for (int i = 0; i < 6; ++i) {
      if (!mask[static_cast<size_t>(i)]) continue;
      P_.row(i).setZero();
      P_.col(i).setZero();
      P_(i, i) = 1.0;  // same as the initial covariance
    }
  }
  // An entirely unfused rotation or translation must not distort the fused DOFs through the SE(3) Logmap
  const gtsam::Pose3 meas = withUnfusedFrom(measured, mask, pose_);
  gtsam::Vector6 innovation = gtsam::Pose3::Logmap(pose_.inverse().compose(meas));

  for (int i = 0; i < 6; ++i) {
    if (!mask[static_cast<size_t>(i)]) continue;

    double innov_i = innovation(i);
    double R_i = robustVariance(innov_i, P_(i, i), noise(i) * noise(i), options, i);
    double S_i = P_(i, i) + R_i;
    if (S_i < 1e-15) continue;

    // Full 15x1 Kalman gain
    Eigen::Matrix<double, N, 1> K = P_.col(i) / S_i;

    if (options.pose_only) {
      // Suboptimal gain (pose rows only): Joseph form keeps P consistent with the gain actually applied
      K.segment<9>(6).setZero();
      Eigen::Matrix<double, N, N> A = Eigen::Matrix<double, N, N>::Identity();
      A.col(i) -= K;
      P_ = A * P_ * A.transpose() + K * K.transpose() * R_i;
    } else {
      P_ -= K * P_.row(i);
    }
    P_ = (P_ + P_.transpose()) * 0.5;

    // Correct pose (states 0..5)
    gtsam::Vector6 pose_delta = K.segment<6>(0) * innov_i;
    pose_ = pose_.compose(gtsam::Pose3::Expmap(pose_delta));

    // Correct velocity (states 6..11) and accel bias (states 12..14) via cross-covariance
    velocity_ += K.segment<6>(6) * innov_i;
    accel_bias_ += K.segment<3>(12) * innov_i;

    // Recompute innovation (pose changed)
    innovation = gtsam::Pose3::Logmap(pose_.inverse().compose(meas));
  }
  rollbackIfNonFinite(before, "pose update");
}

// ---------------------------------------------------------------------------
// Update Twist — full Kalman gain (15x1)
// ---------------------------------------------------------------------------

void HolonomicEKF::updateTwist(
  const gtsam::Vector6 & meas,
  const std::array<bool, 6> & mask,
  const gtsam::Vector6 & noise,
  const UpdateOptions & options)
{
  const Backup before = backup();
  gtsam::Vector6 innovation = meas - velocity_;

  for (int i = 0; i < 6; ++i) {
    if (!mask[static_cast<size_t>(i)]) continue;

    int si = i + 6;  // velocity in state indices 6..11
    double innov_i = innovation(i);
    double R_i = robustVariance(innov_i, P_(si, si), noise(i) * noise(i), options, si);
    double S_i = P_(si, si) + R_i;
    if (S_i < 1e-15) continue;

    // Full 15x1 Kalman gain
    Eigen::Matrix<double, N, 1> K = P_.col(si) / S_i;

    // Correct pose via cross-covariance
    gtsam::Vector6 pose_delta = K.segment<6>(0) * innov_i;
    pose_ = pose_.compose(gtsam::Pose3::Expmap(pose_delta));

    // Correct velocity
    velocity_ += K.segment<6>(6) * innov_i;

    // Correct accel bias via cross-covariance
    accel_bias_ += K.segment<3>(12) * innov_i;

    // Covariance update
    P_ -= K * P_.row(si);
    P_ = (P_ + P_.transpose()) * 0.5;

    // Recompute innovation
    innovation = meas - velocity_;
  }
  rollbackIfNonFinite(before, "twist update");
}

// ---------------------------------------------------------------------------
// Acceleration: control input integrated into the velocity
// ---------------------------------------------------------------------------

void HolonomicEKF::updateAcceleration(const Eigen::Vector3d & accel, const Eigen::Vector3d & noise, double dt)
{
  if (!(dt > 0.0) || !std::isfinite(dt)) return;
  const Backup before = backup();

  // The accelerometer drives the velocity; it is not a measurement of the state. In the rotating body frame
  //   dv/dt = (a - b) - omega x v
  // where the transport term -omega x v removes the centripetal acceleration of a turn, which the accelerometer
  // reads while the body-frame velocity stays constant. The bias becomes observable through the pose and twist
  // updates via the dv/db = -dt*I coupling below.
  const Eigen::Vector3d omega = velocity_.head<3>();
  const Eigen::Vector3d v = velocity_.tail<3>();
  velocity_.tail<3>() = v + (accel - accel_bias_ - omega.cross(v)) * dt;

  // Jacobian of this step (only the linear velocity rows change):
  //   d v+/d v     = I - [omega]x dt
  //   d v+/d omega = [v]x dt          (-omega x v = v x omega)
  //   d v+/d b     = -I dt
  Eigen::Matrix<double, N, N> F = Eigen::Matrix<double, N, N>::Identity();
  F.block<3, 3>(9, 9) -= gtsam::skewSymmetric(omega) * dt;
  F.block<3, 3>(9, 6) += gtsam::skewSymmetric(v) * dt;
  F.block<3, 3>(9, 12) = -Eigen::Matrix3d::Identity() * dt;
  P_ = F * P_ * F.transpose();
  // Accelerometer noise enters the velocity as sigma_a * dt per sample
  for (int i = 0; i < 3; ++i) {
    P_(9 + i, 9 + i) += noise(i) * noise(i) * dt * dt;
  }
  P_ = (P_ + P_.transpose()) * 0.5;
  rollbackIfNonFinite(before, "acceleration step");
}

// ---------------------------------------------------------------------------
// Robustness helpers
// ---------------------------------------------------------------------------

HolonomicEKF::Backup HolonomicEKF::backup() const
{
  return Backup{pose_, velocity_, accel_bias_, P_};
}

bool HolonomicEKF::stateFinite() const
{
  return pose_.matrix().allFinite() && velocity_.allFinite() && accel_bias_.allFinite() && P_.allFinite();
}

void HolonomicEKF::rollbackIfNonFinite(const Backup & b, const char * step)
{
  if (stateFinite()) return;
  pose_ = b.pose;
  velocity_ = b.velocity;
  accel_bias_ = b.accel_bias;
  P_ = b.P;
  RCLCPP_WARN_THROTTLE(
    node_->get_logger(),
    *node_->get_clock(),
    1000,
    "[%s] %s produced a non-finite state (NaN/Inf input?); discarded",
    name_.c_str(),
    step);
}

double HolonomicEKF::robustVariance(double innov, double P_ii, double R_i, const UpdateOptions & options, int dof) const
{
  if (options.outlier_threshold <= 0.0) return R_i;
  const double S = P_ii + R_i;
  const double d = std::abs(innov) / std::sqrt(S);
  if (!(d > options.outlier_threshold)) return R_i;
  // Huber weight w = threshold/d: S' = S/w, so the correction K*innov is capped at threshold*sqrt(S)*P_ii/S
  RCLCPP_DEBUG(node_->get_logger(), "[%s] outlier on state %d: %.1f sigma, down-weighted", name_.c_str(), dof, d);
  noteOutlier(d, dof);
  return S * d / options.outlier_threshold - P_ii;
}

void HolonomicEKF::noteOutlier(double sigma, int dof) const
{
  const double now = node_->get_clock()->now().seconds();
  if (outliers_since_summary_ == 0 || now < outlier_summary_start_) {
    outliers_since_summary_ = 0;
    largest_outlier_sigma_ = 0.0;
    outlier_summary_start_ = now;
  }
  ++outliers_since_summary_;
  if (sigma > largest_outlier_sigma_) {
    largest_outlier_sigma_ = sigma;
    largest_outlier_dof_ = dof;
  }
  if (now - outlier_summary_start_ < kOutlierSummaryPeriod) return;
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] %zu updates down-weighted by outlier_threshold in the last %.0fs (largest %.1f sigma, on state %d)",
    name_.c_str(),
    outliers_since_summary_,
    now - outlier_summary_start_,
    largest_outlier_sigma_,
    largest_outlier_dof_);
  outliers_since_summary_ = 0;
}

// ---------------------------------------------------------------------------
// Accessors
// ---------------------------------------------------------------------------

gtsam::Pose3 HolonomicEKF::pose() const
{
  return pose_;
}

gtsam::Vector6 HolonomicEKF::velocity() const
{
  return velocity_;
}

// ---------------------------------------------------------------------------
// Reset
// ---------------------------------------------------------------------------

void HolonomicEKF::reset(const gtsam::Pose3 & initial)
{
  pose_ = initial;
  velocity_ = gtsam::Vector6::Zero();
  accel_bias_ = Eigen::Vector3d::Zero();
  P_ = Eigen::Matrix<double, N, N>::Identity();
  P_.diagonal().tail<3>().setConstant(initial_bias_sigma_ * initial_bias_sigma_);
}

void HolonomicEKF::resetVelocity(const std::array<bool, 6> & mask)
{
  for (int i = 0; i < 6; ++i) {
    if (!mask[static_cast<size_t>(i)]) continue;
    const int si = 6 + i;
    velocity_(i) = 0.0;
    P_.row(si).setZero();
    P_.col(si).setZero();
    P_(si, si) = 1.0;  // same as the initial covariance
  }
}

// ---------------------------------------------------------------------------
// Snapshot / Restore
// ---------------------------------------------------------------------------

StateSnapshot HolonomicEKF::snapshot(double time) const
{
  StateSnapshot snap;
  snap.time = time;
  snap.pose = pose_;
  snap.velocity = velocity_;
  snap.accel_bias = accel_bias_;
  snap.P = P_;
  return snap;
}

void HolonomicEKF::restore(const StateSnapshot & snap)
{
  pose_ = snap.pose;
  velocity_ = snap.velocity;
  accel_bias_ = snap.accel_bias;
  if (snap.P.rows() == kStateDim && snap.P.cols() == kStateDim) {
    P_ = snap.P;
  }
}

}  // namespace eidos_transform

PLUGINLIB_EXPORT_CLASS(eidos_transform::HolonomicEKF, eidos_transform::EKFModelPlugin)
