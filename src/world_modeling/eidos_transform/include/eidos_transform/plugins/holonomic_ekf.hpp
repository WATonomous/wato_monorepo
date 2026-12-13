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

#pragma once

#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Pose3.h>

#include <Eigen/Dense>

#include "eidos_transform/ekf_model_plugin.hpp"

namespace eidos_transform
{

/**
 * @brief 15-state holonomic EKF: pose (6) + velocity (6) + accel bias (3).
 *
 * State layout:
 *   [0..5]  pose: rx, ry, rz, tx, ty, tz (Lie algebra, stored as Pose3)
 *   [6..11] velocity: angular_x, angular_y, angular_z, linear_x, linear_y, linear_z
 *   [12..14] accelerometer bias: bias_ax, bias_ay, bias_az
 *
 * Predict: constant-velocity model.
 *   pose = pose * Expmap(velocity * dt)
 *   velocity = velocity (unchanged by predict; updated by measurements)
 *   bias = bias (random walk, grows with process noise)
 *
 * Acceleration (updateAcceleration) is a control input integrated into the linear velocity over the IMU sample
 * interval with the rotating-frame kinematics dv/dt = (a - b) - omega x v; the bias is estimated through the
 * dv/db = -dt*I coupling when pose and twist measurements correct the velocity.
 *
 * Update: full Kalman gain with 15x15 covariance. Cross-covariance between
 * pose, velocity, and bias allows pose corrections to adjust velocity and bias,
 * and vice versa.
 */
class HolonomicEKF : public EKFModelPlugin
{
public:
  HolonomicEKF() = default;
  ~HolonomicEKF() override = default;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;

  void predict(double dt) override;

  void updatePose(
    const gtsam::Pose3 & meas,
    const std::array<bool, 6> & mask,
    const gtsam::Vector6 & noise,
    const UpdateOptions & options) override;

  void updateTwist(
    const gtsam::Vector6 & meas,
    const std::array<bool, 6> & mask,
    const gtsam::Vector6 & noise,
    const UpdateOptions & options) override;

  void updateAcceleration(const Eigen::Vector3d & accel, const Eigen::Vector3d & noise, double dt) override;

  gtsam::Pose3 pose() const override;
  gtsam::Vector6 velocity() const override;
  void reset(const gtsam::Pose3 & initial) override;
  void resetVelocity(const std::array<bool, 6> & mask) override;

  Eigen::Vector3d accelBias() const override
  {
    return accel_bias_;
  }

  gtsam::Matrix6 poseCovariance() const override
  {
    return P_.topLeftCorner<6, 6>();
  }

  StateSnapshot snapshot(double time) const override;
  void restore(const StateSnapshot & snap) override;

  /** @brief State dimension. */
  static constexpr int kStateDim = 15;

private:
  /** @brief Full state copy used to undo an update that produced a non-finite state. */
  struct Backup
  {
    gtsam::Pose3 pose;
    gtsam::Vector6 velocity;
    Eigen::Vector3d accel_bias;
    Eigen::Matrix<double, kStateDim, kStateDim> P;
  };

  Backup backup() const;
  bool stateFinite() const;
  /** @brief Restore b if the state is no longer finite: one bad measurement must not poison the filter. */
  void rollbackIfNonFinite(const Backup & b, const char * step);
  /**
   * @brief Noise variance to use for one scalar update, inflated (Huber weight) when the normalised innovation
   *        exceeds options.outlier_threshold.
   */
  double robustVariance(double innov, double P_ii, double R_i, const UpdateOptions & options, int dof) const;
  /** @brief Count one down-weighted update and log a periodic summary. */
  void noteOutlier(double sigma, int dof) const;

  /// Down-weighted updates since the last summary
  mutable size_t outliers_since_summary_ = 0;
  mutable double largest_outlier_sigma_ = 0.0;
  mutable int largest_outlier_dof_ = -1;
  mutable double outlier_summary_start_ = 0.0;  ///< ROS time of the first outlier counted in the current summary

  // ---- State ----
  gtsam::Pose3 pose_;
  gtsam::Vector6 velocity_ = gtsam::Vector6::Zero();
  Eigen::Vector3d accel_bias_ = Eigen::Vector3d::Zero();

  // ---- Full 15x15 covariance ----
  Eigen::Matrix<double, kStateDim, kStateDim> P_ = Eigen::Matrix<double, kStateDim, kStateDim>::Identity();

  /// Sigma of the accelerometer bias (m/s^2) at start and after a reset
  double initial_bias_sigma_ = 1.0;

  // ---- Process noise (15x15 diagonal) ----
  Eigen::Matrix<double, kStateDim, kStateDim> Q_ = Eigen::Matrix<double, kStateDim, kStateDim>::Identity();
};

}  // namespace eidos_transform
