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

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Pose3.h>

#include <array>
#include <Eigen/Core>
#include <memory>
#include <string>

#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace eidos_transform
{

/** @brief Opaque snapshot of an EKF's full internal state for rewind-replay. */
struct StateSnapshot
{
  double time = 0.0;
  gtsam::Pose3 pose;
  gtsam::Vector6 velocity = gtsam::Vector6::Zero();
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();
  Eigen::MatrixXd P;  ///< Covariance matrix (size depends on plugin)
};

/** @brief Per-measurement options for EKFModelPlugin::updatePose / updateTwist. */
struct UpdateOptions
{
  /// Huber-type robust update: when a DOF's normalised innovation |innov|/sqrt(S) exceeds this many sigma,
  /// its noise is inflated so the correction stays bounded (an outlier moves the state by at most this many
  /// sigma, a persistent offset is still absorbed over several updates). 0 disables (plain Kalman update).
  double outlier_threshold = 0.0;

  /// updatePose only: correct the pose but not the velocity or accelerometer bias (their gain is zeroed and the
  /// covariance is updated in Joseph form). Used for map-frame poses, whose steps (loop closures, graph
  /// corrections) are not motion and must not kick the velocity.
  bool pose_only = false;

  /// updatePose only: re-initialise the fused pose DOFs. Their covariance rows/columns are reset to the initial
  /// (uncorrelated, 1) before the update, so the state takes the measured pose however tight its covariance was. Used
  /// for a confirmed jump (outlier_accept_after) and the first pose after a reset or an outage.
  bool reinitialize = false;
};

/**
 * @brief Base class for EKF motion model plugins.
 *
 * Provides the interface for predict/update/reset used by the
 * EidosTransformNode tick loop. Loaded at runtime via pluginlib.
 */
class EKFModelPlugin
{
public:
  virtual ~EKFModelPlugin() = default;

  /**
   * @brief Framework entry point: store name and node handle, then call onInitialize().
   * @param name Plugin instance name (used for parameter namespacing).
   * @param node Shared pointer to the parent lifecycle node.
   * @note Called exactly once by EidosTransformNode after pluginlib construction.
   */
  void initialize(const std::string & name, rclcpp_lifecycle::LifecycleNode::SharedPtr node)
  {
    name_ = name;
    node_ = node;
    onInitialize();
  }

  // ---- Lifecycle (pure virtual) ----

  /** @brief Plugin-specific initialization (declare parameters, allocate state). */
  virtual void onInitialize() = 0;
  /** @brief Activate the plugin (start accepting measurements). */
  virtual void activate() = 0;
  /** @brief Deactivate the plugin (stop accepting measurements). */
  virtual void deactivate() = 0;

  // ---- EKF interface ----

  /**
   * @brief Propagate state forward by dt seconds using constant-velocity model.
   * @param dt Time step in seconds.
   */
  virtual void predict(double dt) = 0;

  /**
   * @brief Fuse a pose measurement (6-DOF, masked).
   * @param meas Measured pose in the odom frame.
   * @param mask Which of the 6 DOF (rx, ry, rz, tx, ty, tz) to use.
   * @param noise Standard deviation for each DOF.
   * @param options Robust-update options.
   * @note Implementations must leave the state unchanged if the update would make it non-finite.
   */
  virtual void updatePose(
    const gtsam::Pose3 & meas,
    const std::array<bool, 6> & mask,
    const gtsam::Vector6 & noise,
    const UpdateOptions & options) = 0;

  /**
   * @brief Fuse a twist measurement (6-DOF body-frame velocity, masked).
   * @param meas Measured twist [angular_x, angular_y, angular_z, linear_x, linear_y, linear_z].
   * @param mask Which of the 6 DOF to use.
   * @param noise Standard deviation for each DOF.
   * @param options Robust-update options.
   * @note Implementations must leave the state unchanged if the update would make it non-finite.
   */
  virtual void updateTwist(
    const gtsam::Vector6 & meas,
    const std::array<bool, 6> & mask,
    const gtsam::Vector6 & noise,
    const UpdateOptions & options) = 0;

  /**
   * @brief Integrate a body-frame linear acceleration (control input) into the velocity.
   *
   * The acceleration must have gravity already removed. The EKF subtracts its estimated accelerometer bias
   * and the rotating-frame transport term (omega x v, using its angular velocity) and integrates the result
   * over dt. It is not treated as a measurement of the state.
   *
   * @param accel Body-frame acceleration [ax, ay, az] (gravity-compensated, at the base_link origin).
   * @param noise Accelerometer standard deviation for each axis (m/s^2).
   * @param dt Time since the previous acceleration sample (integration interval).
   */
  virtual void updateAcceleration(const Eigen::Vector3d & accel, const Eigen::Vector3d & noise, double dt)
  {
    (void)accel;
    (void)noise;
    (void)dt;
  }

  /**
   * @brief Get the current estimated pose.
   * @return The EKF's current pose estimate in the odom frame.
   */
  virtual gtsam::Pose3 pose() const = 0;

  /**
   * @brief Get the current estimated body-frame velocity (6-DOF).
   * @return gtsam::Vector6 [angular_x, angular_y, angular_z, linear_x, linear_y, linear_z].
   */
  virtual gtsam::Vector6 velocity() const = 0;

  /**
   * @brief Get the current estimated accelerometer bias.
   * @return 3D bias vector [bias_ax, bias_ay, bias_az]. Default: zero (no bias state).
   */
  virtual Eigen::Vector3d accelBias() const
  {
    return Eigen::Vector3d::Zero();
  }

  /**
   * @brief Get the covariance of the pose estimate.
   *
   * The node sums its growth in each predict step to report the uncertainty of the motion between two times.
   *
   * @return 6x6 covariance of the pose error as a right (body-frame) perturbation, pose_true = pose * Exp(xi) with
   *         xi = [rx, ry, rz, tx, ty, tz]. Default: zero (not estimated; the service then reports no covariance).
   */
  virtual gtsam::Matrix6 poseCovariance() const
  {
    return gtsam::Matrix6::Zero();
  }

  /**
   * @brief Stop dead-reckoning on the masked velocity DOFs.
   *
   * Called every tick while no source observes those DOFs: set the masked velocity components to zero and reset their
   * covariance to the initial value, uncorrelated with the rest of the state, so that the pose stops extrapolating and
   * the next measurement re-initialises them.
   *
   * @param mask Which velocity DOFs (angular_x, angular_y, angular_z, linear_x, linear_y, linear_z) to reset.
   */
  virtual void resetVelocity(const std::array<bool, 6> & mask) = 0;

  /**
   * @brief Hard-reset the filter to a known pose, zero velocity, and default covariance.
   * @param initial The pose to reset to.
   */
  virtual void reset(const gtsam::Pose3 & initial) = 0;

  /** @brief Capture the full internal state for rewind-replay. */
  virtual StateSnapshot snapshot(double time) const = 0;

  /** @brief Restore the full internal state from a previous snapshot. */
  virtual void restore(const StateSnapshot & snap) = 0;

protected:
  std::string name_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
};

}  // namespace eidos_transform
