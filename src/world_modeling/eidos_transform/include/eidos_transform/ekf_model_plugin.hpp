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
  /// Huber-type robust update: when a DOF's normalised innovation |innov|/sqrt(S) exceeds this many sigma, its noise
  /// is inflated so that an outlier moves the state by at most this many sigma. A persistent offset is still absorbed
  /// over several updates. 0: plain Kalman update.
  double outlier_threshold = 0.0;

  /// updatePose only: correct the pose but not the velocity or accelerometer bias. Their gain is zeroed and the
  /// covariance is updated in Joseph form. Used for map-frame poses, whose steps from loop closures and graph
  /// corrections are not motion.
  bool pose_only = false;

  /// updatePose only: re-initialise the fused pose DOFs. Their covariance rows and columns are reset to the initial
  /// value, uncorrelated and 1, before the update, so the state takes the measured pose. Used for a confirmed jump
  /// (outlier_accept_after) and the first pose after a reset or an outage.
  bool reinitialize = false;
};

/** @brief Base class for the EKF motion model plugins that EidosTransformNode loads through pluginlib. */
class EKFModelPlugin
{
public:
  virtual ~EKFModelPlugin() = default;

  /**
   * @brief Store the name and node, then call onInitialize(). EidosTransformNode calls it once after construction.
   * @param name Plugin instance name, the namespace of its parameters.
   */
  void initialize(const std::string & name, rclcpp_lifecycle::LifecycleNode::SharedPtr node)
  {
    name_ = name;
    node_ = node;
    onInitialize();
  }

  /** @brief Declare the plugin's parameters and allocate its state. */
  virtual void onInitialize() = 0;
  /** @brief Activate the plugin (start accepting measurements). */
  virtual void activate() = 0;
  /** @brief Deactivate the plugin (stop accepting measurements). */
  virtual void deactivate() = 0;

  /** @brief Propagate the state forward by dt seconds with a constant-velocity model. */
  virtual void predict(double dt) = 0;

  /**
   * @brief Fuse a pose measurement (6-DOF, masked).
   * @param meas Measured pose in the odom frame.
   * @param mask Which of the 6 DOF (rx, ry, rz, tx, ty, tz) to use.
   * @param noise Standard deviation for each DOF.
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
   * The EKF subtracts its estimated accelerometer bias and the rotating-frame transport term omega x v, then integrates
   * the result over dt. It is not a measurement of the state.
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

  /** @brief Current pose estimate in the EKF's frame. */
  virtual gtsam::Pose3 pose() const = 0;

  /** @brief Current body-frame velocity [angular_x, angular_y, angular_z, linear_x, linear_y, linear_z]. */
  virtual gtsam::Vector6 velocity() const = 0;

  /** @brief Current accelerometer bias [ax, ay, az]. Default: zero, for a plugin without a bias state. */
  virtual Eigen::Vector3d accelBias() const
  {
    return Eigen::Vector3d::Zero();
  }

  /**
   * @brief Covariance of the pose estimate.
   *
   * The node sums its growth in each predict step to report the uncertainty of the motion between two times.
   *
   * @return 6x6 covariance of the pose error as a right (body-frame) perturbation, pose_true = pose * Exp(xi) with
   *         xi = [rx, ry, rz, tx, ty, tz]. Default: zero, not estimated. The service then reports no covariance.
   */
  virtual gtsam::Matrix6 poseCovariance() const
  {
    return gtsam::Matrix6::Zero();
  }

  /**
   * @brief Stop dead-reckoning on the masked velocity DOFs.
   *
   * Called every tick while no source observes those DOFs. Sets the masked velocity components to zero and resets
   * their covariance to the initial value, uncorrelated with the rest of the state, so that the pose stops
   * extrapolating and the next measurement re-initialises them.
   *
   * @param mask Velocity DOFs [angular_x, angular_y, angular_z, linear_x, linear_y, linear_z] to reset.
   */
  virtual void resetVelocity(const std::array<bool, 6> & mask) = 0;

  /**
   * @brief Reset the filter to the pose initial, zero velocity and the default covariance.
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
