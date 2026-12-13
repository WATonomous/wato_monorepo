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

#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/PreintegratedRotation.h>

#include <atomic>
#include <deque>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "eidos/plugins/base_factor_plugin.hpp"
#include "eidos/plugins/factors/liso_utils.hpp"
#include "eidos/utils/imu_chain.hpp"
#include "eidos/utils/motion_factor_utils.hpp"

namespace eidos
{

/**
 * @brief IMU preintegration factor plugin.
 *
 * Latches a gtsam::ImuFactor between consecutive states created by other plugins, with velocity and bias states
 * alongside the poses (ImuChain). The yaw of the IMU's axes in base_link is refined online and its uncertainty enters
 * each factor's covariance (ImuYawCalibration). The relative rotation of consecutive states stays the state creator's
 * wherever the gyro confirms it (CreatorRotationAnchor).
 *
 * Also publishes the preintegrated odometry (odom_topic) and writes the same pose with setOdomPose().
 */
class ImuFactor : public FactorPlugin
{
public:
  ImuFactor() = default;
  ~ImuFactor() override = default;

  /// @brief Declare ROS parameters, create IMU subscription and odometry publisher.
  void onInitialize() override;

  /// @brief Enable IMU subscription and begin preintegration.
  void activate() override;

  /// @brief Disable IMU subscription and stop processing.
  void deactivate() override;

  /// @brief Drop the IMU subscription before the plugin is destroyed.
  void onCleanup() override;

  /**
   * @brief Start a new tracking session: drop the previous session's chain, partial integration and reference state
   *        (back to the warm-up orientation and bias).
   * @param pose Initial pose of the session (unused).
   */
  void onTrackingBegin(const gtsam::Pose3 & pose) override;

  /**
   * @brief Attach the preintegrated IMU factor between the previous state and the new one.
   *
   * Integrates the buffered samples between the two stamps, rotated with the current yaw estimate, and adds the
   * chain's factors (ImuChain::link). A window the samples do not cover gets no factor and the chain restarts at the
   * new state. The window then feeds the yaw estimate together with the creator's relative pose (previous optimised
   * pose -> ctx.initial_pose).
   *
   * @param ctx Key, timestamp and initial pose of the new state.
   * @return The IMU factors and new values, or empty.
   */
  StampedFactorResult latchFactor(const LatchContext & ctx) override;

  /**
   * @brief Whether IMU warmup (stationarity detection) is complete.
   * @return true once roll, pitch and the gyro bias are known.
   */
  bool isReady() const override
  {
    return warmup_complete_.load(std::memory_order_acquire);
  }

  /// @brief Why the warm-up has not completed (no IMU message, no TF, not still, progress).
  std::string notReadyReason() const override;

  /**
   * @brief tick_mode on_data: whether the IMU window up to `timestamp` is complete: a sample stamped at or after it
   *        has arrived (or factors are off, there is no IMU data, or the IMU stalled more than 1 s before it).
   */
  bool readyForLatch(double timestamp) const override;

  /**
   * @brief Take the last state's optimised pose, velocity and bias, re-anchor the odometry output there and
   *        re-integrate the IMU samples received since that state.
   * @param optimized_values Full optimized GTSAM values after ISAM2 update.
   * @param graph_corrected Whether a significant correction (loop closure or GPS) occurred.
   */
  void onOptimizationComplete(const gtsam::Values & optimized_values, bool graph_corrected) override;

private:
  /// One IMU sample, rotated into base_link.
  struct ImuSample
  {
    double t;
    Eigen::Vector3d acc;
    Eigen::Vector3d gyr;
  };

  /**
   * @brief Integrate the buffered samples in (last_key_time_, @p timestamp], each over the time since the previous one,
   *        with the chain's bias estimate, and remove them from the buffer.
   * @return Number of samples integrated.
   */
  int integrateWindow(double timestamp);

  /**
   * @brief Process incoming IMU message: warmup detection, buffering, and odom output.
   * @param msg Incoming IMU message.
   */
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  /// @brief Feed one sample (IMU frame) to the warm-up; on completion set orientation and gyro bias.
  void warmup(
    const sensor_msgs::msg::Imu & msg,
    const Eigen::Vector3d & acc_imu,
    const Eigen::Vector3d & gyr_imu,
    const Eigen::Vector3d & gyr_base);

  void setStatus(const std::string & status);

  /// @brief Log the yaw estimate after it changed (and warn once when the TF's yaw is clearly off).
  void reportYawEstimate();

  /// @brief RMS angle (rad) between the creator's relative rotation and the gyro's over the anchored windows.
  double anchoredRmsDifference() const;

  // ---- Subscriptions + publishers ----
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  // ---- Graph chain (SLAM thread) ----
  boost::shared_ptr<gtsam::PreintegrationParams> preint_params_;
  std::unique_ptr<gtsam::PreintegratedImuMeasurements> integrator_;  ///< For latchFactor (graph)
  ImuChain chain_;
  double last_key_time_ = 0.0;  ///< Stamp of the chain's last state (start of the next window)
  std::atomic<std::size_t> windows_skipped_{0};  ///< the counters are written here, read by deactivate()'s log line
  std::size_t chain_starts_ = 0;
  ImuYawCalibration yaw_calibration_;  ///< Yaw of the IMU axes still missing after TF + yaw_correction
  std::atomic<std::size_t> windows_anchored_{0};  ///< windows whose relative rotation was anchored on the creator's
  std::atomic<std::size_t> windows_gated_{0};  ///< windows in which creator and gyro disagreed beyond the gate
  std::atomic<double> disagreement_sq_sum_{0.0};  ///< squared creator-gyro rotation differences, anchored windows
  ImuSampleRateCheck rate_check_;  ///< windows holding a burst of bunched samples get no factor
  std::atomic<std::size_t> windows_burst_{0};  ///< windows refused as a burst (also counted in windows_skipped_)
  double yaw_reported_ = 0.0;  ///< Estimate at the last log line
  bool yaw_warned_ = false;

  // ---- IMU buffer and odometry output (imu_mtx_) ----
  mutable std::mutex imu_mtx_;
  std::deque<ImuSample> imu_buffer_;
  std::unique_ptr<gtsam::PreintegratedImuMeasurements> odom_integrator_;  ///< For live odom output
  gtsam::NavState reference_state_;  ///< Odometry is integrated from here (last state's estimate)
  gtsam::imuBias::ConstantBias odom_bias_;
  double last_imu_time_ = 0.0;  ///< Previous buffered sample time
  LeverArm lever_arm_;  ///< IMU position in the body frame (from TF): readings are moved to the body origin
  Eigen::Matrix3d odom_yaw_rotation_ = Eigen::Matrix3d::Identity();  ///< Rz(estimated yaw) for the odometry output

  // ---- Extrinsics (IMU thread) ----
  Eigen::Matrix3d R_base_imu_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_base_imu_ = Eigen::Vector3d::Zero();
  bool has_imu_tf_ = false;

  // ---- Warmup (IMU thread until warmup_complete_; read-only afterwards) ----
  std::atomic<bool> warmup_complete_{false};
  int warmup_samples_ = 200;
  double stationary_gyr_threshold_ = 0.005;
  double max_still_wait_ = 1.0;  ///< s of IMU stamps; then roll/pitch are estimated while moving (< 0: never)
  liso::ImuWarmup warmup_;
  std::deque<Eigen::Vector3d> warmup_gyr_;  ///< base-frame gyro over the warm-up window (its mean is the bias)
  gtsam::Rot3 initial_gravity_orientation_;
  gtsam::imuBias::ConstantBias warmup_bias_;  ///< gyro: warm-up mean; accelerometer: zero
  mutable std::mutex status_mtx_;
  std::string warmup_status_;

  // ---- Parameters ----
  std::string imu_topic_;
  std::string imu_frame_;
  std::string odom_frame_;
  std::string base_link_frame_;
  std::vector<double> acc_cov_;
  std::vector<double> gyr_cov_;
  std::vector<double> integration_cov_;
  double gravity_ = 9.80511;
  double default_imu_dt_ = 0.002;
  ImuChainParams chain_params_;
  ImuYawParams yaw_params_;
  CreatorRotationParams creator_rotation_;
  double burst_ratio_ = 1.5;  ///< sample_burst_ratio: more than this x the learnt rate x window time: no factor
  double yaw_correction_ = 0.0;  ///< rad about base_link z, on top of the TF rotation
  std::atomic<bool> active_{false};
  bool add_factors_ = false;

  static constexpr size_t kMaxImuBuffer = 5000;
};

}  // namespace eidos
