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

#include <atomic>
#include <cstddef>
#include <string>
#include <vector>

#include "eidos/plugins/base_factor_plugin.hpp"
#include "eidos/utils/motion_factor_utils.hpp"
#include "eidos_msgs/srv/predict_relative_transform.hpp"

namespace eidos
{

/**
 * @brief Motion model factor plugin.
 *
 * Constrains every pair of temporally consecutive states, whichever plugin created them, with the motion between
 * their timestamps from eidos_transform's PredictRelativeTransform service (the local EKF's pose history). The
 * prediction must come from sources independent of the state-creating plugin (e.g. wheel odometry + gyro, not LISO's
 * odometry), otherwise the same motion enters the graph twice.
 *
 * Architecturally similar to loop closure — latches onto existing states with
 * a between-factor — but uses temporal prediction instead of spatial GICP matching.
 */
class MotionModelFactor : public FactorPlugin
{
public:
  MotionModelFactor() = default;
  ~MotionModelFactor() override = default;

  /// @brief Declare ROS parameters and create the PredictRelativeTransform service client.
  void onInitialize() override;

  /// @brief Enable the plugin for latching.
  void activate() override;

  /// @brief Disable the plugin.
  void deactivate() override;

  /// @brief Drop the service client before the plugin is destroyed.
  void onCleanup() override;

  /// @brief New tracking session: forget the previous session's last state (its key is not in the new graph).
  void onTrackingBegin(const gtsam::Pose3 & pose) override;

  /**
   * @brief Bridge consecutive states with a BetweenFactor from the motion model.
   *
   * Calls the eidos_transform PredictRelativeTransform service to obtain the
   * relative pose between the previous state's timestamp and the current
   * state's timestamp. Produces a BetweenFactor<Pose3> connecting them.
   *
   * @param key GTSAM key of the newly created state.
   * @param timestamp Timestamp of the new state (seconds).
   * @return StampedFactorResult with the motion model factor, or empty on first call
   *         or if the service call fails.
   */
  StampedFactorResult latchFactor(gtsam::Key key, double timestamp) override;

private:
  rclcpp::Client<eidos_msgs::srv::PredictRelativeTransform>::SharedPtr predict_client_;

  gtsam::Key last_key_{0};
  double last_timestamp_{0.0};
  bool has_last_{false};
  std::atomic<bool> active_{false};  ///< written by the lifecycle hooks, read on the SLAM thread

  DistanceNoise noise_;  ///< sigmas when the service sends no covariance
  bool use_service_covariance_{false};  ///< opt-in: use the response covariance when it is filled
  double predict_timeout_{0.05};  ///< s to wait for the predict service reply
  double max_speed_{50.0};  ///< m/s; a prediction implying a faster mean speed is rejected (<= 0: off)
  double max_dt_{0.0};  ///< s; longer state intervals get no factor (<= 0: off, the service decides)
  std::string robust_kernel_{"none"};  ///< none | huber | cauchy
  double robust_k_{3.5};  ///< threshold on the norm of the 6-D whitened error
  std::size_t timeouts_{0};
  std::size_t rejected_{0};
  std::size_t too_long_{0};
  std::size_t failures_{0};
  std::size_t bad_covariance_{0};
};

}  // namespace eidos
