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

#include "eidos/plugins/factors/motion_model_factor.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>

#include <pluginlib/class_list_macros.hpp>

namespace eidos
{

void MotionModelFactor::onInitialize()
{
  const std::string & prefix = name_;

  // declareParameterOnce: the plugin is created again on every configure while its parameters stay declared.
  const std::string service_name =
    declareParameterOnce(node_, prefix + ".predict_service", std::string("transform/predict_relative"));
  predict_timeout_ = declareParameterOnce(node_, prefix + ".predict_timeout", predict_timeout_);
  max_speed_ = declareParameterOnce(node_, prefix + ".max_speed", max_speed_);
  max_dt_ = declareParameterOnce(node_, prefix + ".max_dt", max_dt_);
  use_service_covariance_ = declareParameterOnce(node_, prefix + ".use_service_covariance", use_service_covariance_);
  noise_.rot_sigma = declareParameterOnce(node_, prefix + ".rot_sigma", noise_.rot_sigma);
  noise_.rot_sigma_per_m = declareParameterOnce(node_, prefix + ".rot_sigma_per_m", noise_.rot_sigma_per_m);
  noise_.trans_sigma = declareParameterOnce(node_, prefix + ".trans_sigma", noise_.trans_sigma);
  noise_.trans_sigma_per_m = declareParameterOnce(node_, prefix + ".trans_sigma_per_m", noise_.trans_sigma_per_m);
  robust_kernel_ = declareParameterOnce(node_, prefix + ".robust_kernel", robust_kernel_);
  robust_k_ = declareParameterOnce(node_, prefix + ".robust_k", robust_k_);

  const std::string noise_error = validateDistanceNoise(noise_);
  if (!noise_error.empty()) throw std::invalid_argument(prefix + ": " + noise_error);
  if (robust_kernel_ != "none" && robust_kernel_ != "huber" && robust_kernel_ != "cauchy") {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] unknown robust_kernel '%s' (none|huber|cauchy); using none",
      name_.c_str(),
      robust_kernel_.c_str());
    robust_kernel_ = "none";
  }

  // Own callback group: the reply must not queue behind the node's default group (save_map, lifecycle services)
  predict_client_ = node_->create_client<eidos_msgs::srv::PredictRelativeTransform>(
    service_name, rclcpp::ServicesQoS(), callback_group_);

  RCLCPP_INFO(
    node_->get_logger(), "[%s] initialized (motion model factor, service=%s)", name_.c_str(), service_name.c_str());
}

void MotionModelFactor::activate()
{
  active_ = true;
  has_last_ = false;
  RCLCPP_INFO(node_->get_logger(), "[%s] activated", name_.c_str());
}

void MotionModelFactor::deactivate()
{
  active_ = false;
  RCLCPP_INFO(node_->get_logger(), "[%s] deactivated", name_.c_str());
}

void MotionModelFactor::onCleanup()
{
  predict_client_.reset();
}

void MotionModelFactor::onTrackingBegin(const gtsam::Pose3 & /*pose*/)
{
  // The new session's graph does not hold the previous session's states
  has_last_ = false;
}

StampedFactorResult MotionModelFactor::latchFactor(gtsam::Key key, double timestamp)
{
  StampedFactorResult result;
  if (!active_) return result;

  if (!has_last_) {
    last_key_ = key;
    last_timestamp_ = timestamp;
    has_last_ = true;
    return result;
  }

  // Every outcome below moves on to the new state: a pair that gets no factor is skipped, never retried
  const gtsam::Key prev_key = last_key_;
  const double prev_timestamp = last_timestamp_;
  const double dt = timestamp - prev_timestamp;
  last_key_ = key;
  last_timestamp_ = timestamp;

  // Skip if timestamps are too close
  if (dt < 0.01) return result;

  // An extra client-side limit, off by default: eidos_transform itself refuses intervals it did not measure
  if (max_dt_ > 0.0 && dt > max_dt_) {
    ++too_long_;
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] no factor for a %.2f s interval (max_dt %.2f s; %zu so far)",
      name_.c_str(),
      dt,
      max_dt_,
      too_long_);
    return result;
  }

  // Call eidos_transform's predict service
  if (!predict_client_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] predict service '%s' not available, no factor",
      name_.c_str(),
      predict_client_->get_service_name());
    return result;
  }

  auto request = std::make_shared<eidos_msgs::srv::PredictRelativeTransform::Request>();
  request->timestamp_from = prev_timestamp;
  request->timestamp_to = timestamp;

  auto future = predict_client_->async_send_request(request);

  // The reply is taken by another executor thread (the client is in this plugin's callback group)
  if (future.wait_for(std::chrono::duration<double>(predict_timeout_)) != std::future_status::ready) {
    predict_client_->remove_pending_request(future);  // a late reply would otherwise stay pending for ever
    ++timeouts_;
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] predict service timeout (%.0f ms), no factor for this pair (%zu timeouts so far)",
      name_.c_str(),
      predict_timeout_ * 1e3,
      timeouts_);
    return result;
  }

  auto response = future.get();
  if (!response->success) {
    ++failures_;
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] predict service refused [%.3f, %.3f] (%.2f s): %s; no factor (%zu refused so far)",
      name_.c_str(),
      prev_timestamp,
      timestamp,
      dt,
      response->message.empty() ? "no reason given" : response->message.c_str(),
      failures_);
    return result;
  }

  // A NaN or diverged EKF state must not reach ISAM2
  const auto & p = response->relative_pose;
  gtsam::Pose3 relative_pose;
  const PredictionCheck check = checkPredictedMotion(
    Eigen::Vector3d(p.position.x, p.position.y, p.position.z),
    Eigen::Vector4d(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z),
    dt,
    max_speed_,
    relative_pose);
  if (check != PredictionCheck::kOk) {
    ++rejected_;
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] rejected predicted motion over %.2f s (|t| = %.3g m): %s (%zu rejected so far)",
      name_.c_str(),
      dt,
      std::sqrt(p.position.x * p.position.x + p.position.y * p.position.y + p.position.z * p.position.z),
      toString(check),
      rejected_);
    return result;
  }

  // The service's covariance is the local EKF's, tuned for the TF and typically far tighter than a graph factor
  // should be, so it is opt-in
  gtsam::SharedNoiseModel noise;
  bool from_service = false;
  if (use_service_covariance_) {
    Eigen::Matrix<double, 6, 6> cov;
    const ResponseCovariance cov_check = relativeCovarianceToGtsam(response->covariance, relative_pose.rotation(), cov);
    if (cov_check == ResponseCovariance::kOk) {
      noise = makeRobust(gtsam::noiseModel::Gaussian::Covariance(cov), robust_kernel_, robust_k_);
      from_service = true;
    } else if (cov_check == ResponseCovariance::kInvalid) {
      ++bad_covariance_;
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        5000,
        "[%s] predict service covariance is not finite and positive definite; using the distance-based sigmas "
        "(%zu so far)",
        name_.c_str(),
        bad_covariance_);
    }
  }
  if (!noise) noise = motionModelNoise(noise_, relative_pose.translation().norm(), robust_kernel_, robust_k_);

  result.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(prev_key, key, relative_pose, noise));

  gtsam::Symbol prev_sym(prev_key);
  gtsam::Symbol curr_sym(key);
  RCLCPP_INFO(
    node_->get_logger(),
    "\033[34m[%s] MotionModelBetween (%c,%lu)->(%c,%lu) dt=%.3f |t|=%.3f m noise=%s\033[0m",
    name_.c_str(),
    prev_sym.chr(),
    prev_sym.index(),
    curr_sym.chr(),
    curr_sym.index(),
    dt,
    relative_pose.translation().norm(),
    from_service ? "service" : "distance");

  return result;
}

}  // namespace eidos

PLUGINLIB_EXPORT_CLASS(eidos::MotionModelFactor, eidos::FactorPlugin)
