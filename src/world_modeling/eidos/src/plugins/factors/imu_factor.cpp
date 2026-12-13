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

#include "eidos/plugins/factors/imu_factor.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/ImuFactor.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

namespace eidos
{

static constexpr double kMaxImuDt = 0.1;
static constexpr double kStalledImuSec = 1.0;  // readyForLatch does not wait for an IMU this far behind the state

// ==========================================================================
// Lifecycle
// ==========================================================================

void ImuFactor::onInitialize()
{
  const std::string & prefix = name_;
  const std::string var_layout = "[x, y, z] variances";

  // declareParameterOnce: the plugin is created again on every configure while its parameters stay declared.
  imu_topic_ = declareParameterOnce(node_, prefix + ".imu_topic", std::string("/imu/data"));
  imu_frame_ = declareParameterOnce(node_, prefix + ".imu_frame", std::string("imu_link"));
  add_factors_ = declareParameterOnce(node_, prefix + ".add_factors", add_factors_);
  const std::string odom_topic = declareParameterOnce(node_, prefix + ".odom_topic", std::string(name_ + "/odometry"));
  odom_frame_ = declareParameterOnce(node_, prefix + ".odom_frame", std::string("odom"));
  acc_cov_ = declareNoiseParameter(node_, prefix + ".acc_cov", std::vector<double>{3e-2, 3e-2, 3e-2}, var_layout);
  gyr_cov_ = declareNoiseParameter(node_, prefix + ".gyr_cov", std::vector<double>{1e-6, 1e-6, 1e-6}, var_layout);
  integration_cov_ =
    declareNoiseParameter(node_, prefix + ".integration_cov", std::vector<double>{1e-4, 1e-4, 1e-4}, var_layout);
  gravity_ = declareParameterOnce(node_, prefix + ".gravity", gravity_);
  default_imu_dt_ = declareParameterOnce(node_, prefix + ".default_imu_dt", default_imu_dt_);
  chain_params_.velocity_sigma = declareParameterOnce(node_, prefix + ".velocity_sigma", chain_params_.velocity_sigma);
  chain_params_.gyr_bias_sigma = declareParameterOnce(node_, prefix + ".gyr_bias_sigma", chain_params_.gyr_bias_sigma);
  chain_params_.acc_bias_sigma = declareParameterOnce(node_, prefix + ".acc_bias_sigma", chain_params_.acc_bias_sigma);
  chain_params_.gyr_bias_rw = declareParameterOnce(node_, prefix + ".gyr_bias_rw", chain_params_.gyr_bias_rw);
  chain_params_.acc_bias_rw = declareParameterOnce(node_, prefix + ".acc_bias_rw", chain_params_.acc_bias_rw);
  warmup_samples_ = declareParameterOnce(node_, prefix + ".initialization.warmup_samples", warmup_samples_);
  stationary_gyr_threshold_ =
    declareParameterOnce(node_, prefix + ".initialization.stationary_gyr_threshold", stationary_gyr_threshold_);
  max_still_wait_ = declareParameterOnce(node_, prefix + ".initialization.max_still_wait", max_still_wait_);
  yaw_correction_ = declareParameterOnce(node_, prefix + ".extrinsic.yaw_correction", yaw_correction_);
  yaw_params_.sigma = declareParameterOnce(node_, prefix + ".extrinsic.yaw_sigma", yaw_params_.sigma);
  yaw_params_.estimate = declareParameterOnce(node_, prefix + ".extrinsic.estimate_yaw", yaw_params_.estimate);
  creator_rotation_.sigma = declareParameterOnce(node_, prefix + ".creator_rotation.sigma", creator_rotation_.sigma);
  creator_rotation_.gate = declareParameterOnce(node_, prefix + ".creator_rotation.gate", creator_rotation_.gate);
  burst_ratio_ = declareParameterOnce(node_, prefix + ".sample_burst_ratio", burst_ratio_);
  node_->get_parameter("frames.base_link", base_link_frame_);

  // A zero sigma would make a prior or random walk infinitely stiff
  validateNoiseValues(
    prefix + ".{velocity_sigma, gyr_bias_sigma, acc_bias_sigma, gyr_bias_rw, acc_bias_rw}",
    {chain_params_.velocity_sigma,
     chain_params_.gyr_bias_sigma,
     chain_params_.acc_bias_sigma,
     chain_params_.gyr_bias_rw,
     chain_params_.acc_bias_rw},
    5,
    "standard deviations");
  chain_.setParams(chain_params_);
  if (!std::isfinite(yaw_correction_) || std::abs(yaw_correction_) > M_PI) {
    throw std::invalid_argument(
      prefix + ".extrinsic.yaw_correction must be an angle in radians within [-pi, pi], got " +
      std::to_string(yaw_correction_));
  }
  if (!std::isfinite(yaw_params_.sigma) || yaw_params_.sigma < 0.0 || yaw_params_.sigma > 0.5) {
    throw std::invalid_argument(
      prefix +
      ".extrinsic.yaw_sigma must be a standard deviation in radians within [0, 0.5] (0: the yaw is exact), "
      "got " +
      std::to_string(yaw_params_.sigma));
  }
  yaw_calibration_.configure(yaw_params_);
  if (!std::isfinite(creator_rotation_.sigma) || creator_rotation_.sigma < 0.0 || creator_rotation_.sigma > 0.5) {
    throw std::invalid_argument(
      prefix +
      ".creator_rotation.sigma must be a standard deviation in radians within [0, 0.5] (0: the gyro alone gives "
      "the relative rotation), got " +
      std::to_string(creator_rotation_.sigma));
  }
  if (!(creator_rotation_.gate > 0.0)) {
    throw std::invalid_argument(
      prefix + ".creator_rotation.gate must be an angle in radians above 0, got " +
      std::to_string(creator_rotation_.gate));
  }
  if (!std::isfinite(burst_ratio_) || (burst_ratio_ != 0.0 && burst_ratio_ <= 1.0)) {
    throw std::invalid_argument(
      prefix + ".sample_burst_ratio must be 0 (off) or above 1, got " + std::to_string(burst_ratio_));
  }
  rate_check_.setBurstRatio(burst_ratio_);
  if (warmup_samples_ < 1) {
    RCLCPP_WARN(
      node_->get_logger(), "[%s] initialization.warmup_samples %d < 1; using 1", name_.c_str(), warmup_samples_);
    warmup_samples_ = 1;
  }
  warmup_.configure(warmup_samples_, stationary_gyr_threshold_, max_still_wait_);
  setStatus("no IMU message on '" + imu_topic_ + "' yet");

  // Set up GTSAM preintegration params
  auto p = gtsam::PreintegrationParams::MakeSharedU(gravity_);  // returns boost::shared_ptr
  p->accelerometerCovariance = Eigen::Vector3d(acc_cov_[0], acc_cov_[1], acc_cov_[2]).asDiagonal();
  p->gyroscopeCovariance = Eigen::Vector3d(gyr_cov_[0], gyr_cov_[1], gyr_cov_[2]).asDiagonal();
  p->integrationCovariance =
    Eigen::Vector3d(integration_cov_[0], integration_cov_[1], integration_cov_[2]).asDiagonal();
  preint_params_ = p;
  integrator_ = std::make_unique<gtsam::PreintegratedImuMeasurements>(p, warmup_bias_);
  odom_integrator_ = std::make_unique<gtsam::PreintegratedImuMeasurements>(p, warmup_bias_);
  chain_.reset(warmup_bias_);

  // IMU subscription
  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = callback_group_;
  imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
    imu_topic_, rclcpp::SensorDataQoS(), std::bind(&ImuFactor::imuCallback, this, std::placeholders::_1), sub_opts);

  odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(odom_topic, 10);

  const std::string rotation_source = creator_rotation_.sigma > 0.0
                                        ? "anchored on the state creator's, sigma " +
                                            std::to_string(creator_rotation_.sigma) + " rad, gate " +
                                            std::to_string(creator_rotation_.gate) + " rad"
                                        : std::string("from the gyro alone");
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] initialized (IMU factor, add_factors=%d, odom=%s; relative rotation %s)",
    name_.c_str(),
    add_factors_,
    odom_topic.c_str(),
    rotation_source.c_str());
}

void ImuFactor::activate()
{
  active_.store(true);
  odom_pub_->on_activate();
  RCLCPP_INFO(node_->get_logger(), "[%s] activated", name_.c_str());
}

void ImuFactor::deactivate()
{
  active_.store(false);
  odom_pub_->on_deactivate();
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] deactivated (%zu IMU windows anchored on the creator's rotation, RMS difference to the gyro %.4f rad; %zu "
    "beyond the gate; %zu unusable, %zu of them sample bursts)",
    name_.c_str(),
    windows_anchored_.load(),
    anchoredRmsDifference(),
    windows_gated_.load(),
    windows_skipped_.load(),
    windows_burst_.load());
}

double ImuFactor::anchoredRmsDifference() const
{
  const std::size_t n = windows_anchored_.load();
  return n > 0 ? std::sqrt(disagreement_sq_sum_.load() / static_cast<double>(n)) : 0.0;
}

void ImuFactor::onCleanup()
{
  imu_sub_.reset();
}

void ImuFactor::onTrackingBegin(const gtsam::Pose3 & /*pose*/)
{
  // The new graph lacks the previous session's keys. The warm-up result (gravity-aligned orientation, gyro bias)
  // describes the sensor and is kept.
  chain_.reset(warmup_bias_);
  last_key_time_ = 0.0;
  // The yaw estimate describes the mount and is kept; only its open block ends with the session
  if (yaw_calibration_.breakBlock()) reportYawEstimate();
  std::lock_guard lock(imu_mtx_);
  integrator_->resetIntegrationAndSetBias(warmup_bias_);
  odom_bias_ = warmup_bias_;
  odom_integrator_->resetIntegrationAndSetBias(warmup_bias_);
  reference_state_ =
    gtsam::NavState(gtsam::Pose3(initial_gravity_orientation_, gtsam::Point3(0, 0, 0)), gtsam::Vector3::Zero());
}

std::string ImuFactor::notReadyReason() const
{
  if (isReady()) return "";
  std::lock_guard lock(status_mtx_);
  return warmup_status_;
}

bool ImuFactor::readyForLatch(double timestamp) const
{
  if (!active_.load() || !add_factors_) return true;
  std::lock_guard lock(imu_mtx_);
  if (imu_buffer_.empty()) return true;
  // A sample at or after the state's stamp closes the window (its reading also covers the tail). An IMU that stopped
  // publishing is not waited for: latchFactor's window check then reports the gap.
  const double newest = imu_buffer_.back().t;
  return newest >= timestamp || newest < timestamp - kStalledImuSec;
}

void ImuFactor::setStatus(const std::string & status)
{
  std::lock_guard lock(status_mtx_);
  warmup_status_ = status;
}

int ImuFactor::integrateWindow(double timestamp)
{
  // The drain keeps its own sample clock: last_imu_time_ belongs to the odometry output
  const Eigen::Matrix3d yaw_rotation = Eigen::AngleAxisd(yaw_calibration_.applied(), Eigen::Vector3d::UnitZ()).matrix();
  int n_integrated = 0;
  {
    std::lock_guard lock(imu_mtx_);
    odom_yaw_rotation_ = yaw_rotation;
    integrator_->resetIntegrationAndSetBias(chain_.bias());
    double prev_sample_time = last_key_time_;
    std::optional<ImuSample> last_sample;
    while (!imu_buffer_.empty()) {
      const ImuSample & s = imu_buffer_.front();
      if (s.t > timestamp) break;
      if (s.t > last_key_time_) {
        const double dt = s.t - prev_sample_time;
        if (dt > 0.0 && dt < kMaxImuDt) {
          integrator_->integrateMeasurement(yaw_rotation * s.acc, yaw_rotation * s.gyr, dt);
          ++n_integrated;
        }
        prev_sample_time = s.t;
        last_sample = s;
      }
      imu_buffer_.pop_front();
    }
    // The tail up to the state's stamp, with the next sample's reading (or the last one's if none arrived yet): the
    // ImuFactor's v_i * dt needs the full interval. The next window starts at this stamp.
    const double tail = timestamp - prev_sample_time;
    if (n_integrated > 0 && tail > 0.0 && tail < kMaxImuDt) {
      const ImuSample & hold = !imu_buffer_.empty() ? imu_buffer_.front() : *last_sample;
      integrator_->integrateMeasurement(yaw_rotation * hold.acc, yaw_rotation * hold.gyr, tail);
    }
  }
  return n_integrated;
}

// ==========================================================================
// latchFactor — attach ImuFactor between previous and current state
// ==========================================================================

StampedFactorResult ImuFactor::latchFactor(const LatchContext & ctx)
{
  StampedFactorResult result;
  if (!active_.load() || !add_factors_) return result;
  if (!chain_.hasLast()) {
    // First state of the session: the first IMU window starts here
    chain_.skip(ctx.key, ctx.initial_pose);
    yaw_calibration_.breakBlock();
    last_key_time_ = ctx.timestamp;
    return result;
  }

  const int n_integrated = integrateWindow(ctx.timestamp);

  gtsam::Symbol prev_x(chain_.lastKey());
  gtsam::Symbol curr_x(ctx.key);
  const double interval = ctx.timestamp - last_key_time_;
  const double integrated_dt = integrator_->deltaTij();
  last_key_time_ = ctx.timestamp;  // the next window starts at this state whatever happens below

  // See checkImuWindow(). The chain then restarts at the new state.
  const ImuWindowCheck check =
    checkImuWindow(n_integrated, integrated_dt, interval, integrator_->preintMeasCov(), kMaxImuDt);
  if (check != ImuWindowCheck::kOk) {
    chain_.skip(ctx.key, ctx.initial_pose);
    ++windows_skipped_;
    if (yaw_calibration_.breakBlock()) reportYawEstimate();
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] no IMU factor (%c,%lu)->(%c,%lu): %s (%d samples covering %.3f of %.3f s); the chain restarts there (%zu "
      "skipped so far)",
      name_.c_str(),
      prev_x.chr(),
      prev_x.index(),
      curr_x.chr(),
      curr_x.index(),
      toString(check),
      n_integrated,
      integrated_dt,
      interval,
      windows_skipped_.load());
    return result;
  }

  // See ImuSampleRateCheck: a burst's readings belong to other moments
  if (rate_check_.isBurst(n_integrated, integrated_dt)) {
    chain_.skip(ctx.key, ctx.initial_pose);
    ++windows_skipped_;
    ++windows_burst_;
    if (yaw_calibration_.breakBlock()) reportYawEstimate();
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] no IMU factor (%c,%lu)->(%c,%lu): sample burst, %d samples in %.3f s where the IMU's rate gives %.0f "
      "(sample_burst_ratio %.2f; stamps bunched by late arrival); the chain restarts there (%zu bursts so far)",
      name_.c_str(),
      prev_x.chr(),
      prev_x.index(),
      curr_x.chr(),
      curr_x.index(),
      n_integrated,
      integrated_dt,
      rate_check_.expected(integrated_dt),
      burst_ratio_,
      windows_burst_.load());
    return result;
  }
  rate_check_.accept(n_integrated, integrated_dt);

  // From the previous state's optimised pose to the new state's initial estimate (for LISO exactly the measurement of
  // its own BetweenFactor)
  const gtsam::Pose3 previous_pose = chain_.state().pose();
  const gtsam::Pose3 creator_relative = previous_pose.between(ctx.initial_pose);
  const CreatorRotationAnchor::Result anchor = CreatorRotationAnchor::make(
    prev_x,
    curr_x,
    creator_relative.rotation(),
    ImuYawCalibration::withYawUncertainty(*integrator_, yaw_calibration_.windowSigma()),
    creator_rotation_);
  ImuChain::Link link = chain_.link(ctx.key, anchor.pim);
  if (link.started) ++chain_starts_;
  if (anchor.factor) {
    link.factors.push_back(anchor.factor);
    ++windows_anchored_;
    disagreement_sq_sum_.store(disagreement_sq_sum_.load() + anchor.disagreement * anchor.disagreement);
  } else if (anchor.gated) {
    ++windows_gated_;
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] (%c,%lu)->(%c,%lu): the creator's relative rotation and the gyro's differ by %.3f rad (gate %.3f): "
      "this window's rotation is the gyro's (%zu such windows, %zu anchored on the creator, RMS difference of "
      "those %.4f rad)",
      name_.c_str(),
      prev_x.chr(),
      prev_x.index(),
      curr_x.chr(),
      curr_x.index(),
      anchor.disagreement,
      creator_rotation_.gate,
      windows_gated_.load(),
      windows_anchored_.load(),
      anchoredRmsDifference());
  }
  if (yaw_calibration_.add(creator_relative, *integrator_, previous_pose.rotation(), preint_params_->n_gravity)) {
    reportYawEstimate();
  }
  result.factors = std::move(link.factors);
  result.values = std::move(link.values);

  const gtsam::NavState predicted = chain_.state();
  RCLCPP_INFO(
    node_->get_logger(),
    "\033[34m[%s] ImuFactor (%c,%lu)->(%c,%lu) dt=%.3f (IMU %.3f s, %d samples) |v|=%.2f m/s%s%s (chain starts: "
    "%zu)\033[0m",
    name_.c_str(),
    prev_x.chr(),
    prev_x.index(),
    curr_x.chr(),
    curr_x.index(),
    interval,
    integrated_dt,
    n_integrated,
    predicted.v().norm(),
    link.started ? ", velocity/bias priors" : "",
    anchor.factor ? ", rotation anchored on the creator's" : "",
    chain_starts_);
  return result;
}

// ==========================================================================
// onOptimizationComplete
// ==========================================================================

void ImuFactor::onOptimizationComplete(const gtsam::Values & optimized_values, bool /*graph_corrected*/)
{
  if (!chain_.hasLast()) return;
  // If the last state's IMU factor did not enter the graph the chain restarts there at the next factor
  chain_.update(optimized_values);

  // Re-anchor the odometry output at the last state and re-integrate the samples received since its stamp (still
  // buffered: latchFactor drains only up to it). Also on ticks without a new state (loop closure, GPS), so the
  // correction is applied and the motion since the last state kept.
  std::lock_guard lock(imu_mtx_);
  reference_state_ = chain_.state();
  odom_bias_ = chain_.bias();
  odom_integrator_->resetIntegrationAndSetBias(odom_bias_);
  double prev_sample_time = last_key_time_;
  for (const ImuSample & s : imu_buffer_) {
    if (s.t <= last_key_time_) continue;
    const double dt = s.t - prev_sample_time;
    if (dt > 0.0 && dt < kMaxImuDt) {
      odom_integrator_->integrateMeasurement(odom_yaw_rotation_ * s.acc, odom_yaw_rotation_ * s.gyr, dt);
    }
    prev_sample_time = s.t;
  }
}

void ImuFactor::reportYawEstimate()
{
  const double yaw = yaw_calibration_.applied();
  const double sigma = yaw_calibration_.sigma();
  const double deg = 180.0 / M_PI;
  const char * base = yaw_correction_ != 0.0 ? " + extrinsic.yaw_correction" : "";
  // The first estimate, then every change of 0.1 deg
  if (yaw_calibration_.blocks() <= 1 || std::abs(yaw - yaw_reported_) >= 0.002) {
    yaw_reported_ = yaw;
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] IMU yaw in %s: estimated %+.4f rad (%+.2f deg) +- %.2f deg from the TF rotation%s (%d blocks, %d left "
      "out, creator noise %.3f m); applied to the next IMU windows",
      name_.c_str(),
      base_link_frame_.c_str(),
      yaw,
      yaw * deg,
      sigma * deg,
      base,
      yaw_calibration_.blocks(),
      yaw_calibration_.rejectedBlocks(),
      yaw_calibration_.poseNoise());
  }
  // Clearly off: say once what to configure, so that the first windows of the next run are right as well
  if (!yaw_warned_ && yaw_calibration_.blocks() >= 3 && std::abs(yaw) > std::max(3.0 * sigma, 1.0 / deg)) {
    yaw_warned_ = true;
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] the IMU's axes are yawed %+.2f deg (+- %.2f) from where TF %s <- %s%s puts them, by the state creator's "
      "poses: set %s.extrinsic.yaw_correction to %.4f or correct the TF. The estimate is applied meanwhile, and the "
      "IMU factors before it settled were loosened accordingly",
      name_.c_str(),
      yaw * deg,
      sigma * deg,
      base_link_frame_.c_str(),
      imu_frame_.c_str(),
      base,
      name_.c_str(),
      yaw_correction_ + yaw);
  }
}

// ==========================================================================
// IMU callback
// ==========================================================================

void ImuFactor::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  if (!active_.load()) return;

  // Resolve base_link ← imu TF (once)
  if (!has_imu_tf_) {
    try {
      auto tf_msg = tf_->lookupTransform(base_link_frame_, imu_frame_, tf2::TimePointZero);
      const auto & t = tf_msg.transform.translation;
      const auto & r = tf_msg.transform.rotation;
      // The TF's rotation, then extrinsic.yaw_correction about base_link z
      R_base_imu_ = Eigen::AngleAxisd(yaw_correction_, Eigen::Vector3d::UnitZ()).matrix() *
                    Eigen::Quaterniond(r.w, r.x, r.y, r.z).toRotationMatrix();
      t_base_imu_ = Eigen::Vector3d(t.x, t.y, t.z);
      {
        std::lock_guard lock(imu_mtx_);
        lever_arm_.setArm(t_base_imu_);
      }
      has_imu_tf_ = true;
      RCLCPP_INFO(
        node_->get_logger(),
        "[%s] IMU at (%.3f, %.3f, %.3f) m in %s: readings are moved to its origin (lever arm); axes by TF with "
        "extrinsic.yaw_correction %.4f rad, yaw sigma %.3f rad%s",
        name_.c_str(),
        t_base_imu_.x(),
        t_base_imu_.y(),
        t_base_imu_.z(),
        base_link_frame_.c_str(),
        yaw_correction_,
        yaw_params_.sigma,
        yaw_params_.estimate && yaw_params_.sigma > 0.0 ? ", refined online" : "");
    } catch (const tf2::TransformException & ex) {
      setStatus("IMU samples dropped, waiting for TF " + base_link_frame_ + " <- " + imu_frame_ + ": " + ex.what());
      return;
    }
  }

  const double t = rclcpp::Time(msg->header.stamp).seconds();
  const Eigen::Vector3d acc_imu(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
  const Eigen::Vector3d gyr_imu(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
  const Eigen::Vector3d gyr = R_base_imu_ * gyr_imu;

  if (!warmup_complete_.load(std::memory_order_acquire)) warmup(*msg, acc_imu, gyr_imu, gyr);

  // Buffer for latchFactor; live preintegration for the odometry output while tracking. Both integrate the specific
  // force at base_link's origin.
  std::optional<gtsam::NavState> odom_state;
  {
    std::lock_guard lock(imu_mtx_);
    const Eigen::Vector3d acc = lever_arm_.compensate(t, R_base_imu_ * acc_imu, gyr);
    imu_buffer_.push_back({t, acc, gyr});
    while (imu_buffer_.size() > kMaxImuBuffer) imu_buffer_.pop_front();
    if (
      warmup_complete_.load(std::memory_order_acquire) &&
      state_->load(std::memory_order_acquire) == SlamState::TRACKING)
    {
      const double dt = (last_imu_time_ > 0.0) ? (t - last_imu_time_) : default_imu_dt_;
      if (dt > 0.0 && dt < kMaxImuDt) {
        odom_integrator_->integrateMeasurement(odom_yaw_rotation_ * acc, odom_yaw_rotation_ * gyr, dt);
        odom_state = odom_integrator_->predict(reference_state_, odom_bias_);
      }
    }
    last_imu_time_ = t;
  }
  if (!odom_state) return;

  gtsam::Pose3 base_pose(odom_state->pose().rotation(), odom_state->pose().translation());
  setOdomPose(base_pose);

  if (odom_pub_->is_activated()) {
    auto q = base_pose.rotation().toQuaternion();
    Eigen::Vector3d v_body = base_pose.rotation().matrix().transpose() * Eigen::Vector3d(odom_state->velocity());

    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = msg->header.stamp;
    odom_msg.header.frame_id = odom_frame_;
    odom_msg.child_frame_id = base_link_frame_;
    odom_msg.pose.pose.position.x = base_pose.translation().x();
    odom_msg.pose.pose.position.y = base_pose.translation().y();
    odom_msg.pose.pose.position.z = base_pose.translation().z();
    odom_msg.pose.pose.orientation.x = q.x();
    odom_msg.pose.pose.orientation.y = q.y();
    odom_msg.pose.pose.orientation.z = q.z();
    odom_msg.pose.pose.orientation.w = q.w();
    odom_msg.twist.twist.linear.x = v_body.x();
    odom_msg.twist.twist.linear.y = v_body.y();
    odom_msg.twist.twist.linear.z = v_body.z();
    odom_msg.twist.twist.angular.x = gyr.x();
    odom_msg.twist.twist.angular.y = gyr.y();
    odom_msg.twist.twist.angular.z = gyr.z();
    odom_pub_->publish(odom_msg);
  }
}

// ==========================================================================
// Warm-up
// ==========================================================================

void ImuFactor::warmup(
  const sensor_msgs::msg::Imu & msg,
  const Eigen::Vector3d & acc_imu,
  const Eigen::Vector3d & gyr_imu,
  const Eigen::Vector3d & gyr_base)
{
  std::optional<Eigen::Quaterniond> orientation;
  if (msg.orientation_covariance[0] >= 0.0) {
    const Eigen::Quaterniond q(msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z);
    if (q.squaredNorm() > 0.5) orientation = q.normalized();
  }
  warmup_gyr_.push_back(gyr_base);
  while (warmup_gyr_.size() > static_cast<std::size_t>(warmup_samples_)) warmup_gyr_.pop_front();

  const double t = rclcpp::Time(msg.header.stamp).seconds();
  if (!warmup_.add(t, gyr_imu, acc_imu, orientation, R_base_imu_)) {
    std::string status = warmup_.status();
    if (!orientation) status += "; IMU reports no orientation, roll/pitch will come from the accelerometer";
    setStatus(status);
    return;
  }

  initial_gravity_orientation_ = warmup_.orientation();
  // If the vehicle stood still for the whole window, the mean gyro reading is the gyro bias. A window taken while
  // moving holds the vehicle's rotation: prior zero.
  const bool still = gyroStill(warmup_gyr_, stationary_gyr_threshold_);
  Eigen::Vector3d gyr_bias = Eigen::Vector3d::Zero();
  if (still) {
    for (const auto & g : warmup_gyr_) gyr_bias += g;
    gyr_bias /= static_cast<double>(warmup_gyr_.size());
  }
  warmup_bias_ = gtsam::imuBias::ConstantBias(Eigen::Vector3d::Zero(), gyr_bias);
  {
    std::lock_guard lock(imu_mtx_);
    reference_state_ =
      gtsam::NavState(gtsam::Pose3(initial_gravity_orientation_, gtsam::Point3(0, 0, 0)), gtsam::Vector3::Zero());
    odom_bias_ = warmup_bias_;
    integrator_->resetIntegrationAndSetBias(warmup_bias_);
    odom_integrator_->resetIntegrationAndSetBias(warmup_bias_);
  }
  const auto source = warmup_.source();
  warmup_complete_.store(true, std::memory_order_release);
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] IMU warmup complete (roll: %.4f, pitch: %.4f from %s, gyro bias: %.5f %.5f %.5f rad/s%s)",
    name_.c_str(),
    initial_gravity_orientation_.roll(),
    initial_gravity_orientation_.pitch(),
    source == liso::ImuWarmup::Source::kOrientation     ? "IMU orientation"
    : source == liso::ImuWarmup::Source::kAccelerometer ? "accelerometer"
                                                        : "nothing: assumed level",
    gyr_bias.x(),
    gyr_bias.y(),
    gyr_bias.z(),
    still ? "" : "; the IMU was moving: roll/pitch estimated while moving, gyro bias prior zero");
  // At rest the accelerometer reads the reaction to gravity, unless the IMU already removed it
  if (std::abs(warmup_.accelNorm() - gravity_) > 1.0) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] the IMU read |a| = %.2f m/s^2 during warm-up but gravity is %.2f: a gravity-compensated IMU needs gravity: "
      "0.0, otherwise the IMU factors carry a %.2f m/s^2 vertical acceleration error",
      name_.c_str(),
      warmup_.accelNorm(),
      gravity_,
      std::abs(warmup_.accelNorm() - gravity_));
  }
}

}  // namespace eidos

PLUGINLIB_EXPORT_CLASS(eidos::ImuFactor, eidos::FactorPlugin)
