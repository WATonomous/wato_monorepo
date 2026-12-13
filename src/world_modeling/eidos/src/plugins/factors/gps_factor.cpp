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

#include "eidos/plugins/factors/gps_factor.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/GPSFactor.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/utils/conversions.hpp"
#include "eidos/utils/gps_utils.hpp"

namespace eidos
{

constexpr double kQuatLength2Min = 0.01;
constexpr double kImuHistorySec = 5.0;  // IMU yaw history kept for time-matched heading lookups
constexpr size_t kMaxLatchedStates = 64;  // states latched between two optimizations
constexpr size_t kMinUnusableFixes = 20;  // states in a row with no usable fix (while fixes arrive) before the WARN
constexpr double kGpsSilentAfter = 2.0;  // s without a fix before readyForLatch() stops waiting for one
constexpr size_t kReliableGpsDepth = 500;  // gps_qos reliable: fixes queued while the callback group is busy
constexpr size_t kReliableImuDepth = 1000;  // imu_qos reliable: 5 s of a 200 Hz IMU
// Fixes kept for latchFactor(). Bounded by time, so that a state latched seconds after its scan still finds its fix
// at any receiver rate; the count only bounds memory.
constexpr double kGpsQueueSeconds = 10.0;
constexpr size_t kMaxQueuedFixes = 1000;

namespace
{
// "sensor_data": best effort, for live use. "reliable": no sample is lost, so that a replay is repeatable (the bag
// player must publish the topic reliable).
rclcpp::QoS subscriptionQos(const std::string & name, const std::string & value, size_t reliable_depth)
{
  if (value == "sensor_data") return rclcpp::SensorDataQoS();
  if (value == "reliable") return rclcpp::QoS(rclcpp::KeepLast(reliable_depth)).reliable();
  throw std::invalid_argument(name + " '" + value + "' must be \"sensor_data\" or \"reliable\"");
}
}  // namespace

// ==========================================================================
// Lifecycle
// ==========================================================================

void GpsFactor::onInitialize()
{
  std::string prefix = name_;

  // declareParameterOnce: the node keeps its parameters when EidosNode re-creates the plugins on configure.
  const std::string gps_topic = declareParameterOnce(node_, prefix + ".gps_topic", "gps/fix");
  const std::string imu_topic = declareParameterOnce(node_, prefix + ".imu_topic", "imu/data");
  imu_frame_ = declareParameterOnce(node_, prefix + ".imu_frame", imu_frame_);
  max_cov_ = declareParameterOnce(node_, prefix + ".max_cov", 2.0);
  use_elevation_ = declareParameterOnce(node_, prefix + ".use_elevation", false);
  min_radius_ = declareParameterOnce(node_, prefix + ".min_radius", 5.0);
  gps_cov_ = declareNoiseParameter(
    node_, prefix + ".gps_cov", std::vector<double>{1.0, 1.0, 1.0}, "[x, y, z] variance floors in m^2");
  add_factors_ = declareParameterOnce(node_, prefix + ".add_factors", add_factors_);
  trust_flagged_orientation_ =
    declareParameterOnce(node_, prefix + ".trust_flagged_orientation", trust_flagged_orientation_);
  imu_max_age_ = declareParameterOnce(node_, prefix + ".imu_max_age", imu_max_age_);
  gps_frame_ = declareParameterOnce(node_, prefix + ".gps_frame", gps_frame_);
  robust_kernel_ = declareParameterOnce(node_, prefix + ".robust_kernel", robust_kernel_);
  robust_k_ = declareParameterOnce(node_, prefix + ".robust_k", robust_k_);
  innovation_gate_ = declareParameterOnce(node_, prefix + ".innovation_gate", innovation_gate_);
  innovation_drift_ratio_ = declareParameterOnce(node_, prefix + ".innovation_drift_ratio", innovation_drift_ratio_);
  innovation_reacquire_distance_ =
    declareParameterOnce(node_, prefix + ".innovation_reacquire_distance", innovation_reacquire_distance_);
  anchor_refine_distance_ = declareParameterOnce(node_, prefix + ".anchor_refine_distance", anchor_refine_distance_);
  consistency_pose_topic_ = declareParameterOnce(node_, prefix + ".consistency.pose_topic", consistency_pose_topic_);
  consistency_max_deviation_ =
    declareParameterOnce(node_, prefix + ".consistency.max_deviation", consistency_max_deviation_);
  consistency_lost_distance_ =
    declareParameterOnce(node_, prefix + ".consistency.lost_distance", consistency_lost_distance_);
  {
    // Applies to new anchors only: a loaded prior map keeps the frame it was made in.
    const std::string frame = declareParameterOnce(node_, prefix + ".anchor_frame", std::string("utm"));
    if (frame == "enu") {
      anchor_convention_ = kGpsAnchorEnu;
    } else if (frame == "utm") {
      anchor_convention_ = kGpsAnchorUtmGrid;
    } else {
      throw std::invalid_argument(prefix + ".anchor_frame '" + frame + "' must be \"enu\" or \"utm\"");
    }
  }
  const rclcpp::QoS gps_qos = subscriptionQos(
    prefix + ".gps_qos",
    declareParameterOnce(node_, prefix + ".gps_qos", std::string("sensor_data")),
    kReliableGpsDepth);
  const rclcpp::QoS imu_qos = subscriptionQos(
    prefix + ".imu_qos",
    declareParameterOnce(node_, prefix + ".imu_qos", std::string("sensor_data")),
    kReliableImuDepth);
  if (robust_kernel_ != "none" && robust_kernel_ != "huber" && robust_kernel_ != "cauchy") {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] unknown robust_kernel '%s' (none|huber|cauchy); using none",
      name_.c_str(),
      robust_kernel_.c_str());
    robust_kernel_ = "none";
  }
  node_->get_parameter("frames.map", map_frame_);
  node_->get_parameter("frames.base_link", base_link_frame_);

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = callback_group_;

  gps_sub_ = node_->create_subscription<sensor_msgs::msg::NavSatFix>(
    gps_topic, gps_qos, std::bind(&GpsFactor::gpsCallback, this, std::placeholders::_1), sub_opts);

  imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
    imu_topic, imu_qos, std::bind(&GpsFactor::imuCallback, this, std::placeholders::_1), sub_opts);

  if (!consistency_pose_topic_.empty()) {
    consistency_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      consistency_pose_topic_,
      rclcpp::QoS(10),
      std::bind(&GpsFactor::consistencyPoseCallback, this, std::placeholders::_1),
      sub_opts);
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] tracking-consistency check: poses on '%s' vs GPS, lost after %.0f m more than %.1f m apart",
      name_.c_str(),
      consistency_sub_->get_topic_name(),
      consistency_lost_distance_,
      consistency_max_deviation_);
  }

  utm_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(name_ + "/utm_pose", 10);
  utm_to_map_pub_ = node_->create_publisher<geometry_msgs::msg::TransformStamped>(
    name_ + "/utm_to_map_tf", rclcpp::QoS(1).transient_local());

  // Register data formats with MapManager for persistence
  map_manager_->registerGlobalFormat("gps_factor/utm_to_map", "raw_double5");
  map_manager_->registerGlobalFormat("gps_factor/anchor_lever", "raw_double3");
  map_manager_->registerGlobalFormat("gps_factor/enu_to_map", "raw_double5");
  map_manager_->registerGlobalFormat("gps_factor/enu_origin", "raw_double3");
  map_manager_->registerKeyframeFormat("gps_factor/position", "raw_double3");
  map_manager_->registerKeyframeFormat("gps_factor/utm_position", "raw_double4_eigen");

  RCLCPP_INFO(node_->get_logger(), "[%s] initialized (unary GPSFactor)", name_.c_str());
}

void GpsFactor::onCleanup()
{
  // EidosNode destroys the plugin after this returns, so no callback may start from here on.
  gps_sub_.reset();
  imu_sub_.reset();
  consistency_sub_.reset();
}

void GpsFactor::activate()
{
  utm_pub_->on_activate();
  utm_to_map_pub_->on_activate();
  {
    // Without a prior map, an offset in MapManager is from an earlier session whose map frame no longer exists.
    std::lock_guard<std::mutex> lock(gps_lock_);
    resetSession();
    lost_offset_.reset();
    gps_bias_.reset();
    if (map_manager_->hasPriorMap() && loadStoredOffset()) {
      publishUtmToMap();
    } else {
      invalidateUtmToMap();
    }
  }
  active_ = true;

  RCLCPP_INFO(node_->get_logger(), "[%s] activated", name_.c_str());
}

void GpsFactor::deactivate()
{
  active_ = false;
  {
    std::lock_guard<std::mutex> lock(gps_lock_);
    resetSession();
    lost_offset_.reset();
    gps_bias_.reset();
  }
  {
    // The next session may be on another time line (bag seek). Not in resetSession(): a tracking start anchors with
    // the headings received while waiting for it.
    std::lock_guard<std::mutex> lock(imu_orientation_lock_);
    imu_yaw_history_.clear();
    has_imu_orientation_.store(false, std::memory_order_relaxed);
  }
  RCLCPP_INFO(node_->get_logger(), "[%s] deactivated", name_.c_str());
}

void GpsFactor::onTrackingBegin(const gtsam::Pose3 & /*pose*/)
{
  // The map may have been loaded or replaced since activate(), so its anchor is read again.
  std::lock_guard<std::mutex> lock(gps_lock_);
  resetSession();
  if (map_manager_->hasPriorMap() && loadStoredOffset()) {
    publishUtmToMap();
  } else {
    invalidateUtmToMap();
  }
}

void GpsFactor::resetSession()
{
  gps_queue_.clear();
  latched_.clear();
  ready_factors_.clear();
  unusable_ = UnusableFixes{};
  has_last_gps_ = false;
  has_path_pos_ = false;
  path_since_accept_ = 0.0;
  rejected_.clear();
  gate_path_hold_.reset();
  loose_variance_ = 0.0;
  loose_fixes_.clear();
  last_fix_passed_ = true;
  odometer_ = 0.0;
  last_fix_odometer_ = 0.0;
  height_gated_.clear();
  height_offset_.reset();
  offset_initialized_ = false;
  anchor_has_elevation_ = true;
  utm_zone_ = 0;
  utm_is_north_ = true;
  anchor_frame_ = GpsAnchorFrame{};
  anchor_ = GpsAnchor{};
  utm_anchor_ = GpsAnchor{};
  anchor_lever_ = Eigen::Vector3d::Zero();
  lever_mismatch_warned_ = false;
  refine_pending_ = false;
  refine_samples_.clear();
  consistency_poses_.clear();
  last_check_.reset();
  consistency_path_ = 0.0;
  disagreement_.clear();
  // The first checks of the new session are compared with the offset of the previous one's lost report. The learned
  // bias itself stays.
  lost_offset_ = reported_offset_;
  reported_offset_.reset();
  streak_offset_sum_.setZero();
  streak_offset_n_ = 0;
  confirm_sum_.setZero();
  confirm_n_ = 0;
  bias_agree_since_.reset();
}

// ==========================================================================
// latchFactor — attach unary GPSFactor to an existing state
// ==========================================================================

StampedFactorResult GpsFactor::latchFactor(const LatchContext & ctx)
{
  const gtsam::Key key = ctx.key;
  const double timestamp = ctx.timestamp;
  StampedFactorResult result;
  if (!active_) return result;

  std::lock_guard<std::mutex> lock(gps_lock_);
  // States without a fix are recorded too: onOptimizationComplete() measures the path driven along all of them.
  if (latched_.size() >= kMaxLatchedStates) latched_.erase(latched_.begin());
  latched_.push_back({key, std::nullopt, ctx.loose_link_variance});
  auto & latched = latched_.back();
  if (gps_queue_.empty()) return result;

  // Anchoring needs an IMU heading; keep the queue until there is one.
  if (!offset_initialized_ && !has_imu_orientation_.load(std::memory_order_relaxed)) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      10000,
      "[%s] no usable IMU orientation on '%s' yet (frame '%s'); GPS anchoring is waiting",
      name_.c_str(),
      imu_sub_->get_topic_name(),
      imu_frame_.c_str());
    return result;
  }

  const auto matched = takeFixFor(timestamp);
  if (!matched) return result;
  const sensor_msgs::msg::NavSatFix & this_fix = *matched;
  if (this_fix.status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
    ++unusable_.status;
    warnUnusableFixes();
    return result;
  }

  // NaN would pass every '>' comparison below and poison the graph.
  if (!isValidUtmLatLon(this_fix.latitude, this_fix.longitude)) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] rejecting fix with non-finite or out-of-UTM-range lat/lon (%f, %f)",
      name_.c_str(),
      this_fix.latitude,
      this_fix.longitude);
    return result;
  }
  // COVARIANCE_TYPE_UNKNOWN: only the gps_cov floor applies.
  const bool cov_known = this_fix.position_covariance_type != sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  double sensor_cov_x = cov_known ? this_fix.position_covariance[0] : 0.0;
  double sensor_cov_y = cov_known ? this_fix.position_covariance[4] : 0.0;
  double sensor_cov_z = cov_known ? this_fix.position_covariance[8] : 0.0;
  if (!std::isfinite(sensor_cov_x) || !std::isfinite(sensor_cov_y) || (use_elevation_ && !std::isfinite(sensor_cov_z)))
  {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 5000, "[%s] rejecting fix with non-finite covariance", name_.c_str());
    return result;
  }
  if (sensor_cov_x > max_cov_ || sensor_cov_y > max_cov_) {
    ++unusable_.covariance;
    unusable_.last_variance = std::max(sensor_cov_x, sensor_cov_y);
    warnUnusableFixes();
    return result;
  }
  unusable_ = UnusableFixes{};  // the checks after this one log their own reason

  // NavSatFix reports a 2D fix as altitude NaN. It still constrains x/y.
  const bool has_altitude = std::isfinite(this_fix.altitude);

  // No value: gps_frame is configured but not in TF yet. A zero lever arm would anchor base_link at the antenna.
  const auto lever = leverArm(this_fix.header.frame_id);
  if (!lever) return result;

  PendingFix pending;
  pending.key = key;
  pending.latitude = this_fix.latitude;
  pending.longitude = this_fix.longitude;
  pending.altitude = has_altitude ? this_fix.altitude : 0.0;
  pending.has_altitude = has_altitude;
  pending.variance = Eigen::Vector3d(sensor_cov_x, sensor_cov_y, sensor_cov_z);
  pending.lever = *lever;

  if (!offset_initialized_) {
    // With use_elevation the anchor ties map z to GPS altitude, so it needs a fix that has one.
    if (use_elevation_ && !has_altitude) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        10000,
        "[%s] use_elevation is set but the fix has no altitude (NaN): utm->map is not anchored and GPS is not "
        "used until a fix with an altitude arrives (set use_elevation false for a receiver that reports none)",
        name_.c_str());
      return result;
    }
    if (!imuYawAt(timestamp, pending.enu_heading)) return result;
    pending.has_enu_heading = true;
  }

  // The factor is built in onOptimizationComplete(), once this state has an optimized pose.
  latched.fix = pending;
  return result;
}

std::optional<sensor_msgs::msg::NavSatFix> GpsFactor::takeFixFor(double timestamp)
{
  double passed_stamp = 0.0;
  while (!gps_queue_.empty() && rclcpp::Time(gps_queue_.front().header.stamp).seconds() < timestamp - kGpsTimeWindow) {
    passed_stamp = rclcpp::Time(gps_queue_.front().header.stamp).seconds();
    gps_queue_.pop_front();
  }
  if (gps_queue_.empty()) {
    ++unusable_.no_match;
    unusable_.last_dt = passed_stamp - timestamp;
    warnUnusableFixes();
    return std::nullopt;
  }
  if (rclcpp::Time(gps_queue_.front().header.stamp).seconds() > timestamp + kGpsTimeWindow) {
    ++unusable_.no_match;
    unusable_.last_dt = rclcpp::Time(gps_queue_.front().header.stamp).seconds() - timestamp;
    warnUnusableFixes();
    if (queue_trimmed_ && queue_trimmed_until_ >= timestamp - kGpsTimeWindow) {
      // The queue's time bound dropped the fixes around this state before it was latched.
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        10000,
        "[%s] state at %.2f s is older than every queued GPS fix (kept %.0f s behind the newest): its fix was "
        "dropped; the SLAM step lags the data",
        name_.c_str(),
        timestamp,
        kGpsQueueSeconds);
    }
    return std::nullopt;
  }

  size_t best_idx = 0;
  double best_dt = std::abs(rclcpp::Time(gps_queue_[0].header.stamp).seconds() - timestamp);
  for (size_t i = 1; i < gps_queue_.size(); ++i) {
    double t = rclcpp::Time(gps_queue_[i].header.stamp).seconds();
    if (t > timestamp + kGpsTimeWindow) break;
    double dt = std::abs(t - timestamp);
    if (dt < best_dt) {
      best_dt = dt;
      best_idx = i;
    }
  }

  const sensor_msgs::msg::NavSatFix fix = gps_queue_[best_idx];
  gps_queue_.erase(gps_queue_.begin(), gps_queue_.begin() + best_idx + 1);
  return fix;
}

void GpsFactor::warnUnusableFixes()
{
  const size_t n = unusable_.no_match + unusable_.status + unusable_.covariance;
  if (n < kMinUnusableFixes) return;
  RCLCPP_WARN_THROTTLE(
    node_->get_logger(),
    *node_->get_clock(),
    30000,
    "[%s] GPS fixes arrive but the last %zu states got none that is usable%s: %zu without a fix within %.1f s (last "
    "one %+.2f s off; a large value means different clocks), %zu with a status below FIX, %zu above max_cov (last "
    "variance %.2f m^2, max_cov %.2f)",
    name_.c_str(),
    n,
    offset_initialized_ ? "" : " and the map has no GPS anchor",
    unusable_.no_match,
    kGpsTimeWindow,
    unusable_.last_dt,
    unusable_.status,
    unusable_.covariance,
    unusable_.last_variance,
    max_cov_);
}

bool GpsFactor::readyForLatch(double timestamp) const
{
  // latchFactor() takes the fix nearest the state. No later fix can be nearer once one at or after it has arrived.
  if (!active_) return true;
  std::lock_guard<std::mutex> lock(gps_lock_);
  if (!has_fix_stamp_) return true;
  return last_fix_stamp_ >= timestamp || last_fix_stamp_ < timestamp - kGpsSilentAfter;
}

// ---- Anchor, and build factors at the optimized states ----

void GpsFactor::onOptimizationComplete(const gtsam::Values & values, bool /*graph_corrected*/)
{
  std::lock_guard<std::mutex> lock(gps_lock_);
  if (!active_) {
    latched_.clear();
    return;
  }
  for (const auto & state : latched_) {
    if (!values.exists(state.key)) continue;
    const auto T_map_base = values.at<gtsam::Pose3>(state.key);
    // Path along the states, not the distance between its ends: on a loop the latter stays short while drift grows.
    const Eigen::Vector2d xy = T_map_base.translation().head<2>();
    if (has_path_pos_) {
      const double step = (xy - path_pos_).norm();
      path_since_accept_ += step;
      odometer_ += step;
    }
    path_pos_ = xy;
    has_path_pos_ = true;
    if (state.loose_link_variance > 0.0 && refine_pending_) {
      // One rigid motion cannot fit the states on both sides of a guess: fit the anchor to those after it.
      refine_samples_.clear();
      restartGate();
    } else if (state.loose_link_variance > 0.0) {
      // A link widens the gate only if GPS was good before it: a GPS jump that the gate already rejected must not
      // get in through the link. Fixes from before an outage say nothing about those after it.
      const bool gps_was_good = last_fix_passed_ || isOutage(odometer_ - last_fix_odometer_);
      loose_variance_ = gps_was_good ? loose_variance_ + state.loose_link_variance : 0.0;
      loose_fixes_.clear();
    }
    if (state.fix) processFix(*state.fix, T_map_base, values);
  }
  latched_.clear();
}

StampedFactorResult GpsFactor::produceFactor(gtsam::Key /*key*/, double /*timestamp*/)
{
  StampedFactorResult result;
  // While RELOCALIZING the node polls the plugins but drops the results.
  if (!active_ || (state_ && state_->load(std::memory_order_acquire) != SlamState::TRACKING)) return result;

  std::lock_guard<std::mutex> lock(gps_lock_);
  if (ready_factors_.empty()) return result;
  // No timestamp: the factors are on existing states, no new one is created.
  result.factors.swap(ready_factors_);
  result.correction = true;
  return result;
}

// ---- Sensor callbacks ----

void GpsFactor::acceptFix(const GpsMeasurement & m)
{
  restartGate();

  gtsam::SharedNoiseModel gps_noise = gtsam::noiseModel::Diagonal::Variances(m.noise);
  if (robust_kernel_ == "huber") {
    gps_noise = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(robust_k_), gps_noise);
  } else if (robust_kernel_ == "cauchy") {
    gps_noise = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(robust_k_), gps_noise);
  }

  if (add_factors_) {
    if (m.lever.isZero()) {
      ready_factors_.push_back(gtsam::make_shared<gtsam::GPSFactor>(m.key, gtsam::Point3(m.measurement), gps_noise));
    } else {
      ready_factors_.push_back(
        gtsam::make_shared<GpsLeverArmFactor>(m.key, gtsam::Point3(m.measurement), gtsam::Point3(m.lever), gps_noise));
    }
  }

  map_manager_->store(m.key, "gps_factor/position", gtsam::Point3(m.measurement));
  map_manager_->store(m.key, "gps_factor/utm_position", m.utm_data);

  gtsam::Symbol sym(m.key);
  RCLCPP_INFO(
    node_->get_logger(),
    "\033[35m[%s] GPSFactor at (%c,%lu): map=(%.2f,%.2f,%.2f) cov=(%.3f,%.3f,%.3f)\033[0m",
    name_.c_str(),
    sym.chr(),
    sym.index(),
    m.measurement.x(),
    m.measurement.y(),
    m.measurement.z(),
    m.noise.x(),
    m.noise.y(),
    m.noise.z());
}

// ==========================================================================
// TF + Callbacks
// ==========================================================================

void GpsFactor::publishUtmToMap()
{
  if (!utm_to_map_pub_ || !utm_to_map_pub_->is_activated()) return;
  if (!utm_anchor_.offset.allFinite() || !std::isfinite(utm_anchor_.yaw)) {
    RCLCPP_ERROR(node_->get_logger(), "[%s] non-finite utm->map offset, not publishing", name_.c_str());
    return;
  }

  // For an ENU anchor this is only an approximation away from the origin: a TF cannot carry the grid scale.
  Eigen::Matrix3d R_map_enu = Eigen::Matrix3d::Identity();
  R_map_enu.topLeftCorner<2, 2>() = mapFromEnuRotation(utm_anchor_.yaw);
  Eigen::Matrix3d R_enu_map = R_map_enu.transpose();
  Eigen::Vector3d t_tf = R_enu_map * utm_anchor_.offset;
  Eigen::Quaterniond q_enu_map(R_enu_map);

  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = node_->now();
  tf.header.frame_id = utm_frame_;
  tf.child_frame_id = map_frame_;
  tf.transform.translation.x = t_tf.x();
  tf.transform.translation.y = t_tf.y();
  tf.transform.translation.z = t_tf.z();
  tf.transform.rotation.x = q_enu_map.x();
  tf.transform.rotation.y = q_enu_map.y();
  tf.transform.rotation.z = q_enu_map.z();
  tf.transform.rotation.w = q_enu_map.w();

  utm_to_map_pub_->publish(tf);
  utm_to_map_may_be_latched_ = true;
}

void GpsFactor::invalidateUtmToMap()
{
  // An earlier instance of the plugin may have published an anchor that eidos_transform still has on /tf_static, so a
  // new instance also sends the marker once. The topic is transient-local: the marker replaces the stale transform for
  // late subscribers.
  if (!utm_to_map_may_be_latched_ || !utm_to_map_pub_ || !utm_to_map_pub_->is_activated()) return;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = node_->now();
  tf.header.frame_id = utm_frame_;
  tf.child_frame_id = "";  // marker: "no utm->map"
  tf.transform.translation.x = nan;
  tf.transform.translation.y = nan;
  tf.transform.translation.z = nan;
  tf.transform.rotation.x = nan;
  tf.transform.rotation.y = nan;
  tf.transform.rotation.z = nan;
  tf.transform.rotation.w = nan;
  utm_to_map_pub_->publish(tf);
  utm_to_map_may_be_latched_ = false;
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] new session without an anchor: any earlier utm->map is withdrawn until the next fix anchors one",
    name_.c_str());
}

void GpsFactor::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  if (!active_) return;  // see gpsCallback()
  // base_link <- imu rotation, resolved once. An empty imu_frame means the message's frame.
  if (!has_imu_tf_) {
    const std::string & frame = imu_frame_.empty() ? msg->header.frame_id : imu_frame_;
    if (frame.empty() || frame == base_link_frame_) {
      R_base_imu_ = Eigen::Matrix3d::Identity();
      has_imu_tf_ = true;
    } else {
      try {
        auto tf_msg = tf_->lookupTransform(base_link_frame_, frame, tf2::TimePointZero);
        const auto & r = tf_msg.transform.rotation;
        R_base_imu_ = Eigen::Quaterniond(r.w, r.x, r.y, r.z).toRotationMatrix();
        has_imu_tf_ = true;
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(),
          *node_->get_clock(),
          10000,
          "[%s] no TF %s -> %s for the IMU heading, GPS cannot anchor: %s",
          name_.c_str(),
          base_link_frame_.c_str(),
          frame.c_str(),
          e.what());
        return;
      }
    }
  }

  // REP-145: orientation_covariance[0] == -1 means "orientation not provided". Many such IMUs publish identity, which
  // would be taken for a heading of 0.
  if (msg->orientation_covariance[0] < 0.0 && !trust_flagged_orientation_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      10000,
      "[%s] IMU orientation is flagged as not provided (orientation_covariance[0] < 0); ignoring it "
      "(set trust_flagged_orientation to use it anyway)",
      name_.c_str());
    return;
  }

  Eigen::Quaterniond q_imu(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);
  if (q_imu.squaredNorm() < kQuatLength2Min) return;
  q_imu.normalize();

  // R_world_base = R_world_imu * inv(R_base_imu)
  Eigen::Matrix3d R_world_base = q_imu.toRotationMatrix() * R_base_imu_.transpose();
  double yaw = std::atan2(R_world_base(1, 0), R_world_base(0, 0));
  double stamp = rclcpp::Time(msg->header.stamp).seconds();

  std::lock_guard<std::mutex> lock(imu_orientation_lock_);
  if (!active_) return;  // deactivate() may have cleared the history meanwhile
  // Time went back (a bag seek, a clock reset): drop the headings of the other time line.
  while (!imu_yaw_history_.empty() && imu_yaw_history_.back().first >= stamp) imu_yaw_history_.pop_back();
  latest_imu_yaw_ = yaw;
  imu_yaw_history_.emplace_back(stamp, yaw);
  while (!imu_yaw_history_.empty() && imu_yaw_history_.front().first < stamp - kImuHistorySec) {
    imu_yaw_history_.pop_front();
  }
  has_imu_orientation_.store(true, std::memory_order_relaxed);
}

bool GpsFactor::imuYawAt(double timestamp, double & yaw)
{
  std::lock_guard<std::mutex> lock(imu_orientation_lock_);
  if (imu_yaw_history_.empty()) return false;
  if (imu_max_age_ <= 0.0) {
    yaw = latest_imu_yaw_;
    return true;
  }
  const std::pair<double, double> * best = nullptr;
  for (const auto & sample : imu_yaw_history_) {
    if (!best || std::abs(sample.first - timestamp) < std::abs(best->first - timestamp)) best = &sample;
  }
  double age = std::abs(best->first - timestamp);
  if (age > imu_max_age_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      10000,
      "[%s] nearest IMU heading is %.2f s from the state at %.3f (imu_max_age %.2f s); not anchoring",
      name_.c_str(),
      age,
      timestamp,
      imu_max_age_);
    return false;
  }
  yaw = best->second;
  return true;
}

std::optional<Eigen::Vector3d> GpsFactor::leverArm(const std::string & fix_frame)
{
  // gps_frame overrides the message's frame_id; empty or base_link means no lever arm.
  const std::string & frame = gps_frame_.empty() ? fix_frame : gps_frame_;
  if (frame.empty() || frame == base_link_frame_) return Eigen::Vector3d::Zero();
  if (has_lever_ && frame == lever_frame_) return lever_;
  try {
    auto tf_msg = tf_->lookupTransform(base_link_frame_, frame, tf2::TimePointZero);
    const auto & t = tf_msg.transform.translation;
    lever_ = Eigen::Vector3d(t.x, t.y, t.z);
    lever_frame_ = frame;
    has_lever_ = true;
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] GPS lever arm %s -> %s: (%.3f, %.3f, %.3f) m",
      name_.c_str(),
      base_link_frame_.c_str(),
      frame.c_str(),
      lever_.x(),
      lever_.y(),
      lever_.z());
    return lever_;
  } catch (const tf2::TransformException & e) {
    if (!gps_frame_.empty()) {
      // Configured explicitly: the lever arm is known to be non-zero, so wait for the TF.
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        10000,
        "[%s] no TF %s -> %s (gps_frame) yet; GPS fixes are not used until it is available: %s",
        name_.c_str(),
        base_link_frame_.c_str(),
        frame.c_str(),
        e.what());
      return std::nullopt;
    }
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      30000,
      "[%s] no TF %s -> %s for the GPS antenna lever arm; using a zero lever arm (set gps_frame): %s",
      name_.c_str(),
      base_link_frame_.c_str(),
      frame.c_str(),
      e.what());
    return Eigen::Vector3d::Zero();
  }
}

void GpsFactor::gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
{
  // Must be the first statement: a callback that starts while inactive may overlap onCleanup().
  if (!active_) return;
  std::lock_guard<std::mutex> lock(gps_lock_);
  const double stamp = rclcpp::Time(msg->header.stamp).seconds();
  // Time jumped back (a replay restarted): the queued fixes would never be matched or trimmed.
  if (!gps_queue_.empty() && stamp < rclcpp::Time(gps_queue_.back().header.stamp).seconds() - kGpsQueueSeconds) {
    gps_queue_.clear();
  }
  gps_queue_.push_back(*msg);
  while (!gps_queue_.empty() && (gps_queue_.size() > kMaxQueuedFixes ||
                                 rclcpp::Time(gps_queue_.front().header.stamp).seconds() < stamp - kGpsQueueSeconds))
  {
    queue_trimmed_until_ = std::max(queue_trimmed_until_, rclcpp::Time(gps_queue_.front().header.stamp).seconds());
    queue_trimmed_ = true;
    gps_queue_.pop_front();
  }
  last_fix_stamp_ = stamp;
  has_fix_stamp_ = true;

  if (!consistency_pose_topic_.empty()) queueConsistencyFix(*msg, stamp);

  // utm_pose carries an orientation, so it waits for the first IMU heading.
  if (
    active_ && has_imu_orientation_.load(std::memory_order_relaxed) && isValidUtmLatLon(msg->latitude, msg->longitude))
  {
    UtmCoordinate utm = projectFix(msg->latitude, msg->longitude, std::isfinite(msg->altitude) ? msg->altitude : 0.0);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = msg->header.stamp;
    pose.header.frame_id = utm_frame_;
    pose.pose.position.x = utm.easting;
    pose.pose.position.y = utm.northing;
    pose.pose.position.z = utm.altitude;
    {
      std::lock_guard<std::mutex> imu_lock(imu_orientation_lock_);
      tf2::Quaternion q;
      q.setRPY(0, 0, latest_imu_yaw_ + utmGridConvergence(msg->latitude, msg->longitude, utm.zone));
      pose.pose.orientation.x = q.x();
      pose.pose.orientation.y = q.y();
      pose.pose.orientation.z = q.z();
      pose.pose.orientation.w = q.w();
    }
    if (utm_pub_->is_activated()) utm_pub_->publish(pose);
  }
}

}  // namespace eidos

PLUGINLIB_EXPORT_CLASS(eidos::GpsFactor, eidos::FactorPlugin)
