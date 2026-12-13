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

#include "eidos/plugins/factors/liso_factor.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/slam/BetweenFactor.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <optional>
#include <queue>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <small_gicp/registration/registration_helper.hpp>
#include <small_gicp/util/downsampling_omp.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/utils/conversions.hpp"
#include "eidos/utils/small_gicp_ros.hpp"

namespace eidos
{

constexpr std::chrono::milliseconds kStepWait{2000};  // tick_mode on_data: longest wait for a keyframe's step
constexpr size_t kImuQueueDepth = 200;  // imu_qos sensor_data: IMU messages queued while the IMU callback is busy
// s; low-pass time constant of the velocity for the guess, so match noise divided by the scan interval does not feed
// into the next guess at full strength
constexpr double kVelocityTimeConstant = 0.25;
constexpr double kMinVelocityDt = 1e-3;  // s; shorter intervals do not update the velocity
constexpr double kGuessOdomSeconds = 60.0;  // guess.odom_topic samples kept
constexpr size_t kGuessOdomQueueDepth = 100;  // guess.odom_qos sensor_data: messages queued while its callback is busy
constexpr size_t kReliableLidarDepth = 200;  // lidar_qos reliable: scans queued while the callback is busy
// imu_qos / guess.odom_qos reliable: 5 s of a 200 Hz IMU and of a 100 Hz odometry, more than the delivery stall a
// scan waits through (liso::sampleWaitGap)
constexpr size_t kReliableImuDepth = 1000;
constexpr size_t kReliableGuessOdomDepth = 500;
// twist.covariance[0] of a message without a twist: its pose goes on from the previous message's, or starts a new
// segment
constexpr double kNoTwistCovariance = -1.0;
constexpr double kNewSegmentCovariance = -2.0;
constexpr double kQuatSquaredNormMin = 0.5;
constexpr float kSubmapRebuildFraction = 0.5f;
constexpr double kSubmapRetrySeconds = 5.0;  // localization without a submap retries the build this often

namespace
{

bool isFiniteNonNegative(double v)
{
  return std::isfinite(v) && v >= 0.0;
}

bool isNonNegativePair(const std::vector<double> & v)
{
  return v.size() == 2 && std::all_of(v.begin(), v.end(), isFiniteNonNegative);
}

}  // namespace

// ==========================================================================
// Lifecycle
// ==========================================================================

void LisoFactor::onInitialize()
{
  // declareParameterOnce: the plugin is created again on every configure while its parameters stay declared
  const std::string prefix = name_ + ".";
  auto param = [&](const std::string & name, const auto & default_value) {
    return declareParameterOnce(node_, prefix + name, default_value);
  };

  const auto lidar_topic = param("lidar_topic", std::string("/lidar/points"));
  const auto odom_topic = param("odom_topic", std::string("liso/odometry"));
  const auto odom_inc_topic = param("odometry_incremental_topic", std::string("liso/odometry_incremental"));
  add_factors_ = param("add_factors", add_factors_);
  submap_source_ = param("submap_source", submap_source_);
  if (submap_source_ != "recent_keyframes" && submap_source_ != "prior_map") {
    throw std::invalid_argument(
      prefix + "submap_source '" + submap_source_ + "' must be \"recent_keyframes\" or \"prior_map\"");
  }
  scan_ds_resolution_ = param("scan_ds_resolution", scan_ds_resolution_);
  submap_ds_resolution_ = param("submap_ds_resolution", submap_ds_resolution_);
  num_neighbors_ = param("num_neighbors", num_neighbors_);
  planar_mode_ = declarePlanarScan(prefix + "planar_scan");
  submap_radius_ = param("submap_radius", submap_radius_);
  max_submap_states_ = param("max_submap_states", max_submap_states_);
  max_correspondence_distance_ = param("max_correspondence_distance", max_correspondence_distance_);
  max_iterations_ = param("max_iterations", max_iterations_);
  translation_eps_ = param("translation_eps", translation_eps_);
  rotation_eps_ = param("rotation_eps", rotation_eps_);
  retry_unconverged_ = param("retry_unconverged", retry_unconverged_);
  settle_tolerance_ = param("retry_settle_tolerance", settle_tolerance_);
  if (!isNonNegativePair(settle_tolerance_)) {
    throw std::invalid_argument(
      prefix + "retry_settle_tolerance must be 2 finite values >= 0 ([rotation rad, translation m]; 0 m: off)");
  }
  num_threads_ = param("num_threads", num_threads_);
  min_inliers_ = param("min_inliers", min_inliers_);
  max_error_per_inlier_ = param("max_error_per_inlier", max_error_per_inlier_);
  degeneracy_min_information_ = param("degeneracy.min_information", degeneracy_min_information_);
  degeneracy_sigma_ = param("degeneracy.sigma", degeneracy_sigma_);
  min_scan_distance_ = param("min_scan_distance", min_scan_distance_);
  min_scan_rotation_ = param("min_scan_rotation", min_scan_rotation_);
  reacquire_gap_ = param("reacquire.gap", reacquire_gap_);
  reacquire_sigma_ = declareNoiseParameter(
    node_, prefix + "reacquire.sigma", reacquire_sigma_, "[rotation rad, translation m] standard deviations");
  reacquire_sigma_per_s_ = param("reacquire.sigma_per_s", reacquire_sigma_per_s_);
  reacquire_sigma_per_s_without_gyro_ =
    param("reacquire.sigma_per_s_without_gyro", reacquire_sigma_per_s_without_gyro_);
  if (!isNonNegativePair(reacquire_sigma_per_s_)) {
    throw std::invalid_argument(
      prefix + "reacquire.sigma_per_s must be 2 finite values >= 0 ([rotation rad/s, translation m/s])");
  }
  if (!isFiniteNonNegative(reacquire_sigma_per_s_without_gyro_)) {
    throw std::invalid_argument(prefix + "reacquire.sigma_per_s_without_gyro must be a finite value >= 0 (rad/s)");
  }
  declareDeskewParameters();
  range_filter_.min_range = param("min_range", range_filter_.min_range);
  range_filter_.max_range = param("max_range", range_filter_.max_range);
  raw_cloud_leaf_size_ = param("raw_cloud_leaf_size", raw_cloud_leaf_size_);
  odom_pose_cov_ = declareNoiseParameter(
    node_, prefix + "odom_pose_cov", odom_pose_cov_, "[x, y, z, roll, pitch, yaw] variances in m^2 and rad^2");
  odom_twist_cov_ = param("odom_twist_cov", odom_twist_cov_);
  lidar_frame_ = param("lidar_frame", lidar_frame_);
  odom_frame_ = param("odom_frame", odom_frame_);
  imu_topic_ = param("imu_topic", imu_topic_);
  imu_frame_ = param("imu_frame", imu_frame_);
  guess_odom_topic_ = param("guess.odom_topic", guess_odom_topic_);
  guess_odom_max_gap_ = param("guess.odom_max_gap", guess_odom_max_gap_);
  const auto imu_acceleration = param("guess.imu_acceleration", std::string("none"));
  if (imu_acceleration != "none" && imu_acceleration != "gravity_free") {
    throw std::invalid_argument(
      prefix + "guess.imu_acceleration '" + imu_acceleration + "' must be \"none\" or \"gravity_free\"");
  }
  guess_imu_acceleration_ = imu_acceleration == "gravity_free";
  guess_max_gap_ = param("guess.max_gap", guess_max_gap_);
  if (!(std::isfinite(guess_max_gap_) && guess_max_gap_ > 0.0)) {
    throw std::invalid_argument(prefix + "guess.max_gap must be a finite value > 0 (s)");
  }
  guess_prior_sigma_ = param("guess.prior_sigma", guess_prior_sigma_);
  guess_prior_sigma_per_motion_ = param("guess.prior_sigma_per_motion", guess_prior_sigma_per_motion_);
  if (!isNonNegativePair(guess_prior_sigma_)) {
    throw std::invalid_argument(
      prefix + "guess.prior_sigma must be 2 finite values >= 0 ([rotation rad, translation m]; 0: no prior on it)");
  }
  if (!isNonNegativePair(guess_prior_sigma_per_motion_)) {
    throw std::invalid_argument(
      prefix + "guess.prior_sigma_per_motion must be 2 finite values >= 0 ([rad per rad, m per m])");
  }
  tracking_lost_timeout_ = param("tracking_lost.timeout", tracking_lost_timeout_);
  imu_warmup_samples_ = param("initialization.warmup_samples", imu_warmup_samples_);
  imu_stationary_gyr_threshold_ = param("initialization.stationary_gyr_threshold", imu_stationary_gyr_threshold_);
  imu_max_still_wait_ = param("initialization.max_still_wait", imu_max_still_wait_);
  if (imu_warmup_samples_ < 1) {
    RCLCPP_WARN(
      node_->get_logger(), "[%s] initialization.warmup_samples %d < 1, using 1", name_.c_str(), imu_warmup_samples_);
    imu_warmup_samples_ = 1;
  }
  warmup_.configure(imu_warmup_samples_, imu_stationary_gyr_threshold_, imu_max_still_wait_);
  velocity_filter_ = liso::VelocityFilter(kVelocityTimeConstant, kMinVelocityDt);
  health_.configure(tracking_lost_timeout_);
  if (reacquire_gap_ > 0.0 && (submap_source_ != "recent_keyframes" || !add_factors_)) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] reacquire.gap only works with submap_source recent_keyframes and add_factors; not re-acquiring",
      name_.c_str());
    reacquire_gap_ = 0.0;
  }
  {
    std::lock_guard lock(warmup_status_mtx_);
    warmup_status_ = "no IMU message received on " + imu_topic_;
  }

  node_->get_parameter("frames.map", map_frame_);
  node_->get_parameter("frames.base_link", base_link_frame_);

  createSubscriptions(lidar_topic);

  odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(odom_topic, 10);
  odom_incremental_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(odom_inc_topic, 10);
  submap_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("liso/submap", rclcpp::QoS(1).transient_local());

  // Register data formats with MapManager for persistence
  map_manager_->registerKeyframeFormat("liso_factor/cloud", "pcl_pcd_binary");
  map_manager_->registerKeyframeFormat("liso_factor/gicp_cloud", "small_gicp_binary");

  if (guess_prior_sigma_[0] > 0.0 || guess_prior_sigma_[1] > 0.0) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] GICP motion prior around the guess: sigma %.4g rad / %.4g m, plus %.3g / %.3g of the predicted "
      "rotation / translation",
      name_.c_str(),
      guess_prior_sigma_[0],
      guess_prior_sigma_[1],
      guess_prior_sigma_per_motion_[0],
      guess_prior_sigma_per_motion_[1]);
  }
  RCLCPP_INFO(node_->get_logger(), "[%s] initialized (GICP scan-to-submap)", name_.c_str());
}

void LisoFactor::declareDeskewParameters()
{
  const std::string prefix = name_ + ".";
  auto param = [&](const std::string & name, const auto & default_value) {
    return declareParameterOnce(node_, prefix + name, default_value);
  };

  time_request_.field = param("deskew.time_field", time_request_.field);
  time_request_.unit = param("deskew.time_unit", time_request_.unit);
  azimuth_times_ = time_request_.field == "azimuth";
  azimuth_period_ = param("deskew.azimuth_period", azimuth_period_);
  const auto azimuth_rotation = param("deskew.azimuth_rotation", std::string("auto"));
  if (azimuth_rotation == "auto") {
    azimuth_rotation_ = liso::Rotation::kAuto;
  } else if (azimuth_rotation == "clockwise") {
    azimuth_rotation_ = liso::Rotation::kClockwise;
  } else if (azimuth_rotation == "counterclockwise") {
    azimuth_rotation_ = liso::Rotation::kCounterClockwise;
  } else {
    throw std::invalid_argument(
      prefix + "deskew.azimuth_rotation '" + azimuth_rotation + "' must be auto, clockwise or counterclockwise");
  }
  const auto azimuth_stamp = param("deskew.azimuth_stamp", std::string("end"));
  if (azimuth_stamp != "end" && azimuth_stamp != "start") {
    throw std::invalid_argument(prefix + "deskew.azimuth_stamp '" + azimuth_stamp + "' must be end or start");
  }
  azimuth_stamp_at_end_ = azimuth_stamp == "end";
  if (!std::isfinite(azimuth_period_) || azimuth_period_ < 0.0 || azimuth_period_ > kMaxSweepSeconds) {
    throw std::invalid_argument(prefix + "deskew.azimuth_period must be in [0, 1] s (0: from the header stamps)");
  }
}

void LisoFactor::createSubscriptions(const std::string & lidar_topic)
{
  const std::string prefix = name_ + ".";
  auto param = [&](const std::string & name, const auto & default_value) {
    return declareParameterOnce(node_, prefix + name, default_value);
  };

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = callback_group_;

  // reliable is for replays with tick_mode on_data: no scan is lost, so two replays see the same scans
  const auto lidar_qos = param("lidar_qos", std::string("sensor_data"));
  if (lidar_qos != "sensor_data" && lidar_qos != "reliable") {
    throw std::invalid_argument(prefix + "lidar_qos '" + lidar_qos + "' must be \"sensor_data\" or \"reliable\"");
  }
  rclcpp::QoS lidar_qos_profile = rclcpp::SensorDataQoS();
  if (lidar_qos == "reliable") lidar_qos_profile = rclcpp::QoS(rclcpp::KeepLast(kReliableLidarDepth)).reliable();
  lidar_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    lidar_topic, lidar_qos_profile, std::bind(&LisoFactor::lidarCallback, this, std::placeholders::_1), sub_opts);

  // Own callback group and a deep queue: samples must keep arriving while the LiDAR callback matches a scan
  imu_callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions imu_sub_opts;
  imu_sub_opts.callback_group = imu_callback_group_;
  const auto stream_qos =
    [&](const std::string & parameter, const std::string & value, size_t depth, size_t reliable_depth) {
      if (value != "sensor_data" && value != "reliable") {
        throw std::invalid_argument(prefix + parameter + " '" + value + "' must be \"sensor_data\" or \"reliable\"");
      }
      rclcpp::QoS profile = rclcpp::SensorDataQoS().keep_last(depth);
      if (value == "reliable") profile = rclcpp::QoS(rclcpp::KeepLast(reliable_depth)).reliable();
      return profile;
    };
  const auto imu_qos = param("imu_qos", std::string("sensor_data"));
  const auto guess_odom_qos_value = param("guess.odom_qos", std::string("sensor_data"));
  imu_wait_gap_ = liso::sampleWaitGap(imu_qos == "reliable", kMaxImuGap, tracking_lost_timeout_);
  guess_odom_wait_gap_ =
    liso::sampleWaitGap(guess_odom_qos_value == "reliable", kGuessOdomMaxExtrapolation, tracking_lost_timeout_);
  imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
    imu_topic_,
    stream_qos("imu_qos", imu_qos, kImuQueueDepth, kReliableImuDepth),
    std::bind(&LisoFactor::imuCallback, this, std::placeholders::_1),
    imu_sub_opts);

  // Same group as the IMU: light, and must not wait for GICP
  const rclcpp::QoS guess_odom_qos =
    stream_qos("guess.odom_qos", guess_odom_qos_value, kGuessOdomQueueDepth, kReliableGuessOdomDepth);
  if (!guess_odom_topic_.empty()) {
    guess_odom_ = OdometryBuffer(guess_odom_max_gap_, kGuessOdomSeconds);
    guess_odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      guess_odom_topic_,
      guess_odom_qos,
      std::bind(&LisoFactor::guessOdomCallback, this, std::placeholders::_1),
      imu_sub_opts);
    RCLCPP_INFO(
      node_->get_logger(), "[%s] GICP guess translation from odometry on %s", name_.c_str(), guess_odom_topic_.c_str());
  }
}

int LisoFactor::declarePlanarScan(const std::string & name)
{
  // A bool or a string: "planar_scan: true" in YAML is a bool, which a string parameter would reject
  if (!node_->has_parameter(name)) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    descriptor.description = "false (default), true or auto (bool or string)";
    node_->declare_parameter(name, rclcpp::ParameterValue(false), descriptor);
  }
  const rclcpp::ParameterValue value = node_->get_parameter(name).get_parameter_value();
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) return value.get<bool>() ? 1 : 0;
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
    const std::string & text = value.get<std::string>();
    if (text == "true") return 1;
    if (text == "false") return 0;
    if (text == "auto") return -1;
  }
  RCLCPP_WARN(
    node_->get_logger(),
    "[%s] %s = %s is not auto, true or false; using false",
    name_.c_str(),
    name.c_str(),
    rclcpp::to_string(value).c_str());
  return 0;
}

LisoFactor::~LisoFactor()
{
  stopSubmapWorker();
}

void LisoFactor::activate()
{
  odom_pub_->on_activate();
  odom_incremental_pub_->on_activate();
  submap_pub_->on_activate();
  {
    std::lock_guard lock(submap_thread_mtx_);
    active_ = true;
  }
  RCLCPP_INFO(node_->get_logger(), "[%s] activated", name_.c_str());
}

void LisoFactor::deactivate()
{
  stopSubmapWorker();
  {
    // A LiDAR callback still running publishes before this or not at all, even if activate() follows at once
    std::lock_guard lock(publish_mtx_);
    ++activation_;
    if (odom_pub_) odom_pub_->on_deactivate();
    if (odom_incremental_pub_) odom_incremental_pub_->on_deactivate();
  }
  if (submap_pub_) submap_pub_->on_deactivate();
  RCLCPP_INFO(node_->get_logger(), "[%s] deactivated", name_.c_str());
}

void LisoFactor::onCleanup()
{
  stopSubmapWorker();
  lidar_sub_.reset();
  imu_sub_.reset();
  guess_odom_sub_.reset();
  imu_callback_group_.reset();
  // The publishers stay: a LiDAR callback that passed its active_ check before deactivate() may still use them. They
  // go with the plugin, which is destroyed only once its callbacks have returned.
}

void LisoFactor::stopSubmapWorker()
{
  // A LiDAR callback starts workers only under this lock and while active_, so after this no worker runs or starts
  std::lock_guard lock(submap_thread_mtx_);
  active_ = false;
  // A LiDAR callback waiting for a sample re-checks active_ and returns. Taking each wait's mutex first means it is
  // either before its check or in its wait, so the notification is not lost.
  {
    std::lock_guard imu_lock(imu_mtx_);
  }
  imu_cv_.notify_all();
  {
    std::lock_guard odom_lock(guess_odom_mtx_);
  }
  guess_odom_cv_.notify_all();
  if (submap_rebuild_thread_.joinable()) submap_rebuild_thread_.join();
}

// ==========================================================================
// onTrackingBegin — build initial submap when submap_source is "prior_map"
// ==========================================================================

void LisoFactor::onTrackingBegin(const TrackingStart & start)
{
  const gtsam::Pose3 & initial_pose = start.pose;
  RCLCPP_INFO(
    node_->get_logger(),
    "\033[33m[%s] onTrackingBegin called: pos=(%.2f,%.2f,%.2f) rpy=(%.2f,%.2f,%.2f) source=%d "
    "submap_source=%s add_factors=%d\033[0m",
    name_.c_str(),
    initial_pose.translation().x(),
    initial_pose.translation().y(),
    initial_pose.translation().z(),
    initial_pose.rotation().roll() * 180.0 / M_PI,
    initial_pose.rotation().pitch() * 180.0 / M_PI,
    initial_pose.rotation().yaw() * 180.0 / M_PI,
    static_cast<int>(start.source),
    submap_source_.c_str(),
    add_factors_);
  // SLAM starts at the given pose only when a relocalization plugin placed the vehicle in a prior map, else at the
  // gravity-aligned origin. Localization always starts from the given pose.
  const bool prior_map = submap_source_ == "prior_map";
  const bool seed = prior_map || start.source == InitSource::RELOCALIZED;

  // A new session is a new graph in a new frame: nothing of the previous one may carry over. The LiDAR thread reads
  // all of this under its shared submap lock, and drops a scan whose session changed.
  std::uint64_t session = 0;
  {
    std::unique_lock submap_lock(submap_mtx_);
    {
      std::lock_guard publish_lock(publish_mtx_);  // after the last session's last message
      session = ++session_;
    }
    // SLAM: the first scan becomes the first state. Localization: it is matched against the prior map.
    first_scan_.store(!prior_map);
    has_match_time_ = false;
    seed_stamp_ = start.pose_stamp;
    cached_submap_.reset();
    cached_submap_tree_.reset();
    clearMapPose();  // the start pose is no measurement: nothing is published until a scan of this session matched
    has_prev_incremental_ = false;
    has_last_match_ = seed;
    if (seed) last_matched_pose_ = initial_pose;
    session_seeded_ = seed;
    velocity_filter_.reset();
    match_level_.clear();
    segment_break_ = false;
    consecutive_failures_ = 0;
    reacquire_pending_ = false;
    reacquire_retry_ = false;
    reacquire_handed_out_ = false;
    prior_map_tracking_ = false;
    {
      std::lock_guard center_lock(center_mtx_);
      submap_center_ = initial_pose.translation().cast<float>();
      last_submap_retry_time_ = 0.0;
    }
    scans_without_submap_ = 0;
    {
      std::lock_guard lock(result_mtx_);
      has_cached_result_ = false;
      has_last_factor_ = false;
      cached_reacquire_ = false;
    }
    std::lock_guard lock(correction_mtx_);
    has_pending_correction_ = false;
  }
  has_prev_liso_ = false;
  segment_start_index_ = 0;  // set by the session's first state (produceFactor)
  {
    std::lock_guard lock(health_mtx_);
    health_.reset(node_->now().seconds());
  }

  if (!prior_map) return;

  Eigen::Vector3f pos(
    static_cast<float>(initial_pose.translation().x()),
    static_cast<float>(initial_pose.translation().y()),
    static_cast<float>(initial_pose.translation().z()));
  prior_map_tracking_ = true;
  if (!rebuildSubmapAtPosition(pos, session)) {
    // Nothing to match against here; the build is retried every kSubmapRetrySeconds.
    RCLCPP_ERROR(
      node_->get_logger(),
      "[%s] onTrackingBegin: no prior map submap at (%.2f, %.2f, %.2f); not localized, no map pose is published "
      "until a scan matches",
      name_.c_str(),
      pos.x(),
      pos.y(),
      pos.z());
    return;
  }

  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] onTrackingBegin: built initial prior map submap at (%.2f, %.2f, %.2f); the first scan is matched from "
    "there",
    name_.c_str(),
    pos.x(),
    pos.y(),
    pos.z());
}

std::optional<std::string> LisoFactor::trackingLost() const
{
  const double now = node_->now().seconds();
  std::lock_guard lock(health_mtx_);
  return health_.lost(now);
}

std::vector<std::string> LisoFactor::checkConfiguration(bool prior_map_loaded) const
{
  std::vector<std::string> problems;
  if (submap_source_ == "prior_map" && !prior_map_loaded) {
    problems.push_back(
      "submap_source prior_map needs a prior map (map.load_path): there is nothing to match scans against");
  }
  if (submap_source_ == "recent_keyframes" && !add_factors_) {
    problems.push_back(
      "add_factors false with submap_source recent_keyframes: LISO creates no keyframes, so it never has a submap "
      "to match scans against (localization uses submap_source prior_map)");
  }
  return problems;
}

// ==========================================================================
// produceFactor — return BetweenFactor from cached GICP result
// ==========================================================================

StampedFactorResult LisoFactor::produceFactor(gtsam::Key key, double /*timestamp*/)
{
  StampedFactorResult result;
  if (!active_ || !add_factors_) return result;
  // InitSequencer calls produceFactor(0, t) while relocalizing: key 0 is no state, so a match taken now would store
  // its clouds under no keyframe
  if (state_->load(std::memory_order_acquire) != SlamState::TRACKING) return result;

  if (reacquire_handed_out_ && reacquire_pending_.load()) {
    // onOptimizationComplete clears both flags in the tick the state is handed out, unless it never reached the
    // graph. The LiDAR thread would then drop every scan for good: chain on from the last state in the graph and
    // re-acquire again with the next scan.
    reacquire_handed_out_ = false;
    prev_liso_key_ = reacquire_prev_key_;
    prev_liso_pose_ = reacquire_prev_pose_;
    has_prev_liso_ = reacquire_prev_has_;
    reacquire_retry_ = true;
    reacquire_pending_ = false;
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] the re-acquired state %s did not reach the graph; re-acquiring again with the next scan",
      name_.c_str(),
      gtsam::DefaultKeyFormatter(reacquire_key_).c_str());
  }

  // Take the cached match under the lock; no plugin lock is held across a MapManager call
  small_gicp::RegistrationResult match;
  gtsam::Pose3 pose;
  small_gicp::PointCloud::Ptr cloud;
  small_gicp::PointCloud::Ptr raw_cloud;
  gtsam::SharedNoiseModel noise;
  bool reacquired = false;
  {
    std::lock_guard lock(result_mtx_);
    if (!has_cached_result_) return result;
    has_cached_result_ = false;
    reacquired = cached_reacquire_;
    cached_reacquire_ = false;
    match = cached_result_;
    pose = cached_pose_;
    cloud = cached_cloud_;
    raw_cloud = cached_raw_cloud_;
    noise = reacquire_noise_;
    result.timestamp = cached_timestamp_;
    // The keyframe gate measures from this state from now on
    last_factor_position_ = pose.translation();
    last_factor_rotation_ = pose.rotation();
    has_last_factor_ = true;
  }
  result.values.insert(key, pose);

  // Positions only for the GICP cloud: every reader recomputes normals and covariances
  map_manager_->store(key, "liso_factor/gicp_cloud", positionsOnly(*cloud));
  map_manager_->store(key, "liso_factor/cloud", toStoredCloud(*raw_cloud));

  if (has_prev_liso_) {
    if (!reacquired) {
      // odom_pose_cov, loosened along translation directions the match did not constrain
      const auto info = liso::analyzeMatch(
        match.H,
        match.num_inliers,
        (gtsam::Vector(6) << odom_pose_cov_[3],
         odom_pose_cov_[4],
         odom_pose_cov_[5],
         odom_pose_cov_[0],
         odom_pose_cov_[1],
         odom_pose_cov_[2])
          .finished(),
        degeneracy_min_information_,
        degeneracy_sigma_);
      noise = gtsam::noiseModel::Gaussian::Covariance(info.covariance);
    }
    gtsam::Pose3 relative_pose = prev_liso_pose_.between(pose);
    result.factors.push_back(
      gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(prev_liso_key_, key, relative_pose, noise));
    if (reacquired) result.loose_link_variance = std::pow(noise->sigmas()(3), 2);  // [rot, trans], same on each axis
  }

  if (reacquired) {
    // The submap starts over from this state: older keyframes are where the prediction left off
    reacquire_key_ = key;
    segment_start_index_ = gtsam::Symbol(key).index();
    reacquire_handed_out_ = true;
    reacquire_prev_key_ = prev_liso_key_;
    reacquire_prev_pose_ = prev_liso_pose_;
    reacquire_prev_has_ = has_prev_liso_;
  } else if (!has_prev_liso_) {
    // First state of the session: keyframes of an earlier session (another frame) stay out of the submap
    segment_start_index_ = gtsam::Symbol(key).index();
  }

  // Update tracking
  prev_liso_key_ = key;
  prev_liso_pose_ = pose;
  has_prev_liso_ = true;

  gtsam::Symbol sym(key);
  RCLCPP_INFO(
    node_->get_logger(),
    "\033[36m[%s] %s at (%c,%lu) pos=(%.2f,%.2f,%.2f) inliers=%zu\033[0m",
    name_.c_str(),
    reacquired               ? "RE-ACQUIRED (predicted pose, loose BetweenFactor)"
    : result.factors.empty() ? "origin"
                             : "BetweenFactor",
    sym.chr(),
    sym.index(),
    pose.translation().x(),
    pose.translation().y(),
    pose.translation().z(),
    match.num_inliers);

  return result;
}

// ==========================================================================
// onOptimizationComplete — re-anchor poses after graph correction
// ==========================================================================

void LisoFactor::onOptimizationComplete(const gtsam::Values & optimized_values, bool /*graph_corrected*/)
{
  // How far optimization moved the newest LISO state, as a map-frame transform. Scans may have been matched since
  // that state was created, so the LiDAR thread's poses are moved by it, not reset to the state, and it reaches them
  // only together with the submap rebuilt in the new frame (installSubmap).
  gtsam::Pose3 correction;
  if (has_prev_liso_ && optimized_values.exists(prev_liso_key_)) {
    const gtsam::Pose3 corrected = liso::renormalized(optimized_values.at<gtsam::Pose3>(prev_liso_key_));
    correction = liso::leftCorrection(prev_liso_pose_, corrected);
    prev_liso_pose_ = corrected;
  }

  if (submap_source_ != "recent_keyframes") {
    installSubmap(nullptr, nullptr, correction);
    return;
  }

  if (reacquire_pending_) {
    bool in_graph = false;
    {
      std::lock_guard lock(result_mtx_);
      in_graph = !cached_reacquire_ && prev_liso_key_ == reacquire_key_ && optimized_values.exists(reacquire_key_);
    }
    if (!in_graph) {
      // The poses still move with the graph, but the old place's submap must not come back
      installSubmap(nullptr, nullptr, correction);
      return;
    }
    rebuildSubmap(correction);  // from the re-acquired state alone (segment_start_index_)
    reacquire_handed_out_ = false;
    reacquire_pending_ = false;
    return;
  }

  rebuildSubmap(correction);  // installs the correction even if no new submap can be built
}

bool LisoFactor::installSubmap(
  const small_gicp::PointCloud::Ptr & submap,
  const std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> & tree,
  const gtsam::Pose3 & correction,
  std::optional<std::uint64_t> session)
{
  std::unique_lock submap_lock(submap_mtx_);
  if (session && *session != session_.load()) return false;  // built for a session that has ended
  if (submap) {
    cached_submap_ = submap;
    cached_submap_tree_ = tree;
  }
  if (correction.equals(gtsam::Pose3())) return true;

  // A match cached since the last produceFactor() and the keyframe gate's reference are still in the old frame: both
  // move with the submap, as the LiDAR thread sees the new frame from its next scan on
  {
    std::lock_guard lock(result_mtx_);
    if (has_cached_result_) cached_pose_ = liso::renormalized(correction * cached_pose_);
    if (has_last_factor_) {
      last_factor_position_ = correction.transformFrom(last_factor_position_);
      last_factor_rotation_ = correction.rotation() * last_factor_rotation_;
    }
  }
  std::lock_guard lock(correction_mtx_);
  pending_correction_ = has_pending_correction_ ? liso::renormalized(correction * pending_correction_) : correction;
  has_pending_correction_ = true;
  return true;
}

void LisoFactor::applyPendingCorrection()
{
  std::lock_guard lock(correction_mtx_);
  if (!has_pending_correction_) return;
  has_pending_correction_ = false;
  last_matched_pose_ = liso::renormalized(pending_correction_ * last_matched_pose_);
  if (has_prev_incremental_) {
    prev_incremental_pose_ = liso::renormalized(pending_correction_ * prev_incremental_pose_);
  }
}

// ==========================================================================
// LiDAR callback — GICP scan matching + odometry publishing
// ==========================================================================

void LisoFactor::lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  // Read before the active_ check: deactivate() clears active_ first, so if this is still the current activation when
  // the result is published, the plugin has been active throughout
  const std::uint64_t activation = activation_.load();
  if (!active_) return;
  // Stamps must grow: the prediction, the velocity and re-acquiring measure time from the last match's stamp. A scan
  // a little older than the newest one is out of order, one as old a repeated message: dropped, and no sign of a live
  // LiDAR. One much older means the clock went back.
  const double header_stamp = rclcpp::Time(msg->header.stamp).seconds();
  const double back = newest_scan_stamp_ ? *newest_scan_stamp_ - header_stamp : 0.0;
  if (newest_scan_stamp_ && back >= 0.0 && back <= kClockJumpBack) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] dropping a LiDAR scan stamped %.3f s before the newest one (out of order or repeated)",
      name_.c_str(),
      back);
    return;
  }
  newest_scan_stamp_ = header_stamp;
  // Kept also while not tracking: a session's first scan needs the one before it (seedHandoffVelocity)
  const sensor_msgs::msg::PointCloud2::SharedPtr previous_msg = std::exchange(previous_scan_msg_, msg);
  if (azimuth_times_) sweep_period_.add(header_stamp);

  if (!scan_received_) {
    scan_received_ = true;
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] first LiDAR scan received (%zu points)",
      name_.c_str(),
      static_cast<size_t>(msg->width * msg->height));
  }

  if (state_->load(std::memory_order_acquire) != SlamState::TRACKING) {
    ++scans_before_tracking_;
    if (!isReady()) logNotReady();
    return;
  }

  // onTrackingBegin() may start another session while the scan is processed; nothing of this scan may reach it then
  const std::uint64_t session = session_.load();
  // The header stamp until the scan is motion-compensated, then the time its points are moved to
  double scan_time = header_stamp;
  builtin_interfaces::msg::Time scan_stamp = msg->header.stamp;
  {
    std::lock_guard lock(health_mtx_);
    health_.scanReceived(scan_time, node_->now().seconds());
  }
  if (back > kClockJumpBack) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] LiDAR time went back by %.2f s: the time since the last match counts from this scan",
      name_.c_str(),
      back);
    restartScanTime(scan_time, session);
  }

  // Resolve base_link ← lidar TF (once)
  if (!has_tf_) {
    try {
      auto tf_msg = tf_->lookupTransform(base_link_frame_, lidar_frame_, tf2::TimePointZero);
      const auto & t = tf_msg.transform.translation;
      const auto & r = tf_msg.transform.rotation;
      T_base_lidar_ = Eigen::Isometry3d::Identity();
      T_base_lidar_.translation() = Eigen::Vector3d(t.x, t.y, t.z);
      T_base_lidar_.linear() = Eigen::Quaterniond(r.w, r.x, r.y, r.z).toRotationMatrix();
      has_tf_ = true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        2000,
        "[%s] waiting for TF %s <- %s: %s",
        name_.c_str(),
        base_link_frame_.c_str(),
        lidar_frame_.c_str(),
        ex.what());
      return;
    }
  }

  // Re-acquired: wait until its state is in the graph and the submap is rebuilt from it
  if (reacquire_pending_.load()) return;

  // Convert + transform to body frame
  std::string cloud_error;
  PointTimes point_times;
  auto raw_cloud = readScan(*msg, point_times, cloud_error);
  if (raw_cloud->empty()) {
    ++empty_clouds_;
    {
      std::lock_guard lock(health_mtx_);
      health_.scanFailed(false);
    }
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] dropping LiDAR scan (%zu so far): %s",
      name_.c_str(),
      empty_clouds_,
      cloud_error.c_str());
    return;
  }

  // The gyro samples up to the scan may still be on their way
  waitForImuOnData(scan_time);

  // The newest point's time becomes the scan's time: state stamp, prediction, published odometry
  if (deskew(*raw_cloud, point_times, rclcpp::Time(msg->header.stamp).seconds(), scan_time)) {
    scan_stamp = rclcpp::Time(static_cast<int64_t>(std::llround(scan_time * 1e9)));
  }
  waitForGuessOdomOnData(scan_time);
  // deactivate() ends the waits: drop the scan rather than match it for a plugin that is shutting down
  if (!active_) return;

  // Preprocess: downsample + normals + covariances
  auto [scan, scan_tree] = preprocessPoints(
    *raw_cloud, scan_ds_resolution_, num_neighbors_, num_threads_, usePlanarCovariances(*raw_cloud, true));
  if (static_cast<int>(scan->size()) < std::max(min_inliers_, 1)) {
    // It can never match, and as a first or re-acquired state it would be a submap nothing matches
    {
      std::lock_guard lock(health_mtx_);
      health_.scanFailed(false);
    }
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] dropping LiDAR scan: %zu points left after downsampling (min_inliers %d)",
      name_.c_str(),
      scan->size(),
      min_inliers_);
    return;
  }

  // A session that starts from a seed pose has no velocity until two of its scans matched
  if (previous_msg && guess_odom_topic_.empty()) {
    bool needed = false;
    double since = scan_time;  // where the prediction starts: at the last match, or at the start pose's scan
    {
      std::shared_lock lock(submap_mtx_);
      needed = session == session_.load() && session_seeded_ && !velocity_filter_.hasVelocity();
      since = has_match_time_ ? last_match_time_ : seed_stamp_.value_or(scan_time);
      if (scan_time - since > kImuBufferSeconds) since = scan_time;  // not used as a start either (see below)
    }
    if (needed) seedHandoffVelocity(*previous_msg, *scan, scan_time, since, session);
  }

  // SLAM on a prior map: the start pose refers to an earlier scan than the session's first one, so that is placed by
  // the motion predicted since and a match against the prior map
  std::optional<gtsam::Pose3> first_pose;
  std::string first_pose_how;
  liso::ImuMotion first_motion;
  if (!placeSeededScan(*scan, scan_time, session, first_pose, first_pose_how, first_motion)) return;

  // Held until this scan's result is stored, so a submap swap and the graph correction that comes with it
  // (installSubmap) cannot fall between the guess and the result
  std::shared_lock submap_lock(submap_mtx_);
  if (session != session_.load()) return;  // a new session began while this scan was converted

  // First scan: cache and return
  if (first_scan_) {
    std::unique_lock lock(result_mtx_);
    cached_cloud_ = scan;
    cached_raw_cloud_ = raw_cloud;
    cached_timestamp_ = scan_time;
    // Relocalized pose if available, otherwise the gravity-aligned origin
    if (has_last_match_) {
      if (first_pose) last_matched_pose_ = *first_pose;
      cached_pose_ = last_matched_pose_;
      setMapPose(cached_pose_, scan_time);
      RCLCPP_INFO(
        node_->get_logger(),
        "\033[33m[%s] first scan: using relocalized pose (%.2f,%.2f,%.2f) rpy=(%.2f,%.2f,%.2f)%s%s\033[0m",
        name_.c_str(),
        cached_pose_.translation().x(),
        cached_pose_.translation().y(),
        cached_pose_.translation().z(),
        cached_pose_.rotation().roll() * 180.0 / M_PI,
        cached_pose_.rotation().pitch() * 180.0 / M_PI,
        cached_pose_.rotation().yaw() * 180.0 / M_PI,
        first_pose_how.empty() ? "" : ": ",
        first_pose_how.c_str());
    } else {
      cached_pose_ = gtsam::Pose3(attitudeAt(scan_time), gtsam::Point3(0, 0, 0));
      last_matched_pose_ = cached_pose_;
      has_last_match_ = true;
      RCLCPP_INFO(
        node_->get_logger(),
        "\033[33m[%s] first scan: using gravity-aligned origin (%.2f,%.2f,%.2f) rpy=(%.2f,%.2f,%.2f)\033[0m",
        name_.c_str(),
        cached_pose_.translation().x(),
        cached_pose_.translation().y(),
        cached_pose_.translation().z(),
        cached_pose_.rotation().roll() * 180.0 / M_PI,
        cached_pose_.rotation().pitch() * 180.0 / M_PI,
        cached_pose_.rotation().yaw() * 180.0 / M_PI);
    }
    cached_result_ = small_gicp::RegistrationResult();
    cached_result_.converged = true;
    cached_result_.num_inliers = scan->size();
    cached_result_.H = Eigen::Matrix<double, 6, 6>::Identity() * kInitialHessianScale;
    has_cached_result_ = true;
    first_scan_ = false;
    last_match_time_ = scan_time;
    has_match_time_ = true;
    // The pose was assigned, not matched: no velocity from it
    velocity_filter_.placed(first_motion.velocity);
    lock.unlock();
    {
      std::lock_guard health_lock(health_mtx_);
      health_.scanMatched(scan_time);
    }
    submap_lock.unlock();
    stepForKeyframe(requestStep());
    return;
  }

  if (!has_match_time_) {
    // Localization: the first scan is matched from the start pose, which is where the vehicle was at the scan
    // relocalization used (seed_stamp_): the prediction covers the time since then
    const double age = seed_stamp_ ? scan_time - *seed_stamp_ : 0.0;
    const bool use_stamp = seed_stamp_ && age >= 0.0 && age <= kImuBufferSeconds;
    has_match_time_ = true;
    last_match_time_ = use_stamp ? *seed_stamp_ : scan_time;
    if (use_stamp) {
      RCLCPP_INFO(
        node_->get_logger(),
        "[%s] first scan of the session, %.3f s after the scan the start pose refers to: matching it from that pose "
        "moved by the motion predicted since",
        name_.c_str(),
        age);
    } else {
      RCLCPP_INFO(
        node_->get_logger(),
        "[%s] first scan of the session: matching it from the start pose (%s)",
        name_.c_str(),
        seed_stamp_ ? "its stamp is not before this scan or too old, not used" : "its stamp is unknown");
    }
  }

  // Move the previous matches into the frame of the current submap
  applyPendingCorrection();

  // Initial guess: the last match moved by the motion predicted since its scan. Rejected scans do not move
  // last_match_time_, so the guess keeps following the vehicle while matching fails.
  const double since_match = scan_time - last_match_time_;
  GuessSource guess_source = GuessSource::kNone;
  liso::ImuMotion imu_motion;
  imu_motion.velocity = velocity_filter_.velocity();
  gtsam::Pose3 motion;
  if (since_match > 0.0) motion = predictMotion(last_match_time_, scan_time, guess_source, imu_motion);
  const gtsam::Pose3 predicted = liso::renormalized(last_matched_pose_ * motion);
  const Eigen::Isometry3d init_guess(predicted.matrix());

  // The re-acquired state never reached the graph (produceFactor): start over from this scan
  if (reacquire_retry_.exchange(false)) {
    reacquire(
      scan,
      raw_cloud,
      scan_time,
      predicted,
      imu_motion.velocity,
      since_match + last_reacquire_gap_,
      imu_motion.uncovered + last_reacquire_uncovered_);
    submap_lock.unlock();
    stepForKeyframe(requestStep());
    return;
  }

  // GICP scan-to-submap matching
  if (!cached_submap_ || !cached_submap_tree_ || cached_submap_->empty()) {
    ++scans_without_submap_;
    {
      std::lock_guard lock(health_mtx_);
      health_.scanFailed(true);
    }
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      2000,
      "[%s] no submap available for GICP matching (%zu scans so far)%s",
      name_.c_str(),
      scans_without_submap_,
      prior_map_tracking_ ? ": not localized, the prior map has no usable keyframe near the pose" : "");
    // Localization: retry the build now and then where the vehicle is predicted to be, so one that started outside
    // the map is found once it has driven into it
    submap_lock.unlock();
    if (prior_map_tracking_ && !submap_rebuilding_.load() && submapRetryDue(scan_time, session)) {
      maybeRecenterPriorMapSubmap(predicted.translation(), session, true);
    }
    return;
  }
  ScanMatch match = matchScan(*scan, init_guess, motion, guess_source, imu_motion.uncovered, since_match);
  judgeMatch(match, *scan, predicted, guess_source, since_match, scan_time);
  const gtsam::Pose3 & matched_pose = match.pose;

  if (!match.accepted) {
    {
      std::lock_guard lock(health_mtx_);
      health_.scanFailed(false);
    }
    reportFailedMatch(match, guess_source, since_match);
    const bool reacquired = reacquire_gap_ > 0.0 && since_match >= reacquire_gap_;
    if (reacquired) {
      reacquire(scan, raw_cloud, scan_time, predicted, imu_motion.velocity, since_match, imu_motion.uncovered);
    }
    submap_lock.unlock();
    if (reacquired) stepForKeyframe(requestStep());
    // Keep the prior-map submap around where the vehicle is predicted to be
    if (submap_source_ == "prior_map" && prior_map_tracking_) {
      maybeRecenterPriorMapSubmap(predicted.translation(), session);
    }
    return;
  }
  {
    std::lock_guard lock(health_mtx_);
    health_.scanMatched(scan_time);
  }
  reportMatch(match, init_guess, guess_source, since_match);

  // EidosNode publishes it as slam/pose while the graph has no state (localization)
  setMapPose(matched_pose, scan_time);

  // Cache for produceFactor (when add_factors is enabled)
  bool cached_keyframe = false;
  if (add_factors_) {
    std::lock_guard lock(result_mtx_);
    if (!has_cached_result_) {
      const bool moved = (matched_pose.translation() - last_factor_position_).norm() >= min_scan_distance_;
      const bool turned =
        min_scan_rotation_ > 0.0 &&
        gtsam::Rot3::Logmap(last_factor_rotation_.between(matched_pose.rotation())).norm() >= min_scan_rotation_;
      const bool should_cache = !has_last_factor_ || moved || turned;
      if (should_cache) {
        cached_result_ = match.result;
        cached_pose_ = matched_pose;
        cached_cloud_ = scan;
        cached_raw_cloud_ = raw_cloud;
        cached_timestamp_ = scan_time;
        has_cached_result_ = true;
        cached_keyframe = true;
      }
    }
  }

  // A match stuck at a predicted guess reproduces the prediction, so the velocity is kept through stretches the scan
  // cannot constrain
  velocity_filter_.matched(last_matched_pose_, matched_pose, since_match, max_correspondence_distance_, &imu_motion);
  match_level_.add(match.fit, scan_time);
  last_matched_pose_ = matched_pose;
  has_last_match_ = true;
  last_match_time_ = scan_time;

  // prev_incremental_pose_ is already in matched_pose's frame (applyPendingCorrection), so a graph correction does
  // not show up as odom-frame motion
  gtsam::Pose3 delta;
  bool has_delta = false;
  double dt = (prev_odom_time_ > 0.0) ? (scan_time - prev_odom_time_) : 0.0;

  if (has_prev_incremental_) {
    delta = prev_incremental_pose_.between(matched_pose);
    incremental_pose_ = incremental_pose_.compose(delta);
    has_delta = true;
  } else if (odom_started_) {
    // A later session: the incremental pose goes on from where the last one left it, marked as the start of a segment
    // as the motion in between is not in it; eidos_transform keeps odom continuous there. Roll and pitch are absolute
    // (both frames are gravity-aligned), so they are this match's: the vehicle may stand on another grade now.
    const gtsam::Rot3 & R = matched_pose.rotation();
    incremental_pose_ = gtsam::Pose3(
      gtsam::Rot3::RzRyRx(R.roll(), R.pitch(), incremental_pose_.rotation().yaw()), incremental_pose_.translation());
    has_prev_incremental_ = true;
  } else {
    // Localization: odom starts at the origin with the vehicle's roll and pitch, and map->odom absorbs the
    // relocalized position and yaw. SLAM: odom starts at the map-frame pose.
    incremental_pose_ = prior_map_tracking_ ? liso::levelled(matched_pose) : matched_pose;
    has_prev_incremental_ = true;
    odom_started_ = true;
  }
  const bool new_segment = std::exchange(segment_break_, false) || !has_delta;
  prev_incremental_pose_ = matched_pose;
  prev_odom_time_ = scan_time;
  submap_lock.unlock();
  // tick_mode on_data: the keyframe becomes a state right away
  const std::uint64_t step = cached_keyframe ? requestStep() : 0;

  // LISO may have been re-activated or a new session begun since the match: this result is of the old frame
  std::unique_lock publish_lock(publish_mtx_);
  if (activation != activation_.load() || session != session_.load()) return;

  // Write odom-frame pose (lock-free)
  setOdomPose(incremental_pose_);

  // Without a twist covariance[0] says how the pose relates to the previous message's: kNoTwistCovariance after a gap
  // (connected by measured motion, so eidos_transform follows it), kNewSegmentCovariance on a session's first match
  // and after a break of the chain (eidos_transform re-references the source there)
  std::optional<gtsam::Vector6> twist;
  if (!new_segment) twist = liso::scanTwist(delta, dt, liso::kMinTwistDt, liso::kMaxTwistDt);
  const auto fill_twist = [&](nav_msgs::msg::Odometry & msg) {
    if (!twist) {
      msg.twist.covariance[0] = new_segment ? kNewSegmentCovariance : kNoTwistCovariance;
      return;
    }
    msg.twist.twist.angular.x = (*twist)(0);
    msg.twist.twist.angular.y = (*twist)(1);
    msg.twist.twist.angular.z = (*twist)(2);
    msg.twist.twist.linear.x = (*twist)(3);
    msg.twist.twist.linear.y = (*twist)(4);
    msg.twist.twist.linear.z = (*twist)(5);
    for (size_t i = 0; i < odom_twist_cov_.size() && i < 6; i++) msg.twist.covariance[i * 7] = odom_twist_cov_[i];
  };

  // The odom-frame message first: eidos_transform takes this twist and the map-frame pose, and then has the velocity
  // once the pose arrives
  if (odom_incremental_pub_->is_activated()) {
    auto q_inc = incremental_pose_.rotation().toQuaternion();
    nav_msgs::msg::Odometry odom_inc_msg;
    odom_inc_msg.header.stamp = scan_stamp;
    odom_inc_msg.header.frame_id = odom_frame_;
    odom_inc_msg.child_frame_id = base_link_frame_;
    odom_inc_msg.pose.pose.position.x = incremental_pose_.translation().x();
    odom_inc_msg.pose.pose.position.y = incremental_pose_.translation().y();
    odom_inc_msg.pose.pose.position.z = incremental_pose_.translation().z();
    odom_inc_msg.pose.pose.orientation.x = q_inc.x();
    odom_inc_msg.pose.pose.orientation.y = q_inc.y();
    odom_inc_msg.pose.pose.orientation.z = q_inc.z();
    odom_inc_msg.pose.pose.orientation.w = q_inc.w();
    for (size_t i = 0; i < odom_pose_cov_.size() && i < 6; i++) odom_inc_msg.pose.covariance[i * 7] = odom_pose_cov_[i];
    fill_twist(odom_inc_msg);
    odom_incremental_pub_->publish(odom_inc_msg);
  }

  // Publish map-frame odometry
  if (odom_pub_->is_activated()) {
    auto q = matched_pose.rotation().toQuaternion();
    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = scan_stamp;
    odom_msg.header.frame_id = map_frame_;
    odom_msg.child_frame_id = base_link_frame_;
    odom_msg.pose.pose.position.x = matched_pose.translation().x();
    odom_msg.pose.pose.position.y = matched_pose.translation().y();
    odom_msg.pose.pose.position.z = matched_pose.translation().z();
    odom_msg.pose.pose.orientation.x = q.x();
    odom_msg.pose.pose.orientation.y = q.y();
    odom_msg.pose.pose.orientation.z = q.z();
    odom_msg.pose.pose.orientation.w = q.w();
    for (size_t i = 0; i < odom_pose_cov_.size() && i < 6; i++) odom_msg.pose.covariance[i * 7] = odom_pose_cov_[i];
    fill_twist(odom_msg);
    odom_pub_->publish(odom_msg);
  }
  publish_lock.unlock();

  // Prior map: async distance-based submap rebuild
  if (submap_source_ == "prior_map" && prior_map_tracking_) {
    maybeRecenterPriorMapSubmap(matched_pose.translation(), session);
  }
  stepForKeyframe(step);
}

void LisoFactor::stepForKeyframe(std::uint64_t ticket)
{
  // Called without any lock a SLAM hook takes: the step runs produceFactor() and onOptimizationComplete() on the step
  // thread
  if (ticket == 0) return;
  if (!waitForStep(ticket, kStepWait)) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] tick_mode on_data: the step for a keyframe did not finish within %ld ms; the next scan may see the "
      "previous submap",
      name_.c_str(),
      static_cast<long>(kStepWait.count()));  // NOLINT(runtime/int)
  }
}

void LisoFactor::restartScanTime(double stamp, std::uint64_t session)
{
  std::shared_lock lock(submap_mtx_);
  if (session != session_.load()) return;
  if (has_match_time_) last_match_time_ = stamp;
  velocity_filter_.unmatched();  // the interval to the next match is unknown: no velocity from it
  match_level_.clear();  // after a bag loop the scene is another one
  segment_break_ = true;  // nor a twist, and after a bag loop the vehicle is not where it was
  std::lock_guard center_lock(center_mtx_);
  last_submap_retry_time_ = 0.0;
}

bool LisoFactor::submapRetryDue(double scan_time, std::uint64_t session)
{
  std::lock_guard lock(center_mtx_);
  if (session != session_.load() || scan_time - last_submap_retry_time_ < kSubmapRetrySeconds) return false;
  last_submap_retry_time_ = scan_time;
  return true;
}

void LisoFactor::maybeRecenterPriorMapSubmap(const gtsam::Point3 & position, std::uint64_t session, bool force)
{
  const Eigen::Vector3f pos(
    static_cast<float>(position.x()), static_cast<float>(position.y()), static_cast<float>(position.z()));
  if (submap_rebuilding_.load()) return;
  {
    // onTrackingBegin() bumps session_ before it sets the centre: a scan of the old session either sets it before
    // that and is overwritten, or sees the new session here
    std::lock_guard center_lock(center_mtx_);
    if (session != session_.load()) return;
    if (!force && (pos - submap_center_).norm() <= submap_radius_ * kSubmapRebuildFraction) return;
    submap_center_ = pos;
  }
  std::lock_guard lock(submap_thread_mtx_);
  if (!active_) return;  // deactivate() has joined the last worker: start none after it
  if (stepsOnData()) {
    // tick_mode on_data: build it before the next scan, so which scan first sees it does not depend on timing
    rebuildSubmapAtPosition(pos, session);
    return;
  }
  submap_rebuilding_ = true;
  if (submap_rebuild_thread_.joinable()) submap_rebuild_thread_.join();
  submap_rebuild_thread_ = std::thread([this, pos, session]() {
    rebuildSubmapAtPosition(pos, session);
    submap_rebuilding_ = false;
  });
}

// ==========================================================================
// IMU and odometry input of the guess
// ==========================================================================

std::string LisoFactor::notReadyReason() const
{
  if (isReady()) return "";
  std::lock_guard lock(warmup_status_mtx_);
  return warmup_status_;
}

void LisoFactor::logNotReady()
{
  bool blocked = false;
  std::string reason;
  {
    std::lock_guard lock(warmup_status_mtx_);
    blocked = warmup_blocked_ || imu_msgs_received_.load(std::memory_order_relaxed) == 0;
    reason = warmup_status_;
  }
  if (blocked) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] not ready (%zu LiDAR scans dropped so far): %s",
      name_.c_str(),
      scans_before_tracking_,
      reason.c_str());
  } else {
    RCLCPP_INFO_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 5000, "[%s] IMU warmup: %s", name_.c_str(), reason.c_str());
  }
}

void LisoFactor::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  imu_msgs_received_.fetch_add(1, std::memory_order_relaxed);
  double current_time = rclcpp::Time(msg->header.stamp).seconds();

  // Resolve base_link ← imu TF (once)
  if (!has_imu_tf_) {
    try {
      auto tf_msg = tf_->lookupTransform(base_link_frame_, imu_frame_, tf2::TimePointZero);
      const auto & r = tf_msg.transform.rotation;
      R_base_imu_ = Eigen::Quaterniond(r.w, r.x, r.y, r.z).toRotationMatrix();
      has_imu_tf_ = true;
    } catch (const tf2::TransformException & ex) {
      const std::string reason =
        "IMU samples dropped, waiting for TF " + base_link_frame_ + " <- " + imu_frame_ + ": " + ex.what();
      {
        std::lock_guard lock(warmup_status_mtx_);
        warmup_status_ = reason;
        warmup_blocked_ = true;
      }
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "[%s] %s", name_.c_str(), reason.c_str());
      return;
    }
  }

  const Eigen::Vector3d gyro(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
  const Eigen::Vector3d accel(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
  liso::ImuSample sample{current_time, R_base_imu_ * gyro};
  // Not turned by the imu_frame TF: an INS reports its gravity-free acceleration along the vehicle's axes.
  // covariance[0] -1 means the IMU reports none.
  if (guess_imu_acceleration_ && accel.allFinite() && msg->linear_acceleration_covariance[0] >= 0.0) {
    sample.acceleration = accel;
  }
  // Turned by the TF even where an INS reports the vehicle's own attitude: the poses LISO estimates are in the
  // LiDAR's base_link, which hangs on the same extrinsics as imu_link
  const auto & o = msg->orientation;
  const Eigen::Quaterniond q(o.w, o.x, o.y, o.z);
  if (msg->orientation_covariance[0] >= 0.0 && q.squaredNorm() > kQuatSquaredNormMin) {
    const gtsam::Rot3 R(q.normalized().toRotationMatrix() * R_base_imu_.transpose());
    sample.attitude = gtsam::Rot3::RzRyRx(R.roll(), R.pitch(), 0.0);
  } else if (submap_source_ != "prior_map") {
    sample.attitude = estimateAttitude(current_time, gyro, accel);
  }

  double jumped_back = 0.0;
  {
    std::lock_guard lock(imu_mtx_);
    if (sample.attitude) initial_gravity_orientation_ = *sample.attitude;
    // Time went back (bag loop): the old samples would hide every new one
    if (!imu_buffer_.empty() && current_time < imu_buffer_.back().t - kClockJumpBack) {
      jumped_back = imu_buffer_.back().t - current_time;
      imu_buffer_.clear();
    }
    // By stamp (out-of-order samples are dropped)
    if (imu_buffer_.empty() || current_time > imu_buffer_.back().t) {
      imu_buffer_.push_back(sample);
      while (imu_buffer_.front().t < current_time - kImuBufferSeconds) imu_buffer_.pop_front();
    }
  }
  imu_cv_.notify_all();
  if (jumped_back > 0.0) {
    RCLCPP_WARN(
      node_->get_logger(), "[%s] IMU time went back by %.2f s: IMU buffer cleared", name_.c_str(), jumped_back);
  }
  if (sample.attitude && !imu_warmup_complete_.exchange(true)) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] IMU ready (roll: %.4f, pitch: %.4f)",
      name_.c_str(),
      sample.attitude->roll(),
      sample.attitude->pitch());
  }
}

pcl::PointCloud<PointType>::Ptr LisoFactor::toStoredCloud(const small_gicp::PointCloud & body_cloud) const
{
  small_gicp::PointCloud::Ptr downsampled;
  if (raw_cloud_leaf_size_ > 0.0) {
    downsampled = small_gicp::voxelgrid_sampling_omp(body_cloud, raw_cloud_leaf_size_, num_threads_);
  }
  const small_gicp::PointCloud & src = downsampled ? *downsampled : body_cloud;
  auto out = pcl::make_shared<pcl::PointCloud<PointType>>();
  out->reserve(src.size());
  for (size_t i = 0; i < src.size(); i++) {
    PointType pt;
    pt.x = static_cast<float>(src.point(i).x());
    pt.y = static_cast<float>(src.point(i).y());
    pt.z = static_cast<float>(src.point(i).z());
    pt.intensity = 0.0f;
    out->push_back(pt);
  }
  return out;
}

// ==========================================================================
// Submap management
// ==========================================================================

void LisoFactor::rebuildSubmap(const gtsam::Pose3 & correction)
{
  if (state_->load(std::memory_order_acquire) != SlamState::TRACKING) return;

  // One consistent view of the store: index i is snap.keys[i] at snap.poses_6d->points[i]
  const auto snap = map_manager_->getKeyframeSnapshot();
  if (snap.keys.empty()) {
    RCLCPP_WARN(node_->get_logger(), "[%s] rebuildSubmap: key_list empty", name_.c_str());
    installSubmap(nullptr, nullptr, correction);
    return;
  }

  const auto collected = collectRecentStates(snap.keys, *snap.poses_6d, submap_radius_);
  if (collected.empty()) {
    RCLCPP_WARN(node_->get_logger(), "[%s] rebuildSubmap: no keys within radius %.1fm", name_.c_str(), submap_radius_);
    installSubmap(nullptr, nullptr, correction);
    return;
  }

  auto merged = std::make_shared<small_gicp::PointCloud>();
  for (std::size_t idx : collected) {
    auto body_cloud = map_manager_->retrieve<small_gicp::PointCloud::Ptr>(snap.keys[idx], "liso_factor/gicp_cloud");
    if (!body_cloud || (*body_cloud)->empty()) continue;

    const auto & pose = snap.poses_6d->points[idx];
    Eigen::Affine3f world_T = poseTypeToAffine3f(pose);
    Eigen::Isometry3d world_T_d;
    world_T_d.matrix() = world_T.matrix().cast<double>();

    for (size_t i = 0; i < (*body_cloud)->size(); i++) {
      Eigen::Vector3d p = world_T_d * (*body_cloud)->point(i).head<3>();
      merged->points.emplace_back(p.x(), p.y(), p.z(), 1.0);
    }
  }

  if (merged->empty()) {
    RCLCPP_WARN(
      node_->get_logger(), "[%s] rebuildSubmap: merged cloud empty after %zu keys", name_.c_str(), collected.size());
    installSubmap(nullptr, nullptr, correction);
    return;
  }

  auto [submap, submap_tree] = preprocessPoints(
    *merged, submap_ds_resolution_, num_neighbors_, num_threads_, usePlanarCovariances(*merged, false));

  installSubmap(submap, submap_tree, correction);

  // Publish submap for visualization
  if (submap_pub_->is_activated()) {
    pcl::PointCloud<PointType> pcl_submap;
    pcl_submap.reserve(submap->size());
    for (size_t i = 0; i < submap->size(); i++) {
      PointType pt;
      pt.x = static_cast<float>(submap->point(i).x());
      pt.y = static_cast<float>(submap->point(i).y());
      pt.z = static_cast<float>(submap->point(i).z());
      pt.intensity = 0.0f;
      pcl_submap.push_back(pt);
    }
    sensor_msgs::msg::PointCloud2 submap_msg;
    pcl::toROSMsg(pcl_submap, submap_msg);
    submap_msg.header.stamp = node_->now();
    submap_msg.header.frame_id = map_frame_;
    submap_pub_->publish(submap_msg);
  }
}

bool LisoFactor::buildPriorMapSubmap(
  const Eigen::Vector3f & position,
  small_gicp::PointCloud::Ptr & submap,
  std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> & tree,
  std::uint64_t & generation,
  std::string & why)
{
  // One consistent view of the store: KD-tree point i is snap.keys[i] at snap.poses_6d->points[i]
  const auto snap = map_manager_->getKeyframeSnapshot(true);
  generation = snap.generation;
  if (snap.keys.empty()) {
    why = "key_list is empty, no keyframes loaded";
    return false;
  }
  if (!snap.kdtree) {
    why = "KdTree is null";
    return false;
  }

  PointType search_point;
  search_point.x = position.x();
  search_point.y = position.y();
  search_point.z = position.z();

  std::vector<int> indices;
  std::vector<float> distances;
  snap.kdtree->radiusSearch(search_point, submap_radius_, indices, distances);

  if (static_cast<int>(indices.size()) > max_submap_states_) {
    std::vector<std::pair<float, int>> dist_idx;
    dist_idx.reserve(indices.size());
    for (size_t i = 0; i < indices.size(); i++) dist_idx.emplace_back(distances[i], indices[i]);
    std::sort(dist_idx.begin(), dist_idx.end());
    indices.clear();
    for (int i = 0; i < max_submap_states_; i++) indices.push_back(dist_idx[i].second);
  }

  auto merged = std::make_shared<small_gicp::PointCloud>();
  for (int idx : indices) {
    if (idx < 0 || idx >= static_cast<int>(snap.keys.size())) continue;
    auto body_cloud = map_manager_->retrieve<small_gicp::PointCloud::Ptr>(snap.keys[idx], "liso_factor/gicp_cloud");
    if (!body_cloud || (*body_cloud)->empty()) continue;

    const auto & pose = snap.poses_6d->points[idx];
    Eigen::Affine3f world_T = poseTypeToAffine3f(pose);
    Eigen::Isometry3d world_T_d;
    world_T_d.matrix() = world_T.matrix().cast<double>();

    for (size_t i = 0; i < (*body_cloud)->size(); i++) {
      Eigen::Vector3d p = world_T_d * (*body_cloud)->point(i).head<3>();
      merged->points.emplace_back(p.x(), p.y(), p.z(), 1.0);
    }
  }

  if (merged->empty()) {
    char buf[192];
    if (indices.empty()) {
      std::snprintf(
        buf,
        sizeof(buf),
        "no keyframe within submap_radius %.1f m of (%.1f,%.1f,%.1f)",
        submap_radius_,
        position.x(),
        position.y(),
        position.z());
    } else {
      std::snprintf(
        buf,
        sizeof(buf),
        "none of the %zu keyframes near (%.1f,%.1f,%.1f) has a liso_factor/gicp_cloud",
        indices.size(),
        position.x(),
        position.y(),
        position.z());
    }
    why = buf;
    return false;
  }

  std::tie(submap, tree) = preprocessPoints(
    *merged, submap_ds_resolution_, num_neighbors_, num_threads_, usePlanarCovariances(*merged, false));
  return true;
}

bool LisoFactor::rebuildSubmapAtPosition(const Eigen::Vector3f & position, std::uint64_t session)
{
  small_gicp::PointCloud::Ptr submap;
  std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> submap_tree;
  std::uint64_t generation = 0;
  std::string why;
  if (!buildPriorMapSubmap(position, submap, submap_tree, generation, why)) {
    RCLCPP_WARN(node_->get_logger(), "[%s] rebuildSubmapAtPosition: %s", name_.c_str(), why.c_str());
    return false;
  }

  // The store was re-indexed meanwhile (map loaded, session cleared): drop it
  if (map_manager_->generation() != generation) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] prior map submap dropped: the keyframe store changed while it was built",
      name_.c_str());
    return false;
  }
  if (!installSubmap(submap, submap_tree, gtsam::Pose3(), session)) {
    RCLCPP_DEBUG(node_->get_logger(), "[%s] prior map submap dropped: tracking restarted meanwhile", name_.c_str());
    return false;
  }

  // Publish submap for visualization
  if (submap_pub_->is_activated()) {
    pcl::PointCloud<PointType> pcl_submap;
    pcl_submap.reserve(submap->size());
    for (size_t i = 0; i < submap->size(); i++) {
      PointType pt;
      pt.x = static_cast<float>(submap->point(i).x());
      pt.y = static_cast<float>(submap->point(i).y());
      pt.z = static_cast<float>(submap->point(i).z());
      pt.intensity = 0.0f;
      pcl_submap.push_back(pt);
    }
    sensor_msgs::msg::PointCloud2 submap_msg;
    pcl::toROSMsg(pcl_submap, submap_msg);
    submap_msg.header.stamp = node_->now();
    submap_msg.header.frame_id = map_frame_;
    submap_pub_->publish(submap_msg);
  }

  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] prior map submap rebuilt at (%.1f,%.1f,%.1f): %zu points",
    name_.c_str(),
    position.x(),
    position.y(),
    position.z(),
    submap->size());
  return true;
}

std::vector<std::size_t> LisoFactor::collectRecentStates(
  const std::vector<gtsam::Key> & keys, const pcl::PointCloud<PoseType> & poses, double radius) const
{
  // Walk back chronologically from the newest keyframe, collecting states within radius of it
  std::vector<std::size_t> collected;
  const std::size_t n = std::min(keys.size(), poses.size());
  if (n == 0) return collected;
  const auto & start_pose = poses.points[n - 1];
  const Eigen::Vector3f start_pos(start_pose.x, start_pose.y, start_pose.z);
  for (std::size_t i = n; i-- > 0 && static_cast<int>(collected.size()) < max_submap_states_;) {
    // From before the session's first state or the last re-acquire
    if (gtsam::Symbol(keys[i]).index() < segment_start_index_) break;
    const auto & pose = poses.points[i];
    if ((Eigen::Vector3f(pose.x, pose.y, pose.z) - start_pos).norm() > radius) break;
    collected.push_back(i);
  }
  return collected;
}

}  // namespace eidos

PLUGINLIB_EXPORT_CLASS(eidos::LisoFactor, eidos::FactorPlugin)
