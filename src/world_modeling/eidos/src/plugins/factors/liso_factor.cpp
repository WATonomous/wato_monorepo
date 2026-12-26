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
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_set>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <small_gicp/registration/registration_helper.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/utils/conversions.hpp"
#include "eidos/utils/small_gicp_ros.hpp"

namespace eidos
{

constexpr double kInitialHessianScale = 100.0;
constexpr double kImuBufferSeconds = 300.0;  // dead-reckoning reaches back to the last match, but not further than this
// Sigmas (rad, m) of a re-acquired state's link to another plugin's state older than that. The turns before the
// buffer are then missing from the guess, and its heading can be wrong by any angle. A residual that close to
// 180 deg makes the optimizer diverge if the position counts next to it, so the link is left free.
constexpr double kFreeRotationSigma = 10.0;
constexpr double kFreeTranslationSigma = 1.0e4;
// Starting over alone, LISO links the new state to its old one only after a gap up to this (s). Across a longer one the
// IMU factor knows the motion better than LISO's dead-reckoning, which would pull against it; without an IMU factor the
// SLAM loop ties the state loosely. Up to this the link's heading is still tight enough to help GNSS without an IMU factor.
constexpr double kMaxLinkedGap = 5.0;
constexpr double kClockJump = 1.0;  // s; an IMU sample this much older than the newest: the recording started again
constexpr double kMaxImuStep = 0.5;  // s; a longer gap between IMU samples is crossed at zero rates
constexpr double kMaxTwistDt = 1.0;
// Forward speed filter over the match-vs-guess error (s). With the accelerometer following speed
// changes, the filter only has to average out match noise, so it can be slow; without, it has to
// follow acceleration itself. Dead-reckoning 2 s / 5 s from LISO's matches on the Nov 24 2026 drive,
// p95 error: 0.25 s with accel 1.33 / 2.80 m, 2 s with accel 0.71 / 1.31 m (flat out to 5 s),
// 0.25 s without accel 3.29 / 14.3 m (best without).
constexpr double kSpeedTimeConstantWithAccel = 2.0;
constexpr double kSpeedTimeConstant = 0.25;
constexpr double kRematchLogGap = 0.5;  // s; a match after a gap this long is logged
constexpr double kGraphSpeedInterval = 0.3;  // s; the speed from two states closer together is mostly noise
constexpr std::size_t kNewestStates = 10;  // a state can enter the graph this many after newer ones
constexpr double kQuatSquaredNormMin = 0.5;
constexpr double kGravity = 9.80665;
constexpr float kSubmapRebuildFraction = 0.5f;

namespace
{
/// Rounding slowly stops a product of rotation matrices from being a rotation. Graph corrections are
/// built from earlier poses and multiplied into later ones, which compounds that error from one
/// keyframe to the next until tracking fails and the output turns into NaN. So every pose in that loop
/// is renormalized.
gtsam::Pose3 renormalized(const gtsam::Pose3 & pose)
{
  return gtsam::Pose3(gtsam::Rot3(pose.rotation().toQuaternion().normalized()), pose.translation());
}
}  // namespace

// ==========================================================================
// Lifecycle
// ==========================================================================

void LisoFactor::onInitialize()
{
  std::string prefix = name_;

  node_->declare_parameter(prefix + ".lidar_topic", "/lidar/points");
  node_->declare_parameter(prefix + ".odom_topic", "liso/odometry");
  node_->declare_parameter(prefix + ".odometry_incremental_topic", "liso/odometry_incremental");
  node_->declare_parameter(prefix + ".add_factors", true);
  node_->declare_parameter(prefix + ".submap_source", std::string("recent_keyframes"));
  node_->declare_parameter(prefix + ".scan_ds_resolution", scan_ds_resolution_);
  node_->declare_parameter(prefix + ".submap_ds_resolution", submap_ds_resolution_);
  node_->declare_parameter(prefix + ".num_neighbors", num_neighbors_);
  node_->declare_parameter(prefix + ".submap_radius", submap_radius_);
  node_->declare_parameter(prefix + ".max_submap_states", max_submap_states_);
  node_->declare_parameter(prefix + ".max_correspondence_distance", max_correspondence_distance_);
  node_->declare_parameter(prefix + ".max_iterations", max_iterations_);
  node_->declare_parameter(prefix + ".num_threads", num_threads_);
  node_->declare_parameter(prefix + ".min_inliers", min_inliers_);
  node_->declare_parameter(prefix + ".min_noise", min_noise_);
  node_->declare_parameter(prefix + ".min_scan_distance", min_scan_distance_);
  node_->declare_parameter(prefix + ".odom_pose_cov", odom_pose_cov_);
  node_->declare_parameter(prefix + ".odom_twist_cov", odom_twist_cov_);
  node_->declare_parameter(prefix + ".lidar_frame", lidar_frame_);
  node_->declare_parameter(prefix + ".imu_topic", imu_topic_);
  node_->declare_parameter(prefix + ".imu_frame", imu_frame_);
  node_->declare_parameter(prefix + ".initialization.warmup_samples", imu_warmup_samples_);
  node_->declare_parameter(prefix + ".initialization.stationary_gyr_threshold", imu_stationary_gyr_threshold_);
  node_->declare_parameter(prefix + ".reacquire.gap", reacquire_gap_);
  node_->declare_parameter(prefix + ".reacquire.max_match_gap", max_match_gap_);
  node_->declare_parameter(prefix + ".reacquire.sigma", reacquire_sigma_);
  node_->declare_parameter(prefix + ".reacquire.sigma_per_s", reacquire_sigma_per_s_);

  std::string lidar_topic, odom_topic, odom_inc_topic;
  node_->get_parameter(prefix + ".lidar_topic", lidar_topic);
  node_->get_parameter(prefix + ".odom_topic", odom_topic);
  node_->get_parameter(prefix + ".odometry_incremental_topic", odom_inc_topic);
  node_->get_parameter(prefix + ".add_factors", add_factors_);
  node_->get_parameter(prefix + ".submap_source", submap_source_);
  node_->get_parameter(prefix + ".scan_ds_resolution", scan_ds_resolution_);
  node_->get_parameter(prefix + ".submap_ds_resolution", submap_ds_resolution_);
  node_->get_parameter(prefix + ".num_neighbors", num_neighbors_);
  node_->get_parameter(prefix + ".submap_radius", submap_radius_);
  node_->get_parameter(prefix + ".max_submap_states", max_submap_states_);
  node_->get_parameter(prefix + ".max_correspondence_distance", max_correspondence_distance_);
  node_->get_parameter(prefix + ".max_iterations", max_iterations_);
  node_->get_parameter(prefix + ".num_threads", num_threads_);
  node_->get_parameter(prefix + ".min_inliers", min_inliers_);
  node_->get_parameter(prefix + ".min_noise", min_noise_);
  node_->get_parameter(prefix + ".min_scan_distance", min_scan_distance_);
  node_->get_parameter(prefix + ".odom_pose_cov", odom_pose_cov_);
  node_->get_parameter(prefix + ".odom_twist_cov", odom_twist_cov_);
  node_->get_parameter(prefix + ".lidar_frame", lidar_frame_);
  node_->get_parameter(prefix + ".imu_topic", imu_topic_);
  node_->get_parameter(prefix + ".imu_frame", imu_frame_);
  node_->get_parameter(prefix + ".initialization.warmup_samples", imu_warmup_samples_);
  node_->get_parameter(prefix + ".initialization.stationary_gyr_threshold", imu_stationary_gyr_threshold_);
  node_->get_parameter(prefix + ".reacquire.gap", reacquire_gap_);
  node_->get_parameter(prefix + ".reacquire.max_match_gap", max_match_gap_);
  node_->get_parameter(prefix + ".reacquire.sigma", reacquire_sigma_);
  node_->get_parameter(prefix + ".reacquire.sigma_per_s", reacquire_sigma_per_s_);
  if (reacquire_sigma_.size() != 2 || reacquire_sigma_per_s_.size() != 2) {
    throw std::invalid_argument(name_ + ": reacquire.sigma and reacquire.sigma_per_s need [rot, trans]");
  }
  if ((reacquire_gap_ > 0.0 || max_match_gap_ > 0.0) && (submap_source_ != "recent_keyframes" || !add_factors_)) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] reacquire.gap and reacquire.max_match_gap only work with submap_source recent_keyframes and "
      "add_factors; not re-acquiring",
      name_.c_str());
    reacquire_gap_ = 0.0;
    max_match_gap_ = 0.0;
  }

  node_->get_parameter("frames.map", map_frame_);
  node_->get_parameter("frames.odometry", odom_frame_);
  node_->get_parameter("frames.base_link", base_link_frame_);

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = callback_group_;

  lidar_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    lidar_topic, rclcpp::SensorDataQoS(), std::bind(&LisoFactor::lidarCallback, this, std::placeholders::_1), sub_opts);

  // Own callback group: the guess dead-reckons from these samples, so they must not queue up (and
  // overflow the queue) behind a scan being matched
  imu_callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions imu_sub_opts;
  imu_sub_opts.callback_group = imu_callback_group_;
  imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
    imu_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&LisoFactor::imuCallback, this, std::placeholders::_1),
    imu_sub_opts);

  odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(odom_topic, 10);
  odom_incremental_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(odom_inc_topic, 10);
  submap_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("liso/submap", rclcpp::QoS(1).transient_local());

  // Register data formats with MapManager for persistence
  map_manager_->registerKeyframeFormat("liso_factor/cloud", "pcl_pcd_binary");
  map_manager_->registerKeyframeFormat("liso_factor/gicp_cloud", "small_gicp_binary");

  const std::string reacquire =
    reacquire_gap_ > 0.0 ? ", re-acquires after " + std::to_string(reacquire_gap_) + " s without a match" : "";
  RCLCPP_INFO(node_->get_logger(), "[%s] initialized (GICP scan-to-submap%s)", name_.c_str(), reacquire.c_str());
}

void LisoFactor::activate()
{
  active_ = true;
  odom_pub_->on_activate();
  odom_incremental_pub_->on_activate();
  submap_pub_->on_activate();
  RCLCPP_INFO(node_->get_logger(), "[%s] activated", name_.c_str());
}

void LisoFactor::deactivate()
{
  active_ = false;
  if (submap_rebuild_thread_.joinable()) submap_rebuild_thread_.join();
  RCLCPP_INFO(node_->get_logger(), "[%s] deactivated", name_.c_str());
}

// ==========================================================================
// onTrackingBegin — build initial submap when submap_source is "prior_map"
// ==========================================================================

void LisoFactor::onTrackingBegin(const gtsam::Pose3 & initial_pose)
{
  RCLCPP_INFO(
    node_->get_logger(),
    "\033[33m[%s] onTrackingBegin called: pos=(%.2f,%.2f,%.2f) rpy=(%.2f,%.2f,%.2f) "
    "submap_source=%s add_factors=%d\033[0m",
    name_.c_str(),
    initial_pose.translation().x(),
    initial_pose.translation().y(),
    initial_pose.translation().z(),
    initial_pose.rotation().roll() * 180.0 / M_PI,
    initial_pose.rotation().pitch() * 180.0 / M_PI,
    initial_pose.rotation().yaw() * 180.0 / M_PI,
    submap_source_.c_str(),
    add_factors_);
  // Reset incremental odom state so it initializes fresh after relocalization
  first_scan_.store(true);
  has_prev_incremental_ = false;
  has_last_match_ = false;
  has_last_factor_ = false;
  has_prev_liso_ = false;
  unoptimized_.clear();
  {
    // The recording may have started again: its stamps can be older than all of these
    std::lock_guard lock(imu_mtx_);
    imu_buffer_.clear();
    last_match_time_ = 0.0;
  }
  forward_speed_ = 0.0;
  has_forward_speed_ = false;
  {
    std::lock_guard lock(correction_mtx_);
    has_pending_correction_ = false;
  }
  {
    std::lock_guard lock(result_mtx_);
    cached_reacquire_ = false;
    reacquire_from_.reset();
  }
  {
    std::unique_lock lock(submap_mtx_);
    graph_state_.reset();
  }
  next_graph_state_.reset();
  reacquire_pending_ = false;
  segment_start_index_ = 0;

  if (submap_source_ != "prior_map") return;

  Eigen::Vector3f pos(
    static_cast<float>(initial_pose.translation().x()),
    static_cast<float>(initial_pose.translation().y()),
    static_cast<float>(initial_pose.translation().z()));
  submap_center_ = pos;
  rebuildSubmapAtPosition(pos);
  prior_map_submap_initialized_ = true;
  last_matched_pose_ = initial_pose;
  has_last_match_ = true;

  // Seed the lock-free pose outputs so eidos_transform has data immediately
  setMapPose(initial_pose);
  setOdomPose(gtsam::Pose3());

  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] onTrackingBegin: built initial prior map submap at (%.2f, %.2f, %.2f)",
    name_.c_str(),
    pos.x(),
    pos.y(),
    pos.z());
}

// ==========================================================================
// produceFactor — return BetweenFactor from cached GICP result
// ==========================================================================

StampedFactorResult LisoFactor::produceFactor(gtsam::Key key, double /*timestamp*/)
{
  StampedFactorResult result;
  if (!active_ || !add_factors_) return result;

  std::lock_guard lock(result_mtx_);
  if (!has_cached_result_) return result;

  // Consume the cached result
  has_cached_result_ = false;
  const bool reacquired = cached_reacquire_;
  cached_reacquire_ = false;
  gtsam::Point3 current_pos = cached_pose_.translation();

  result.timestamp = cached_timestamp_;
  result.values.insert(key, cached_pose_);

  // Store body-frame clouds in MapManager
  map_manager_->store(key, "liso_factor/gicp_cloud", cached_cloud_);
  map_manager_->store(key, "liso_factor/cloud", cached_pcl_cloud_);

  // BetweenFactor: relative LiDAR odometry from the previous LISO state (dead-reckoned if re-acquired)
  if ((has_prev_liso_ && (!reacquired || reacquire_linked_)) || (reacquired && reacquire_from_)) {
    gtsam::SharedNoiseModel noise = reacquire_noise_;
    if (!reacquired) {
      noise = gtsam::noiseModel::Diagonal::Variances((gtsam::Vector(6) << odom_pose_cov_[3],
                                                      odom_pose_cov_[4],
                                                      odom_pose_cov_[5],
                                                      odom_pose_cov_[0],
                                                      odom_pose_cov_[1],
                                                      odom_pose_cov_[2])
                                                       .finished());
    }
    gtsam::Key from = prev_liso_key_;
    gtsam::Pose3 relative_pose = prev_liso_pose_.between(cached_pose_);
    if (reacquired && reacquire_from_) std::tie(from, relative_pose) = *reacquire_from_;
    result.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(from, key, relative_pose, noise));
  }
  if (reacquired) {
    // The submap starts over from this state: older keyframes are where the dead-reckoning left off
    reacquire_key_ = key;
    segment_start_index_ = gtsam::Symbol(key).index();
  }

  // Update tracking
  last_factor_position_ = current_pos;
  has_last_factor_ = true;
  prev_liso_key_ = key;
  prev_liso_pose_ = cached_pose_;
  has_prev_liso_ = true;
  unoptimized_.emplace_back(key, cached_pose_);

  gtsam::Symbol sym(key);
  RCLCPP_INFO(
    node_->get_logger(),
    "\033[36m[%s] %s at (%c,%lu) pos=(%.2f,%.2f,%.2f) inliers=%zu\033[0m",
    name_.c_str(),
    reacquired               ? (result.factors.empty() ? "RE-ACQUIRED (no link)" : "RE-ACQUIRED (dead-reckoned link)")
    : result.factors.empty() ? "origin"
                             : "BetweenFactor",
    sym.chr(),
    sym.index(),
    cached_pose_.translation().x(),
    cached_pose_.translation().y(),
    cached_pose_.translation().z(),
    cached_result_.num_inliers);

  return result;
}

// ==========================================================================
// onOptimizationComplete — rebuild the submap, carrying the tracking poses along with it
// ==========================================================================

void LisoFactor::onOptimizationComplete(const gtsam::Values & optimized_values, bool graph_corrected)
{
  gtsam::Pose3 correction;
  // The newest LISO state the graph has: with state_reorder_delay later ones may still be waiting, and
  // they move along with it.
  while (unoptimized_.size() > 1 && optimized_values.exists(unoptimized_[1].first)) unoptimized_.pop_front();
  if (has_prev_liso_ && !unoptimized_.empty() && optimized_values.exists(unoptimized_.front().first)) {
    const gtsam::Pose3 corrected = renormalized(optimized_values.at<gtsam::Pose3>(unoptimized_.front().first));

    // Only the motion of that state is passed on. Scans may have been matched since it was created,
    // so the LiDAR thread's last match must not be reset to it: that would move the next guess back.
    correction = renormalized(corrected * unoptimized_.front().second.inverse());
    for (auto & [key, pose] : unoptimized_) pose = renormalized(correction * pose);
    prev_liso_pose_ = unoptimized_.back().second;

    if (graph_corrected) {
      submap_stale_ = true;
    }
  }

  next_graph_state_ = newestGraphState(optimized_values);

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
    rebuildSubmap(correction);  // from the re-acquired state alone
    reacquire_pending_ = false;
    return;
  }

  // Rebuild submap with corrected poses
  rebuildSubmap(correction);
}

std::optional<LisoFactor::GraphState> LisoFactor::newestGraphState(const gtsam::Values & optimized_values) const
{
  // Only mapping starts over
  if (submap_source_ != "recent_keyframes" || !add_factors_) return std::nullopt;
  const auto keys = map_manager_->getKeyList();
  const auto poses = map_manager_->getKeyPoses6D();
  auto stampOf = [&](gtsam::Key key) -> std::optional<double> {
    const int i = map_manager_->getCloudIndex(key);
    if (i < 0 || i >= static_cast<int>(poses->size()) || !optimized_values.exists(key)) return std::nullopt;
    return poses->points[i].time;
  };
  std::optional<gtsam::Key> newest;
  double stamp = 0.0;
  for (std::size_t i = 0; i < std::min(keys.size(), kNewestStates); ++i) {
    const gtsam::Key key = keys[keys.size() - 1 - i];
    const auto t = stampOf(key);
    if (t && (!newest || *t > stamp)) {
      newest = key;
      stamp = *t;
    }
  }
  if (!newest || map_manager_->getOwnerPlugin(*newest) == name_) return std::nullopt;
  GraphState state{*newest, stamp, renormalized(optimized_values.at<gtsam::Pose3>(*newest)), 0.0};
  for (auto it = keys.rbegin(); it != keys.rend(); ++it) {
    const auto t = stampOf(*it);
    if (!t || stamp - *t < kGraphSpeedInterval) continue;
    const gtsam::Pose3 moved = optimized_values.at<gtsam::Pose3>(*it).between(state.pose);
    const gtsam::Rot3 mid = gtsam::Rot3::Expmap(0.5 * gtsam::Rot3::Logmap(moved.rotation()));
    state.speed = moved.translation().dot(gtsam::Point3(mid.matrix().col(0))) / (stamp - *t);
    break;
  }
  return state;
}

void LisoFactor::installSubmap(
  const small_gicp::PointCloud::Ptr & submap,
  const std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> & tree,
  const gtsam::Pose3 & correction)
{
  std::unique_lock submap_lock(submap_mtx_);
  if (submap) {
    cached_submap_ = submap;
    cached_submap_tree_ = tree;
  }
  graph_state_ = next_graph_state_;
  if (correction.equals(gtsam::Pose3())) return;

  // A match cached since the last produceFactor() is still in the old frame
  {
    std::lock_guard lock(result_mtx_);
    if (has_cached_result_) cached_pose_ = renormalized(correction * cached_pose_);
  }
  std::lock_guard lock(correction_mtx_);
  pending_correction_ = has_pending_correction_ ? renormalized(correction * pending_correction_) : correction;
  has_pending_correction_ = true;
}

void LisoFactor::applyPendingCorrection()
{
  std::lock_guard lock(correction_mtx_);
  if (!has_pending_correction_) return;
  has_pending_correction_ = false;
  last_matched_pose_ = renormalized(pending_correction_ * last_matched_pose_);
  if (has_prev_incremental_) prev_incremental_pose_ = renormalized(pending_correction_ * prev_incremental_pose_);
}

// ==========================================================================
// LiDAR callback — GICP scan matching + odometry publishing
// ==========================================================================

void LisoFactor::lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!active_) return;

  if (!scan_received_) {
    scan_received_ = true;
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] first LiDAR scan received (%zu points)",
      name_.c_str(),
      static_cast<size_t>(msg->width * msg->height));
  }

  if (state_->load(std::memory_order_acquire) != SlamState::TRACKING) return;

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

  // Convert + transform to body frame
  auto raw_cloud = fromRosMsg(*msg);
  if (raw_cloud->empty()) return;

  auto pcl_cloud = pcl::make_shared<pcl::PointCloud<PointType>>();
  pcl_cloud->reserve(raw_cloud->size());
  for (size_t i = 0; i < raw_cloud->size(); i++) {
    Eigen::Vector4d & pt = raw_cloud->point(i);
    Eigen::Vector3d p = T_base_lidar_ * pt.head<3>();
    pt.head<3>() = p;
    PointType pcl_pt;
    pcl_pt.x = static_cast<float>(p.x());
    pcl_pt.y = static_cast<float>(p.y());
    pcl_pt.z = static_cast<float>(p.z());
    pcl_pt.intensity = 0.0f;
    pcl_cloud->push_back(pcl_pt);
  }

  // Preprocess: downsample + normals + covariances
  auto [scan, scan_tree] = small_gicp::preprocess_points(*raw_cloud, scan_ds_resolution_, num_neighbors_, num_threads_);
  if (scan->empty()) return;

  double scan_time = rclcpp::Time(msg->header.stamp).seconds();

  // First scan: cache and return
  if (first_scan_) {
    std::lock_guard lock(result_mtx_);
    cached_cloud_ = scan;
    cached_pcl_cloud_ = pcl_cloud;
    cached_timestamp_ = scan_time;
    // Use relocalized pose if available (set by onTrackingBegin), otherwise origin
    if (has_last_match_) {
      cached_pose_ = last_matched_pose_;
      RCLCPP_INFO(
        node_->get_logger(),
        "\033[33m[%s] first scan: using relocalized pose (%.2f,%.2f,%.2f) rpy=(%.2f,%.2f,%.2f)\033[0m",
        name_.c_str(),
        cached_pose_.translation().x(),
        cached_pose_.translation().y(),
        cached_pose_.translation().z(),
        cached_pose_.rotation().roll() * 180.0 / M_PI,
        cached_pose_.rotation().pitch() * 180.0 / M_PI,
        cached_pose_.rotation().yaw() * 180.0 / M_PI);
    } else {
      cached_pose_ = gtsam::Pose3(initial_gravity_orientation_, gtsam::Point3(0, 0, 0));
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
    forward_speed_ = 0.0;
    has_forward_speed_ = false;
    return;
  }

  // Re-acquired: wait until its state is in the graph and the submap is rebuilt from it
  if (reacquire_pending_.load()) return;

  if (submap_stale_.load()) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000, "[%s] submap is stale, skipping scan", name_.c_str());
    return;
  }

  // Held until the match is cached, so a submap swap cannot fall between the guess and the result
  std::shared_lock submap_lock(submap_mtx_);
  applyPendingCorrection();

  // Initial guess: dead-reckoned from the last match, however long ago that was
  const double since_match = scan_time - last_match_time_;
  Motion motion{gtsam::Pose3(), forward_speed_};
  if (since_match > 0.0) motion = predictMotion(last_match_time_, scan_time, forward_speed_);
  gtsam::Pose3 predicted = renormalized(last_matched_pose_ * motion.delta);

  // After a long gap the guess can be tens of metres off, and a match close to it is then a similar
  // looking place, not the scan's.
  const bool gap_too_long = max_match_gap_ > 0.0 && since_match > max_match_gap_;
  const bool may_start_over = gap_too_long || (reacquire_gap_ > 0.0 && since_match >= reacquire_gap_);
  // Another plugin knows better where the vehicle went, if it has made states since the last match
  std::optional<GraphState> from;
  if (may_start_over && graph_state_ && graph_state_->stamp > last_match_time_ && graph_state_->stamp <= scan_time) {
    from = graph_state_;
    motion = predictMotion(from->stamp, scan_time, from->speed);
    predicted = renormalized(from->pose * motion.delta);
  }
  const Eigen::Isometry3d init_guess(predicted.matrix());

  // GICP scan-to-submap matching
  small_gicp::RegistrationResult result;
  {
    if (!cached_submap_ || !cached_submap_tree_ || cached_submap_->empty()) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000, "[%s] no submap available for GICP matching", name_.c_str());
      return;
    }

    small_gicp::RegistrationSetting setting;
    setting.type = small_gicp::RegistrationSetting::GICP;
    setting.max_correspondence_distance = max_correspondence_distance_;
    setting.max_iterations = max_iterations_;
    setting.num_threads = num_threads_;

    result = small_gicp::align(*cached_submap_, *scan, *cached_submap_tree_, init_guess, setting);
  }

  const gtsam::Pose3 matched_pose = renormalized(
    gtsam::Pose3(gtsam::Rot3(result.T_target_source.rotation()), gtsam::Point3(result.T_target_source.translation())));
  // Once the speed is known the guess is dead-reckoned, so a match that ends up farther than
  // max_correspondence_distance from it most likely slid somewhere (e.g. along a straight road)
  // instead of finding the scan. Before that (the first scans) the guess assumes standing still.
  const double guess_offset = (matched_pose.translation() - predicted.translation()).norm();
  const bool slid = has_forward_speed_ && guess_offset > max_correspondence_distance_;

  if (!result.converged || static_cast<int>(result.num_inliers) < min_inliers_ || slid || gap_too_long) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] GICP %s: converged=%d inliers=%zu (min=%d) moved %.2f m from the guess (max %.2f), "
      "%.2f s since the last match",
      name_.c_str(),
      gap_too_long ? "match not used after a long gap" : "failed",
      result.converged,
      result.num_inliers,
      min_inliers_,
      guess_offset,
      max_correspondence_distance_,
      since_match);
    if (may_start_over) {
      const double gap = from ? scan_time - from->stamp : since_match;
      reacquire(scan, pcl_cloud, scan_time, predicted, motion.speed, gap, from);
    }
    return;
  }

  if (since_match > kRematchLogGap) {
    const gtsam::Point3 off = predicted.transformTo(matched_pose.translation());
    RCLCPP_INFO(
      node_->get_logger(),
      "\033[36m[%s] matched again after %.2f s: dead-reckoned %.1f m at %.1f -> %.1f m/s, guess off by %.2f m "
      "(base_link x %.2f y %.2f z %.2f), yaw %.2f deg\033[0m",
      name_.c_str(),
      since_match,
      motion.delta.translation().norm(),
      from ? from->speed : forward_speed_,
      motion.speed,
      guess_offset,
      off.x(),
      off.y(),
      off.z(),
      predicted.rotation().between(matched_pose.rotation()).yaw() * 180.0 / M_PI);
  }

  RCLCPP_INFO_THROTTLE(
    node_->get_logger(),
    *node_->get_clock(),
    2000,
    "\033[36m[%s] GICP match: pos=(%.2f,%.2f,%.2f) yaw=%.2f° | "
    "guess: pos=(%.2f,%.2f,%.2f) yaw=%.2f° | inliers=%zu\033[0m",
    name_.c_str(),
    matched_pose.translation().x(),
    matched_pose.translation().y(),
    matched_pose.translation().z(),
    matched_pose.rotation().yaw() * 180.0 / M_PI,
    init_guess.translation().x(),
    init_guess.translation().y(),
    init_guess.translation().z(),
    gtsam::Rot3(init_guess.rotation()).yaw() * 180.0 / M_PI,
    result.num_inliers);

  // Lock-free pose outputs — eidos_transform reads these
  setMapPose(matched_pose);

  // Cache for produceFactor (when add_factors is enabled)
  if (add_factors_) {
    std::lock_guard lock(result_mtx_);
    if (!has_cached_result_) {
      bool should_cache =
        !has_last_factor_ || (matched_pose.translation() - last_factor_position_).norm() >= min_scan_distance_;
      if (should_cache) {
        cached_result_ = result;
        cached_pose_ = matched_pose;
        cached_cloud_ = scan;
        cached_pcl_cloud_ = pcl_cloud;
        cached_timestamp_ = scan_time;
        has_cached_result_ = true;
      }
    }
  }

  // Forward speed: the dead-reckoned speed, corrected by how far along base_link +x (at mid-interval)
  // the match landed from the guess, low-pass filtered. Forward only: a car barely moves along
  // base_link y or z, so those parts of the difference are mostly match noise, which the next guess
  // would feed back magnified by 1/dt.
  if (from) {
    forward_speed_ = motion.speed;  // the offset is the graph's drift, not a wrong speed
    has_forward_speed_ = true;
  } else if (since_match > 0.0) {
    const gtsam::Rot3 mid = gtsam::Rot3::Expmap(0.5 * gtsam::Rot3::Logmap(motion.delta.rotation()));
    const Eigen::Vector3d forward = mid.matrix().col(0);
    const Eigen::Vector3d offset = last_matched_pose_.between(matched_pose).translation() - motion.delta.translation();
    const double tau = use_accel_.load(std::memory_order_relaxed) ? kSpeedTimeConstantWithAccel : kSpeedTimeConstant;
    const double gain = has_forward_speed_ ? 1.0 - std::exp(-since_match / tau) : 1.0;
    forward_speed_ = motion.speed + gain * offset.dot(forward) / since_match;
    has_forward_speed_ = true;
  }
  last_matched_pose_ = matched_pose;
  has_last_match_ = true;
  last_match_time_ = scan_time;

  // Incremental odometry (odom frame). prev_incremental_pose_ is already in matched_pose's frame.
  gtsam::Pose3 delta;
  bool has_delta = false;
  double dt = (prev_odom_time_ > 0.0) ? (scan_time - prev_odom_time_) : 0.0;

  if (has_prev_incremental_) {
    delta = prev_incremental_pose_.between(matched_pose);
    incremental_pose_ = incremental_pose_.compose(delta);
    has_delta = true;
  } else {
    // In localization (prior_map), odom starts at identity — map→odom absorbs
    // the relocalized offset. In SLAM, odom ≈ map frame (no offset to absorb).
    incremental_pose_ = prior_map_submap_initialized_ ? gtsam::Pose3() : matched_pose;
    has_prev_incremental_ = true;
  }
  prev_incremental_pose_ = matched_pose;
  prev_odom_time_ = scan_time;
  submap_lock.unlock();

  // Write odom-frame pose (lock-free)
  setOdomPose(incremental_pose_);

  // Publish map-frame odometry
  if (odom_pub_->is_activated()) {
    auto q = matched_pose.rotation().toQuaternion();
    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = msg->header.stamp;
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
    if (has_delta && dt > 0.0 && dt < kMaxTwistDt) {
      // delta = prev.between(current) = prev^{-1} * current
      // delta.translation() = R_prev^T * (t_current - t_prev) — already in body frame
      gtsam::Point3 t = delta.translation();
      gtsam::Vector3 rpy = delta.rotation().rpy();
      odom_msg.twist.twist.linear.x = t.x() / dt;
      odom_msg.twist.twist.linear.y = t.y() / dt;
      odom_msg.twist.twist.linear.z = t.z() / dt;
      odom_msg.twist.twist.angular.x = rpy(0) / dt;
      odom_msg.twist.twist.angular.y = rpy(1) / dt;
      odom_msg.twist.twist.angular.z = rpy(2) / dt;
      for (size_t i = 0; i < odom_twist_cov_.size() && i < 6; i++)
        odom_msg.twist.covariance[i * 7] = odom_twist_cov_[i];
    }
    odom_pub_->publish(odom_msg);
  }

  // Publish odom-frame incremental odometry
  if (odom_incremental_pub_->is_activated()) {
    auto q_inc = incremental_pose_.rotation().toQuaternion();
    nav_msgs::msg::Odometry odom_inc_msg;
    odom_inc_msg.header.stamp = msg->header.stamp;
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
    if (has_delta && dt > 0.0 && dt < kMaxTwistDt) {
      // delta = prev.between(current) — translation is already in body frame
      gtsam::Point3 t = delta.translation();
      gtsam::Vector3 rpy = delta.rotation().rpy();
      odom_inc_msg.twist.twist.linear.x = t.x() / dt;
      odom_inc_msg.twist.twist.linear.y = t.y() / dt;
      odom_inc_msg.twist.twist.linear.z = t.z() / dt;
      odom_inc_msg.twist.twist.angular.x = rpy(0) / dt;
      odom_inc_msg.twist.twist.angular.y = rpy(1) / dt;
      odom_inc_msg.twist.twist.angular.z = rpy(2) / dt;
      for (size_t i = 0; i < odom_twist_cov_.size() && i < 6; i++)
        odom_inc_msg.twist.covariance[i * 7] = odom_twist_cov_[i];
    }
    odom_incremental_pub_->publish(odom_inc_msg);
  }

  // No TF broadcasting — eidos_transform reads setMapPose/setOdomPose lock-free

  // Prior map: async distance-based submap rebuild
  if (submap_source_ == "prior_map" && prior_map_submap_initialized_) {
    Eigen::Vector3f pos(
      static_cast<float>(matched_pose.translation().x()),
      static_cast<float>(matched_pose.translation().y()),
      static_cast<float>(matched_pose.translation().z()));
    if (!submap_rebuilding_.load() && (pos - submap_center_).norm() > submap_radius_ * kSubmapRebuildFraction) {
      submap_center_ = pos;
      submap_rebuilding_ = true;
      if (submap_rebuild_thread_.joinable()) submap_rebuild_thread_.join();
      submap_rebuild_thread_ = std::thread([this, pos]() {
        rebuildSubmapAtPosition(pos);
        submap_rebuilding_ = false;
      });
    }
  }
}

// ==========================================================================
// IMU callback — warmup + gyro integration for GICP initial guess
// ==========================================================================

void LisoFactor::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  double current_time = rclcpp::Time(msg->header.stamp).seconds();

  // Resolve base_link ← imu TF (once)
  if (!has_imu_tf_) {
    try {
      auto tf_msg = tf_->lookupTransform(base_link_frame_, imu_frame_, tf2::TimePointZero);
      const auto & r = tf_msg.transform.rotation;
      R_base_imu_ = Eigen::Quaterniond(r.w, r.x, r.y, r.z).toRotationMatrix();
      has_imu_tf_ = true;
    } catch (const tf2::TransformException &) {
      return;
    }
  }

  const Eigen::Vector3d gyro_imu(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
  const Eigen::Vector3d accel_imu(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
  {
    std::lock_guard lock(imu_mtx_);
    if (!imu_buffer_.empty() && current_time < imu_buffer_.back().t - kClockJump) imu_buffer_.clear();
    if (imu_buffer_.empty() || current_time > imu_buffer_.back().t) {
      imu_buffer_.push_back({current_time, R_base_imu_ * gyro_imu, (R_base_imu_ * accel_imu).x()});
      const double keep_from = std::max(last_match_time_.load(), current_time - kImuBufferSeconds);
      // A sample can be older than the last match (a late IMU, or a burst after a stall): the newest one stays
      while (imu_buffer_.size() > 1 && imu_buffer_.front().t < keep_from) imu_buffer_.pop_front();
    }
  }

  // Warmup: stationarity + gravity alignment
  if (!imu_warmup_complete_) {
    bool has_orientation = msg->orientation_covariance[0] >= 0.0;
    double gyr_mag = gyro_imu.norm();

    if (gyr_mag < imu_stationary_gyr_threshold_ && has_orientation) {
      Eigen::Quaterniond q(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);
      if (q.squaredNorm() > kQuatSquaredNormMin) {
        q.normalize();
        if (!warmup_quat_hemisphere_set_) {
          warmup_quat_reference_ = q;
          warmup_quat_hemisphere_set_ = true;
        } else if (q.dot(warmup_quat_reference_) < 0.0) {
          q.coeffs() = -q.coeffs();
        }
        warmup_quat_sum_ += Eigen::Vector4d(q.w(), q.x(), q.y(), q.z());
        warmup_accel_norm_sum_ += accel_imu.norm();
        imu_warmup_count_++;
      }
    } else {
      imu_warmup_count_ = 0;
      warmup_quat_sum_ = Eigen::Vector4d::Zero();
      warmup_accel_norm_sum_ = 0.0;
      warmup_quat_hemisphere_set_ = false;
    }

    if (imu_warmup_count_ >= imu_warmup_samples_) {
      Eigen::Vector4d avg = warmup_quat_sum_ / imu_warmup_count_;
      Eigen::Quaterniond q_avg(avg(0), avg(1), avg(2), avg(3));
      q_avg.normalize();
      Eigen::Matrix3d R_world_base = q_avg.toRotationMatrix() * R_base_imu_.transpose();
      gtsam::Rot3 full_rot(R_world_base);
      initial_gravity_orientation_ = gtsam::Rot3::RzRyRx(0.0, full_rot.pitch(), full_rot.roll());
      // An IMU that reports specific force reads about 1 g at rest. Its forward acceleration would
      // need the vehicle's pitch to remove gravity, so only gravity-compensated acceleration is used.
      const double accel_norm = warmup_accel_norm_sum_ / imu_warmup_count_;
      use_accel_ = accel_norm < 0.5 * kGravity;
      imu_warmup_complete_ = true;
      RCLCPP_INFO(
        node_->get_logger(),
        "[%s] IMU warmup complete (roll: %.4f, pitch: %.4f); mean |accel| %.2f m/s^2: %s",
        name_.c_str(),
        initial_gravity_orientation_.roll(),
        initial_gravity_orientation_.pitch(),
        accel_norm,
        use_accel_ ? "gravity-compensated, dead-reckoning uses forward accel" : "includes gravity, not used");
    }
  }
}

LisoFactor::Motion LisoFactor::predictMotion(double t0, double t1, double speed) const
{
  gtsam::Rot3 rotation;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  const bool use_accel = use_accel_.load(std::memory_order_relaxed);
  // Constant rates over dt: rotate, and travel along +x at mid-interval
  auto step = [&](double dt, const Eigen::Vector3d & gyro, double accel) {
    const gtsam::Rot3 mid = rotation * gtsam::Rot3::Expmap(gyro * (0.5 * dt));
    position += mid.matrix().col(0) * ((speed + 0.5 * accel * dt) * dt);
    speed += accel * dt;
    rotation = rotation * gtsam::Rot3::Expmap(gyro * dt);
  };

  double t = t0;
  {
    std::lock_guard lock(imu_mtx_);
    auto it = std::upper_bound(
      imu_buffer_.begin(), imu_buffer_.end(), t0, [](double time, const ImuSample & s) { return time < s.t; });
    // Each sample's rates cover the time since the one before it
    for (; it != imu_buffer_.end() && t < t1; ++it) {
      const double dt = std::min(it->t, t1) - t;
      if (dt <= kMaxImuStep) {
        step(dt, it->gyro, use_accel ? it->accel_x : 0.0);
      } else {
        step(dt, Eigen::Vector3d::Zero(), 0.0);
      }
      t += dt;
    }
  }
  if (t < t1) step(t1 - t, Eigen::Vector3d::Zero(), 0.0);  // past the newest sample
  return {gtsam::Pose3(rotation, gtsam::Point3(position)), speed};
}

void LisoFactor::reacquire(
  const small_gicp::PointCloud::Ptr & scan,
  const pcl::PointCloud<PointType>::Ptr & pcl_cloud,
  double scan_time,
  const gtsam::Pose3 & pose,
  double speed,
  double gap,
  const std::optional<GraphState> & from)
{
  double sr = reacquire_sigma_[0] + reacquire_sigma_per_s_[0] * gap;
  double st = reacquire_sigma_[1] + reacquire_sigma_per_s_[1] * gap;
  if (gap > kImuBufferSeconds) {
    sr = std::max(sr, kFreeRotationSigma);
    st = std::max(st, kFreeTranslationSigma);
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] the gap of %.0f s is longer than the %.0f s of IMU samples kept: turns before that are missing from the "
      "dead-reckoned pose",
      name_.c_str(),
      gap,
      kImuBufferSeconds);
  }
  // GTSAM Pose3 tangent order: [rot, trans]
  const bool linked = from || gap <= kMaxLinkedGap;
  const auto noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << sr, sr, sr, st, st, st).finished());
  {
    // Replaces a match not yet in the graph, if any: the BetweenFactor still starts at the previous state
    std::lock_guard lock(result_mtx_);
    cached_result_ = small_gicp::RegistrationResult();
    cached_result_.converged = true;
    cached_result_.num_inliers = scan->size();
    cached_result_.H = Eigen::Matrix<double, 6, 6>::Identity() * kInitialHessianScale;
    cached_pose_ = pose;
    cached_cloud_ = scan;
    cached_pcl_cloud_ = pcl_cloud;
    cached_timestamp_ = scan_time;
    has_cached_result_ = true;
    cached_reacquire_ = true;
    reacquire_noise_ = noise;
    reacquire_linked_ = linked;
    reacquire_from_.reset();
    if (from) reacquire_from_.emplace(from->key, from->pose.between(pose));
    // Set together with the result: if the SLAM thread optimized the new state first, nothing would
    // clear it again and every later scan would be skipped.
    reacquire_pending_ = true;
  }

  const gtsam::Point3 last = last_matched_pose_.translation();
  const double since_match = scan_time - last_match_time_;
  last_matched_pose_ = pose;
  last_match_time_ = scan_time;
  forward_speed_ = speed;
  if (from) has_forward_speed_ = true;
  ++reacquisitions_;
  // The odom-frame reference stays at the last match, so the next match's odometry step carries the
  // dead-reckoned travel and odom does not jump

  std::ostringstream link;
  if (linked) {
    link << std::fixed << std::setprecision(2) << "BetweenFactor sigma " << st << " m / " << std::setprecision(3) << sr
         << " rad";
  } else {
    link << "no link across the gap";
  }
  RCLCPP_WARN(
    node_->get_logger(),
    "\033[33m[%s] no match for %.2f s: re-acquiring (#%zu) at the pose dead-reckoned from %s (%.2f,%.2f,%.2f), "
    "%.1f m from the last match, %.1f m/s; %s\033[0m",
    name_.c_str(),
    since_match,
    reacquisitions_,
    from ? gtsam::DefaultKeyFormatter(from->key).c_str() : "the last match",
    pose.x(),
    pose.y(),
    pose.z(),
    (pose.translation() - last).norm(),
    speed,
    link.str().c_str());
}

// ==========================================================================
// Submap management
// ==========================================================================

void LisoFactor::rebuildSubmap(const gtsam::Pose3 & correction)
{
  if (state_->load(std::memory_order_acquire) != SlamState::TRACKING) return;

  // Without anything to build from the old submap stays, off by the corrections since. It must not stay marked as
  // stale: scans would be skipped until a rebuild works, and without scans it never does.
  auto keepSubmap = [&]() {
    installSubmap(nullptr, nullptr, correction);
    submap_stale_ = false;
  };

  auto key_list = map_manager_->getKeyList();
  if (key_list.empty()) {
    RCLCPP_WARN(node_->get_logger(), "[%s] rebuildSubmap: key_list empty", name_.c_str());
    keepSubmap();
    return;
  }

  // From the newest state with a LiDAR cloud. While another plugin makes the states (the camera in a LiDAR
  // outage) the newest ones have none, and a submap around them would be empty. The submap may then be far
  // behind the vehicle: the next scan does not match it from its dead-reckoned guess, and LISO re-acquires.
  gtsam::Key start_key = key_list.back();
  for (auto it = key_list.rbegin(); it != key_list.rend(); ++it) {
    if (map_manager_->retrieve<small_gicp::PointCloud::Ptr>(*it, "liso_factor/gicp_cloud")) {
      start_key = *it;
      break;
    }
  }
  auto collected_keys = collectRecentStates(start_key, submap_radius_);
  if (collected_keys.empty()) {
    RCLCPP_WARN(node_->get_logger(), "[%s] rebuildSubmap: no keys within radius %.1fm", name_.c_str(), submap_radius_);
    keepSubmap();
    return;
  }

  auto merged = std::make_shared<small_gicp::PointCloud>();
  auto poses_6d = map_manager_->getKeyPoses6D();

  for (gtsam::Key k : collected_keys) {
    auto body_cloud = map_manager_->retrieve<small_gicp::PointCloud::Ptr>(k, "liso_factor/gicp_cloud");
    if (!body_cloud || (*body_cloud)->empty()) continue;

    int idx = map_manager_->getCloudIndex(k);
    if (idx < 0 || idx >= static_cast<int>(poses_6d->size())) continue;

    const auto & pose = poses_6d->points[idx];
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
      node_->get_logger(),
      "[%s] rebuildSubmap: merged cloud empty after %zu keys",
      name_.c_str(),
      collected_keys.size());
    keepSubmap();
    return;
  }

  auto [submap, submap_tree] =
    small_gicp::preprocess_points(*merged, submap_ds_resolution_, num_neighbors_, num_threads_);

  installSubmap(submap, submap_tree, correction);
  submap_stale_ = false;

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

void LisoFactor::rebuildSubmapAtPosition(const Eigen::Vector3f & position)
{
  auto poses_6d = map_manager_->getKeyPoses6D();
  auto key_list = map_manager_->getKeyList();
  if (key_list.empty()) {
    RCLCPP_WARN(
      node_->get_logger(), "[%s] rebuildSubmapAtPosition: key_list is empty, no keyframes loaded", name_.c_str());
    return;
  }

  auto kdtree = map_manager_->getKdTree();
  if (!kdtree) {
    RCLCPP_WARN(node_->get_logger(), "[%s] rebuildSubmapAtPosition: KdTree is null", name_.c_str());
    return;
  }

  PointType search_point;
  search_point.x = position.x();
  search_point.y = position.y();
  search_point.z = position.z();

  std::vector<int> indices;
  std::vector<float> distances;
  kdtree->radiusSearch(search_point, submap_radius_, indices, distances);

  // Other plugins' states have no LiDAR cloud and must not use up max_submap_states_
  for (std::size_t i = 0; i < indices.size();) {
    const gtsam::Key k = map_manager_->getKeyFromCloudIndex(indices[i]);
    if (map_manager_->retrieve<small_gicp::PointCloud::Ptr>(k, "liso_factor/gicp_cloud")) {
      ++i;
      continue;
    }
    indices.erase(indices.begin() + static_cast<std::ptrdiff_t>(i));
    distances.erase(distances.begin() + static_cast<std::ptrdiff_t>(i));
  }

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
    if (idx < 0 || idx >= static_cast<int>(key_list.size())) continue;
    gtsam::Key k = map_manager_->getKeyFromCloudIndex(idx);

    auto body_cloud = map_manager_->retrieve<small_gicp::PointCloud::Ptr>(k, "liso_factor/gicp_cloud");
    if (!body_cloud || (*body_cloud)->empty()) continue;

    if (idx >= static_cast<int>(poses_6d->size())) continue;
    const auto & pose = poses_6d->points[idx];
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
      node_->get_logger(),
      "[%s] rebuildSubmapAtPosition: merged cloud is empty after collecting %zu keyframes",
      name_.c_str(),
      indices.size());
    return;
  }

  auto [submap, submap_tree] =
    small_gicp::preprocess_points(*merged, submap_ds_resolution_, num_neighbors_, num_threads_);

  installSubmap(submap, submap_tree, gtsam::Pose3());
  submap_stale_ = false;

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
}

/// Walk backwards chronologically from start, collecting states within radius.
std::vector<gtsam::Key> LisoFactor::collectRecentStates(gtsam::Key start, double radius)
{
  auto poses_6d = map_manager_->getKeyPoses6D();
  auto key_list = map_manager_->getKeyList();

  int start_idx = map_manager_->getCloudIndex(start);
  if (start_idx < 0) return {};
  const auto & start_pose = poses_6d->points[start_idx];
  Eigen::Vector3f start_pos(start_pose.x, start_pose.y, start_pose.z);

  int list_pos = -1;
  for (int i = static_cast<int>(key_list.size()) - 1; i >= 0; i--) {
    if (key_list[i] == start) {
      list_pos = i;
      break;
    }
  }
  if (list_pos < 0) return {};

  std::vector<gtsam::Key> collected;
  for (int i = list_pos; i >= 0 && static_cast<int>(collected.size()) < max_submap_states_; i--) {
    gtsam::Key k = key_list[i];
    if (gtsam::Symbol(k).index() < segment_start_index_) break;  // from before the last re-acquire
    int idx = map_manager_->getCloudIndex(k);
    if (idx < 0 || idx >= static_cast<int>(poses_6d->size())) continue;
    const auto & pose = poses_6d->points[idx];
    Eigen::Vector3f pos(pose.x, pose.y, pose.z);
    if ((pos - start_pos).norm() > radius) break;
    // Other plugins' states have no LiDAR cloud and must not use up max_submap_states_
    if (!map_manager_->retrieve<small_gicp::PointCloud::Ptr>(k, "liso_factor/gicp_cloud")) continue;
    collected.push_back(k);
  }

  return collected;
}

}  // namespace eidos

PLUGINLIB_EXPORT_CLASS(eidos::LisoFactor, eidos::FactorPlugin)
