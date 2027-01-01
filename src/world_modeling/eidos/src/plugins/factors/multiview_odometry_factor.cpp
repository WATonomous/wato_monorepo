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

#include "eidos/plugins/factors/multiview_odometry_factor.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/utils/biased_relative_pose_factor.hpp"
#include "eidos/utils/conversions.hpp"
#include "eidos/utils/utm.hpp"

namespace eidos
{

namespace
{

constexpr double kLogPeriodSec = 10.0;
constexpr double kGpsHistorySec = 120.0;
/// When a camera has no image near the chosen time, the next attempt is this much later (s).
constexpr double kRetryStepSec = 0.05;
/// keyframe_trigger camera, taking over in latch mode: least time from the other plugin's state to the first
/// look and between looks (s). A healthy LISO makes its next state sooner, also on a motorway.
constexpr double kProbeStepSec = 0.5;
/// The look aims this much past fallback_distance: just short of it, it would have to be repeated.
constexpr double kProbeMargin = 1.1;
/// Longest wall time to wait for the lidar to fire past a frame set's images (s).
constexpr double kDepthWaitSec = 2.0;
/// The lidar counts as silent (no point waiting for it) when its newest scan is this much older
/// than the images (s of data time), e.g. during an outage.
constexpr double kLidarSilentSec = 0.5;
/// Latch mode: a queued state whose images or map entry never appear is given up after this (wall s).
constexpr double kGiveUpSec = 10.0;
/// A new anchor is looked for after this many failed looks in a row from one this old (s of data time).
constexpr std::size_t kNewAnchorLooks = 3;
constexpr double kNewAnchorAgeSec = 2.0;
/// The speed after a gap counts as travel over the gap only up to this length (s). After a longer one the vehicle may
/// have stood all the time, so only what looks have seen counts: a parked one that drives off is then left to its
/// healthy LISO, and the noise of a single look does not become a long way.
constexpr double kMaxCountedGapSec = 2.0;
/// A step slower than this (m/s) is noise. Recorded looks at a standing vehicle drift by up to 0.05 m a second, always
/// the same way, so they would add up.
constexpr double kMinCountedSpeed = 0.2;
/// Sigmas of the link to a new anchor. Its motion is the speed after the gap held over all of it.
constexpr double kLooseRotationSigma = 1.0;  // rad
constexpr double kLooseTranslationSigma = 10.0;  // m
constexpr double kLooseTranslationSigmaPerSec = 30.0;  // m per second of gap
/// In a prior map, the first state must be this close to the start of tracking (s): it is put at the
/// pose tracking started from, which the vehicle has left since.
constexpr double kStartPoseMaxAgeSec = 1.0;

double toSec(const builtin_interfaces::msg::Time & t)
{
  return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
}

geometry_msgs::msg::Pose toMsg(const gtsam::Pose3 & pose)
{
  geometry_msgs::msg::Pose msg;
  const auto q = pose.rotation().toQuaternion();
  msg.position.x = pose.x();
  msg.position.y = pose.y();
  msg.position.z = pose.z();
  msg.orientation.w = q.w();
  msg.orientation.x = q.x();
  msg.orientation.y = q.y();
  msg.orientation.z = q.z();
  return msg;
}

void sleepMs(int ms)
{
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

}  // namespace

gtsam::Key MultiViewOdometryFactor::biasKey(gtsam::Key state)
{
  return gtsam::Symbol('c', gtsam::Symbol(state).index());
}

// ==========================================================================
// Lifecycle
// ==========================================================================

MultiViewOdometryFactor::~MultiViewOdometryFactor()
{
  running_ = false;
  if (keyframes_) keyframes_->cancel();
  if (worker_.joinable()) worker_.join();
}

void MultiViewOdometryFactor::onInitialize()
{
  const std::string prefix = name_;
  std::string gps_topic;
  std::string mode = "create";
  int max_ready = static_cast<int>(max_ready_);

  node_->declare_parameter(prefix + ".mode", mode);
  node_->declare_parameter(prefix + ".fallback_distance", fallback_distance_);
  node_->declare_parameter(prefix + ".max_frame_wait", max_frame_wait_);
  node_->declare_parameter(prefix + ".max_lag", max_lag_);
  node_->declare_parameter(prefix + ".gps_topic", std::string("/novatel/oem7/fix"));
  node_->declare_parameter(prefix + ".time_offset", time_offset_);
  node_->declare_parameter(prefix + ".depth.enabled", false);
  node_->declare_parameter(prefix + ".keyframe_distance", keyframe_distance_);
  node_->declare_parameter(prefix + ".keyframe_max_interval", keyframe_max_interval_);
  node_->declare_parameter(prefix + ".keyframe_trigger", std::string("gps"));
  node_->declare_parameter(prefix + ".add_factors", add_factors_);
  node_->declare_parameter(prefix + ".create_without_measurement", create_without_measurement_);
  node_->declare_parameter(prefix + ".cloud.enabled", true);
  node_->declare_parameter(prefix + ".cloud.voxel", 0.2);
  node_->declare_parameter(prefix + ".cloud.max_range", 40.0);
  node_->declare_parameter(prefix + ".cloud.every_n", cloud_every_n_);
  node_->declare_parameter(prefix + ".min_cameras", min_cameras_);
  node_->declare_parameter(prefix + ".max_trans_spread", max_trans_spread_);
  node_->declare_parameter(prefix + ".max_rot_spread", max_rot_spread_);
  node_->declare_parameter(prefix + ".rot_sigma", rot_sigma_);
  node_->declare_parameter(prefix + ".trans_sigma", trans_sigma_);
  node_->declare_parameter(prefix + ".trans_sigma_per_m", trans_sigma_per_m_);
  node_->declare_parameter(prefix + ".robust_kernel", robust_kernel_);
  node_->declare_parameter(prefix + ".bias.enabled", bias_enabled_);
  node_->declare_parameter(prefix + ".bias.prior_sigma", bias_prior_sigma_);
  node_->declare_parameter(prefix + ".bias.random_walk", bias_random_walk_);
  node_->declare_parameter(prefix + ".robust_k", robust_k_);
  node_->declare_parameter(prefix + ".max_queue", max_ready);
  node_->declare_parameter(prefix + ".ready_timeout", ready_timeout_);

  double cloud_voxel = 0.2, cloud_max_range = 40.0;
  bool depth_enabled = false;
  node_->get_parameter(prefix + ".mode", mode);
  node_->get_parameter(prefix + ".fallback_distance", fallback_distance_);
  node_->get_parameter(prefix + ".max_frame_wait", max_frame_wait_);
  node_->get_parameter(prefix + ".gps_topic", gps_topic);
  node_->get_parameter(prefix + ".time_offset", time_offset_);
  node_->get_parameter(prefix + ".depth.enabled", depth_enabled);
  node_->get_parameter(prefix + ".keyframe_distance", keyframe_distance_);
  node_->get_parameter(prefix + ".keyframe_max_interval", keyframe_max_interval_);
  std::string trigger;
  node_->get_parameter(prefix + ".keyframe_trigger", trigger);
  if (trigger != "gps" && trigger != "camera") {
    throw std::invalid_argument(name_ + ": keyframe_trigger must be 'gps' or 'camera', not '" + trigger + "'");
  }
  camera_trigger_ = trigger == "camera";
  if (camera_trigger_) {
    if (keyframe_max_interval_ <= 0.0) {
      throw std::invalid_argument(name_ + ": keyframe_trigger 'camera' needs a keyframe_max_interval");
    }
    gps_topic.clear();  // the camera's own motion decides; no GPS is read
  }
  node_->get_parameter(prefix + ".add_factors", add_factors_);
  node_->get_parameter(prefix + ".create_without_measurement", create_without_measurement_);
  node_->get_parameter(prefix + ".cloud.enabled", cloud_request_.enabled);
  node_->get_parameter(prefix + ".cloud.voxel", cloud_voxel);
  node_->get_parameter(prefix + ".cloud.max_range", cloud_max_range);
  node_->get_parameter(prefix + ".cloud.every_n", cloud_every_n_);
  node_->get_parameter(prefix + ".min_cameras", min_cameras_);
  node_->get_parameter(prefix + ".max_trans_spread", max_trans_spread_);
  node_->get_parameter(prefix + ".max_rot_spread", max_rot_spread_);
  node_->get_parameter(prefix + ".rot_sigma", rot_sigma_);
  node_->get_parameter(prefix + ".trans_sigma", trans_sigma_);
  node_->get_parameter(prefix + ".trans_sigma_per_m", trans_sigma_per_m_);
  node_->get_parameter(prefix + ".robust_kernel", robust_kernel_);
  node_->get_parameter(prefix + ".bias.enabled", bias_enabled_);
  node_->get_parameter(prefix + ".bias.prior_sigma", bias_prior_sigma_);
  node_->get_parameter(prefix + ".bias.random_walk", bias_random_walk_);
  if (robust_kernel_ != "none" && robust_kernel_ != "huber" && robust_kernel_ != "cauchy") {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] unknown robust_kernel '%s' (none|huber|cauchy); using huber",
      name_.c_str(),
      robust_kernel_.c_str());
    robust_kernel_ = "huber";
  }
  if (bias_prior_sigma_.size() != 3 || bias_random_walk_.size() != 3) {
    throw std::invalid_argument(name_ + ": bias.prior_sigma and bias.random_walk need three values");
  }
  node_->get_parameter(prefix + ".robust_k", robust_k_);
  node_->get_parameter(prefix + ".max_queue", max_ready);
  node_->get_parameter(prefix + ".ready_timeout", ready_timeout_);
  node_->get_parameter(prefix + ".max_lag", max_lag_);
  node_->get_parameter("frames.base_link", base_link_frame_);
  cloud_request_.voxel = static_cast<float>(cloud_voxel);
  cloud_request_.max_range = static_cast<float>(cloud_max_range);
  max_ready_ = static_cast<std::size_t>(std::max(1, max_ready));
  cloud_every_n_ = std::max(1, cloud_every_n_);
  if (mode == "create") {
    mode_ = Mode::kCreate;
  } else if (mode == "latch") {
    mode_ = Mode::kLatch;
  } else {
    throw std::invalid_argument(name_ + ": mode must be 'create' or 'latch', not '" + mode + "'");
  }
  if (mode_ == Mode::kCreate && keyframe_max_interval_ <= 0.0 && gps_topic.empty()) {
    throw std::invalid_argument(name_ + ": needs a gps_topic or a keyframe_max_interval to choose keyframes");
  }
  double state_reorder_delay = 0.0;
  if (node_->has_parameter("state_reorder_delay")) node_->get_parameter("state_reorder_delay", state_reorder_delay);
  if (mode_ == Mode::kLatch && fallback_distance_ > 0.0 && state_reorder_delay > 0.0) {
    // latchFactor() is called when a state leaves the queue. Meanwhile it would look as if nobody made states,
    // and an own keyframe would be measured from, or share a bias chain with, states the graph does not have.
    throw std::invalid_argument(
      name_ +
      ": latch mode with own keyframes (fallback_distance) does not work with state_reorder_delay; set one of "
      "them to 0");
  }
  if (mode_ == Mode::kLatch && fallback_distance_ > 0.0 && gps_topic.empty() && !camera_trigger_) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] latch mode without a gps_topic: fallback keyframes (fallback_distance) are never created",
      name_.c_str());
  }

  keyframes_ = std::make_unique<VisualKeyframes>(node_, prefix, callback_group_);
  if (depth_enabled) depth_ = std::make_unique<LidarDepth>(node_, prefix, callback_group_, tf_);

  if (!gps_topic.empty()) {
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = callback_group_;
    gps_sub_ = node_->create_subscription<sensor_msgs::msg::NavSatFix>(
      gps_topic,
      rclcpp::SensorDataQoS(),
      std::bind(&MultiViewOdometryFactor::gpsCallback, this, std::placeholders::_1),
      sub_opts);
  }
  measurement_pub_ = node_->create_publisher<eidos_msgs::msg::LoopClosureMeasurement>(name_ + "/measurement", 100);
  bias_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3Stamped>(name_ + "/bias", 100);

  cloud_key_ = name_ + "/cloud";
  map_manager_->registerKeyframeFormat(cloud_key_, "pcl_xyzrgb_binary");

  if (mode_ == Mode::kCreate) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] initialized (create mode: keyframes every %.1f m on %s or %.1f s; add_factors=%d, "
      "create_without_measurement=%d, cloud=%d, lidar depth=%d, camera time offset %.3f s, bias states=%d)",
      name_.c_str(),
      keyframe_distance_,
      camera_trigger_     ? "the camera's own motion"
      : gps_topic.empty() ? "(no GPS)"
                          : gps_topic.c_str(),
      keyframe_max_interval_,
      add_factors_,
      create_without_measurement_,
      cloud_request_.enabled,
      depth_ != nullptr,
      time_offset_,
      bias_enabled_);
  } else {
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] initialized (latch mode: measures other plugins' states; own keyframes after %.1f m of %s "
      "without any (then every %.1f m or %.1f s); add_factors=%d, cloud=%d, lidar depth=%d, camera time "
      "offset %.3f s, bias states=%d)",
      name_.c_str(),
      fallback_distance_,
      camera_trigger_     ? "the camera's own motion"
      : gps_topic.empty() ? "(no GPS: never)"
                          : gps_topic.c_str(),
      keyframe_distance_,
      keyframe_max_interval_,
      add_factors_,
      cloud_request_.enabled,
      depth_ != nullptr,
      time_offset_,
      bias_enabled_);
  }
}

void MultiViewOdometryFactor::activate()
{
  if (running_.exchange(true)) return;
  measurement_pub_->on_activate();
  bias_pub_->on_activate();
  keyframes_->activate();
  if (depth_) depth_->setActive(true);
  warnUncorrectedLatch();
  wait_over_ = false;
  worker_ = mode_ == Mode::kCreate ? std::thread(&MultiViewOdometryFactor::workLoop, this)
                                   : std::thread(&MultiViewOdometryFactor::latchLoop, this);
  RCLCPP_INFO(node_->get_logger(), "[%s] activated", name_.c_str());
}

void MultiViewOdometryFactor::warnUncorrectedLatch() const
{
  if (mode_ != Mode::kLatch || !add_factors_) return;
  std::vector<std::string> plugins;
  node_->get_parameter("factor_plugins", plugins);
  const bool gnss = std::any_of(plugins.begin(), plugins.end(), [this](const std::string & plugin) {
    std::string type;
    return node_->get_parameter(plugin + ".plugin", type) && type == "eidos::GpsFactor";
  });
  if (bias_enabled_ && gnss) return;
  RCLCPP_WARN(
    node_->get_logger(),
    "[%s] latch mode with %s%s%s: the camera's heading error is in one direction and adds up, which can make the map "
    "much worse than without the camera. Use it together with ImuFactor, GpsFactor and bias.enabled",
    name_.c_str(),
    bias_enabled_ ? "" : "bias.enabled false",
    bias_enabled_ || gnss ? "" : " and ",
    gnss ? "" : "no GpsFactor loaded");
}

void MultiViewOdometryFactor::deactivate()
{
  if (!running_.exchange(false)) return;
  tracking_ = false;
  keyframes_->cancel();
  if (worker_.joinable()) worker_.join();
  keyframes_->deactivate();
  if (depth_) depth_->setActive(false);
  measurement_pub_->on_deactivate();
  bias_pub_->on_deactivate();
  {
    std::lock_guard<std::mutex> lock(ready_mtx_);
    ready_.clear();
    latched_.clear();
    measured_.clear();
    fallback_.reset();
  }
  pending_.clear();
  RCLCPP_INFO(node_->get_logger(), "[%s] deactivated", name_.c_str());
}

bool MultiViewOdometryFactor::isReady() const
{
  if (mode_ != Mode::kCreate) return true;
  return running_ && (wait_over_ || (keyframes_->servicesReady(false) && keyframes_->latestFrames().has_value()));
}

void MultiViewOdometryFactor::limitWait(double & wait_start)
{
  if (wait_over_) return;
  // Node time, so that a replay at any speed waits as long as the vehicle does. It is 0 until /clock comes.
  const double now = node_->now().seconds();
  if (now <= 0.0) return;
  if (wait_start <= 0.0 || now < wait_start) wait_start = now;
  if (now - wait_start < ready_timeout_) return;
  if (!isReady()) {
    const std::string missing = keyframes_->missingServices(false);
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] not waiting any longer (ready_timeout %.0f s): eidos may start without this plugin; %s. It joins when that "
      "is there",
      name_.c_str(),
      ready_timeout_,
      missing.empty() ? "still waiting for images from every camera" : missing.c_str());
  }
  wait_over_ = true;
}

void MultiViewOdometryFactor::onTrackingBegin(const gtsam::Pose3 & /*pose*/)
{
  // Runs on the SLAM thread before the worker may choose keyframes for this tracking session.
  tracking_ = false;
  {
    std::lock_guard<std::mutex> lock(ready_mtx_);
    ready_.clear();
    latched_.clear();
    measured_.clear();
    fallback_.reset();
    verdict_ = Verdict::kDropped;  // a worker waiting on a proposal lets go of it
    newest_state_stamp_ = -1.0;
    restart_ = true;
  }
  prev_key_.reset();
  prev_pose_.reset();
  own_key_.reset();
  last_bias_key_.reset();
  bias_ = gtsam::Vector3::Zero();
  pending_.clear();
  graph_has_states_ = false;
  tracking_start_ = node_->now().seconds();
  start_pose_ages_ = map_manager_->hasPriorMap();
  tracking_ = true;
}

// ==========================================================================
// Choosing and measuring keyframes (worker thread)
// ==========================================================================

void MultiViewOdometryFactor::gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
{
  if (msg->status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) return;
  const auto utm = latLonToUtm(msg->latitude, msg->longitude, msg->altitude);
  const double t = toSec(msg->header.stamp);
  std::lock_guard<std::mutex> lock(gps_mtx_);
  if (!gps_.empty() && t <= gps_.back().first) {
    if (t < gps_.back().first - 1.0)
      gps_.clear();  // the clock restarted (bag replayed)
    else
      return;
  }
  gps_.emplace_back(t, Eigen::Vector2d(utm.easting, utm.northing));
  while (gps_.size() > 2 && gps_.back().first - gps_.front().first > kGpsHistorySec) gps_.pop_front();
}

std::optional<double> MultiViewOdometryFactor::nextKeyframeTime(
  double after, double not_before, double distance, double max_interval) const
{
  const double limit =
    max_interval > 0.0 ? std::max(after + max_interval, not_before) : std::numeric_limits<double>::infinity();
  if (camera_trigger_) {
    // The time the last measured speed takes to cover the distance
    const double t = camera_speed_ > 0.0 ? after + distance / camera_speed_ : limit;
    return std::max(std::min(t, limit), not_before);
  }
  std::lock_guard<std::mutex> lock(gps_mtx_);
  // GPS position at `after` (the first fix after it if none is before)
  std::optional<Eigen::Vector2d> start;
  for (std::size_t i = 0; i < gps_.size(); ++i) {
    if (gps_[i].first < after) continue;
    if (i == 0 || gps_[i].first == after) {
      start = gps_[i].second;
    } else {
      const auto & [ta, pa] = gps_[i - 1];
      const auto & [tb, pb] = gps_[i];
      start = pa + (after - ta) / (tb - ta) * (pb - pa);
    }
    break;
  }
  if (start) {
    for (const auto & [t, p] : gps_) {
      if (t < not_before || t <= after) continue;
      if (t >= limit) break;
      if ((p - *start).norm() >= distance) return t;
    }
  }
  if (std::isfinite(limit)) return limit;
  return std::nullopt;
}

bool MultiViewOdometryFactor::check(const VisualPoseEstimate & estimate, std::string & reason) const
{
  if (static_cast<int>(estimate.cameras) < min_cameras_) {
    reason = "too few cameras";
  } else if (estimate.trans_spread > max_trans_spread_ || estimate.rot_spread > max_rot_spread_) {
    reason = "cameras disagree";
  } else {
    return true;
  }
  return false;
}

std::vector<sensor_msgs::msg::PointCloud2> MultiViewOdometryFactor::depthFor(const VisualFrameSet & frames)
{
  if (!depth_) return {};
  double newest = frames.stamp;
  for (const auto & f : frames.frames) newest = std::max(newest, f->stamp);
  const double t = newest + time_offset_;
  // Wait until the lidar has fired past all images; not while it is silent (an outage), when the
  // images go without points.
  auto lidar_live = [&] {
    const auto scan = depth_->newestScan();
    return scan && *scan >= t - kLidarSilentSec;
  };
  const auto waited = std::chrono::steady_clock::now();
  while (running_ && !depth_->covers(t) && lidar_live() &&
         std::chrono::duration<double>(std::chrono::steady_clock::now() - waited).count() < kDepthWaitSec)
  {
    sleepMs(10);
  }
  LidarDepth::Stats stats;
  auto depth = depth_->clouds(frames, time_offset_, stats);
  counters_.depth_points += stats.points;
  ++counters_.depth_sets;
  if (!stats.deskewed) ++counters_.not_deskewed;
  return depth;
}

std::optional<VisualPoseEstimate> MultiViewOdometryFactor::measure(
  const VisualFrameSet & a,
  const std::vector<sensor_msgs::msg::PointCloud2> & depth_a,
  const VisualFrameSet & b,
  const std::vector<sensor_msgs::msg::PointCloud2> & depth_b,
  const VisualCloudRequest & cloud,
  std::string & reject,
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr & cloud_out)
{
  std::string error;
  auto estimate = keyframes_->estimateRelativePose(a, b, error, cloud, {depth_a, depth_b});
  if (!estimate) {
    ++counters_.failed;
    reject = "pose service: " + error;
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "[%s] %s", name_.c_str(), reject.c_str());
    return std::nullopt;
  }
  ++counters_.measured;
  if (!check(*estimate, reject)) {
    ++counters_.rejected;
  } else {
    if (b.stamp > a.stamp) camera_speed_ = estimate->a_from_b.translation().norm() / (b.stamp - a.stamp);
    if (estimate->cloud && estimate->cloud->width > 0) {
      cloud_out = pcl::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
      pcl::fromROSMsg(*estimate->cloud, *cloud_out);
    }
  }
  estimate->cloud.reset();  // kept in cloud_out
  return estimate;
}

std::optional<VisualFrameSet> MultiViewOdometryFactor::chooseFrames(double t, double after, double & not_before)
{
  if (!keyframes_->covers(t)) {
    sleepMs(10);
    return std::nullopt;
  }
  if (max_lag_ > 0.0) {
    auto newest = keyframes_->latestFrames();
    if (newest && newest->stamp > after && newest->stamp - t > max_lag_) {
      warnBehind(newest->stamp - t, "keyframes");
      return newest;
    }
  }
  auto frames = keyframes_->framesNear(t);
  if (!frames || frames->stamp <= after) {
    ++counters_.no_images;  // a camera has no image near t: try a little later
    not_before = t + kRetryStepSec;
    return std::nullopt;
  }
  return frames;
}

void MultiViewOdometryFactor::warnBehind(double lag, const char * skipped)
{
  ++counters_.skips;
  RCLCPP_WARN_THROTTLE(
    node_->get_logger(),
    *node_->get_clock(),
    10000,
    "[%s] %.1f s behind the images (max_lag %.1f s): measuring takes longer than the keyframes are apart; skipping "
    "%s to the newest (%zu times so far)",
    name_.c_str(),
    lag,
    max_lag_,
    skipped,
    counters_.skips.load());
}

void MultiViewOdometryFactor::logRejected(
  double from, double to, const std::optional<VisualPoseEstimate> & estimate, const std::string & reason) const
{
  RCLCPP_WARN(
    node_->get_logger(),
    "[%s] look over %.2f s rejected: %s (%.1f m, %u cameras, spread %.2f m, %.3f rad)",
    name_.c_str(),
    to - from,
    reason.c_str(),
    estimate ? estimate->a_from_b.translation().norm() : 0.0,
    estimate ? estimate->cameras : 0u,
    estimate ? estimate->trans_spread : 0.0,
    estimate ? estimate->rot_spread : 0.0);
}

double MultiViewOdometryFactor::nextProbe(double last) const
{
  const double due = camera_speed_ > 0.0 ? anchor_->stamp + kProbeMargin * fallback_distance_ / camera_speed_
                                         : std::numeric_limits<double>::infinity();
  return std::clamp(due, last + std::min(kProbeStepSec, keyframe_max_interval_), last + keyframe_max_interval_);
}

void MultiViewOdometryFactor::lookFailed(
  const VisualFrameSet & frames, std::vector<sensor_msgs::msg::PointCloud2> depth, bool at_once)
{
  ++failed_looks_;
  if (!at_once && (failed_looks_ < kNewAnchorLooks || frames.stamp - anchor_->stamp < kNewAnchorAgeSec)) return;
  RCLCPP_WARN_THROTTLE(
    node_->get_logger(),
    *node_->get_clock(),
    5000,
    "[%s] %zu measurement(s) in a row failed, the last over %.1f s: looking for a new anchor",
    name_.c_str(),
    failed_looks_,
    frames.stamp - anchor_->stamp);
  candidate_ = frames;
  candidate_depth_ = std::move(depth);
}

std::optional<MultiViewOdometryFactor::Keyframe> MultiViewOdometryFactor::tryCandidate(
  double & not_before, double distance)
{
  const auto t = nextKeyframeTime(candidate_->stamp, not_before, keyframe_distance_, keyframe_max_interval_);
  if (!t) {
    sleepMs(10);
    return std::nullopt;
  }
  const auto frames = chooseFrames(*t, candidate_->stamp, not_before);
  if (!frames) return std::nullopt;
  auto depth = depthFor(*frames);
  not_before = 0.0;
  std::string reject;
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr points;
  const auto estimate = measure(*candidate_, candidate_depth_, *frames, depth, {}, reject, points);
  if (!estimate || !reject.empty()) {
    if (mode_ == Mode::kLatch) logRejected(candidate_->stamp, frames->stamp, estimate, reject);
    candidate_ = *frames;
    candidate_depth_ = std::move(depth);
    return std::nullopt;
  }
  // From the last look that worked, or the anchor, the speed after the gap held over it
  const Reached from = reached_.value_or(Reached{anchor_->stamp, {}, {}, 0.0});
  const double gap = candidate_->stamp - from.stamp;
  const double unseen = from.unseen + gap;
  const double seconds = frames->stamp - candidate_->stamp;
  const gtsam::Point3 step = estimate->a_from_b.translation();
  const auto held = [&](double t) { return gtsam::Pose3(gtsam::Rot3(), step * (t / seconds)); };
  const gtsam::Pose3 motion = from.motion * held(gap);
  // A step the cameras disagree about by as much as its length does not show that the vehicle moves
  const bool moves = step.norm() > std::max(estimate->trans_spread, kMinCountedSpeed * seconds);
  const gtsam::Pose3 travelled =
    moves ? from.travelled * held(gap > kMaxCountedGapSec ? 0.0 : gap) * estimate->a_from_b : from.travelled;
  if (travelled.translation().norm() < distance) {
    failed_looks_ = 0;
    if (moves && unseen > kMaxCountedGapSec) {
      reached_ = Reached{frames->stamp, motion * estimate->a_from_b, travelled, unseen};
      candidate_ = *frames;
      candidate_depth_ = std::move(depth);
    } else {
      // Not far from the anchor yet (parked, say): keep it
      not_before = nextProbe(candidate_->stamp);
      candidate_.reset();
      candidate_depth_.clear();
    }
    return std::nullopt;
  }
  Keyframe keyframe;
  keyframe.frames = *candidate_;
  keyframe.reject = "new anchor";
  keyframe.loose = LooseLink{motion, kLooseTranslationSigma + kLooseTranslationSigmaPerSec * unseen};
  return keyframe;
}

void MultiViewOdometryFactor::clearCandidate()
{
  failed_looks_ = 0;
  candidate_.reset();
  candidate_depth_.clear();
  reached_.reset();
}

void MultiViewOdometryFactor::workLoop()
{
  double not_before = 0.0;  // earliest time for the next keyframe (after a frame set was missing)
  double wait_start = 0.0;  // node time since when isReady() has been waiting
  while (running_) {
    if (restart_.exchange(false)) {
      anchor_.reset();
      anchor_depth_.clear();
      camera_speed_ = 0.0;
      clearCandidate();
      not_before = 0.0;
    }
    if (!tracking_) {
      limitWait(wait_start);
      sleepMs(50);
      continue;
    }
    if (!keyframes_->servicesReady(false)) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 10000, "[%s] waiting for the pose service", name_.c_str());
      // Keyframes that do not need a measurement go on without the service, so the graph does not stop.
      // The first one waits for it: until then other plugins may well be tracking without the camera.
      if (!anchor_ || (add_factors_ && !create_without_measurement_)) {
        sleepMs(200);
        continue;
      }
    }
    {
      std::lock_guard<std::mutex> lock(ready_mtx_);
      if (ready_.size() >= max_ready_) {
        // The SLAM loop is not taking keyframes (e.g. not tracking yet): do not run ahead of it.
        sleepMs(20);
        continue;
      }
    }

    if (candidate_) {
      auto keyframe = tryCandidate(not_before, 0.0);
      if (!keyframe) continue;
      anchor_ = std::move(candidate_);
      anchor_depth_ = std::move(candidate_depth_);
      clearCandidate();
      ++counters_.new_anchors;
      ++counters_.keyframes;
      std::lock_guard<std::mutex> lock(ready_mtx_);
      if (restart_) continue;
      ready_.push_back(std::move(*keyframe));
      continue;
    }

    std::optional<VisualFrameSet> frames;
    if (!anchor_) {
      frames = keyframes_->latestFrames();
      if (!frames) {
        sleepMs(20);
        continue;
      }
      const double age = node_->now().seconds() - tracking_start_;
      if (start_pose_ages_ && !graph_has_states_ && age > kStartPoseMaxAgeSec) {
        RCLCPP_ERROR_THROTTLE(
          node_->get_logger(),
          *node_->get_clock(),
          10000,
          "[%s] the start pose is %.0f s old and no plugin has made a state since: the vehicle's place in "
          "the prior map is not known any more, so no state is made. Restart eidos to relocalize",
          name_.c_str(),
          age);
        sleepMs(200);
        continue;
      }
    } else {
      const auto t = nextKeyframeTime(anchor_->stamp, not_before, keyframe_distance_, keyframe_max_interval_);
      if (!t) {
        sleepMs(10);
        continue;
      }
      frames = chooseFrames(*t, anchor_->stamp, not_before);
      if (!frames) continue;
    }

    auto depth = depthFor(*frames);  // lidar depth for the new images

    Keyframe keyframe;
    keyframe.frames = *frames;
    if (anchor_) {
      // The dense points cost about three times the pose alone: only every cloud.every_n keyframes.
      VisualCloudRequest cloud = cloud_request_;
      cloud.enabled = cloud.enabled && counters_.keyframes % static_cast<std::size_t>(cloud_every_n_) == 0;
      keyframe.estimate = measure(*anchor_, anchor_depth_, *frames, depth, cloud, keyframe.reject, keyframe.cloud);
      const bool usable = keyframe.estimate && keyframe.reject.empty();
      if (!usable && add_factors_ && !create_without_measurement_) {
        // Nothing would constrain this state: measure the next keyframe from the previous one.
        ++counters_.dropped;
        not_before = frames->stamp + kRetryStepSec;
        lookFailed(*frames, std::move(depth), false);
        continue;
      }
    }

    anchor_ = keyframe.frames;
    anchor_depth_ = std::move(depth);
    clearCandidate();
    not_before = 0.0;
    ++counters_.keyframes;
    std::lock_guard<std::mutex> lock(ready_mtx_);
    if (restart_) continue;  // tracking restarted while measuring
    ready_.push_back(std::move(keyframe));
  }
}

void MultiViewOdometryFactor::latchLoop()
{
  double not_before = 0.0;  // earliest time for the next fallback keyframe (after a frame set was missing)
  while (running_) {
    if (restart_.exchange(false)) {
      anchor_.reset();
      anchor_depth_.clear();
      anchor_key_.reset();
      anchor_own_ = false;
      camera_speed_ = 0.0;
      clearCandidate();
      not_before = 0.0;
    }
    if (!tracking_) {
      sleepMs(50);
      continue;
    }
    if (!keyframes_->servicesReady(false)) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 10000, "[%s] waiting for the pose service", name_.c_str());
      sleepMs(200);
      continue;
    }

    std::optional<LatchedState> next;
    double newest_state = -1.0;
    {
      std::lock_guard<std::mutex> lock(ready_mtx_);
      newest_state = newest_state_stamp_;
      if (max_lag_ > 0.0 && latched_.size() > 1 && latched_.back().stamp - latched_.front().stamp > max_lag_) {
        // The next measurement spans the skipped states; they keep the factors of the plugin that made them
        warnBehind(latched_.back().stamp - latched_.front().stamp, "states");
        latched_.erase(latched_.begin(), std::prev(latched_.end()));
      }
      if (!latched_.empty()) next = latched_.front();
    }

    // ---- 1. The oldest state of another plugin that is waiting ----
    if (next) {
      // Its images are known once every camera has delivered a later one (or has been silent for
      // max_frame_wait); its neighbours (for the time correction) once it is in the map.
      const double image_t = next->stamp - time_offset_;
      const auto newest_image = keyframes_->newestStamp();
      const bool images_known =
        keyframes_->covers(image_t) || (newest_image && *newest_image - image_t > max_frame_wait_);
      const bool in_map = map_manager_->getCloudIndex(next->key) >= 0;
      const bool gave_up =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - next->queued).count() > kGiveUpSec;
      if ((!images_known || !in_map) && !gave_up) {
        sleepMs(10);
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(ready_mtx_);
        if (restart_ || latched_.empty() || latched_.front().key != next->key) continue;
        latched_.pop_front();
      }
      if (anchor_key_ && next->stamp <= anchor_stamp_) continue;  // older than the chain (a fallback won)
      auto frames = in_map ? keyframes_->framesNear(image_t) : std::nullopt;
      if (!frames) {
        ++counters_.no_images;  // measure the next state from the same anchor
        continue;
      }
      auto depth = depthFor(*frames);
      if (anchor_) {
        VisualCloudRequest cloud = cloud_request_;
        cloud.enabled = cloud.enabled && counters_.keyframes % static_cast<std::size_t>(cloud_every_n_) == 0;
        Pending m{*anchor_key_, next->key, anchor_stamp_, next->stamp, {}, {}, false};
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr points;
        auto estimate = measure(*anchor_, anchor_depth_, *frames, depth, cloud, m.reject, points);
        if (estimate) {
          // The service measures between the image times; move both ends to the states' times.
          estimate->a_from_b = motionSinceKeyframe(*map_manager_, *anchor_key_, anchor_->stamp + time_offset_) *
                               estimate->a_from_b *
                               motionSinceKeyframe(*map_manager_, next->key, frames->stamp + time_offset_).inverse();
          m.estimate = *estimate;
          if (points) map_manager_->store(next->key, cloud_key_, points);
          std::lock_guard<std::mutex> lock(ready_mtx_);
          if (restart_) continue;
          measured_.push_back(std::move(m));
        }
      }
      anchor_ = std::move(frames);
      anchor_depth_ = std::move(depth);
      anchor_key_ = next->key;
      anchor_stamp_ = next->stamp;
      anchor_own_ = false;
      clearCandidate();
      not_before = 0.0;
      ++counters_.keyframes;
      continue;
    }

    // ---- 2. No other plugin creates states: keyframes of our own ----
    // Only while the chain is up to date (no newer state than its last keyframe) and the GPS shows
    // fallback_distance of travel since that state; then every keyframe_distance / max_interval.
    if (fallback_distance_ <= 0.0 || !add_factors_ || !anchor_ || !anchor_key_ || newest_state > anchor_stamp_) {
      sleepMs(10);
      continue;
    }
    // keyframe_trigger camera: a look when the last measured speed makes fallback_distance, at least one
    // every keyframe_max_interval. It becomes a state once the measured motion reaches fallback_distance.
    // Longer looks are harder to match, so after a rejected one the next starts at its images.
    const bool probing = camera_trigger_ && !anchor_own_;
    Fallback proposal{{}, *anchor_key_, anchor_stamp_};
    std::optional<VisualFrameSet> frames;
    std::vector<sensor_msgs::msg::PointCloud2> depth;
    if (candidate_) {
      auto keyframe = tryCandidate(not_before, probing ? fallback_distance_ : 0.0);
      if (!keyframe) continue;
      proposal.keyframe = std::move(*keyframe);
      frames = candidate_;
      depth = candidate_depth_;
    } else {
      const std::optional<double> t =
        probing       ? std::max(nextProbe(anchor_->stamp), not_before)
        : anchor_own_ ? nextKeyframeTime(anchor_->stamp, not_before, keyframe_distance_, keyframe_max_interval_)
                      : nextKeyframeTime(anchor_->stamp, not_before, fallback_distance_, 0.0);
      if (!t) {
        sleepMs(10);
        continue;
      }
      frames = chooseFrames(*t, anchor_->stamp, not_before);
      if (!frames) continue;
      depth = depthFor(*frames);
      proposal.keyframe.frames = *frames;
      VisualCloudRequest cloud = cloud_request_;
      cloud.enabled = cloud.enabled && counters_.keyframes % static_cast<std::size_t>(cloud_every_n_) == 0;
      proposal.keyframe.estimate =
        measure(*anchor_, anchor_depth_, *frames, depth, cloud, proposal.keyframe.reject, proposal.keyframe.cloud);
      const bool usable = proposal.keyframe.estimate && proposal.keyframe.reject.empty();
      if (!usable) {
        logRejected(anchor_->stamp, frames->stamp, proposal.keyframe.estimate, proposal.keyframe.reject);
      }
      if (probing && usable && proposal.keyframe.estimate->a_from_b.translation().norm() < fallback_distance_) {
        failed_looks_ = 0;
        const gtsam::Pose3 & seen = proposal.keyframe.estimate->a_from_b;
        reached_ = Reached{frames->stamp, seen, seen, 0.0};
        not_before = nextProbe(frames->stamp);
        continue;
      }
      if (proposal.keyframe.estimate) {
        // The new state is at its images' time; only the anchor end needs moving.
        proposal.keyframe.estimate->a_from_b =
          motionSinceKeyframe(*map_manager_, *anchor_key_, anchor_->stamp + time_offset_) *
          proposal.keyframe.estimate->a_from_b;
      }
      if (!usable && (probing || !create_without_measurement_)) {
        // Probing, also with create_without_measurement: an unmeasured motion does not say that the vehicle drives
        ++counters_.dropped;
        // A failed call says nothing about the distance: only a rejected answer starts a new anchor at once
        lookFailed(*frames, std::move(depth), probing && proposal.keyframe.estimate.has_value());
        not_before = frames->stamp + (probing && !candidate_ ? kProbeStepSec : kRetryStepSec);
        continue;
      }
    }

    // Propose it to the SLAM loop and wait: it is dropped if another plugin created a state since.
    {
      std::lock_guard<std::mutex> lock(ready_mtx_);
      if (restart_) continue;
      fallback_ = std::move(proposal);
      verdict_ = Verdict::kNone;
    }
    Verdict verdict = Verdict::kNone;
    gtsam::Key created = 0;
    while (running_ && !restart_) {
      {
        std::lock_guard<std::mutex> lock(ready_mtx_);
        verdict = verdict_;
        created = verdict_key_;
      }
      if (verdict != Verdict::kNone) break;
      sleepMs(5);
    }
    if (verdict == Verdict::kCreated) {
      anchor_ = std::move(frames);
      anchor_depth_ = std::move(depth);
      anchor_key_ = created;
      anchor_stamp_ = anchor_->stamp + time_offset_;
      anchor_own_ = true;
      ++counters_.keyframes;
      if (candidate_) ++counters_.new_anchors;
    }
    clearCandidate();
    not_before = 0.0;
  }
}

// ==========================================================================
// SLAM loop
// ==========================================================================

gtsam::SharedNoiseModel MultiViewOdometryFactor::noiseFor(double distance) const
{
  const double st = trans_sigma_ + trans_sigma_per_m_ * distance;
  // GTSAM Pose3 tangent order: [rot, trans]
  auto diagonal = gtsam::noiseModel::Diagonal::Sigmas(
    (gtsam::Vector6() << rot_sigma_, rot_sigma_, rot_sigma_, st, st, st).finished());
  if (robust_kernel_ == "huber") {
    return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(robust_k_), diagonal);
  }
  if (robust_kernel_ == "cauchy") {
    return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(robust_k_), diagonal);
  }
  return diagonal;
}

void MultiViewOdometryFactor::addBias(StampedFactorResult & result, gtsam::Key key, double stamp)
{
  // A zero-mean prior on the first bias, a random walk from the previous one after
  const gtsam::Key c = biasKey(key);
  result.values.insert(c, gtsam::Vector3(bias_));
  if (!last_bias_key_) {
    result.factors.push_back(gtsam::make_shared<gtsam::PriorFactor<gtsam::Vector3>>(
      c,
      gtsam::Vector3::Zero(),
      gtsam::noiseModel::Diagonal::Sigmas(
        gtsam::Vector3(bias_prior_sigma_[0], bias_prior_sigma_[1], bias_prior_sigma_[2]))));
  } else {
    const double root_dt = std::sqrt(std::max(std::abs(stamp - last_bias_stamp_), 1e-3));
    result.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<gtsam::Vector3>>(
      biasKey(*last_bias_key_),
      c,
      gtsam::Vector3::Zero(),
      gtsam::noiseModel::Diagonal::Sigmas(
        root_dt * gtsam::Vector3(bias_random_walk_[0], bias_random_walk_[1], bias_random_walk_[2]))));
  }
  last_bias_key_ = key;
  last_bias_stamp_ = stamp;
}

std::optional<gtsam::Pose3> MultiViewOdometryFactor::addMeasurement(
  StampedFactorResult & result,
  gtsam::Key from,
  gtsam::Key to,
  double to_stamp,
  const gtsam::Pose3 & motion,
  const std::optional<gtsam::Pose3> & from_pose)
{
  const auto noise = noiseFor(motion.translation().norm());
  if (bias_enabled_) {
    if (last_bias_key_ != to) addBias(result, to, to_stamp);
    result.factors.push_back(gtsam::make_shared<BiasedRelativePoseFactor>(from, to, biasKey(to), motion, noise));
    if (from_pose) return *from_pose * unbiasedRelativePose(motion, bias_);
  } else {
    result.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(from, to, motion, noise));
    if (from_pose) return *from_pose * motion;
  }
  return std::nullopt;
}

void MultiViewOdometryFactor::addLooseLink(
  StampedFactorResult & result, gtsam::Key from, gtsam::Key to, const LooseLink & link)
{
  // No initial value: ImuFactor's prediction is better than this guess, if there is one
  result.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
    from,
    to,
    link.motion,
    gtsam::noiseModel::Diagonal::Sigmas(
      (gtsam::Vector6() << gtsam::Vector3::Constant(kLooseRotationSigma), gtsam::Vector3::Constant(link.sigma))
        .finished())));
}

std::optional<gtsam::Pose3> MultiViewOdometryFactor::keyframePose(gtsam::Key key) const
{
  const int idx = map_manager_->getCloudIndex(key);
  const auto poses = map_manager_->getKeyPoses6D();
  if (idx < 0 || idx >= static_cast<int>(poses->size())) return std::nullopt;
  return poseTypeToGtsamPose3(poses->points[idx]);
}

StampedFactorResult MultiViewOdometryFactor::produceFactor(gtsam::Key key, double /*timestamp*/)
{
  StampedFactorResult result;
  if (!running_ || state_->load(std::memory_order_acquire) != SlamState::TRACKING) return result;
  if (mode_ == Mode::kLatch) return produceFallback(key);

  Keyframe keyframe;
  {
    std::lock_guard<std::mutex> lock(ready_mtx_);
    if (ready_.empty()) return result;
    keyframe = std::move(ready_.front());
    ready_.pop_front();
  }
  const double stamp = keyframe.frames.stamp + time_offset_;  // when the images were taken
  result.timestamp = stamp;

  const bool usable = keyframe.estimate && keyframe.reject.empty();
  // Every state gets a bias, also one without a measurement
  if (bias_enabled_ && add_factors_) addBias(result, key, stamp);
  bool added = false;
  if (prev_key_ && usable && add_factors_) {
    const gtsam::Pose3 prev = prev_pose_.value_or(estimator_pose_->load().value_or(gtsam::Pose3()));
    result.values.insert(key, *addMeasurement(result, *prev_key_, key, stamp, keyframe.estimate->a_from_b, prev));
    added = true;
  }
  if (prev_key_ && keyframe.loose) addLooseLink(result, *prev_key_, key, *keyframe.loose);
  if (keyframe.cloud) map_manager_->store(key, cloud_key_, keyframe.cloud);
  keyframe.cloud.reset();

  if (prev_key_ && keyframe.estimate) {
    pending_.push_back({*prev_key_, key, prev_stamp_, stamp, *keyframe.estimate, keyframe.reject, added});
  }
  prev_key_ = key;
  prev_stamp_ = stamp;
  prev_pose_.reset();
  logCounters();
  return result;
}

void MultiViewOdometryFactor::deliverMeasured(StampedFactorResult & result)
{
  std::deque<Pending> ready;
  {
    std::lock_guard<std::mutex> lock(ready_mtx_);
    ready.swap(measured_);
  }
  for (auto & m : ready) {
    m.added = m.reject.empty() && add_factors_;
    if (m.added) addMeasurement(result, m.from, m.to, m.to_stamp, m.estimate.a_from_b, std::nullopt);
    pending_.push_back(std::move(m));
  }
}

StampedFactorResult MultiViewOdometryFactor::produceFallback(gtsam::Key key)
{
  StampedFactorResult result;
  std::optional<Fallback> proposal;
  {
    std::lock_guard<std::mutex> lock(ready_mtx_);
    if (!fallback_) return result;
    const double stamp = fallback_->keyframe.frames.stamp + time_offset_;
    if (newest_state_stamp_ > fallback_->anchor_stamp || stamp <= newest_state_stamp_) {
      // Another plugin created a state since the worker chose this keyframe: it measures that one.
      fallback_.reset();
      verdict_ = Verdict::kDropped;
      ++counters_.fallback_dropped;
      return result;
    }
    proposal = std::move(fallback_);
    fallback_.reset();
    verdict_ = Verdict::kCreated;
    verdict_key_ = key;
  }
  Keyframe & keyframe = proposal->keyframe;
  const double stamp = keyframe.frames.stamp + time_offset_;
  result.timestamp = stamp;
  ++counters_.fallback;
  // Measurements of earlier states first, so the bias chain stays in time order
  deliverMeasured(result);

  const bool usable = keyframe.estimate && keyframe.reject.empty();
  bool added = false;
  if (usable && add_factors_) {
    const gtsam::Pose3 anchor =
      keyframePose(proposal->anchor).value_or(estimator_pose_->load().value_or(gtsam::Pose3()));
    result.values.insert(
      key, *addMeasurement(result, proposal->anchor, key, stamp, keyframe.estimate->a_from_b, anchor));
    added = true;
  }
  if (keyframe.loose) addLooseLink(result, proposal->anchor, key, *keyframe.loose);
  if (keyframe.cloud) map_manager_->store(key, cloud_key_, keyframe.cloud);
  if (keyframe.estimate) {
    pending_.push_back(
      {proposal->anchor, key, proposal->anchor_stamp, stamp, *keyframe.estimate, keyframe.reject, added});
  }
  own_key_ = key;
  RCLCPP_INFO_THROTTLE(
    node_->get_logger(),
    *node_->get_clock(),
    5000,
    "[%s] no other plugin creates states: own keyframe %s at %.3f (%s)",
    name_.c_str(),
    gtsam::DefaultKeyFormatter(key).c_str(),
    stamp,
    added ? "measured" : (keyframe.reject.empty() ? "no measurement" : keyframe.reject.c_str()));
  logCounters();
  return result;
}

StampedFactorResult MultiViewOdometryFactor::latchFactor(gtsam::Key key, double timestamp)
{
  StampedFactorResult result;
  graph_has_states_ = true;
  if (mode_ != Mode::kLatch || !running_) return result;
  if (state_->load(std::memory_order_acquire) != SlamState::TRACKING) return result;

  const bool own = own_key_ && *own_key_ == key;
  {
    std::lock_guard<std::mutex> lock(ready_mtx_);
    newest_state_stamp_ = std::max(newest_state_stamp_, timestamp);
    if (!own) {
      latched_.push_back({key, timestamp, std::chrono::steady_clock::now()});
      ++counters_.latched;
      while (latched_.size() > max_ready_) {
        latched_.pop_front();  // the pose service cannot keep up: the next state spans the gap
        ++counters_.dropped;
      }
    }
  }
  deliverMeasured(result);
  logCounters();
  return result;
}

void MultiViewOdometryFactor::onOptimizationComplete(const gtsam::Values & values, bool /*graph_corrected*/)
{
  if (prev_key_ && values.exists(*prev_key_)) prev_pose_ = values.at<gtsam::Pose3>(*prev_key_);
  if (bias_enabled_ && last_bias_key_ && values.exists(biasKey(*last_bias_key_))) {
    bias_ = values.at<gtsam::Vector3>(biasKey(*last_bias_key_));
    if (bias_pub_->is_activated()) {
      geometry_msgs::msg::Vector3Stamped msg;
      msg.header.stamp = rclcpp::Time(static_cast<int64_t>(last_bias_stamp_ * 1e9), RCL_ROS_TIME);
      msg.header.frame_id = base_link_frame_;
      msg.vector.x = bias_(kTranslationScale);
      msg.vector.y = bias_(kYawPerMetre);
      msg.vector.z = bias_(kRotationScale);
      bias_pub_->publish(msg);
    }
  }
  while (!pending_.empty() && values.exists(pending_.front().from) && values.exists(pending_.front().to)) {
    publish(pending_.front(), values);
    pending_.pop_front();
  }
}

void MultiViewOdometryFactor::publish(const Pending & pending, const gtsam::Values & values)
{
  const auto & estimate = pending.estimate;
  eidos_msgs::msg::LoopClosureMeasurement msg;
  msg.header.stamp = rclcpp::Time(static_cast<int64_t>(pending.to_stamp * 1e9), RCL_ROS_TIME);
  msg.header.frame_id = base_link_frame_;
  msg.source = name_;
  msg.candidate_source = "consecutive";
  msg.from_index = gtsam::Symbol(pending.from).index();
  msg.to_index = gtsam::Symbol(pending.to).index();
  msg.from_stamp = pending.from_stamp;
  msg.to_stamp = pending.to_stamp;
  msg.measured = toMsg(estimate.a_from_b);
  msg.graph = toMsg(values.at<gtsam::Pose3>(pending.from).between(values.at<gtsam::Pose3>(pending.to)));
  msg.accepted = pending.reject.empty();
  msg.added = pending.added;
  msg.reject_reason = pending.reject;
  msg.trans_spread = estimate.trans_spread;
  msg.rot_spread = estimate.rot_spread;
  msg.confidence = estimate.confidence;
  msg.cameras = estimate.cameras;
  msg.duration = estimate.duration;
  measurement_pub_->publish(msg);
}

void MultiViewOdometryFactor::logCounters()
{
  const auto now = std::chrono::steady_clock::now();
  if (std::chrono::duration<double>(now - last_log_).count() < kLogPeriodSec) return;
  last_log_ = now;
  std::size_t waiting = 0;
  {
    std::lock_guard<std::mutex> lock(ready_mtx_);
    waiting = mode_ == Mode::kCreate ? ready_.size() : latched_.size();
  }
  const std::string latch = mode_ == Mode::kLatch
                              ? " | latched=" + std::to_string(counters_.latched.load()) +
                                  " own=" + std::to_string(counters_.fallback.load()) +
                                  " own_dropped=" + std::to_string(counters_.fallback_dropped.load())
                              : std::string();
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] keyframes=%zu waiting=%zu | measured=%zu failed=%zu rejected=%zu dropped=%zu no_images=%zu skips=%zu "
    "new_anchors=%zu (%s) | "
    "lidar points per keyframe=%zu not_deskewed=%zu | bias: scale %+.2f %%, yaw %+.3f deg/100 m, rotation %+.2f %%%s",
    name_.c_str(),
    counters_.keyframes.load(),
    waiting,
    counters_.measured.load(),
    counters_.failed.load(),
    counters_.rejected.load(),
    counters_.dropped.load(),
    counters_.no_images.load(),
    counters_.skips.load(),
    counters_.new_anchors.load(),
    add_factors_ ? "factors added" : "shadow",
    counters_.depth_sets.load() ? counters_.depth_points.load() / counters_.depth_sets.load() : 0,
    counters_.not_deskewed.load(),
    100.0 * bias_(kTranslationScale),
    bias_(kYawPerMetre) * 180.0 / M_PI * 100.0,
    100.0 * bias_(kRotationScale),
    latch.c_str());
}

}  // namespace eidos

PLUGINLIB_EXPORT_CLASS(eidos::MultiViewOdometryFactor, eidos::FactorPlugin)
