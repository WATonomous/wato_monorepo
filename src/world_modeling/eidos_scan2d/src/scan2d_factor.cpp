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

#include "eidos_scan2d/scan2d_factor.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <pcl/point_cloud.h>
#include <tf2/exceptions.h>
#include <tf2/time.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/utils/motion_factor_utils.hpp"

namespace eidos
{

namespace
{

double toSec(const builtin_interfaces::msg::Time & t)
{
  return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
}

gtsam::Pose3 toPose3(const gtsam::Pose2 & p)
{
  return gtsam::Pose3(gtsam::Rot3::Rz(p.theta()), gtsam::Point3(p.x(), p.y(), 0.0));
}

gtsam::Pose2 toPose2(const gtsam::Pose3 & p)
{
  return gtsam::Pose2(p.x(), p.y(), p.rotation().yaw());
}

gtsam::Pose2 toPose2(const geometry_msgs::msg::Pose & p)
{
  const auto & q = p.orientation;
  const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  return gtsam::Pose2(p.position.x, p.position.y, yaw);
}

gtsam::Pose2 interpolate(const gtsam::Pose2 & a, const gtsam::Pose2 & b, double s)
{
  const double dth = std::atan2(std::sin(b.theta() - a.theta()), std::cos(b.theta() - a.theta()));
  return gtsam::Pose2(a.x() + s * (b.x() - a.x()), a.y() + s * (b.y() - a.y()), a.theta() + s * dth);
}

constexpr double kOdomBufferSec = 30.0;
constexpr double kLogPeriodSec = 10.0;
constexpr double kLiveStampSec = 5.0;  // scan stamps this close to the system clock come from a live sensor
constexpr double kMaxTfStepSec = 0.5;  // TF mode: longest time between scans over which an odometry jump is judged

/// v with two decimals, for log messages.
std::string num(double v)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.2f", v);
  return buf;
}

}  // namespace

Scan2DFactor::~Scan2DFactor()
{
  running_ = false;
  queue_cv_.notify_all();
  if (worker_.joinable()) worker_.join();
  if (edges_csv_) std::fclose(edges_csv_);
  if (loops_csv_) std::fclose(loops_csv_);
}

// ==========================================================================
// Lifecycle
// ==========================================================================

void Scan2DFactor::onInitialize()
{
  const std::string p = name_ + ".";
  const auto & g = graph_cfg_;

  scan_topic_ = declareParameterOnce(node_, p + "scan_topic", scan_topic_);
  odom_topic_ = declareParameterOnce(node_, p + "odom_topic", odom_topic_);
  odom_frame_ = declareParameterOnce(node_, p + "odom_frame", odom_frame_);
  laser_frame_ = declareParameterOnce(node_, p + "laser_frame", laser_frame_);
  max_laser_range_ = declareParameterOnce(node_, p + "max_laser_range", max_laser_range_);
  transform_timeout_ = declareParameterOnce(node_, p + "transform_timeout", transform_timeout_);
  planar_sigma_ = declareParameterOnce(node_, p + "planar_sigma", planar_sigma_);
  robust_kernel_ = declareParameterOnce(node_, p + "robust_kernel", robust_kernel_);
  robust_k_ = declareParameterOnce(node_, p + "robust_k", robust_k_);
  loop_robust_kernel_ = declareParameterOnce(node_, p + "loop_robust_kernel", loop_robust_kernel_);
  loop_robust_k_ = declareParameterOnce(node_, p + "loop_robust_k", loop_robust_k_);
  max_queue_ = declareParameterOnce(node_, p + "max_queue", max_queue_);
  debug_edges_file_ = declareParameterOnce(node_, p + "debug_edges_file", debug_edges_file_);
  debug_loops_file_ = declareParameterOnce(node_, p + "debug_loops_file", debug_loops_file_);
  graph_sync_timeout_ = declareParameterOnce(node_, p + "graph_sync_timeout", graph_sync_timeout_);
  // In TF mode the odometry is not received here; an outage shows as scans that cannot be placed.
  monitor_.configure(declareParameterOnce(node_, p + "tracking_lost.timeout", 2.0), !odom_topic_.empty());

  declareGraphParameters();

  // A smaller odometry jump stays inside the sequential matcher's window, which corrects it.
  odom_continuity_.configure(0.5 * g.sequential.search_space_dimension, g.sequential.coarse_search_angle_offset);

  node_->get_parameter("frames.base_link", base_link_frame_);
  node_->get_parameter("frames.map", map_frame_);

  checkKernelName("robust_kernel", robust_kernel_);
  checkKernelName("loop_robust_kernel", loop_robust_kernel_);
  if (odom_topic_.empty() && odom_frame_.empty()) {
    RCLCPP_ERROR(
      node_->get_logger(), "[%s] needs odometry for the scan prediction: set odom_topic or odom_frame", name_.c_str());
  }
  if (g.do_loop_closing && g.loop_match_anti_aliasing && !g.loop_edge_coarse_covariance) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] loop_match_anti_aliasing without loop_edge_coarse_covariance: corridor closures that pass the %.1f m^2 "
      "variance gate get a too small along-track sigma. Turn anti-aliasing off or the coarse covariance on, or tighten "
      "loop_match_maximum_variance_coarse",
      name_.c_str(),
      g.loop_match_maximum_variance_coarse);
  }

  checkLoopChainSpacing();

  map_manager_->registerKeyframeFormat(name_ + "/cloud", "pcl_pcd_binary");

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = callback_group_;
  scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_,
    rclcpp::SensorDataQoS().keep_last(50),
    std::bind(&Scan2DFactor::scanCallback, this, std::placeholders::_1),
    sub_opts);
  if (!odom_topic_.empty()) {
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_,
      rclcpp::SensorDataQoS().keep_last(200),
      std::bind(&Scan2DFactor::odometryCallback, this, std::placeholders::_1),
      sub_opts);
  }
  odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(name_ + "/odometry", 10);

  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] initialized (2D scan matcher, scan=%s, odometry=%s, %s keyframe gate, travel %.2f m / %.2f rad, buffer "
    "%d / %.1f m, loop closing %s)",
    name_.c_str(),
    scan_topic_.c_str(),
    odom_topic_.empty() ? ("TF " + odom_frame_).c_str() : odom_topic_.c_str(),
    g.keyframe_gate == scan2d::KeyframeGate::kTwoStage ? "two-stage" : "slam_toolbox",
    g.minimum_travel_distance,
    g.minimum_travel_heading,
    g.scan_buffer_size,
    g.scan_buffer_maximum_scan_distance,
    g.do_loop_closing ? "on" : "off");
}

void Scan2DFactor::declareGraphParameters()
{
  const std::string p = name_ + ".";
  auto & g = graph_cfg_;
  auto & s = g.sequential;
  auto & l = g.loop;

  g.minimum_time_interval = declareParameterOnce(node_, p + "minimum_time_interval", g.minimum_time_interval);
  g.minimum_travel_distance = declareParameterOnce(node_, p + "minimum_travel_distance", g.minimum_travel_distance);
  g.minimum_travel_heading = declareParameterOnce(node_, p + "minimum_travel_heading", g.minimum_travel_heading);
  const std::string keyframe_gate = declareParameterOnce(node_, p + "keyframe_gate", std::string("slam_toolbox"));
  g.scan_buffer_size = declareParameterOnce(node_, p + "scan_buffer_size", g.scan_buffer_size);
  g.scan_buffer_maximum_scan_distance =
    declareParameterOnce(node_, p + "scan_buffer_maximum_scan_distance", g.scan_buffer_maximum_scan_distance);
  g.link_match_minimum_response_fine =
    declareParameterOnce(node_, p + "link_match_minimum_response_fine", g.link_match_minimum_response_fine);
  g.sequential_match_minimum_response =
    declareParameterOnce(node_, p + "sequential_match_minimum_response", g.sequential_match_minimum_response);
  g.sequential_match_minimum_points =
    declareParameterOnce(node_, p + "sequential_match_minimum_points", g.sequential_match_minimum_points);
  g.sequential_research_maximum_response =
    declareParameterOnce(node_, p + "sequential_research_maximum_response", g.sequential_research_maximum_response);
  g.link_scan_maximum_distance =
    declareParameterOnce(node_, p + "link_scan_maximum_distance", g.link_scan_maximum_distance);
  g.do_loop_closing = declareParameterOnce(node_, p + "do_loop_closing", g.do_loop_closing);
  g.loop_search_maximum_distance =
    declareParameterOnce(node_, p + "loop_search_maximum_distance", g.loop_search_maximum_distance);
  g.loop_match_minimum_chain_size =
    declareParameterOnce(node_, p + "loop_match_minimum_chain_size", g.loop_match_minimum_chain_size);
  // This and the two penalties below are squared by setSlamToolboxVariances(), as slam_toolbox does.
  const double loop_max_coarse = declareParameterOnce(node_, p + "loop_match_maximum_variance_coarse", 3.0);
  g.loop_match_minimum_response_coarse =
    declareParameterOnce(node_, p + "loop_match_minimum_response_coarse", g.loop_match_minimum_response_coarse);
  g.loop_match_minimum_response_fine =
    declareParameterOnce(node_, p + "loop_match_minimum_response_fine", g.loop_match_minimum_response_fine);
  g.use_scan_barycenter = declareParameterOnce(node_, p + "use_scan_barycenter", g.use_scan_barycenter);
  g.loop_by_sensor_position = declareParameterOnce(node_, p + "loop_by_sensor_position", g.loop_by_sensor_position);
  g.loop_match_anti_aliasing = declareParameterOnce(node_, p + "loop_match_anti_aliasing", g.loop_match_anti_aliasing);
  g.loop_edge_coarse_covariance =
    declareParameterOnce(node_, p + "loop_edge_coarse_covariance", g.loop_edge_coarse_covariance);

  s.search_space_dimension = declareParameterOnce(node_, p + "correlation_search_space_dimension", 0.5);
  s.search_space_resolution = declareParameterOnce(node_, p + "correlation_search_space_resolution", 0.01);
  s.smear_deviation = declareParameterOnce(node_, p + "correlation_search_space_smear_deviation", 0.1);
  l.search_space_dimension = declareParameterOnce(node_, p + "loop_search_space_dimension", 8.0);
  l.search_space_resolution = declareParameterOnce(node_, p + "loop_search_space_resolution", 0.05);
  l.smear_deviation = declareParameterOnce(node_, p + "loop_search_space_smear_deviation", 0.03);
  const double distance_penalty = declareParameterOnce(node_, p + "distance_variance_penalty", 0.5);
  const double angle_penalty = declareParameterOnce(node_, p + "angle_variance_penalty", 1.0);
  s.fine_search_angle_offset = declareParameterOnce(node_, p + "fine_search_angle_offset", 0.00349);
  s.coarse_search_angle_offset = declareParameterOnce(node_, p + "coarse_search_angle_offset", 0.349);
  s.coarse_angle_resolution = declareParameterOnce(node_, p + "coarse_angle_resolution", 0.0349);
  s.minimum_angle_penalty = declareParameterOnce(node_, p + "minimum_angle_penalty", 0.9);
  s.minimum_distance_penalty = declareParameterOnce(node_, p + "minimum_distance_penalty", 0.5);
  s.use_response_expansion = declareParameterOnce(node_, p + "use_response_expansion", true);
  // The loop matcher shares the angle settings; its penalties are unused (match() is called without them).
  scan2d::setSlamToolboxVariances(g, distance_penalty, angle_penalty, loop_max_coarse);
  l.fine_search_angle_offset = s.fine_search_angle_offset;
  l.coarse_search_angle_offset = s.coarse_search_angle_offset;
  l.coarse_angle_resolution = s.coarse_angle_resolution;
  l.minimum_angle_penalty = s.minimum_angle_penalty;
  l.minimum_distance_penalty = s.minimum_distance_penalty;
  l.use_response_expansion = s.use_response_expansion;

  // These become a noise sigma, a divisor or a step: fail the configure instead of dividing by zero later.
  const auto require_positive = [&p](const std::string & param, double value) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument(p + param + " must be finite and > 0, got " + std::to_string(value));
    }
  };
  require_positive("planar_sigma", planar_sigma_);
  require_positive("robust_k", robust_k_);
  require_positive("loop_robust_k", loop_robust_k_);
  require_positive("loop_match_maximum_variance_coarse", loop_max_coarse);
  require_positive("distance_variance_penalty", distance_penalty);
  require_positive("angle_variance_penalty", angle_penalty);
  require_positive("correlation_search_space_resolution", s.search_space_resolution);
  require_positive("loop_search_space_resolution", l.search_space_resolution);
  require_positive("coarse_angle_resolution", s.coarse_angle_resolution);
  require_positive("fine_search_angle_offset", s.fine_search_angle_offset);
  require_positive("max_laser_range", max_laser_range_);
  // Grid sizes, smear limits and window / resolution ratios (the range is clamped to range_max later).
  {
    auto check = g;
    check.sequential.range_threshold = max_laser_range_;
    check.loop.range_threshold = max_laser_range_;
    try {
      scan2d::validateGraphConfig(check);
    } catch (const std::invalid_argument & e) {
      throw std::invalid_argument("[" + name_ + "] " + e.what());
    }
  }

  if (keyframe_gate == "two_stage") {
    g.keyframe_gate = scan2d::KeyframeGate::kTwoStage;
  } else {
    if (keyframe_gate != "slam_toolbox") {
      RCLCPP_WARN(
        node_->get_logger(),
        "[%s] unknown keyframe_gate '%s'; using slam_toolbox",
        name_.c_str(),
        keyframe_gate.c_str());
    }
    g.keyframe_gate = scan2d::KeyframeGate::kSlamToolbox;
  }
}

void Scan2DFactor::checkKernelName(const char * param, std::string & kernel) const
{
  if (kernel == "none" || kernel == "huber" || kernel == "cauchy") return;
  RCLCPP_WARN(node_->get_logger(), "[%s] unknown %s '%s'; using none", name_.c_str(), param, kernel.c_str());
  kernel = "none";
}

void Scan2DFactor::checkLoopChainSpacing()
{
  const auto & g = graph_cfg_;
  // A chain of N keyframes spans (N - 1) spacings and must fit in a disc of the search radius around the new
  // keyframe. The spacing depends on the keyframe gate and the speed (keyframeSpacingSpeedRanges).
  const bool two_stage = g.keyframe_gate == scan2d::KeyframeGate::kTwoStage;
  const double min_spacing =
    (two_stage ? (g.minimum_time_interval > 0.0 ? 1.0 : 2.0 * std::sqrt(0.8)) : std::sqrt(0.8)) *
    g.minimum_travel_distance;
  const int gaps = g.loop_match_minimum_chain_size - 1;
  if (gaps > 0) {
    max_loop_spacing_ = 2.0 * g.loop_search_maximum_distance / gaps;
    if (gaps * min_spacing > 2.0 * g.link_scan_maximum_distance) {
      RCLCPP_WARN(
        node_->get_logger(),
        "[%s] near-chain links cannot form: %d keyframes at >= %.2f m spacing never fit within "
        "link_scan_maximum_distance %.2f m (as in slam_toolbox at its defaults)",
        name_.c_str(),
        g.loop_match_minimum_chain_size,
        min_spacing,
        g.link_scan_maximum_distance);
    }
    // Steady speeds at which loop chains fit, and what to change when the running keyframe spacing is too wide.
    const auto ranges = scan2d::keyframeSpacingSpeedRanges(g, max_loop_spacing_);
    std::string speeds;
    for (const auto & [lo, hi] : ranges) {
      if (!speeds.empty()) speeds += " or ";
      if (std::isinf(hi)) {
        speeds += lo > 0.0 ? ">= " + num(lo) : std::string("any");
      } else {
        speeds += lo > 0.0 ? num(lo) + "-" + num(hi) : "<= " + num(hi);
      }
    }
    if (ranges.empty()) {
      loop_spacing_advice_ = "no steady speed fits: lower minimum_travel_distance or loop_match_minimum_chain_size";
    } else {
      loop_spacing_advice_ = "loop chains fit at speeds " + speeds + " m/s";
      if (ranges.front().first > 0.0 || ranges.size() > 1) {
        // Only the two-stage gate leaves slow speeds out.
        loop_spacing_advice_ += ranges.size() > 1 ? "; at " + num(ranges[0].second) + "-" + num(ranges[1].first)
                                                  : "; below " + num(ranges[0].first);
        loop_spacing_advice_ +=
          " m/s, where keyframe_gate two_stage keeps every second gate candidate, lower minimum_travel_distance or use "
          "keyframe_gate slam_toolbox";
      }
      if (std::isfinite(ranges.back().second)) {
        loop_spacing_advice_ +=
          "; above " + num(ranges.back().second) + " m/s drive slower or lower minimum_time_interval";
      }
      loop_spacing_advice_ += "; or lower loop_match_minimum_chain_size";
    }
    if (g.do_loop_closing && gaps * min_spacing > 2.0 * g.loop_search_maximum_distance) {
      RCLCPP_WARN(
        node_->get_logger(),
        "[%s] loop closure cannot find a chain: %d keyframes at >= %.2f m spacing never fit within "
        "loop_search_maximum_distance %.2f m",
        name_.c_str(),
        g.loop_match_minimum_chain_size,
        min_spacing,
        g.loop_search_maximum_distance);
    } else if (g.do_loop_closing && g.minimum_time_interval > 0.0) {
      const std::string gate_note =
        two_stage ? " (keyframe_gate two_stage: below " + num(g.minimum_travel_distance / g.minimum_time_interval) +
                      " m/s keyframes are " + num(2.0 * std::sqrt(0.8) * g.minimum_travel_distance) + "-" +
                      num(2.0 * g.minimum_travel_distance) + " m apart)"
                  : std::string();
      RCLCPP_INFO(
        node_->get_logger(),
        "[%s] loop closure needs keyframes <= %.2f m apart, i.e. speeds %s m/s%s",
        name_.c_str(),
        max_loop_spacing_,
        speeds.c_str(),
        gate_note.c_str());
    }
  }
}

void Scan2DFactor::activate()
{
  // Every activation starts a new SLAM session with a new graph, so nothing of the previous one may survive. The
  // worker is stopped here, and the SLAM timer only starts after all plugins are activated.
  resetSession();
  if (map_manager_->hasPriorMap()) {
    // Backstop: checkConfiguration() normally fails the activation before this.
    RCLCPP_ERROR(
      node_->get_logger(),
      "[%s] a prior map is loaded, but Scan2DFactor cannot relocalize in, localize in or extend a map: it will "
      "create no states. Clear map.load_path to map from scratch.",
      name_.c_str());
  }
  odom_pub_->on_activate();
  active_ = true;
  running_ = true;
  worker_ = std::thread(&Scan2DFactor::workerLoop, this);
  RCLCPP_INFO(node_->get_logger(), "[%s] activated", name_.c_str());
}

void Scan2DFactor::deactivate()
{
  active_ = false;
  running_ = false;
  queue_cv_.notify_all();
  if (worker_.joinable()) worker_.join();
  {
    std::lock_guard<std::mutex> lock(queue_mtx_);
    queue_.clear();
  }
  odom_pub_->on_deactivate();
  logStats(true);
  RCLCPP_INFO(node_->get_logger(), "[%s] deactivated", name_.c_str());
}

bool Scan2DFactor::createsStates() const
{
  return true;  // every keyframe becomes a state (produceFactor() sets result.timestamp)
}

std::vector<std::string> Scan2DFactor::checkConfiguration(bool prior_map_loaded) const
{
  if (!prior_map_loaded) return {};
  return {
    "Scan2DFactor cannot relocalize in, localize in or extend a prior map (no LaserScan relocalization, no "
    "localization mode); clear map.load_path to map from scratch"};
}

void Scan2DFactor::onCleanup()
{
  // Nothing of this plugin may start once this returns. deactivate() has normally stopped the worker already
  // (not when the node is torn down while active); the subscription callbacks are bound to this.
  active_ = false;
  running_ = false;
  queue_cv_.notify_all();
  if (worker_.joinable()) worker_.join();
  scan_sub_.reset();
  odom_sub_.reset();
  odom_pub_.reset();
}

void Scan2DFactor::resetScanGraph()
{
  graph_.reset();  // rebuilt, with the extrinsic resolved again, from the next scan
  graph_failed_ = false;
  last_emitted_id_ = -1;
  last_optimized_id_ = -1;
  keyframe_meter_.reset();
  newest_scan_time_.reset();
  scan_time_back_ = false;
  late_scan_ = false;
  std::lock_guard<std::mutex> lock(odom_mtx_);
  odom_back_from_.reset();
  odom_jump_after_back_.reset();
}

void Scan2DFactor::resetSession()
{
  resetScanGraph();
  {
    std::lock_guard<std::mutex> lock(queue_mtx_);
    queue_.clear();
  }
  {
    std::lock_guard<std::mutex> lock(odom_mtx_);
    odom_samples_.clear();
    odom_continuity_.reset();
  }
  {
    std::lock_guard<std::mutex> lock(out_mtx_);
    out_queue_.clear();
    keys_.clear();
  }
  {
    std::lock_guard<std::mutex> lock(poses_mtx_);
    pending_poses_.reset();
  }
  std::lock_guard<std::mutex> lock(session_mtx_);
  initial_pose_.reset();
  prior_map_session_ = false;
}

void Scan2DFactor::onTrackingBegin(const gtsam::Pose3 & pose)
{
  // Backstop for checkConfiguration(): stay idle rather than build a map in the wrong frame on top of a loaded one.
  const bool prior_map = map_manager_->hasPriorMap();
  if (prior_map) {
    RCLCPP_ERROR(node_->get_logger(), "[%s] prior map loaded: no states are created in this session", name_.c_str());
  }
  // A new graph knows no key issued before: drop the id -> key map and everything in flight. The worker drops its
  // scan graph when it sees the new session; produceFactor() discards keyframes it finishes for the old one.
  std::uint64_t session = 0;
  {
    std::lock_guard<std::mutex> lock(session_mtx_);
    initial_pose_ = toPose2(pose);
    prior_map_session_ = prior_map;
    session = ++session_;
    clearMapPose();  // the last session's pose is no output of this one (publishPose() drops late ones)
  }
  {
    std::lock_guard<std::mutex> lock(out_mtx_);
    out_queue_.clear();
    keys_.clear();
    out_session_ = session;
  }
  {
    std::lock_guard<std::mutex> lock(monitor_mtx_);
    monitor_.reset(node_->now().seconds());
  }
  std::lock_guard<std::mutex> lock(poses_mtx_);
  pending_poses_.reset();
}

std::optional<std::string> Scan2DFactor::trackingLost() const
{
  std::optional<std::string> reason;
  {
    std::lock_guard<std::mutex> lock(monitor_mtx_);
    reason = monitor_.lost(node_->now().seconds());
  }
  if (reason) {
    // The node logs the transition only.
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      10000,
      "[%s] %s (scan topic '%s', odometry %s)",
      name_.c_str(),
      reason->c_str(),
      scan_topic_.c_str(),
      odom_topic_.empty() ? ("TF " + odom_frame_).c_str() : odom_topic_.c_str());
  }
  return reason;
}

void Scan2DFactor::scanSkipped(const char * reason)
{
  std::lock_guard<std::mutex> lock(monitor_mtx_);
  monitor_.scanSkipped(reason);
}

// ==========================================================================
// Input
// ==========================================================================

void Scan2DFactor::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  if (!active_) return;
  ++n_scans_;
  {
    std::lock_guard<std::mutex> lock(monitor_mtx_);
    monitor_.scanReceived(node_->now().seconds(), toSec(msg->header.stamp));
  }
  {
    std::lock_guard<std::mutex> lock(queue_mtx_);
    queue_.push_back(msg);
    while (static_cast<int>(queue_.size()) > max_queue_) {
      queue_.pop_front();
      ++n_dropped_;
    }
  }
  queue_cv_.notify_one();
}

void Scan2DFactor::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (!active_) return;
  const double t = toSec(msg->header.stamp);
  std::lock_guard<std::mutex> lock(odom_mtx_);
  gtsam::Pose2 pose;
  const auto event = odom_continuity_.add(t, toPose2(msg->pose.pose), pose);
  reportOdometry(event);
  if (event == scan2d::OdometryContinuity::Event::kNonFinite || event == scan2d::OdometryContinuity::Event::kNotNewer) {
    return;
  }
  if (!odom_samples_.empty() && t <= odom_samples_.back().first) {  // time jumped backwards
    odom_back_from_ = std::max(odom_samples_.back().first, odom_back_from_.value_or(t));
    odom_samples_.clear();
  }
  if (odom_back_from_ && event == scan2d::OdometryContinuity::Event::kJump) {
    odom_jump_after_back_ = std::min(t, odom_jump_after_back_.value_or(t));
  }
  odom_samples_.emplace_back(t, pose);
  while (odom_samples_.size() > 2 && odom_samples_.back().first - odom_samples_.front().first > kOdomBufferSec) {
    odom_samples_.pop_front();
  }
  std::lock_guard<std::mutex> monitor_lock(monitor_mtx_);
  monitor_.odometryReceived(node_->now().seconds());
}

void Scan2DFactor::reportOdometry(scan2d::OdometryContinuity::Event event)
{
  if (event == scan2d::OdometryContinuity::Event::kNonFinite) {
    ++n_odom_non_finite_;
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 10000, "[%s] non-finite odometry sample dropped", name_.c_str());
  } else if (event == scan2d::OdometryContinuity::Event::kJump) {
    ++n_odom_jumps_;
    const gtsam::Pose2 & jump = odom_continuity_.jump();
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      1000,
      "[%s] odometry jumped by (%.2f, %.2f) m, %.1f deg (source reset?): rebased, the jump is not taken as motion "
      "(%zu so far)",
      name_.c_str(),
      jump.x(),
      jump.y(),
      jump.theta() * 180.0 / M_PI,
      n_odom_jumps_.load());
  }
}

std::optional<gtsam::Pose2> Scan2DFactor::odometryAt(double t)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(transform_timeout_);
  if (odom_topic_.empty()) {
    // TF mode: poll the buffer without its own timeout, which runs on the ROS clock and never expires while a
    // bag's /clock is paused. Bounded by a steady-clock deadline and running_, like topic mode.
    const tf2::TimePoint when = tf2::timeFromSec(t);
    while (running_) {
      try {
        const auto tf = tf_->lookupTransform(odom_frame_, base_link_frame_, when);
        geometry_msgs::msg::Pose p;
        p.position.x = tf.transform.translation.x;
        p.position.y = tf.transform.translation.y;
        p.orientation = tf.transform.rotation;
        // Looked up once per scan: after a scan outage the step says nothing about the source, so it is not checked.
        gtsam::Pose2 pose;
        std::lock_guard<std::mutex> lock(odom_mtx_);
        const auto event = odom_continuity_.add(t, toPose2(p), pose, kMaxTfStepSec);
        reportOdometry(event);
        if (event == scan2d::OdometryContinuity::Event::kNonFinite) return std::nullopt;
        return pose;
      } catch (const tf2::TransformException &) {
      }
      // Waiting only helps while the odometry has not reached the scan time. If it has, the scan is older than
      // the TF cache (or falls in a gap): give up at once so a backlog of old scans drains quickly.
      try {
        const auto latest = tf_->lookupTransform(odom_frame_, base_link_frame_, tf2::TimePointZero);
        if (toSec(latest.header.stamp) >= t) return std::nullopt;
      } catch (const tf2::TransformException &) {
        // No odometry TF yet: keep waiting.
      }
      if (std::chrono::steady_clock::now() > deadline) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return std::nullopt;
  }
  // Topic mode: wait (bounded) until the odometry covers the scan time, then interpolate.
  while (running_) {
    {
      std::lock_guard<std::mutex> lock(odom_mtx_);
      if (!odom_samples_.empty() && odom_samples_.front().first <= t && odom_samples_.back().first >= t) {
        auto it = std::lower_bound(
          odom_samples_.begin(), odom_samples_.end(), t, [](const auto & a, double v) { return a.first < v; });
        const auto & b = *it;
        if (b.first == t) return b.second;
        const auto & a = *(it - 1);
        if (b.first - a.first > scan2d::kOdometryGapSec) return std::nullopt;
        const double s = (t - a.first) / (b.first - a.first);
        return interpolate(a.second, b.second, s);
      }
      if (!odom_samples_.empty() && t < odom_samples_.front().first) return std::nullopt;
    }
    if (std::chrono::steady_clock::now() > deadline) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  // The odometry never reached the scan time: where the vehicle was then is unknown, as in a gap. The newest sample
  // is older than the scan by an unknown part of the motion, so it is not used in its place.
  return std::nullopt;
}

bool Scan2DFactor::resolveExtrinsic(const sensor_msgs::msg::LaserScan & msg)
{
  const std::string frame = laser_frame_.empty() ? msg.header.frame_id : laser_frame_;
  try {
    const auto tf = tf_->lookupTransform(base_link_frame_, frame, tf2::TimePointZero);
    const auto & t = tf.transform.translation;
    const auto & r = tf.transform.rotation;
    T_base_laser_ = gtsam::Pose3(gtsam::Rot3::Quaternion(r.w, r.x, r.y, r.z), gtsam::Point3(t.x, t.y, t.z));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      2000,
      "[%s] waiting for TF %s <- %s: %s",
      name_.c_str(),
      base_link_frame_.c_str(),
      frame.c_str(),
      ex.what());
    return false;
  }
  // Planar sensor pose: position and the heading of the laser's x axis projected on the ground plane.
  const gtsam::Matrix3 R = T_base_laser_->rotation().matrix();
  base_to_sensor_ = gtsam::Pose2(T_base_laser_->x(), T_base_laser_->y(), std::atan2(R(1, 0), R(0, 0)));
  scan_frame_ = frame;

  auto cfg = graph_cfg_;
  const double range = scan2d::rangeThreshold(max_laser_range_, msg.range_min, msg.range_max);
  cfg.sequential.range_threshold = range;
  cfg.loop.range_threshold = range;
  try {
    graph_ = std::make_unique<scan2d::ScanGraph2D>(cfg, base_to_sensor_);
  } catch (const std::exception & ex) {
    // E.g. a scan with range_max <= 0: no grid can be built for it. Also a grid that cannot be allocated.
    RCLCPP_ERROR_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 10000, "[%s] cannot match these scans: %s", name_.c_str(), ex.what());
    return false;
  }
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] %s <- %s: (%.3f, %.3f, %.1f deg)%s%s, range threshold %.1f m",
    name_.c_str(),
    base_link_frame_.c_str(),
    frame.c_str(),
    base_to_sensor_.x(),
    base_to_sensor_.y(),
    base_to_sensor_.theta() * 180.0 / M_PI,
    R(2, 2) < 0.0 ? " upside down" : "",
    msg.angle_increment < 0.0 ? ", clockwise readings (angle_increment < 0)" : "",
    range);
  return true;
}

// ==========================================================================
// Worker
// ==========================================================================

void Scan2DFactor::workerLoop()
{
  while (running_) {
    sensor_msgs::msg::LaserScan::SharedPtr msg;
    {
      std::unique_lock<std::mutex> lock(queue_mtx_);
      queue_cv_.wait_for(lock, std::chrono::milliseconds(100), [this] { return !queue_.empty() || !running_; });
      if (!running_) break;
      if (queue_.empty()) continue;
      msg = queue_.front();
      queue_.pop_front();
    }
    if (state_->load() != SlamState::TRACKING) continue;
    try {
      processScan(*msg);
    } catch (const std::exception & ex) {
      // E.g. std::bad_alloc while matching, or a stamp rclcpp::Time cannot hold. An exception that leaves this thread
      // would end the whole node: the scan is dropped instead. If the scan graph took the scan as a keyframe that
      // was never handed to the SLAM loop, later keyframes would link to a state that does not exist, so mapping
      // stops for this session (and tracking lost is reported).
      ++n_failed_;
      graph_failed_ = graph_ && static_cast<int>(graph_->scans().size()) != last_emitted_id_ + 1;
      RCLCPP_ERROR_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        10000,
        "[%s] scan dropped, processing failed: %s (%zu so far)%s",
        name_.c_str(),
        ex.what(),
        n_failed_.load(),
        graph_failed_ ? "; the scan graph is incomplete, no scan is used until the next session" : "");
      scanSkipped("processing failed");
    }
    logStats(false);
  }
}

bool Scan2DFactor::timeWentBack(double t)
{
  if (!scan_time_back_) return false;
  // Scans are skipped until their stamps pass the newest used one again. Then the odometry since that scan is the
  // vehicle's motion, unless it jumped: in a looped bag the jump was rebased, and the pose at the end of the next pass
  // is off by the bag's start-to-end displacement. On a live vehicle a jump is a source that restarted, and the rebased
  // odometry is right. In TF mode nothing tells whether the odometry jumped, as the TF buffer mixes both time lines.
  const bool tf_mode = odom_topic_.empty();
  const bool live = !node_->get_clock()->ros_time_is_active() && std::abs(node_->now().seconds() - t) < kLiveStampSec;
  bool odom_jumped = false;
  {
    std::lock_guard<std::mutex> lock(odom_mtx_);
    odom_jumped = odom_jump_after_back_ && *odom_jump_after_back_ <= t;
  }
  const bool ended = tf_mode || (odom_jumped && !live);
  if (t > *newest_scan_time_ && !ended) return false;
  RCLCPP_WARN_THROTTLE(
    node_->get_logger(),
    *node_->get_clock(),
    10000,
    "[%s] scan stamps went back (looped bag, or a clock set back; now %.3f, newest used %.3f): scans are skipped "
    "%s; deactivate and activate the node to start a new session",
    name_.c_str(),
    t,
    *newest_scan_time_,
    !ended    ? "until their stamps pass the newest used one"
    : tf_mode ? "for the rest of this session, because odometry from TF cannot be followed across the step"
              : "for the rest of this session, because the odometry jumped as well");
  return true;
}

bool Scan2DFactor::stampUsable(double t)
{
  // One scan far behind the newest used one may just have arrived late; time went back if the next one is behind too.
  const bool late = newest_scan_time_ && t < *newest_scan_time_ - scan2d::kTimeBackSec;
  if (late_scan_ && t <= *newest_scan_time_) scan_time_back_ = true;
  late_scan_ = late;
  // No scan is matched into the past. After a clock step back of less than kTimeBackSec the stamps only have to pass
  // the newest used one; the odometry is followed across the step.
  if (newest_scan_time_ && t <= *newest_scan_time_ && !scan_time_back_) {
    scanSkipped("scan not newer than the newest used one");
    return false;
  }
  if (timeWentBack(t)) {
    scanSkipped("scan stamps went back");
    return false;
  }
  return true;
}

std::shared_ptr<scan2d::Scan> Scan2DFactor::convertScan(
  const sensor_msgs::msg::LaserScan & msg, const gtsam::Pose2 & odom, std::vector<std::size_t> & used)
{
  // Readings -> points in the planar sensor frame in counter-clockwise order (and the base frame, for the
  // stored cloud). The order is taken per message from the mounting and the sign of angle_increment.
  auto scan = std::make_shared<scan2d::Scan>();
  scan->time = toSec(msg.header.stamp);
  scan->odom_pose = odom;
  // The keyframe gate compares integer nanoseconds; scan->time has lost the last ~240 of them.
  scan->stamp_ns = static_cast<std::int64_t>(msg.header.stamp.sec) * 1000000000LL + msg.header.stamp.nanosec;
  const double threshold = scan2d::rangeThreshold(max_laser_range_, msg.range_min, msg.range_max);
  if (laser_frame_.empty() && msg.header.frame_id != scan_frame_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      10000,
      "[%s] scan frame changed from '%s' to '%s'; the extrinsic of '%s' is still used",
      name_.c_str(),
      scan_frame_.c_str(),
      msg.header.frame_id.c_str(),
      scan_frame_.c_str());
  }
  if (threshold <= msg.range_min) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      10000,
      "[%s] usable range is empty: range_min %.2f m, range_max %.2f m, max_laser_range %.2f m",
      name_.c_str(),
      msg.range_min,
      msg.range_max,
      max_laser_range_);
  }
  scan->points = scan2d::scanToPoints(
    msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, threshold, *T_base_laser_, base_to_sensor_, &used);
  // Without enough of them nothing can be matched: such a scan places nothing, whatever the odometry says.
  const auto minimum_points = static_cast<std::size_t>(std::max(1, graph_cfg_.sequential_match_minimum_points));
  if (scan->points.size() < minimum_points) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      10000,
      "[%s] scan skipped: %zu of its %zu readings are usable, %zu are needed",
      name_.c_str(),
      scan->points.size(),
      msg.ranges.size(),
      minimum_points);
    scanSkipped("too few usable readings");
    return nullptr;
  }
  return scan;
}

pcl::PointCloud<PointType>::Ptr Scan2DFactor::baseCloud(
  const sensor_msgs::msg::LaserScan & msg, const std::vector<std::size_t> & used) const
{
  auto cloud = std::make_shared<pcl::PointCloud<PointType>>();
  cloud->reserve(used.size());
  for (const std::size_t i : used) {
    const double r = msg.ranges[i];
    const double a = msg.angle_min + static_cast<double>(i) * msg.angle_increment;
    const gtsam::Point3 pb = T_base_laser_->transformFrom(gtsam::Point3(r * std::cos(a), r * std::sin(a), 0.0));
    PointType q;
    q.x = static_cast<float>(pb.x());
    q.y = static_cast<float>(pb.y());
    q.z = 0.0f;
    q.intensity = i < msg.intensities.size() ? msg.intensities[i] : 0.0f;
    cloud->push_back(q);
  }
  return cloud;
}

void Scan2DFactor::waitForOptimizedPoses()
{
  // Like slam_toolbox, never match against a map the back end has not finished correcting: wait (bounded)
  // until the newest keyframe handed to the graph has come back optimised, then apply those poses.
  applyPendingPoses();
  if (graph_sync_timeout_ > 0.0 && last_optimized_id_ < last_emitted_id_) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(graph_sync_timeout_);
    while (running_ && last_optimized_id_ < last_emitted_id_ && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      applyPendingPoses();
    }
    if (last_optimized_id_ < last_emitted_id_) ++n_sync_timeouts_;
  }
}

void Scan2DFactor::processScan(const sensor_msgs::msg::LaserScan & msg)
{
  const auto t0 = std::chrono::steady_clock::now();
  gtsam::Pose2 initial_pose;
  bool prior_map = false;
  std::uint64_t session = 0;
  {
    std::lock_guard<std::mutex> lock(session_mtx_);
    if (!initial_pose_) return;  // TRACKING is already set, onTrackingBegin has not run yet
    initial_pose = *initial_pose_;
    prior_map = prior_map_session_;
    session = session_;
  }
  if (session != worker_session_) {
    resetScanGraph();  // a new tracking session: start a new scan graph at its initial pose
    worker_session_ = session;
  }
  if (prior_map) {
    RCLCPP_ERROR_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      30000,
      "[%s] idle: a prior map is loaded and Scan2DFactor cannot use it (clear map.load_path)",
      name_.c_str());
    scanSkipped("a prior map is loaded");
    return;
  }
  if (graph_failed_) {
    scanSkipped("processing failed");
    return;
  }
  const double t = toSec(msg.header.stamp);
  if (!stampUsable(t)) return;
  if (!graph_ && !resolveExtrinsic(msg)) {
    scanSkipped("no TF from the laser to the base");
    return;
  }

  const auto odom = odometryAt(t);
  if (!odom) {
    ++n_no_odom_;
    scanSkipped("no odometry at the scan time");
    return;
  }
  if (timeWentBack(t)) {  // the odometry jumped while odometryAt() waited
    scanSkipped("scan stamps went back");
    return;
  }
  {
    // The scan and the odometry are past the odometry's own step back too: a later jump has nothing to do with it.
    std::lock_guard<std::mutex> lock(odom_mtx_);
    if (odom_back_from_ && t > *odom_back_from_ && odom_samples_.back().first > *odom_back_from_) {
      odom_back_from_.reset();
      odom_jump_after_back_.reset();
    }
  }
  keyframe_meter_.addScan(t, *odom);  // every scan, so the spacing WARN's speed leaves out standstill

  std::vector<std::size_t> used;
  const auto scan = convertScan(msg, *odom, used);
  if (!scan) return;
  newest_scan_time_ = newest_scan_time_ ? std::max(*newest_scan_time_, t) : t;
  scan_time_back_ = false;
  waitForOptimizedPoses();

  const auto result = graph_->process(scan, initial_pose);
  if (!result) {
    if (const auto pred = graph_->predict(*odom)) publishPose(*pred, msg.header.stamp);
    return;
  }

  if (!debug_edges_file_.empty()) writeEdges(*result, *scan);
  if (!debug_loops_file_.empty() && !result->loop_attempts.empty()) writeLoopAttempts(*result, t);

  Keyframe kf;
  kf.id = result->id;
  kf.time = t;
  kf.pose = scan->pose;
  kf.edges = result->edges;
  kf.loop_closures = result->loop_closures;
  kf.cloud = baseCloud(msg, used);
  kf.session = session;
  {
    std::lock_guard<std::mutex> lock(out_mtx_);
    out_queue_.push_back(std::move(kf));
  }
  // tick_mode on_data: the node runs a tracking step for this keyframe at once (ticket 0 in the timer modes).
  const std::uint64_t step = requestStep();
  last_emitted_id_ = result->id;
  ++n_keyframes_;
  n_loops_ += result->loop_closures;
  n_near_links_ += result->near_chain_links;
  n_unlinked_loops_ += result->unlinked_loop_matches;
  if (result->sequential_fallback) ++n_seq_fallbacks_;
  if (result->sequential_research) ++n_seq_researches_;
  last_response_ = result->response;
  for (const auto & e : result->edges) {
    if (e.type != scan2d::Edge::Type::kLoop) continue;
    RCLCPP_INFO(
      node_->get_logger(),
      "\033[35m[%s] loop closure %d -> %d (response %.2f, |t| %.2f m)\033[0m",
      name_.c_str(),
      e.from,
      e.to,
      e.response,
      e.measurement.translation().norm());
  }
  if (keyframe_meter_.keyframe()) checkKeyframeSpacing();
  publishPose(scan->pose, msg.header.stamp);

  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  last_ms_ = ms;
  if (ms > max_ms_) max_ms_ = ms;
  // Match the next scan only after that step optimised the keyframe, so that a replay gives the same keyframes at any
  // playback rate. No lock may be held here.
  if (step != 0 && graph_sync_timeout_ > 0.0) {
    waitForStep(step, std::chrono::milliseconds(static_cast<int64_t>(graph_sync_timeout_ * 1000.0)));
  }
}

void Scan2DFactor::checkKeyframeSpacing()
{
  if (!graph_cfg_.do_loop_closing || max_loop_spacing_ <= 0.0 || keyframe_meter_.spacing() <= max_loop_spacing_) return;
  RCLCPP_WARN_THROTTLE(
    node_->get_logger(),
    *node_->get_clock(),
    30000,
    "[%s] keyframes are %.2f m apart at %.2f m/s: chains of %d keyframes do not fit within "
    "loop_search_maximum_distance, so loops close only where the spacing is shorter (%s)",
    name_.c_str(),
    keyframe_meter_.spacing(),
    keyframe_meter_.speed(),
    graph_cfg_.loop_match_minimum_chain_size,
    loop_spacing_advice_.c_str());
}

void Scan2DFactor::applyPendingPoses()
{
  std::optional<std::unordered_map<int, gtsam::Pose2>> poses;
  {
    std::lock_guard<std::mutex> lock(poses_mtx_);
    poses.swap(pending_poses_);
  }
  if (!poses || poses->empty()) return;
  graph_->applyPoses(*poses);
  int newest = -1;
  for (const auto & kv : *poses) newest = std::max(newest, kv.first);
  last_optimized_id_ = std::max(last_optimized_id_, newest);
}

// ==========================================================================
// Graph interface (SLAM thread)
// ==========================================================================

gtsam::SharedNoiseModel Scan2DFactor::noiseFor(const scan2d::Edge & e) const
{
  // Edge covariance is (x, y, theta) in the `from` frame. BetweenFactor<Pose3> measures its error in
  // the frame of the measured `to` pose, tangent order (rx, ry, rz, tx, ty, tz).
  const double c = std::cos(e.measurement.theta());
  const double s = std::sin(e.measurement.theta());
  Eigen::Matrix3d J;
  J << c, s, 0, -s, c, 0, 0, 0, 1;
  // Gaussian::Covariance() inverts the matrix: a singular or non-finite one must not reach it.
  const Eigen::Matrix3d C = scan2d::conditionedCovariance(J * e.covariance * J.transpose());
  gtsam::Matrix6 S = gtsam::Matrix6::Zero();
  const double v = planar_sigma_ * planar_sigma_;
  S(0, 0) = v;
  S(1, 1) = v;
  S(5, 5) = v;
  S(2, 2) = C(2, 2);
  S(3, 3) = C(0, 0);
  S(4, 4) = C(1, 1);
  S(3, 4) = S(4, 3) = C(0, 1);
  S(2, 3) = S(3, 2) = C(2, 0);
  S(2, 4) = S(4, 2) = C(2, 1);
  const bool loop = e.type == scan2d::Edge::Type::kLoop;
  return makeRobust(
    gtsam::noiseModel::Gaussian::Covariance(S),
    loop ? loop_robust_kernel_ : robust_kernel_,
    loop ? loop_robust_k_ : robust_k_);
}

StampedFactorResult Scan2DFactor::produceFactor(gtsam::Key key, double /*timestamp*/)
{
  StampedFactorResult result;
  if (state_->load() != SlamState::TRACKING) return result;

  Keyframe kf;
  {
    std::lock_guard<std::mutex> lock(out_mtx_);
    // Keyframes the worker finished for an earlier tracking session refer to its scan graph: drop them.
    while (!out_queue_.empty() && out_queue_.front().session != out_session_) out_queue_.pop_front();
    if (out_queue_.empty()) return result;
    kf = std::move(out_queue_.front());
    out_queue_.pop_front();
    keys_[kf.id] = key;
    for (const auto & e : kf.edges) {
      const auto from = keys_.find(e.from);
      if (from == keys_.end() || e.to != kf.id) {
        RCLCPP_WARN(node_->get_logger(), "[%s] dropping edge %d -> %d (no state)", name_.c_str(), e.from, e.to);
        continue;
      }
      result.factors.push_back(
        gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(from->second, key, toPose3(e.measurement), noiseFor(e)));
    }
  }
  result.timestamp = kf.time;
  result.values.insert(key, toPose3(kf.pose));
  result.loop_closure = kf.loop_closures > 0;
  map_manager_->store(key, name_ + "/cloud", kf.cloud);
  return result;
}

void Scan2DFactor::onOptimizationComplete(const gtsam::Values & values, bool /*graph_corrected*/)
{
  std::unordered_map<int, gtsam::Pose2> poses;
  {
    std::lock_guard<std::mutex> lock(out_mtx_);
    poses.reserve(keys_.size());
    for (const auto & [id, key] : keys_) {
      if (values.exists(key)) poses.emplace(id, toPose2(values.at<gtsam::Pose3>(key)));
    }
  }
  std::lock_guard<std::mutex> lock(poses_mtx_);
  pending_poses_ = std::move(poses);
}

// ==========================================================================
// Output
// ==========================================================================

void Scan2DFactor::publishPose(const gtsam::Pose2 & pose, const rclcpp::Time & stamp)
{
  const gtsam::Pose3 p3 = toPose3(pose);
  {
    std::lock_guard<std::mutex> lock(session_mtx_);
    if (worker_session_ != session_) return;  // a new session began while this scan was matched
    setMapPose(p3, stamp.seconds());
    // Only now: tracking lost must not end while the graph-sync wait or the matching still leaves the old pose.
    std::lock_guard<std::mutex> monitor_lock(monitor_mtx_);
    monitor_.scanUsed(node_->now().seconds(), stamp.seconds());
  }
  if (!odom_pub_->is_activated()) return;
  nav_msgs::msg::Odometry m;
  m.header.stamp = stamp;
  m.header.frame_id = map_frame_;
  m.child_frame_id = base_link_frame_;
  m.pose.pose.position.x = pose.x();
  m.pose.pose.position.y = pose.y();
  m.pose.pose.orientation.z = std::sin(0.5 * pose.theta());
  m.pose.pose.orientation.w = std::cos(0.5 * pose.theta());
  odom_pub_->publish(m);
}

void Scan2DFactor::writeEdges(const scan2d::ProcessResult & result, const scan2d::Scan & scan)
{
  if (!edges_csv_) {
    edges_csv_ = std::fopen(debug_edges_file_.c_str(), "w");
    if (edges_csv_)
      std::fprintf(edges_csv_, "id,time,x,y,theta,from,to,type,mx,my,mth,cxx,cxy,cyy,cxt,cyt,ctt,response\n");
  }
  if (edges_csv_) {
    std::fprintf(
      edges_csv_,
      "%d,%.6f,%.6f,%.6f,%.6f,-1,-1,-1,0,0,0,0,0,0,0,0,0,%.4f\n",
      result.id,
      scan.time,
      scan.pose.x(),
      scan.pose.y(),
      scan.pose.theta(),
      result.response);
    for (const auto & e : result.edges) {
      const auto & c = e.covariance;
      std::fprintf(
        edges_csv_,
        "%d,%.6f,0,0,0,%d,%d,%d,%.6f,%.6f,%.6f,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.4f\n",
        result.id,
        scan.time,
        e.from,
        e.to,
        static_cast<int>(e.type),
        e.measurement.x(),
        e.measurement.y(),
        e.measurement.theta(),
        c(0, 0),
        c(0, 1),
        c(1, 1),
        c(0, 2),
        c(1, 2),
        c(2, 2),
        e.response);
    }
    std::fflush(edges_csv_);
  }
}

void Scan2DFactor::writeLoopAttempts(const scan2d::ProcessResult & result, double time)
{
  if (!loops_csv_) {
    loops_csv_ = std::fopen(debug_loops_file_.c_str(), "w");
    if (!loops_csv_) return;
    std::fprintf(
      loops_csv_,
      "id,time,chain_front,chain_back,coarse_response,coarse_cxx,coarse_cxy,coarse_cyy,coarse_ctt,fine_response,"
      "fine_cxx,fine_cxy,fine_cyy,fine_ctt,outcome\n");
  }
  for (const auto & a : result.loop_attempts) {
    const char * outcome = "coarse_rejected";
    if (a.outcome == scan2d::LoopAttempt::Outcome::kFineRejected) outcome = "fine_rejected";
    if (a.outcome == scan2d::LoopAttempt::Outcome::kUnlinked) outcome = "unlinked";
    if (a.outcome == scan2d::LoopAttempt::Outcome::kLinked) outcome = "linked";
    const auto & c = a.coarse_covariance;
    const auto & f = a.fine_covariance;
    std::fprintf(
      loops_csv_,
      "%d,%.6f,%d,%d,%.4f,%.9g,%.9g,%.9g,%.9g,%.4f,%.9g,%.9g,%.9g,%.9g,%s\n",
      result.id,
      time,
      a.chain_front,
      a.chain_back,
      a.coarse_response,
      c(0, 0),
      c(0, 1),
      c(1, 1),
      c(2, 2),
      a.fine_response,
      f(0, 0),
      f(0, 1),
      f(1, 1),
      f(2, 2),
      outcome);
  }
  std::fflush(loops_csv_);
}

void Scan2DFactor::logStats(bool force)
{
  const rclcpp::Time now = node_->get_clock()->now();
  if (!force && last_log_time_.nanoseconds() != 0 && (now - last_log_time_).seconds() < kLogPeriodSec) return;
  last_log_time_ = now;
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] scans %zu, keyframes %zu, loop closures %zu, near-chain links %zu, no odometry %zu, dropped %zu, "
    "unlinked loop matches %zu, sequential fallbacks %zu, border re-searches %zu, last response %.2f, match %.1f "
    "ms (max %.1f), graph-sync timeouts %zu, odometry jumps %zu, non-finite odometry %zu, failed %zu",
    name_.c_str(),
    n_scans_.load(),
    n_keyframes_.load(),
    n_loops_.load(),
    n_near_links_.load(),
    n_no_odom_.load(),
    n_dropped_.load(),
    n_unlinked_loops_.load(),
    n_seq_fallbacks_.load(),
    n_seq_researches_.load(),
    last_response_.load(),
    last_ms_.load(),
    max_ms_.load(),
    n_sync_timeouts_.load(),
    n_odom_jumps_.load(),
    n_odom_non_finite_.load(),
    n_failed_.load());
}

}  // namespace eidos

PLUGINLIB_EXPORT_CLASS(eidos::Scan2DFactor, eidos::FactorPlugin)
