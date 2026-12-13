// Copyright (c) 2025-present WATonomous. All rights reserved.
//
// This file is part of eidos_scan2d.
//
// eidos_scan2d is free software: you can redistribute it and/or modify it under the terms of the GNU Lesser General
// Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option)
// any later version.
//
// eidos_scan2d is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied
// warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License for more
// details.
//
// You should have received a copy of the GNU Lesser General Public License along with eidos_scan2d (COPYING.LESSER).
// If not, see <https://www.gnu.org/licenses/>.

#include "eidos_scan2d/scan2d_factor.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <pcl/point_cloud.h>
#include <tf2/exceptions.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

#include "eidos/map/map_manager.hpp"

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

}  // namespace

Scan2DFactor::~Scan2DFactor()
{
  running_ = false;
  queue_cv_.notify_all();
  if (worker_.joinable()) worker_.join();
  if (edges_csv_) std::fclose(edges_csv_);
}

// ==========================================================================
// Lifecycle
// ==========================================================================

void Scan2DFactor::onInitialize()
{
  const std::string p = name_ + ".";
  auto & g = graph_cfg_;
  auto & s = g.sequential;
  auto & l = g.loop;

  scan_topic_ = node_->declare_parameter(p + "scan_topic", scan_topic_);
  odom_topic_ = node_->declare_parameter(p + "odom_topic", odom_topic_);
  odom_frame_ = node_->declare_parameter(p + "odom_frame", odom_frame_);
  laser_frame_ = node_->declare_parameter(p + "laser_frame", laser_frame_);
  max_laser_range_ = node_->declare_parameter(p + "max_laser_range", max_laser_range_);
  transform_timeout_ = node_->declare_parameter(p + "transform_timeout", transform_timeout_);
  planar_sigma_ = node_->declare_parameter(p + "planar_sigma", planar_sigma_);
  robust_kernel_ = node_->declare_parameter(p + "robust_kernel", robust_kernel_);
  robust_k_ = node_->declare_parameter(p + "robust_k", robust_k_);
  max_queue_ = node_->declare_parameter(p + "max_queue", max_queue_);
  debug_edges_file_ = node_->declare_parameter(p + "debug_edges_file", debug_edges_file_);
  graph_sync_timeout_ = node_->declare_parameter(p + "graph_sync_timeout", graph_sync_timeout_);

  g.minimum_time_interval = node_->declare_parameter(p + "minimum_time_interval", g.minimum_time_interval);
  g.minimum_travel_distance = node_->declare_parameter(p + "minimum_travel_distance", g.minimum_travel_distance);
  g.minimum_travel_heading = node_->declare_parameter(p + "minimum_travel_heading", g.minimum_travel_heading);
  g.scan_buffer_size = node_->declare_parameter(p + "scan_buffer_size", g.scan_buffer_size);
  g.scan_buffer_maximum_scan_distance =
    node_->declare_parameter(p + "scan_buffer_maximum_scan_distance", g.scan_buffer_maximum_scan_distance);
  g.link_match_minimum_response_fine =
    node_->declare_parameter(p + "link_match_minimum_response_fine", g.link_match_minimum_response_fine);
  g.link_scan_maximum_distance =
    node_->declare_parameter(p + "link_scan_maximum_distance", g.link_scan_maximum_distance);
  g.do_loop_closing = node_->declare_parameter(p + "do_loop_closing", g.do_loop_closing);
  g.loop_search_maximum_distance =
    node_->declare_parameter(p + "loop_search_maximum_distance", g.loop_search_maximum_distance);
  g.loop_match_minimum_chain_size =
    node_->declare_parameter(p + "loop_match_minimum_chain_size", g.loop_match_minimum_chain_size);
  g.loop_match_maximum_variance_coarse =
    node_->declare_parameter(p + "loop_match_maximum_variance_coarse", g.loop_match_maximum_variance_coarse);
  g.loop_match_minimum_response_coarse =
    node_->declare_parameter(p + "loop_match_minimum_response_coarse", g.loop_match_minimum_response_coarse);
  g.loop_match_minimum_response_fine =
    node_->declare_parameter(p + "loop_match_minimum_response_fine", g.loop_match_minimum_response_fine);
  g.use_scan_barycenter = node_->declare_parameter(p + "use_scan_barycenter", g.use_scan_barycenter);
  g.loop_by_sensor_position = node_->declare_parameter(p + "loop_by_sensor_position", g.loop_by_sensor_position);

  s.search_space_dimension = node_->declare_parameter(p + "correlation_search_space_dimension", 0.5);
  s.search_space_resolution = node_->declare_parameter(p + "correlation_search_space_resolution", 0.01);
  s.smear_deviation = node_->declare_parameter(p + "correlation_search_space_smear_deviation", 0.1);
  l.search_space_dimension = node_->declare_parameter(p + "loop_search_space_dimension", 8.0);
  l.search_space_resolution = node_->declare_parameter(p + "loop_search_space_resolution", 0.05);
  l.smear_deviation = node_->declare_parameter(p + "loop_search_space_smear_deviation", 0.03);
  s.distance_variance_penalty = node_->declare_parameter(p + "distance_variance_penalty", 0.5);
  s.angle_variance_penalty = node_->declare_parameter(p + "angle_variance_penalty", 1.0);
  s.fine_search_angle_offset = node_->declare_parameter(p + "fine_search_angle_offset", 0.00349);
  s.coarse_search_angle_offset = node_->declare_parameter(p + "coarse_search_angle_offset", 0.349);
  s.coarse_angle_resolution = node_->declare_parameter(p + "coarse_angle_resolution", 0.0349);
  s.minimum_angle_penalty = node_->declare_parameter(p + "minimum_angle_penalty", 0.9);
  s.minimum_distance_penalty = node_->declare_parameter(p + "minimum_distance_penalty", 0.5);
  s.use_response_expansion = node_->declare_parameter(p + "use_response_expansion", true);
  // The loop matcher shares the penalty / angle settings (it never penalises anyway).
  l.distance_variance_penalty = s.distance_variance_penalty;
  l.angle_variance_penalty = s.angle_variance_penalty;
  l.fine_search_angle_offset = s.fine_search_angle_offset;
  l.coarse_search_angle_offset = s.coarse_search_angle_offset;
  l.coarse_angle_resolution = s.coarse_angle_resolution;
  l.minimum_angle_penalty = s.minimum_angle_penalty;
  l.minimum_distance_penalty = s.minimum_distance_penalty;
  l.use_response_expansion = s.use_response_expansion;

  node_->get_parameter("frames.base_link", base_link_frame_);
  node_->get_parameter("frames.map", map_frame_);

  if (robust_kernel_ != "none" && robust_kernel_ != "huber" && robust_kernel_ != "cauchy") {
    RCLCPP_WARN(
      node_->get_logger(), "[%s] unknown robust_kernel '%s'; using none", name_.c_str(), robust_kernel_.c_str());
    robust_kernel_ = "none";
  }
  if (odom_topic_.empty() && odom_frame_.empty()) {
    RCLCPP_ERROR(
      node_->get_logger(), "[%s] needs odometry for the scan prediction: set odom_topic or odom_frame", name_.c_str());
  }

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
    "[%s] initialized (2D scan matcher, scan=%s, odometry=%s, travel %.2f m / %.2f rad, buffer %d / %.1f m, "
    "loop closing %s)",
    name_.c_str(),
    scan_topic_.c_str(),
    odom_topic_.empty() ? ("TF " + odom_frame_).c_str() : odom_topic_.c_str(),
    g.minimum_travel_distance,
    g.minimum_travel_heading,
    g.scan_buffer_size,
    g.scan_buffer_maximum_scan_distance,
    g.do_loop_closing ? "on" : "off");
}

void Scan2DFactor::activate()
{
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
  odom_pub_->on_deactivate();
  logStats(true);
  RCLCPP_INFO(node_->get_logger(), "[%s] deactivated", name_.c_str());
}

void Scan2DFactor::onTrackingBegin(const gtsam::Pose3 & pose)
{
  initial_pose_ = toPose2(pose);
}

// ==========================================================================
// Input
// ==========================================================================

void Scan2DFactor::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  if (!active_) return;
  ++n_scans_;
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
  if (!odom_samples_.empty() && t <= odom_samples_.back().first) {
    if (odom_samples_.back().first - t > 1.0)
      odom_samples_.clear();  // time jumped backwards
    else
      return;
  }
  odom_samples_.emplace_back(t, toPose2(msg->pose.pose));
  while (odom_samples_.size() > 2 && odom_samples_.back().first - odom_samples_.front().first > kOdomBufferSec) {
    odom_samples_.pop_front();
  }
}

std::optional<gtsam::Pose2> Scan2DFactor::odometryAt(double t, const rclcpp::Time & stamp)
{
  if (odom_topic_.empty()) {
    try {
      const auto tf =
        tf_->lookupTransform(odom_frame_, base_link_frame_, stamp, rclcpp::Duration::from_seconds(transform_timeout_));
      geometry_msgs::msg::Pose p;
      p.position.x = tf.transform.translation.x;
      p.position.y = tf.transform.translation.y;
      p.orientation = tf.transform.rotation;
      return toPose2(p);
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }
  // Topic mode: wait (bounded) until the odometry covers the scan time, then interpolate.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(transform_timeout_);
  while (running_) {
    {
      std::lock_guard<std::mutex> lock(odom_mtx_);
      if (!odom_samples_.empty() && odom_samples_.front().first <= t && odom_samples_.back().first >= t) {
        auto it = std::lower_bound(
          odom_samples_.begin(), odom_samples_.end(), t, [](const auto & a, double v) { return a.first < v; });
        if (it == odom_samples_.begin()) return it->second;
        const auto & b = *it;
        const auto & a = *(it - 1);
        const double s = (b.first > a.first) ? (t - a.first) / (b.first - a.first) : 0.0;
        return interpolate(a.second, b.second, s);
      }
      if (!odom_samples_.empty() && t < odom_samples_.front().first) return std::nullopt;
    }
    if (std::chrono::steady_clock::now() > deadline) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  std::lock_guard<std::mutex> lock(odom_mtx_);
  if (!odom_samples_.empty() && t - odom_samples_.back().first < transform_timeout_) return odom_samples_.back().second;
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
  laser_flipped_ = R(2, 2) < 0.0;  // mounted upside down: readings run clockwise in the base frame

  auto cfg = graph_cfg_;
  const double range = std::min(max_laser_range_, static_cast<double>(msg.range_max));
  cfg.sequential.range_threshold = range;
  cfg.loop.range_threshold = range;
  graph_ = std::make_unique<scan2d::ScanGraph2D>(cfg, base_to_sensor_);
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] %s <- %s: (%.3f, %.3f, %.1f deg)%s, range threshold %.1f m",
    name_.c_str(),
    base_link_frame_.c_str(),
    frame.c_str(),
    base_to_sensor_.x(),
    base_to_sensor_.y(),
    base_to_sensor_.theta() * 180.0 / M_PI,
    laser_flipped_ ? " upside down" : "",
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
    processScan(*msg);
    logStats(false);
  }
}

void Scan2DFactor::processScan(const sensor_msgs::msg::LaserScan & msg)
{
  const auto t0 = std::chrono::steady_clock::now();
  if (!graph_ && !resolveExtrinsic(msg)) return;

  const double t = toSec(msg.header.stamp);
  const auto odom = odometryAt(t, rclcpp::Time(msg.header.stamp));
  if (!odom) {
    ++n_no_odom_;
    return;
  }

  // Readings -> points in the planar sensor frame (and the base frame, for the stored cloud).
  auto scan = std::make_shared<scan2d::Scan>();
  scan->time = t;
  scan->odom_pose = *odom;
  auto cloud = std::make_shared<pcl::PointCloud<PointType>>();
  const double threshold = std::min(max_laser_range_, static_cast<double>(msg.range_max));
  scan->points.reserve(msg.ranges.size());
  cloud->reserve(msg.ranges.size());
  for (std::size_t i = 0; i < msg.ranges.size(); ++i) {
    const double r = msg.ranges[i];
    if (!std::isfinite(r) || r < msg.range_min || r > threshold) continue;
    const double a = msg.angle_min + static_cast<double>(i) * msg.angle_increment;
    const gtsam::Point3 pb = T_base_laser_->transformFrom(gtsam::Point3(r * std::cos(a), r * std::sin(a), 0.0));
    scan->points.push_back(base_to_sensor_.transformTo(gtsam::Point2(pb.x(), pb.y())));
    PointType q;
    q.x = static_cast<float>(pb.x());
    q.y = static_cast<float>(pb.y());
    q.z = 0.0f;
    q.intensity = i < msg.intensities.size() ? msg.intensities[i] : 0.0f;
    cloud->push_back(q);
  }
  if (laser_flipped_) std::reverse(scan->points.begin(), scan->points.end());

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

  const auto result = graph_->process(scan, initial_pose_);
  if (!result) {
    if (const auto pred = graph_->predict(*odom)) publishPose(*pred, msg.header.stamp);
    return;
  }

  if (!debug_edges_file_.empty()) {
    if (!edges_csv_) {
      edges_csv_ = std::fopen(debug_edges_file_.c_str(), "w");
      if (edges_csv_)
        std::fprintf(edges_csv_, "id,time,x,y,theta,from,to,type,mx,my,mth,cxx,cxy,cyy,cxt,cyt,ctt,response\n");
    }
    if (edges_csv_) {
      std::fprintf(
        edges_csv_,
        "%d,%.6f,%.6f,%.6f,%.6f,-1,-1,-1,0,0,0,0,0,0,0,0,0,%.4f\n",
        result->id,
        t,
        scan->pose.x(),
        scan->pose.y(),
        scan->pose.theta(),
        result->response);
      for (const auto & e : result->edges) {
        const auto & c = e.covariance;
        std::fprintf(
          edges_csv_,
          "%d,%.6f,0,0,0,%d,%d,%d,%.6f,%.6f,%.6f,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.4f\n",
          result->id,
          t,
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

  Keyframe kf;
  kf.id = result->id;
  kf.time = t;
  kf.pose = scan->pose;
  kf.edges = result->edges;
  kf.loop_closures = result->loop_closures;
  kf.cloud = cloud;
  {
    std::lock_guard<std::mutex> lock(out_mtx_);
    out_queue_.push_back(std::move(kf));
  }
  last_emitted_id_ = result->id;
  ++n_keyframes_;
  n_loops_ += result->loop_closures;
  n_near_links_ += result->near_chain_links;
  n_unlinked_loops_ += result->unlinked_loop_matches;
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
  publishPose(scan->pose, msg.header.stamp);

  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  last_ms_ = ms;
  if (ms > max_ms_) max_ms_ = ms;
}

int Scan2DFactor::applyPendingPoses()
{
  std::optional<std::unordered_map<int, gtsam::Pose2>> poses;
  {
    std::lock_guard<std::mutex> lock(poses_mtx_);
    poses.swap(pending_poses_);
  }
  if (!poses || poses->empty()) return -1;
  graph_->applyPoses(*poses);
  int newest = -1;
  for (const auto & kv : *poses) newest = std::max(newest, kv.first);
  last_optimized_id_ = std::max(last_optimized_id_, newest);
  return newest;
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
  const Eigen::Matrix3d C = J * e.covariance * J.transpose();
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
  gtsam::SharedNoiseModel model = gtsam::noiseModel::Gaussian::Covariance(S);
  if (robust_kernel_ == "huber") {
    model = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(robust_k_), model);
  } else if (robust_kernel_ == "cauchy") {
    model = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(robust_k_), model);
  }
  return model;
}

StampedFactorResult Scan2DFactor::produceFactor(gtsam::Key key, double /*timestamp*/)
{
  StampedFactorResult result;
  if (state_->load() != SlamState::TRACKING) return result;

  Keyframe kf;
  {
    std::lock_guard<std::mutex> lock(out_mtx_);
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
  setMapPose(p3);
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

void Scan2DFactor::logStats(bool force)
{
  const rclcpp::Time now = node_->get_clock()->now();
  if (!force && last_log_time_.nanoseconds() != 0 && (now - last_log_time_).seconds() < kLogPeriodSec) return;
  last_log_time_ = now;
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] scans %zu, keyframes %zu, loop closures %zu, near-chain links %zu, no odometry %zu, dropped %zu, "
    "unlinked loop matches %zu, last response %.2f, match %.1f ms (max %.1f), graph-sync timeouts %zu",
    name_.c_str(),
    n_scans_.load(),
    n_keyframes_.load(),
    n_loops_.load(),
    n_near_links_.load(),
    n_no_odom_.load(),
    n_dropped_.load(),
    n_unlinked_loops_.load(),
    last_response_.load(),
    last_ms_.load(),
    max_ms_.load(),
    n_sync_timeouts_.load());
}

}  // namespace eidos

PLUGINLIB_EXPORT_CLASS(eidos::Scan2DFactor, eidos::FactorPlugin)
