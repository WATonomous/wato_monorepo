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

#pragma once

#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>

#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "eidos/plugins/base_factor_plugin.hpp"
#include "eidos/utils/types.hpp"
#include "eidos_scan2d/scan_graph_2d.hpp"

namespace eidos
{

/**
 * @brief 2D lidar SLAM factor plugin that takes sensor_msgs/LaserScan directly.
 *
 * Reimplements the slam_toolbox / Karto 2D mapping front end on top of the Eidos pose graph:
 *  - a scan becomes a keyframe (Eidos state) after the odometry moved minimum_travel_distance
 *    (or minimum_travel_heading);
 *  - its pose is predicted from the previous keyframe plus the odometry motion and corrected by a
 *    brute-force correlative match against a running buffer of recent keyframes;
 *  - links to the previous keyframe, the running buffer and nearby earlier passes ("near chains")
 *    and loop closures (wide coarse search against chains of earlier keyframes that are near in
 *    space but not connected in the graph) become planar BetweenFactor<Pose3> whose noise is the
 *    matcher's response-surface covariance.
 *
 * The odometry (nav_msgs/Odometry topic, or TF odom_frame -> base_link) is only used as the
 * prediction, exactly as in slam_toolbox; it is not a factor.
 * Matching runs on a worker thread; keyframes are handed to the SLAM loop in produceFactor().
 */
class Scan2DFactor : public FactorPlugin
{
public:
  Scan2DFactor() = default;
  ~Scan2DFactor() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;

  /// @brief Deliver the oldest pending keyframe as a new state with its scan-matching factors.
  StampedFactorResult produceFactor(gtsam::Key key, double timestamp) override;

  /// @brief Feed optimised keyframe poses back to the scan matcher.
  void onOptimizationComplete(const gtsam::Values & values, bool graph_corrected) override;

  void onTrackingBegin(const gtsam::Pose3 & pose) override;

private:
  struct Keyframe
  {
    int id = -1;
    double time = 0.0;
    gtsam::Pose2 pose;
    std::vector<scan2d::Edge> edges;
    int loop_closures = 0;
    pcl::PointCloud<PointType>::Ptr cloud;
  };

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void workerLoop();
  void processScan(const sensor_msgs::msg::LaserScan & msg);
  bool resolveExtrinsic(const sensor_msgs::msg::LaserScan & msg);
  std::optional<gtsam::Pose2> odometryAt(double t, const rclcpp::Time & stamp);
  gtsam::SharedNoiseModel noiseFor(const scan2d::Edge & e) const;
  void publishPose(const gtsam::Pose2 & pose, const rclcpp::Time & stamp);
  void logStats(bool force);
  /// Apply optimised poses that arrived since the last call. @return newest id in them, or -1.
  int applyPendingPoses();

  // ---- ROS ----
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  // ---- Parameters ----
  std::string scan_topic_ = "/scan";
  std::string odom_topic_ = "";
  std::string odom_frame_ = "odom";
  std::string laser_frame_ = "";
  std::string base_link_frame_ = "base_link";
  std::string map_frame_ = "map";
  double max_laser_range_ = 20.0;
  double transform_timeout_ = 0.2;
  double planar_sigma_ = 1e-3;
  std::string robust_kernel_ = "none";
  double robust_k_ = 1.0;
  int max_queue_ = 400;
  double graph_sync_timeout_ = 0.5;  ///< wait this long for the last keyframe's optimised pose before matching
  std::string debug_edges_file_ = "";  ///< if set, every edge is appended to this CSV (analysis)
  scan2d::GraphConfig graph_cfg_;

  // ---- Scan queue (callback -> worker) ----
  std::mutex queue_mtx_;
  std::condition_variable queue_cv_;
  std::deque<sensor_msgs::msg::LaserScan::SharedPtr> queue_;
  std::thread worker_;
  std::atomic<bool> running_{false};
  std::atomic<bool> active_{false};

  // ---- Odometry samples (topic mode) ----
  std::mutex odom_mtx_;
  std::deque<std::pair<double, gtsam::Pose2>> odom_samples_;

  // ---- Worker-owned mapping state ----
  std::unique_ptr<scan2d::ScanGraph2D> graph_;
  std::optional<gtsam::Pose3> T_base_laser_;
  gtsam::Pose2 base_to_sensor_;
  bool laser_flipped_ = false;
  gtsam::Pose2 initial_pose_;

  // ---- Optimised poses (SLAM thread -> worker) ----
  std::mutex poses_mtx_;
  std::optional<std::unordered_map<int, gtsam::Pose2>> pending_poses_;
  int last_emitted_id_ = -1;  ///< worker-owned: newest keyframe id handed to the SLAM thread
  int last_optimized_id_ = -1;  ///< worker-owned: newest keyframe id whose optimised pose was applied

  // ---- Keyframes (worker -> SLAM thread) and id <-> key map ----
  std::mutex out_mtx_;
  std::deque<Keyframe> out_queue_;
  std::unordered_map<int, gtsam::Key> keys_;
  std::FILE * edges_csv_ = nullptr;

  // ---- Stats ----
  std::atomic<std::size_t> n_scans_{0}, n_keyframes_{0}, n_loops_{0}, n_near_links_{0}, n_dropped_{0}, n_no_odom_{0},
    n_sync_timeouts_{0}, n_unlinked_loops_{0};
  std::atomic<double> last_response_{0.0}, last_ms_{0.0}, max_ms_{0.0};
  rclcpp::Time last_log_time_{0, 0, RCL_ROS_TIME};
};

}  // namespace eidos
