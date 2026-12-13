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
#include <cstdint>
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
#include "eidos_scan2d/input_checks.hpp"
#include "eidos_scan2d/scan_graph_2d.hpp"

namespace eidos
{

/**
 * @brief 2D lidar SLAM factor plugin that takes sensor_msgs/LaserScan directly.
 *
 * The slam_toolbox / Karto mapping front end (scan2d::ScanGraph2D) on top of the Eidos pose graph:
 *  - scans become keyframes (Eidos states) by odometric travel and time;
 *  - a keyframe's pose is predicted with the odometry and corrected by a correlative match against the recent
 *    keyframes;
 *  - links to the recent keyframes and nearby earlier passes, and loop closures, become planar BetweenFactor<Pose3>
 *    with the covariance of the match.
 *
 * The odometry (topic, or TF odom_frame -> base_link) is only the prediction, not a factor; add an OdometryFactor for
 * that. Matching runs on a worker thread; produceFactor() hands its keyframes to the SLAM loop.
 */
class Scan2DFactor : public FactorPlugin
{
public:
  Scan2DFactor() = default;
  ~Scan2DFactor() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;

  /// @brief Stop the worker and drop the subscriptions and publisher before the plugin is destroyed.
  void onCleanup() override;

  /// @brief Deliver the oldest pending keyframe as a new state with its scan-matching factors.
  StampedFactorResult produceFactor(gtsam::Key key, double timestamp) override;

  /// @brief Feed optimised keyframe poses back to the scan matcher.
  void onOptimizationComplete(const gtsam::Values & values, bool graph_corrected) override;

  void onTrackingBegin(const gtsam::Pose3 & pose) override;

  /// @brief Lost after tracking_lost.timeout seconds without scans, odometry or a used scan (scan2d::InputMonitor).
  std::optional<std::string> trackingLost() const override;

  /// @brief Always true: every keyframe becomes a state.
  bool createsStates() const override;

  /// @brief Fails the activation when a prior map is loaded: the plugin cannot relocalize in or extend it.
  std::vector<std::string> checkConfiguration(bool prior_map_loaded) const override;

private:
  struct Keyframe
  {
    int id = -1;
    double time = 0.0;
    gtsam::Pose2 pose;
    std::vector<scan2d::Edge> edges;
    int loop_closures = 0;
    pcl::PointCloud<PointType>::Ptr cloud;
    std::uint64_t session = 0;  ///< tracking session the keyframe was matched in
  };

  /// Declare the matcher's and mapper's parameters. Throws if a value that must be positive is not.
  void declareGraphParameters();
  /// Replace an unknown robust kernel name by "none", with a WARN.
  void checkKernelName(const char * param, std::string & kernel) const;
  /// Report at which speeds keyframes are close enough together for loop chains; sets max_loop_spacing_.
  void checkLoopChainSpacing();
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void workerLoop();
  void processScan(const sensor_msgs::msg::LaserScan & msg);
  /// @return False (scan skipped) if the stamp is not newer than the newest used one or time went back.
  bool stampUsable(double t);
  /// Readings -> points in the planar sensor frame. `used` gets the index of the reading behind each point.
  /// @return nullptr (scan skipped) if too few readings are usable.
  std::shared_ptr<scan2d::Scan> convertScan(
    const sensor_msgs::msg::LaserScan & msg, const gtsam::Pose2 & odom, std::vector<std::size_t> & used);
  /// The used readings as a flat cloud in the base frame, for the map.
  pcl::PointCloud<PointType>::Ptr baseCloud(
    const sensor_msgs::msg::LaserScan & msg, const std::vector<std::size_t> & used) const;
  /// Wait (at most graph_sync_timeout) until the newest keyframe has come back optimised, and apply the poses.
  void waitForOptimizedPoses();
  /// WARN while keyframes are too far apart for loop chains.
  void checkKeyframeSpacing();
  /// @return True (with a WARN) if the scan stamps went back and the scan at t cannot be used (yet).
  bool timeWentBack(double t);
  /// Look up base <- laser and create the scan graph. @return False while the TF is missing.
  bool resolveExtrinsic(const sensor_msgs::msg::LaserScan & msg);
  /// Odometry at time t, waiting up to transform_timeout for it. Worker thread.
  std::optional<gtsam::Pose2> odometryAt(double t);
  /// Count and WARN about a dropped or rebased odometry sample. Caller holds odom_mtx_.
  void reportOdometry(scan2d::OdometryContinuity::Event event);
  /// Tell the tracking monitor that a scan was not used; `reason` must be a string literal.
  void scanSkipped(const char * reason);
  /// Noise of a link: the edge's planar covariance, planar_sigma on z, roll and pitch, and the robust kernel.
  gtsam::SharedNoiseModel noiseFor(const scan2d::Edge & e) const;
  void publishPose(const gtsam::Pose2 & pose, const rclcpp::Time & stamp);
  void logStats(bool force);
  /// Append the keyframe and its edges to debug_edges_file (worker thread).
  void writeEdges(const scan2d::ProcessResult & result, const scan2d::Scan & scan);
  /// Append the scan's loop-closure attempts to debug_loops_file (worker thread).
  void writeLoopAttempts(const scan2d::ProcessResult & result, double time);
  /// Apply optimised poses that arrived since the last call.
  void applyPendingPoses();
  /// Drop everything of the previous SLAM session (scan graph, id -> key map, queues). Worker must be stopped.
  void resetSession();
  /// Drop the worker-owned scan graph and its bookkeeping. Worker thread, or worker stopped.
  void resetScanGraph();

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
  std::string robust_kernel_ = "none";  ///< on sequential, running-buffer and near-chain links
  double robust_k_ = 1.0;
  std::string loop_robust_kernel_ = "huber";  ///< on loop-closure links (slam_toolbox: none)
  double loop_robust_k_ = 2.0;
  int max_queue_ = 400;
  double graph_sync_timeout_ = 0.5;  ///< wait this long for the last keyframe's optimised pose before matching
  std::string debug_edges_file_ = "";  ///< if set, every edge is appended to this CSV (analysis)
  std::string debug_loops_file_ = "";  ///< if set, every loop-closure attempt is appended to this CSV (analysis)
  scan2d::GraphConfig graph_cfg_;

  // ---- Scan queue (callback -> worker) ----
  std::mutex queue_mtx_;
  std::condition_variable queue_cv_;
  std::deque<sensor_msgs::msg::LaserScan::SharedPtr> queue_;
  std::thread worker_;
  std::atomic<bool> running_{false};
  std::atomic<bool> active_{false};

  // ---- Odometry (samples: topic mode only) ----
  std::mutex odom_mtx_;
  std::deque<std::pair<double, gtsam::Pose2>> odom_samples_;
  scan2d::OdometryContinuity odom_continuity_;  ///< guarded by odom_mtx_
  /// Newest odometry stamp before its stamps went back; unset once a newer scan was placed. Guarded by odom_mtx_.
  std::optional<double> odom_back_from_;
  std::optional<double> odom_jump_after_back_;  ///< stamp of the first jump since then; guarded by odom_mtx_

  // ---- Tracking health (trackingLost) ----
  mutable std::mutex monitor_mtx_;
  mutable scan2d::InputMonitor monitor_;  ///< guarded by monitor_mtx_

  // ---- Worker-owned mapping state ----
  std::unique_ptr<scan2d::ScanGraph2D> graph_;
  std::optional<gtsam::Pose3> T_base_laser_;
  gtsam::Pose2 base_to_sensor_;
  std::string scan_frame_;  ///< laser frame the extrinsic was resolved for
  std::optional<double> newest_scan_time_;  ///< newest stamp of a scan used in this session
  bool scan_time_back_ = false;  ///< the scan stamps went back, and no scan was used since
  bool late_scan_ = false;  ///< the last scan was > 1 s behind the newest used one: late, or a step back began

  // ---- Session start (SLAM thread -> worker) ----
  std::mutex session_mtx_;
  std::optional<gtsam::Pose2> initial_pose_;  ///< set by onTrackingBegin; unset until this session tracks
  bool prior_map_session_ = false;  ///< a prior map was loaded when tracking began: create no states
  std::uint64_t session_ = 0;  ///< tracking sessions begun (onTrackingBegin); guarded by session_mtx_
  std::uint64_t worker_session_ = 0;  ///< worker-owned: session the scan graph belongs to

  // ---- Optimised poses (SLAM thread -> worker) ----
  std::mutex poses_mtx_;
  std::optional<std::unordered_map<int, gtsam::Pose2>> pending_poses_;
  int last_emitted_id_ = -1;  ///< worker-owned: newest keyframe id handed to the SLAM thread
  int last_optimized_id_ = -1;  ///< worker-owned: newest keyframe id whose optimised pose was applied
  scan2d::KeyframeSpacingMeter keyframe_meter_;  ///< worker-owned: keyframe spacing and speed (spacing WARN)
  double max_loop_spacing_ = 0.0;  ///< keyframe spacing above which no loop chain fits (0 = no limit)
  std::string loop_spacing_advice_;  ///< what to change when the keyframe spacing exceeds max_loop_spacing_

  // ---- Keyframes (worker -> SLAM thread) and id <-> key map ----
  std::mutex out_mtx_;
  std::deque<Keyframe> out_queue_;
  std::unordered_map<int, gtsam::Key> keys_;
  std::uint64_t out_session_ = 0;  ///< session whose keyframes produceFactor() accepts; guarded by out_mtx_
  std::FILE * edges_csv_ = nullptr;
  std::FILE * loops_csv_ = nullptr;  ///< worker-owned

  // ---- Stats ----
  std::atomic<std::size_t> n_scans_{0}, n_keyframes_{0}, n_loops_{0}, n_near_links_{0}, n_dropped_{0}, n_no_odom_{0},
    n_sync_timeouts_{0}, n_unlinked_loops_{0}, n_seq_fallbacks_{0}, n_seq_researches_{0}, n_odom_jumps_{0},
    n_odom_non_finite_{0};
  std::atomic<double> last_response_{0.0}, last_ms_{0.0}, max_ms_{0.0};
  rclcpp::Time last_log_time_{0, 0, RCL_ROS_TIME};
};

}  // namespace eidos
