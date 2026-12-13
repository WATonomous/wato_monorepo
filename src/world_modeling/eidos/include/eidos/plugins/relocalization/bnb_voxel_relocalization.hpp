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

#pragma once

#include <gtsam/inference/Key.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <Eigen/Geometry>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/registration/registration_helper.hpp>

#include "eidos/plugins/base_relocalization_plugin.hpp"
#include "eidos/utils/bnb_search.hpp"
#include "eidos/utils/small_gicp_ros.hpp"
#include "eidos/utils/types.hpp"
#include "eidos/utils/voxel_pyramid.hpp"

namespace eidos
{

// GPS-free global relocalization by branch-and-bound voxel search against a prior map. Builds a
// multi-resolution voxel pyramid from the prior map's keyframe clouds, runs a best-first
// branch-and-bound search over 4-DOF (x, y, z, yaw) with a small roll/pitch grid around the IMU
// gravity estimate, then refines the top hypotheses with small_gicp GICP for a full 6-DOF pose.
// Build and search run on a background worker thread; tryRelocalize() never blocks the SLAM
// loop -- it only launches or polls the worker.
class BnbVoxelRelocalization : public RelocalizationPlugin
{
public:
  BnbVoxelRelocalization() = default;
  ~BnbVoxelRelocalization() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;

  // Never does heavy work itself: launches the worker thread on first call, then polls it.
  std::optional<RelocalizationResult> tryRelocalize(double timestamp) override;

  /// @brief Tracking began: stop a running search, free the pyramid and stop the per-scan work in the
  /// sensor callbacks. Does not block.
  void onRelocalizationEnd() override;

  /// @brief Relocalization (re)starts: drop an earlier lock and the scans received before, and re-arm what
  /// onRelocalizationEnd() stopped. Does not block: tryRelocalize() joins a search that is still stopping.
  /// `last_pose` is not used, the search is always global.
  void onRelocalizationBegin(const std::optional<gtsam::Pose3> & last_pose) override;

  /// @brief Stop the watchdog, the subscriptions and the worker.
  void onCleanup() override;

private:
  // Larger of num_threads_ (shared config cap) and the hardware thread count -- capping search
  // loops at a configured GICP thread count left half a 32-core box idle during search.
  int searchThreads() const;

  /// Body-frame height band. Always tested on the raw base_link z, before levelling, for the map clouds and
  /// for every query, so that both sides keep the same points.
  bool inHeightBand(double z) const
  {
    if (min_height_ > 0.0 && z < min_height_) return false;
    if (max_height_ > 0.0 && z > max_height_) return false;
    return true;
  }

  // One cached prior-map keyframe used for corridor roots and submap assembly.
  struct TrajectoryEntry
  {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    int cloud_index = -1;
    gtsam::Key key = 0;
    double yaw = 0.0;  // map-frame heading
  };

  // A branch-and-bound hypothesis paired with the roll/pitch offset that produced it.
  struct ScoredHypothesis
  {
    eidos::reloc::Hypothesis hyp;
    double dr = 0.0;
    double dp = 0.0;
  };

  // Best level-0 score (and argmax pose) for one root cell from the fine prefilter scan. Same
  // order/index as `roots_`.
  struct FineRootScore
  {
    int score = -1;  // -1 if unscored (e.g. stop_requested_ fired mid-scan).
    std::size_t idx = 0;
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    double yaw = 0.0;
  };

  void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  // Linear scan over the cached trajectory -- never MapManager::getKdTree(), which is non-const
  // and unsafe off the SLAM thread.
  std::shared_ptr<small_gicp::PointCloud> assembleSubmap(const Eigen::Vector3d & centre, double radius) const;

  // Re-runs branch-and-bound against the CURRENT scan, restricted to a corridor of roots within
  // reanchor_search_radius_ of `locked`, and refines with the same GICP gates the lock passed.
  // Needed because a search can take tens of seconds, during which the vehicle drives on and no
  // odometry is published while RELOCALIZING (both odometry producers gate on TRACKING) -- so the
  // prior map's own trajectory plus a fresh scan is what's available to correct the stale pose.
  // Returns true with out = locked if re-anchoring is disabled or the searched scan is younger than
  // reanchor_min_gap_, and false if the lock must be discarded. On success catchUp() also follows the scans
  // that arrived meanwhile. `stamp` is the stamp of the scan `out` describes.
  bool reanchorToCurrent(const gtsam::Pose3 & locked, gtsam::Pose3 & out, double & stamp);
  /// Moves the lock onto the newest scan: GICP at the lock first, else a search of the roots in reach.
  bool reanchorOnto(const gtsam::Pose3 & locked, gtsam::Pose3 & out, double & stamp);
  /// Accepts GICP of the newest scan started at the lock if it passes the polish checks, moved at most `reach`
  /// and scores about as well as the lock did. `gap` is the time (s) since the searched scan.
  bool reanchorAtLock(
    const gtsam::Pose3 & locked,
    const std::vector<Eigen::Vector3d> & query,
    const small_gicp::PointCloud & src,
    const small_gicp::RegistrationSetting & setting,
    double gap,
    double reach,
    double floor,
    std::chrono::steady_clock::time_point t_start,
    gtsam::Pose3 & out) const;
  /// Refines the best hypotheses on level 0, then ranks them and suppresses neighbours again.
  void refineHypotheses(std::vector<eidos::reloc::Hypothesis> & hyps, const std::vector<Eigen::Vector3d> & query) const;
  /// Follows the vehicle through the scans buffered since `stamp` with scan-to-map GICP from
  /// constant-velocity guesses, until the pose is within kCatchupLiveEdge of the newest scan. A step must
  /// pass checkPolishedPose() with bounds that grow with the hop. A failed scan is skipped;
  /// kCatchupMaxFailures in a row discard the lock. Advances `pose` and `stamp`.
  bool catchUp(const gtsam::Pose3 & locked, gtsam::Pose3 & pose, double & stamp);
  /// Waits at most `timeout_s` (steady clock) for a scan newer than `stamp`.
  bool waitForNewerScan(double stamp, double timeout_s);

  void workerMain();

  // Rasterizes prior-map keyframe clouds into the pyramid and builds corridor roots. Runs once.
  bool buildPyramid();

  // Tries the PCL-typed cloud retrieval, then the small_gicp-typed one, so either source works
  // regardless of the configured key's naming. Also raycasts free space when use_free_space_ is
  // set, in the same pass as occupancy insertion (VoxelPyramid::insertRay() isn't thread-safe, so
  // a second pass would double the iteration cost for nothing).
  bool insertKeyframeCloud(
    gtsam::Key key,
    const std::string & data_key,
    const Eigen::Isometry3d & world_t,
    const Eigen::Vector3d & sensor_offset_body);

  // Thread-safe insertKeyframeCloud() for buildPyramid()'s parallel path: rasterizes into a
  // caller-owned shard instead of the shared pyramid, and never raycasts free space (see
  // VoxelPyramid::insertIntoShard()). Safe to call concurrently across keyframes as long as each
  // thread owns its shard/out_of_range and no keyframe is shared between threads.
  bool insertKeyframeCloudShard(
    gtsam::Key key,
    const std::string & data_key,
    const Eigen::Isometry3d & world_t,
    eidos::reloc::VoxelSet & shard,
    std::size_t & out_of_range);

  void buildRoots();
  void publishDebugGrid();

  /// A prior-map keyframe of buildPyramid()'s snapshot: key, snapshot index, map-frame pose.
  struct PriorKeyframe
  {
    gtsam::Key key = 0;
    int index = -1;
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  };

  std::vector<PriorKeyframe> priorKeyframes() const;

  std::vector<ScoredHypothesis> searchPoses(const std::vector<Eigen::Vector3d> & query);

  // Builds a query from the nearest prior-map keyframe's own cloud, de-tilted/filtered/
  // downsampled exactly like the live path -- so the result is, by construction, exactly
  // registered to the map. Used by the debug_self_test_/debug_use_self_query_ diagnostics.
  bool buildSelfQuery(
    const Eigen::Vector3d & near_position,
    std::vector<Eigen::Vector3d> & query_out,
    Eigen::Vector3d & kf_translation_out,
    double & kf_yaw_out,
    int & kf_index_out);

  /// Roots to pass on to branchAndBound(), and the fine prefilter's best poses as extra hypotheses.
  struct PrefilterResult
  {
    std::vector<std::size_t> root_indices;  // into the `roots` passed in
    std::vector<ScoredHypothesis> candidates;  // empty in the coarse mode
  };

  // Cheaply ranks roots and keeps only the top root_prefilter_keep_ before branchAndBound() --
  // a heuristic shortcut (wrong survivors are still caught by the GICP/uniqueness gates
  // downstream), not a soundness-preserving filter. Two modes via prefilter_fine_: the original
  // coarse-level ranking (kept for A/B testing) saturates almost every root at the same ceiling
  // on this map and was the measured cause of a 281m mislocalization; the fine, heading-
  // constrained level-0 ranking (default) discriminates and is what scoreRootsFine() implements.
  // The fine mode supplies its candidates even when every root is kept.
  PrefilterResult prefilterRoots(
    const std::vector<Eigen::Vector3d> & rotated_query,
    double dr,
    double dp,
    const std::vector<eidos::reloc::RootCell> & roots,
    const std::vector<float> & headings);

  /// Roots to search and the heading each one's yaw window is centred on. INS heading: every root once, at
  /// that heading. Map-heading prior: one entry per (root, labelled heading). NaN = every yaw, for roots
  /// without a label or without any prior.
  void activeRoots(
    bool imu_heading, double imu_yaw, std::vector<eidos::reloc::RootCell> & roots, std::vector<float> & headings) const;

  // Scores every root's best (position, yaw) at level 0 within a heading-constrained local
  // search inside its cell. Shared verbatim by prefilterRoots() and the TRACE 9 diagnostic so
  // the two can never disagree on ranking.
  // `headings` is index-aligned with `roots`; NaN scans the full circle.
  std::vector<FineRootScore> scoreRootsFine(
    const std::vector<Eigen::Vector3d> & sub_query,
    const std::vector<eidos::reloc::RootCell> & roots,
    const std::vector<float> & headings) const;

  /// GICP on the best hypotheses and the acceptance checks. `query` is the levelled query the hypotheses were
  /// scored on, without roll/pitch offset.
  std::optional<RelocalizationResult> gicpPolish(
    const std::vector<ScoredHypothesis> & hypotheses, const std::vector<Eigen::Vector3d> & query);

  /// Result of checkPolishedPose().
  struct PolishCheck
  {
    bool ok = false;
    const char * why = "";
    double inlier_ratio = 0.0;
    double shift = 0.0;
    double dyaw_deg = 0.0;
    double post_normalized = 0.0;
    double other_normalized = 0.0;
  };

  /// Acceptance checks on a GICP pose: inlier ratio of the in-band, in-range points, distance from the
  /// hypothesis, and the pose's own level-0 score against min_match_score and, through the uniqueness gate,
  /// against the best other place. A negative `max_shift` / `max_yaw_deg` uses max_polish_shift /
  /// max_polish_yaw_deg.
  PolishCheck checkPolishedPose(
    const Eigen::Isometry3d & T,
    const eidos::reloc::Hypothesis & hyp,
    const std::vector<Eigen::Vector3d> & scored_query,
    const small_gicp::PointCloud & source,
    const small_gicp::KdTree<small_gicp::PointCloud> & target_tree,
    double best_other_normalized,
    bool has_other,
    double floor,
    double max_shift = -1.0,
    double max_yaw_deg = -1.0) const;

  /// Result of polishFromSeeds().
  struct SeededGicp
  {
    small_gicp::RegistrationResult result;
    int seed = 0;  // seed kept, 0 = the hypothesis itself
    int n_seeds = 0;
    int n_converged = 0;
    bool first_converged = false;  // the run from the hypothesis itself
    double first_error = 0.0;
    Eigen::Vector3d first_translation = Eigen::Vector3d::Zero();
  };

  SeededGicp polishFromSeeds(
    const small_gicp::PointCloud & submap,
    const small_gicp::KdTree<small_gicp::PointCloud> & submap_tree,
    const small_gicp::PointCloud & source,
    const eidos::reloc::Hypothesis & hyp,
    double roll,
    double pitch,
    const small_gicp::RegistrationSetting & setting,
    bool extra_seeds) const;
  /// Normalized level-0 score of a GICP pose on `scored_query`.
  double polishedScore(const Eigen::Isometry3d & T, const std::vector<Eigen::Vector3d> & scored_query) const;
  /// Best normalized score at the place of `hyp` over the admissible yaws at least 45 deg from its own; -1
  /// if there is none.
  double headingRival(const std::vector<Eigen::Vector3d> & scored_query, const eidos::reloc::Hypothesis & hyp) const;

  // Heading to centre the yaw window on, and its half-width (rad). Returns false when no
  // override applies and the caller should fall back to per-root map headings. Call it only through
  // resolveHeadingGate(), because the answer depends on the age of the last IMU sample.
  bool imuHeadingOverride(double & yaw, double & tol_rad) const;

  /// The heading gate used throughout one search.
  struct HeadingGate
  {
    bool imu = false;  // INS window; else the map-heading prior or none
    double imu_yaw = 0.0;  // map-frame centre of the INS window (rad)
    double imu_tol = 0.0;  // its half-width (rad)
  };

  /// Sets heading_gate_, once at the start of searchPoses() and of reanchorOnto().
  void resolveHeadingGate();
  void resolveImuYawToMap();

  /// eidos::reloc::uniquenessGate() with this plugin's thresholds. `floor` is the chance floor of the query
  /// the scores came from.
  eidos::reloc::UniquenessGate uniquenessGate(
    double best_normalized, double runner_up_normalized, bool has_runner_up, double floor) const;

  /// Mean normalized level-0 score of random poses near the mapped route: the score of "no match".
  double estimateChanceFloor(const std::vector<Eigen::Vector3d> & query) const;

  // Releases pyramid_'s memory and logs RSS before/after -- freeing the buffers doesn't by
  // itself guarantee the OS reclaims them, so the log is what makes "memory actually came back"
  // checkable instead of assumed. No-op when the pyramid is already empty.
  void releasePyramidMemory(const char * context);

  /// Clears the lock hand-off and the resolved INS anchor. Only while no worker runs.
  void resetHandOff();

  /// Forgets the newest scan and the catch-up buffer.
  void clearLatestScan();

  /// Frees everything a search holds, so a later attempt rebuilds it. Only on the worker thread or while no
  /// worker runs.
  void releaseSearchState(const char * context);

  /// Ends this relocalization: stops a running worker, which then frees the search state on exit, or frees it
  /// at once if none runs.
  void endRelocalization(const char * reason);

  /// Exit path of an attempt without a lock: frees the search state if relocalization has ended meanwhile and
  /// clears search_running_.
  void finishAttempt();

  /// Ends the relocalization if tryRelocalize() has not been polled for abandon_timeout_ seconds.
  void watchdogTick();

  // Subscriptions / publisher
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::OccupancyGrid>::SharedPtr debug_grid_pub_;

  // Buffered sensor data -- written by callbacks, read by the worker thread.
  small_gicp::PointCloud::Ptr latest_scan_;
  std::vector<Eigen::Vector3d> latest_query_;
  double latest_scan_stamp_ = 0.0;

  // Scans kept for catchUp() while a re-anchor runs, also under scan_lock_. At most one per
  // catchup_spacing_ s; when the buffer is full, every other scan is dropped and the spacing doubles.
  struct BufferedScan
  {
    double stamp = 0.0;
    small_gicp::PointCloud::Ptr cloud;
    std::vector<Eigen::Vector3d> query;
  };

  std::deque<BufferedScan> catchup_scans_;
  bool buffer_scans_ = false;
  double catchup_spacing_ = 0.0;
  std::mutex scan_lock_;

  // Scan the CURRENT search is bound to, latched once at search start (worker-owned, no lock
  // needed) -- the live buffers above keep advancing at sensor rate mid-search, and refining
  // hypotheses against a newer cloud would register the wrong data against the right guess.
  small_gicp::PointCloud::Ptr search_scan_;
  double search_scan_stamp_ = 0.0;

  double latest_imu_roll_ = 0.0;
  double latest_imu_pitch_ = 0.0;
  // Absolute body-frame heading from the IMU. Only meaningful when the unit fuses a
  // heading source (GNSS/INS, magnetometer); a bare gyro+accel IMU cannot observe it.
  double latest_imu_yaw_ = 0.0;
  std::chrono::steady_clock::time_point latest_imu_rx_time_{};  // receipt time
  mutable std::mutex imu_lock_;  // mutable: imuHeadingOverride() reads under lock from const context
  bool has_imu_ = false;

  std::atomic<bool> active_{false};

  Eigen::Isometry3d T_base_lidar_ = Eigen::Isometry3d::Identity();
  bool has_lidar_tf_ = false;
  Eigen::Matrix3d R_base_imu_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d R_base_heading_ = Eigen::Matrix3d::Identity();  // base_link <- imu_heading_frame_
  bool has_imu_tf_ = false;

  std::string base_link_frame_;
  std::string map_frame_;
  std::string lidar_frame_;
  std::string imu_frame_;
  std::string imu_heading_frame_;  // frame of the INS heading

  // Launch-or-poll protocol
  std::atomic<bool> search_running_{false};
  std::atomic<bool> result_ready_{false};
  std::atomic<bool> stop_requested_{false};
  std::thread worker_;
  std::optional<RelocalizationResult> result_;
  std::mutex result_mtx_;
  // Serialises launching and joining worker_ and the end-of-relocalization release between the SLAM
  // thread, the watchdog timer and the worker's exit path. Never held while joining a running worker.
  std::mutex worker_mtx_;
  std::atomic<bool> ended_{false};  // see endRelocalization()
  // Set by onRelocalizationEnd() only: the sensor callbacks then skip all per-scan work. The watchdog does
  // not set it, because a search re-armed by the next poll needs fresh scans.
  std::atomic<bool> relocalization_over_{false};
  std::atomic<int64_t> last_poll_ns_{0};  // steady_clock, 0 = never
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  double abandon_timeout_ = 5.0;  // s

  // Worker-owned state (touched only by the worker thread)
  eidos::reloc::VoxelPyramid pyramid_;
  bool pyramid_built_ = false;
  bool pyramid_failed_ = false;
  // MapManager::getKeyframeSnapshot() taken by buildPyramid(): poses6d_->points[i] is the pose of
  // map_keys_[i], which is a prior-map key if map_is_prior_[i]. Cloud indices refer to it.
  pcl::PointCloud<PoseType>::Ptr poses6d_;
  std::vector<gtsam::Key> map_keys_;
  std::vector<bool> map_is_prior_;
  uint64_t pyramid_generation_ = 0;  // MapManager::generation() of that snapshot
  std::vector<TrajectoryEntry> trajectory_;
  std::vector<eidos::reloc::RootCell> roots_;
  // Per root: clustered headings of the keyframes within one coarse cell, see labelRootHeadings(). Empty =
  // none that close, search every yaw.
  std::vector<std::vector<float>> root_heading_sets_;
  // Per xy column of roots_ (key packVoxel(ix, iy, 0)): ground heights, see columnGroundHeights().
  std::unordered_map<int64_t, std::vector<float>> root_column_heights_;

  // Chance floor of the latest main search's query, see estimateChanceFloor().
  double last_chance_floor_ = 0.0;
  // Post-GICP score of the last accepted lock, the reference of the lock-first check in reanchorOnto().
  double lock_score_ = 0.0;
  eidos::reloc::SearchStats last_search_stats_;  // totals of the latest searchPoses()
  bool build_free_space_this_run_ = false;  // Whether free-space raycast actually ran this build.
  eidos::reloc::ScoreMode active_score_mode_ = eidos::reloc::ScoreMode::DistanceField;  // Mode
    // actually built with (may differ from score_mode_
    // after an overflow fallback).

  // ---- Parameters ----
  std::string pointcloud_from_;
  bool prefer_downsampled_source_ = false;
  double min_voxel_size_ = 1.0;
  int num_levels_ = 4;

  // distance_field (default) vs occupancy (kept for A/B testing). Binary occupancy was measured
  // to carry almost no alignment signal on ring_road.map; the distance field's graded falloff
  // keeps the "near structure" distinction that binary containment throws away.
  eidos::reloc::ScoreMode score_mode_ = eidos::reloc::ScoreMode::DistanceField;
  double df_sigma_ = 1.0;
  int df_truncation_voxels_ = 2;
  std::size_t max_score_voxels_ = 40000000;
  double min_height_ = 0.6;
  double max_height_ = 6.0;
  std::size_t max_voxels_per_level_ = 8000000;
  int target_query_points_ = 400;
  double max_query_range_ = 40.0;
  // Set to LISO's limits, so that the scan is cut like the map's keyframe clouds.
  CloudRangeFilter range_filter_;
  std::vector<double> debug_probe_pose_;  // Optional [x,y,z,yaw_deg] diagnostic probe.

  // Diagnostic switches, all zero-cost/zero-behaviour-change when false and debug_probe_pose_
  // unset -- see each block's doc comment in the .cpp for procedure/rationale.
  bool debug_band_sweep_ = false;  // Height-band discrimination sweep.
  bool debug_res_sweep_ = false;  // Resolution/scoring-mode/min-observation sweep.
  bool debug_self_test_ = false;  // Scores a keyframe's own cloud at its own pose.
  bool debug_use_self_query_ = false;  // Runs a self-query through the full production path.

  double rp_search_range_ = 0.02;
  int rp_search_steps_ = 1;  // 1 = trust IMU gravity; each extra step multiplies search cost
  double search_corridor_ = 30.0;
  double z_margin_ = 5.0;
  double prune_slack_ = 0.8;
  int max_search_nodes_ = 200000;
  double nms_radius_ = 5.0;
  int root_prefilter_points_ = 128;
  int root_prefilter_keep_ = 256;

  bool prefilter_fine_ = true;  // false = old coarse prefilter (kept for A/B testing).
  // Only correct with an absolute IMU yaw and a map whose anchor holds the INS -> map offset.
  bool use_imu_heading_ = false;
  // Worker state: whether this attempt may use the INS window, and whether the last INS-gated attempt
  // failed. The next one then uses the map-heading prior.
  bool attempt_imu_heading_ = true;
  bool imu_attempt_failed_ = false;
  bool last_attempt_used_imu_ = false;
  HeadingGate heading_gate_;
  double imu_heading_tolerance_deg_ = 10.0;  // Window half-width when use_imu_heading_.
  double imu_yaw_to_map_ = 0.0;
  double imu_grid_convergence_ = 0.0;  // UTM grid convergence at the map origin (rad)
  bool has_imu_yaw_to_map_ = false;
  bool use_heading_prior_ = true;
  double heading_tolerance_deg_ = 30.0;
  bool allow_reverse_heading_ = true;  // Also scan the tolerance window around heading+180deg.
  double prefilter_xy_step_ = 2.0;
  double prefilter_z_step_ = 4.0;
  double prefilter_yaw_step_deg_ = 10.0;
  double min_match_score_ = 0.45;
  double min_score_ratio_ = 1.20;
  double min_score_margin_ = 0.06;
  int num_gicp_candidates_ = 5;
  double gicp_seed_step_ = 1.0;
  double min_inlier_ratio_ = 0.30;
  double acceptance_inlier_distance_ = 1.0;
  double max_polish_shift_ = 2.0;
  double max_polish_yaw_deg_ = 5.0;
  double scan_ds_resolution_ = 0.5;
  double submap_radius_ = 40.0;
  double submap_leaf_size_ = 0.4;
  double max_correspondence_distance_ = 2.0;
  int max_icp_iterations_ = 100;
  int num_threads_ = 16;
  int num_neighbors_ = 10;
  bool publish_debug_grid_ = true;
  std::string debug_grid_topic_;

  // ---- Trajectory re-anchor ----
  bool use_trajectory_reanchor_ = true;
  double reanchor_search_radius_ = 250.0;  // Must cover distance travelled during a search.
  int reanchor_max_nodes_ = 40000;
  double reanchor_min_gap_ = 0.5;
  double reanchor_warn_distance_ = 25.0;
  double reanchor_max_speed_mps_ = 30.0;  // Reject a re-anchor whose displacement implies a
    // speed above this (m/s) over the gap between the searched and fresh scans.

  // Root chunks per roll/pitch offset, as a multiple of the search thread count -- the search's
  // only parallelism is over (offset x chunk) tasks, so with one offset (the default) this sets
  // the task count directly; oversubscribing gives schedule(dynamic) something to balance since
  // chunk cost varies widely with how much structure each root's subtree holds.
  int search_task_multiplier_ = 4;
  // Root chunks (parallel tasks) per roll/pitch offset. Fixed, so the result does not depend on the host.
  int search_chunks_ = 64;

  // ---- Free-space channel (occupancy mode only; ignored under DistanceField) ----
  bool use_free_space_ = false;  // Off by default: didn't help on ring_road.map (the underlying
    // occupancy score wasn't discriminative there to begin with).
  int free_rays_per_keyframe_ = 2000;
  double free_max_range_ = 40.0;
  double free_end_margin_ = 1.0;
  bool free_clear_near_occupied_ = true;
  std::size_t max_free_voxels_ = 20000000;
  double free_ray_origin_height_ = 2.0;
  int hit_weight_ = 3;
};

}  // namespace eidos
