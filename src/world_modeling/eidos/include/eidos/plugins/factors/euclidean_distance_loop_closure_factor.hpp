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

#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/points/point_cloud.hpp>

#include "eidos/plugins/base_factor_plugin.hpp"
#include "eidos/plugins/factors/loop_closure_utils.hpp"
#include "eidos/utils/types.hpp"

namespace eidos
{

/**
 * @brief Loop closure via euclidean-distance candidate search + GICP.
 *
 * - Search (SLAM thread, onOptimizationComplete): every keyframe latched in this tick is tested against
 *   the keyframes of the current graph. A hit becomes a job that holds the keys, poses and initial guess,
 *   all from the same optimised values.
 * - Registration (worker thread, FIFO): the worker reads the clouds from MapManager, because evicted
 *   clouds come from disk and must not stall the SLAM tick. With `deterministic` jobs run inline instead.
 * - Delivery (SLAM thread, produceFactor): accepted closures are returned as standalone BetweenFactors.
 *
 * The target is assembled in the body frame of the candidate keyframe and GICP starts from the relative
 * pose in the graph; from an identity guess it would not converge after a large rotation.
 *
 * 3D clouds are registered against the merged target submap. Flat 2D-scan clouds use scan-pair
 * verification: the source is registered against every target keyframe alone (see loop_closure_utils.hpp).
 *
 * Jobs and results belong to one tracking session and one MapManager generation; both are checked, since
 * keys are only meaningful within them.
 */
class EuclideanDistanceLoopClosureFactor : public FactorPlugin
{
public:
  EuclideanDistanceLoopClosureFactor() = default;

  /// @brief Stop and join the background worker.
  ~EuclideanDistanceLoopClosureFactor() override;

  /// @brief Declare ROS parameters for search radius, GICP settings, etc.
  void onInitialize() override;

  /// @brief Enable loop closure detection and start the worker.
  void activate() override;

  /// @brief Disable loop closure detection, join the worker and drop queued work and results.
  void deactivate() override;

  /// @brief Join the worker and drop queued work (before the plugin is destroyed).
  void onCleanup() override;

  /**
   * @brief Wait (at most flush_timeout) until the worker has no queued or running registration.
   *
   * EidosNode calls this before a map save and then runs one tracking step, which delivers the closures
   * of the last keyframes. No-op in deterministic mode.
   */
  void flush() override;

  /// @brief Deliver finished loop closures as standalone BetweenFactors; nothing outside TRACKING.
  StampedFactorResult produceFactor(gtsam::Key key, double timestamp) override;

  /// @brief Remember a new keyframe as a source for onOptimizationComplete(). Always returns an empty result.
  StampedFactorResult latchFactor(gtsam::Key key, double timestamp) override;

  /// @brief New tracking session: drop queued jobs and undelivered results.
  void onTrackingBegin(const gtsam::Pose3 & pose) override;

  /// @brief Search candidates for the keyframes created this tick and dispatch registrations.
  void onOptimizationComplete(const gtsam::Values & values, bool graph_corrected) override;

private:
  /// A keyframe cloud as stored in MapManager; one of the two pointers is set (by loadClouds).
  struct CloudRef
  {
    small_gicp::PointCloud::Ptr gicp;
    pcl::PointCloud<PointType>::Ptr pcl;

    bool valid() const
    {
      return gicp || pcl;
    }
  };

  /// One keyframe of the candidate submap, with its pose in the candidate's body frame.
  struct TargetMember
  {
    gtsam::Key key;
    CloudRef cloud;
    Eigen::Isometry3d T_center_member;
    size_t entry_index = 0;  ///< position in the session's keyframe order
  };

  /// Registration job, built on the SLAM thread at dispatch; the clouds are filled in by loadClouds().
  struct Job
  {
    uint64_t generation = 0;
    uint64_t map_generation = 0;  ///< MapManager::generation() at dispatch
    gtsam::Key source_key = 0;
    gtsam::Key candidate_key = 0;
    double source_path = 0.0;  ///< travelled path at the source (m), for min_closure_spacing
    size_t source_index = 0;  ///< position of the source in the session's keyframe order
    CloudRef source;
    std::vector<gtsam::Key> target_keys;  ///< keys of the members with a cloud, for correlated_noise_inflation
    std::vector<TargetMember> target;
    gtsam::Pose3 relative_estimate;  ///< T_candidate^-1 * T_source from the optimised values
    /// Optimised poses of the source, the pair_window keyframes before it and the target members, so that
    /// pair confirmation compares closures within one snapshot of the graph.
    std::vector<std::pair<gtsam::Key, Eigen::Isometry3d>> graph_poses;
  };

  /// Accepted loop closure waiting for delivery.
  struct LoopConstraint
  {
    uint64_t generation = 0;
    uint64_t map_generation = 0;
    gtsam::Key from_key = 0;
    gtsam::Key to_key = 0;
    gtsam::Pose3 relative_pose;
    gtsam::SharedNoiseModel noise;
    bool significant = false;  ///< correction large enough to flag loop_closure (extra iterations)
    double correlation = 0.0;  ///< estimated error correlation with the previous accepted closure
    double variance_scale = 1.0;  ///< factor applied to loop_closure_cov (correlated_noise_inflation)
    double source_path = 0.0;  ///< of the job, for min_closure_spacing and the correlation chain
    std::vector<gtsam::Key> target_keys;  ///< of the job, for the correlation
    /// Set when some direction is weakly constrained (directionalTranslationCovariance, factor frame);
    /// otherwise loop_closure_cov applies.
    std::optional<Eigen::Matrix3d> translation_cov;
    std::string accept_log;  ///< LOOP CLOSURE line, printed when the closure is accepted
  };

  /// Result of registerJob() that passed the acceptance gates.
  struct Registration
  {
    LoopConstraint lc;
    bool scan_pair = false;  ///< registered by scan-pair verification
    bool alone = true;  ///< scan_overlap >= confirmed_scan_overlap (or not a scan-pair closure)
    loop_closure::PairRecord record;  ///< for pair confirmation
  };

  /// A target keyframe preprocessed for scan-pair registration (worker side).
  struct CachedScan
  {
    small_gicp::PointCloud::Ptr cloud;
    std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> tree;
    bool planar = false;  ///< covariance model it was preprocessed with
    uint64_t last_used = 0;
  };

  /// @brief Build and submit the job for entries[source] if a candidate exists.
  void dispatch(
    const std::vector<loop_closure::KeyframeEntry> & entries,
    size_t source,
    const gtsam::Values & values,
    uint64_t map_generation);

  /// @brief Look up a keyframe cloud in MapManager (any thread; may read an evicted cloud from disk).
  CloudRef retrieveCloud(gtsam::Key key) const;

  /**
   * @brief Retrieve the source and target clouds of a job (worker).
   *
   * Drops members without a cloud. Returns false (skip the job) if the session or the MapManager
   * generation changed since dispatch, the source has no cloud or no member has one.
   */
  bool loadClouds(Job & job) const;

  /// @brief Convert a stored cloud to small_gicp points (worker side).
  static small_gicp::PointCloud::Ptr toPoints(const CloudRef & ref);

  /// @brief Queue a job for the worker, or run it inline in deterministic mode.
  void submit(Job && job);

  /// @brief Worker: process jobs in FIFO order until stopped.
  void workerLoop();

  /// @brief Load the job's clouds, register it and store an accepted result for delivery.
  void processJob(Job & job);

  /// @brief GICP registration and acceptance test of one job whose clouds are loaded.
  std::optional<Registration> registerJob(const Job & job);

  /// @brief Scan-pair verification of one job (flat clouds).
  std::optional<Registration> registerScanPairs(
    const Job & job, const small_gicp::PointCloud & source, bool planar, int num_threads, double t_src_ms);

  /// @brief Register the source against every usable target scan alone (invalid match where scans[i] is nullptr).
  std::vector<loop_closure::ScanPairMatch> matchTargets(
    const std::vector<const CachedScan *> & scans,
    const std::vector<Eigen::Isometry3d> & guesses,
    const small_gicp::PointCloud & source,
    int num_threads) const;

  /// @brief The three target keyframes with the highest scan_overlap, as text for the log.
  static std::string bestMatches(const Job & job, const std::vector<loop_closure::ScanPairMatch> & matches);

  /// @brief Preprocessed target keyframe clouds of a job (nullptr: unusable), from the cache where possible.
  std::vector<const CachedScan *> cachedScans(const Job & job, bool planar, int num_threads);

  /// @brief Warn about unusable parameter values and replace unknown names by their defaults.
  void validateParameters();

  /// @brief Neighbour distance (m) of the tight re-association.
  double tightDistance() const;

  /// @brief The configured acceptance thresholds.
  loop_closure::AcceptanceGates acceptanceGates() const;

  /// @brief An accepted closure from the job's source to to_key, with loop_closure_cov as its noise.
  LoopConstraint makeConstraint(
    const Job & job,
    gtsam::Key to_key,
    const gtsam::Pose3 & measured,
    const loop_closure::AcceptanceMetrics & metrics) const;

  void startWorker();
  void stopWorker();

  /// @brief End the current session: drop sources, queued jobs and results; reset the spacing.
  void dropSession();

  /// @brief loop_closure_cov x variance_scale, wrapped in the robust kernel; with translation_cov
  ///        (factor frame) in place of loop_closure_cov's translation variances.
  gtsam::SharedNoiseModel makeNoise(
    double variance_scale, const std::optional<Eigen::Matrix3d> & translation_cov = std::nullopt) const;

  // SLAM-thread state
  std::vector<gtsam::Key> new_keys_;  ///< keyframes latched in the current tick

  // Worker / delivery state, guarded by job_mtx_
  std::mutex job_mtx_;
  std::condition_variable job_cv_;
  std::condition_variable idle_cv_;  ///< notified when the worker finishes a job or stops
  std::deque<Job> jobs_;
  std::deque<LoopConstraint> results_;
  bool stop_worker_ = false;
  bool busy_ = false;  ///< the worker is registering a job taken from jobs_
  size_t dropped_jobs_ = 0;
  loop_closure::ClosureSpacing spacing_;  ///< worker side, FIFO order
  loop_closure::ClosureCorrelation correlation_;  ///< worker side, FIFO order
  loop_closure::PairConfirmation<LoopConstraint> pairs_;  ///< worker side, FIFO order

  // Worker-only state (or SLAM thread in deterministic mode; never both)
  std::unordered_map<gtsam::Key, CachedScan> scan_cache_;  ///< preprocessed target keyframes
  uint64_t scan_cache_epoch_ = 0;  ///< generation / map generation the cache belongs to
  uint64_t scan_cache_clock_ = 0;
  std::atomic<uint64_t> generation_{0};  ///< tracking session; bumped by dropSession()
  std::thread worker_;
  std::atomic<bool> active_{false};

  // Parameters
  double search_radius_ = 15.0;
  double search_time_diff_ = 30.0;
  double search_path_diff_ = -1.0;  ///< min travelled path source-candidate (m); < 0: 2 x search_radius
  double min_heading_span_ = 90.0;  ///< min range of headings between candidate and source (deg); 0 = off
  double min_closure_spacing_ = 0.0;  ///< min path between accepted closures (m); < 0: search_radius; 0 = off
  bool correlated_noise_inflation_ = false;  ///< inflate loop_closure_cov by the correlation with the last closure
  double significant_correction_translation_ = 0.1;  ///< (m)
  double significant_correction_rotation_ = 1.0;  ///< (deg)
  int search_num_ = 25;
  double min_inlier_ratio_ = 0.3;
  double verify_max_distance_ = -1.0;  ///< tight re-association gate (m); <= 0: 2 x submap_leaf_size
  double min_overlap_ratio_ = 0.25;
  double max_fitness_rms_ = -1.0;  ///< (m); <= 0: submap_leaf_size
  int min_inliers_ = 50;
  double degeneracy_threshold_ = 2.0;  ///< min information of the weakest translation, per inlier; 0 = off
  double min_constraining_points_ = 10.0;  ///< min weakest-translation information in facing points; 0 = off
  double max_correction_translation_ = 0.0;  ///< (m); 0 = off
  double max_correction_rotation_ = 0.0;  ///< (deg); 0 = off
  double submap_leaf_size_ = 0.4;
  double submap_radius_ = 25.0;
  double max_correspondence_distance_ = 2.0;
  int max_iterations_ = 100;
  int num_threads_ = 4;
  int num_neighbors_ = 10;
  /// Variances [x, y, z, roll, pitch, yaw]: 20 cm and 1.8 deg sigma.
  std::vector<double> loop_closure_cov_ = {0.04, 0.04, 0.04, 1.0e-3, 1.0e-3, 1.0e-3};
  std::string robust_kernel_ = "huber";  ///< none | huber | cauchy, on the whitened closure error
  double robust_k_ = 1.345;
  gtsam::SharedNoiseModel loop_noise_;  ///< built once from loop_closure_cov + robust kernel
  bool deterministic_ = false;  ///< register inline on the SLAM thread, single-threaded
  double flush_timeout_ = 5.0;  ///< longest wait of flush() (s); 0 = no wait
  std::string covariance_model_ = "auto";  ///< auto | 3d | planar point covariances for GICP
  // Scan-pair verification (flat clouds)
  std::string scan_pair_verification_ = "auto";  ///< auto (flat clouds) | on | off
  double min_scan_overlap_ = 0.85;  ///< min tight overlap with the chosen keyframe scan
  double confirmed_scan_overlap_ = 0.90;  ///< below: needs an agreeing neighbour; <= min_scan_overlap: never
  int pair_window_ = 3;  ///< keyframes between two sources whose closures may confirm each other
  double pair_max_translation_ = 0.3;  ///< (m)
  double pair_max_rotation_ = 3.0;  ///< (deg)
  double scan_pair_max_distance_ = 1.5;  ///< max distance of the registered source from its keyframe (m)
  double rival_overlap_ratio_ = 0.9;  ///< ambiguous if a far keyframe reaches this share; <= 0: off
  int rival_min_keyframe_gap_ = 4;  ///< "far": this many keyframes or more from the chosen one
  double scan_pair_start_offset_ = 0.5;  ///< (m)
  double scan_pair_start_yaw_ = 10.0;  ///< (deg)
  std::string pointcloud_from_;  ///< PCL cloud data key (fallback)
  std::string gicp_pointcloud_from_;  ///< small_gicp cloud data key (preferred, optional)
};

}  // namespace eidos
