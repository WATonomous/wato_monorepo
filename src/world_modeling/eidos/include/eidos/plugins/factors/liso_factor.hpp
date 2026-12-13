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
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <pcl/point_cloud.h>

#include <array>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <string>
#include <thread>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/registration/registration_result.hpp>

#include "eidos/plugins/base_factor_plugin.hpp"
#include "eidos/plugins/factors/liso_utils.hpp"
#include "eidos/utils/odometry_buffer.hpp"
#include "eidos/utils/small_gicp_ros.hpp"
#include "eidos/utils/types.hpp"

namespace eidos
{

/**
 * @brief LiDAR-Inertial Submap Odometry factor plugin.
 *
 * Subscribes to LiDAR + IMU. Performs GICP scan-to-submap matching to produce:
 * - BetweenFactor<Pose3> for the SLAM graph (via produceFactor)
 * - Map-frame and odom-frame poses (via setMapPose / setOdomPose, lock-free)
 * - Odometry topics (map-frame absolute + odom-frame incremental)
 *
 * Does NOT broadcast TF — eidos_transform reads poses lock-free.
 *
 * The GICP initial guess is the last match moved by the motion predicted since its scan: rotation from the gyro,
 * translation from guess.odom_topic when set and covering the interval, otherwise from the velocity of the last
 * matches. Scan matching only adds the motion the geometry constrains, so along a corridor or straight road the guess
 * is what carries the travel.
 *
 * Re-acquiring (reacquire.gap > 0, SLAM mode): when nothing has matched for reacquire.gap seconds, the next failing
 * scan becomes a new state at the predicted pose, tied to the previous LISO state by a BetweenFactor whose sigma
 * grows with the gap, and the submap restarts from it alone. In localization the prior-map submap follows the
 * predicted pose instead.
 *
 * Threading:
 * - LiDAR callback: GICP matching, pose slots, cached factor. The only writer of its tracking poses (last match,
 *   odom-frame reference); holds submap_mtx_ shared from the guess until the result is stored.
 * - IMU callback (own callback group, so samples keep arriving while a scan is matched): roll and pitch for the first
 *   state, and the base-frame samples for the guess.
 * - SLAM thread: produceFactor(), onTrackingBegin() and onOptimizationComplete(). The latter rebuilds the SLAM submap
 *   and installs it together with the map-frame correction of the newest LISO state (installSubmap); the LiDAR thread
 *   applies that correction to its poses at its next scan (applyPendingCorrection).
 * - Worker thread (localization): rebuilds the prior-map submap, installed the same way.
 */
class LisoFactor : public FactorPlugin
{
public:
  LisoFactor() = default;
  /// @brief Joins the prior-map submap worker, if one is still running.
  ~LisoFactor() override;

  /// @brief Declare ROS parameters, create LiDAR/IMU subscriptions and odometry publishers.
  void onInitialize() override;

  /// @brief Enable subscriptions and begin processing LiDAR/IMU data.
  void activate() override;

  /// @brief Stop processing scans and publishing, end a LiDAR callback's waits and join the prior-map submap worker.
  void deactivate() override;

  /// @brief Release the subscriptions and callback group and join the submap worker. The publishers stay until the
  ///        plugin is destroyed: a LiDAR callback that was already running may still use them.
  void onCleanup() override;

  /**
   * @brief Localization starts from a given pose and is ready at once. SLAM is ready once roll and pitch are known
   *        for the first scan: from the IMU's orientation output, or for an IMU without one from a window of samples
   *        (liso::ImuWarmup).
   */
  bool isReady() const override
  {
    return submap_source_ == "prior_map" || imu_warmup_complete_.load(std::memory_order_acquire);
  }

  /// @brief Why isReady() is false (no IMU data, no TF, IMU not still, ...); empty once ready.
  std::string notReadyReason() const override;

  /// @brief Why tracking is lost: no scan has matched, or none has arrived, for tracking_lost.timeout seconds.
  std::optional<std::string> trackingLost() const override;

  /**
   * @brief Rejects settings that can never match a scan: submap_source prior_map without a prior map,
   *        and add_factors false with submap_source recent_keyframes (no keyframes, so no submap).
   */
  std::vector<std::string> checkConfiguration(bool prior_map_loaded) const override;

  /// @brief LISO creates the graph's states when it adds factors (add_factors).
  bool createsStates() const override
  {
    return add_factors_;
  }

  /**
   * @brief Produce a BetweenFactor<Pose3> from the latest GICP scan-to-submap match.
   *
   * Returns the cached GICP result if a new scan has been matched since the last call.
   * This is the primary state-creating plugin: each returned factor defines a new keyframe.
   *
   * @param key GTSAM key allocated for this potential new state.
   * @param timestamp Current SLAM cycle timestamp (seconds).
   * @return StampedFactorResult with factors and timestamp, or empty if no new match.
   */
  StampedFactorResult produceFactor(gtsam::Key key, double timestamp) override;

  using FactorPlugin::onTrackingBegin;

  /**
   * @brief Start a tracking session (a new graph in a new frame). Drops everything of the previous one, including
   *        submap builds still running.
   *
   * SLAM: the first scan becomes the session's first state, at start.pose when a relocalization plugin placed the
   * vehicle in a prior map (start.source RELOCALIZED), else at the gravity-aligned origin.
   *
   * Localization: builds the submap from the prior map around start.pose and matches the first scan against it from
   * start.pose, moved by the motion predicted since start.pose_stamp (the scan the relocalization used).
   *
   * @param start Start pose, its source and the stamp it refers to.
   */
  void onTrackingBegin(const TrackingStart & start) override;

  /**
   * @brief Rebuild the submap after an ISAM2 update and move the tracking poses with the graph.
   * @param optimized_values Full optimized GTSAM values after ISAM2 update.
   * @param graph_corrected Unused: every update hands over its correction the same way.
   */
  void onOptimizationComplete(const gtsam::Values & optimized_values, bool graph_corrected) override;

private:
  /**
   * @brief Process incoming LiDAR scan: downsample, GICP match, cache result.
   * @param msg Incoming PointCloud2 message.
   */
  void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Process incoming IMU: roll and pitch for a session's first state, and buffer the sample for the guess.
   * @param msg Incoming IMU message.
   */
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  /// @brief Log why the plugin is not ready: a WARN if something blocks it, else the warm-up's progress.
  void logNotReady();

  /// @brief IMU without orientation output: roll and pitch when this sample completes a warm-up window.
  std::optional<gtsam::Rot3> estimateAttitude(double t, const Eigen::Vector3d & gyro, const Eigen::Vector3d & accel);

  /// @brief Roll and pitch (yaw 0) of the newest IMU sample up to @p t that has them.
  gtsam::Rot3 attitudeAt(double t);

  /// What the GICP guess translation came from.
  enum class GuessSource
  {
    kNone,  ///< no motion predicted (scan not newer than the last match)
    kGyro,  ///< rotation only: no velocity yet and no odometry
    kVelocity,  ///< velocity of the last matches, with the IMU's acceleration if guess.imu_acceleration is set
    kOdometry  ///< guess.odom_topic
  };
  static const char * toString(GuessSource source);

  /// @brief Buffer guess.odom_topic samples for predictMotion().
  void guessOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

  /**
   * @brief Body motion from @p t0 (last match) to @p t1 (scan) for the GICP guess.
   *
   * Rotation: the gyro; where the IMU samples do not cover the interval, the angular velocity of the last matches.
   * Translation: guess.odom_topic if it covers [t0, t1] without gaps (extrapolated by at most
   * kGuessOdomMaxExtrapolation), else the velocity of the last matches with the IMU's acceleration
   * (liso::integrateMotion), else none.
   *
   * @param source Set to what the translation came from.
   * @param imu Set to what the velocity and the IMU alone predict, also when the translation is the odometry's.
   */
  gtsam::Pose3 predictMotion(double t0, double t1, GuessSource & source, liso::ImuMotion & imu);

  /// A scan matched against the submap, and what decides whether the match is accepted.
  struct ScanMatch
  {
    small_gicp::RegistrationResult result;
    bool retried = false;  ///< a second pass was needed (retry_unconverged)
    bool settled = false;  ///< accepted by retry_settle_tolerance
    gtsam::Pose3 pose;  ///< base_link in the map frame
    double guess_offset = 0.0;  ///< m from the predicted pose
    double error_per_inlier = 0.0;
    liso::MatchLevel fit{};
    std::optional<liso::MatchLevel> level;  ///< fit of the last accepted matches, if known
    liso::MatchInformation info;
    bool accepted = false;
    int fail_reason = 0;  ///< first failed test, index into fail_reasons_since_warn_ (meaningless if accepted)
  };

  /// @brief GICP settings from the parameters.
  small_gicp::RegistrationSetting registrationSetting(double max_correspondence_distance) const;

  /**
   * @brief Run GICP from @p init_guess, with the motion prior and the retry of an unconverged pass. Call with
   *        submap_mtx_ held and a submap.
   * @param motion Motion predicted since the last match, @p since_match seconds ago.
   * @param gyro_uncovered Seconds of it without IMU samples.
   */
  ScanMatch matchScan(
    const small_gicp::PointCloud & scan,
    const Eigen::Isometry3d & init_guess,
    const gtsam::Pose3 & motion,
    GuessSource guess_source,
    double gyro_uncovered,
    double since_match) const;

  /// @brief Compute the quality of @p match and decide whether it is accepted. Call with submap_mtx_ held.
  void judgeMatch(
    ScanMatch & match,
    const small_gicp::PointCloud & scan,
    const gtsam::Pose3 & predicted,
    GuessSource guess_source,
    double since_match,
    double scan_time) const;

  /// @brief Count a rejected match and log it, as a WARN that sums up the failures at most every 5 s.
  void reportFailedMatch(const ScanMatch & match, GuessSource guess_source, double since_match);

  /// @brief Log an accepted match, the end of a failure streak and poorly constrained directions.
  void reportMatch(
    const ScanMatch & match, const Eigen::Isometry3d & init_guess, GuessSource guess_source, double since_match);

  /**
   * @brief Rebuild the submap from recent keyframes (SLAM mode) and install it.
   * @param correction See installSubmap(). It is installed even if no submap can be built.
   */
  void rebuildSubmap(const gtsam::Pose3 & correction);

  /**
   * @brief Swap in a new submap together with the map-frame correction that goes with it.
   *
   * Both change under submap_mtx_, so the LiDAR thread never matches a guess from before a graph correction against a
   * submap from after it. The correction is also applied to a cached, not yet consumed match and to the keyframe
   * gate's reference, and composed with one the LiDAR thread has not applied yet.
   *
   * @param submap New submap, or nullptr to keep the current one.
   * @param tree KD-tree of the new submap.
   * @param correction How far optimization moved the newest LISO state, as a map-frame transform.
   * @param session If set, install only if this is still the current tracking session (session_).
   * @return false if the submap was dropped because the session changed.
   */
  bool installSubmap(
    const small_gicp::PointCloud::Ptr & submap,
    const std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> & tree,
    const gtsam::Pose3 & correction,
    std::optional<std::uint64_t> session = std::nullopt);

  /// @brief Move the LiDAR thread's poses by any pending correction. Call with submap_mtx_ held.
  void applyPendingCorrection();

  /**
   * @brief Start over from a scan that did not match after a gap (reacquire.gap).
   *
   * The scan is cached as a new state at the predicted pose. The sigmas of its BetweenFactor to the previous LISO
   * state grow with the gap, the rotation's also with @p gyro_uncovered (the part of the gap where the rotation was
   * only extrapolated). Scans are skipped until that state is optimized and the submap is rebuilt from it.
   * @param velocity Body-frame velocity predicted at the scan: the next guess starts from it.
   */
  void reacquire(
    const small_gicp::PointCloud::Ptr & scan,
    const small_gicp::PointCloud::Ptr & raw_cloud,
    double scan_time,
    const gtsam::Pose3 & pose,
    const Eigen::Vector3d & velocity,
    double gap,
    double gyro_uncovered);

  /**
   * @brief Whether to give clouds the in-plane line covariances of a 2D scan (planar_scan).
   *
   * The first cloud with enough points decides whether the input is planar, which is logged once. Line covariances
   * are used with planar_scan true, or auto on planar input, for scans and submaps alike.
   */
  bool usePlanarCovariances(const small_gicp::PointCloud & cloud, bool is_scan);

  /**
   * @brief Motion-compensate a scan (base_link) with its per-point times (deskew.time_field).
   *
   * Moves every point to base_link at the newest point's time by the gyro and the velocity of the last matches, and
   * sets @p scan_time to that time.
   * @return false, with the scan unchanged, when it has no usable per-point time (logged when that changes).
   */
  bool deskew(small_gicp::PointCloud & cloud, const PointTimes & times, double header_stamp, double & scan_time);

  /**
   * @brief Read a scan into base_link with its per-point times (deskew.time_field, or derived from the
   *        azimuth with time_field "azimuth"); not motion-compensated yet. Empty, with @p error, if unusable.
   */
  small_gicp::PointCloud::Ptr readScan(
    const sensor_msgs::msg::PointCloud2 & msg, PointTimes & times, std::string & error);

  /**
   * @brief Seed the velocity filter in a session that starts from a seed pose.
   *
   * Such a session has no velocity until two of its scans matched, so its first guesses would stand still while the
   * vehicle moves on. Registers @p scan against the scan received just before it (@p previous) and uses the result
   * when it is a confident match of a moving vehicle.
   * @param since Stamp the next prediction starts from; the filter's velocity belongs to it.
   */
  void seedHandoffVelocity(
    const sensor_msgs::msg::PointCloud2 & previous,
    const small_gicp::PointCloud & scan,
    double scan_time,
    double since,
    std::uint64_t session);

  /// @brief The LiDAR's clock went back: @p stamp, the first one in the new time, replaces the last match's, so
  ///        motion is predicted and re-acquiring timed from here.
  void restartScanTime(double stamp, std::uint64_t session);

  /// @brief Declare and check the deskew.* parameters.
  void declareDeskewParameters();

  /// @brief Declare the *_qos parameters and subscribe to the LiDAR, the IMU and guess.odom_topic.
  void createSubscriptions(const std::string & lidar_topic);

  /// @brief Declare planar_scan (bool, or the string auto/true/false) and return -1 auto, 0 3D, 1 planar.
  int declarePlanarScan(const std::string & name);

  /// @brief The cloud stored for a keyframe: the body-frame scan, voxel-filtered when raw_cloud_leaf_size > 0.
  pcl::PointCloud<PointType>::Ptr toStoredCloud(const small_gicp::PointCloud & body_cloud) const;

  /**
   * @brief Localization: rebuild the prior-map submap around @p position on the worker thread if it is farther than
   *        half the submap radius from the current centre (or always, with @p force). Call without submap_mtx_ held.
   *        Starts nothing once deactivate() has run.
   * @param session Tracking session the position belongs to; nothing happens if another has begun.
   */
  void maybeRecenterPriorMapSubmap(const gtsam::Point3 & position, std::uint64_t session, bool force = false);

  /// @brief Localization without a submap: whether the build may be retried at this scan; if so the time is noted.
  bool submapRetryDue(double scan_time, std::uint64_t session);

  /**
   * @brief tick_mode on_data: wait (bounded) until the step requested for a cached keyframe has run, so the next scan
   *        is matched against the submap rebuilt with it. No-op for ticket 0 (timer modes). Call without submap_mtx_,
   *        result_mtx_ or health_mtx_ held.
   */
  void stepForKeyframe(std::uint64_t ticket);

  /// @brief Mark the plugin inactive, wake a LiDAR callback waiting for a sample and join the submap worker.
  void stopSubmapWorker();

  /**
   * @brief SLAM on a prior map: place the session's first scan, if this is one that starts from a pose.
   * @param first_pose Set to its pose (placeFirstScan), left empty for any other scan.
   * @param how Set to how it was placed, for the log.
   * @param first_motion Set to the motion predicted since the start pose's scan.
   * @return false if the scan could not be placed and must be dropped.
   */
  bool placeSeededScan(
    const small_gicp::PointCloud & scan,
    double scan_time,
    std::uint64_t session,
    std::optional<gtsam::Pose3> & first_pose,
    std::string & how,
    liso::ImuMotion & first_motion);

  /**
   * @brief SLAM on a prior map: the pose of the session's first scan.
   *
   * The start pose @p seed refers to the scan stamped @p seed_stamp that the relocalization used: it is moved by @p
   * motion (@p source kNone if the stamp is not usable), and the scan is matched against the prior map around the
   * result. The predicted pose is kept when there is no prior-map submap to match against. Call without submap_mtx_
   * held (MapManager is read).
   * @param how Set to what was done, for the log.
   * @return std::nullopt if the match fails the usual gates: the first state is anchored by a prior, so a wrong pose
   *        must not start the graph; the next scan is tried.
   */
  std::optional<gtsam::Pose3> placeFirstScan(
    const small_gicp::PointCloud & scan,
    const gtsam::Pose3 & seed,
    const std::optional<double> & seed_stamp,
    double scan_time,
    const gtsam::Pose3 & motion,
    GuessSource source,
    std::string & how);

  /**
   * @brief tick_mode on_data: wait until the IMU buffer holds a sample stamped at or after @p scan_time, so that
   *        replays integrate the same samples. Bounded, see liso::sampleWaitState. No-op in timer modes and while the
   *        IMU is not live. Returns at once when deactivate() runs.
   */
  void waitForImuOnData(double scan_time);

  /// @brief The same wait for guess.odom_topic.
  void waitForGuessOdomOnData(double scan_time);

  /**
   * @brief The wait behind both: @p newest (called with @p mtx held) gives the stream's newest stamp, @p cv
   *        is notified when a sample is buffered.
   */
  template <typename Newest>
  void waitForSampleOnData(
    std::mutex & mtx, std::condition_variable & cv, double scan_time, double max_gap, const char * what, Newest newest);

  /**
   * @brief Prior-map submap from the keyframes within submap_radius of @p position (at most
   *        max_submap_states, nearest first), preprocessed; nothing is installed.
   * @param generation Set to the MapManager generation the keyframes were read at.
   * @param why Set to why there is none when false is returned.
   */
  bool buildPriorMapSubmap(
    const Eigen::Vector3f & position,
    small_gicp::PointCloud::Ptr & submap,
    std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> & tree,
    std::uint64_t & generation,
    std::string & why);

  /**
   * @brief Rebuild the submap from prior map keyframes near the given position (localization mode).
   * @param position Center position for prior map submap assembly.
   * @param session Tracking session to install it for (dropped if the session or the store changed).
   * @return true if a submap was built and installed; false (with a WARN naming why) if the prior map
   *         has no usable keyframe there.
   */
  bool rebuildSubmapAtPosition(const Eigen::Vector3f & position, std::uint64_t session);

  /**
   * @brief Recent states for the SLAM submap: walking back from the newest keyframe, those within
   *        @p radius of it, at most max_submap_states, none from before segment_start_index_.
   * @param keys Keyframe keys in insertion order; @p poses holds their poses at the same indices (one
   *        MapManager::getKeyframeSnapshot()).
   * @return Indices into @p keys / @p poses.
   */
  std::vector<std::size_t> collectRecentStates(
    const std::vector<gtsam::Key> & keys, const pcl::PointCloud<PoseType> & poses, double radius) const;

  // ---- Constants used by more than one source file ----
  static constexpr double kInitialHessianScale = 100.0;
  static constexpr double kImuBufferSeconds = 60.0;  ///< the guess integrates the gyro back this far
  static constexpr double kMaxImuGap = 0.2;  ///< s; a longer gap between IMU samples is crossed at zero rate
  static constexpr double kClockJumpBack = 1.0;  ///< s; a sample this much older than the newest: time went back
  static constexpr double kMaxSweepSeconds = 1.0;  ///< per-point times spanning more than this are not one sweep
  /// s; a scan up to this much newer than the newest guess.odom_topic sample is predicted by holding the odometry's
  /// latest rate
  static constexpr double kGuessOdomMaxExtrapolation = 0.1;

  // ---- State flags ----
  std::atomic<bool> first_scan_{true};
  std::atomic<bool> active_{false};
  std::atomic<bool> scan_received_{false};

  // ---- Cached submap ----
  small_gicp::PointCloud::Ptr cached_submap_;
  std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> cached_submap_tree_;
  mutable std::shared_mutex submap_mtx_;

  // ---- Cached GICP result for produceFactor ----
  small_gicp::RegistrationResult cached_result_;
  gtsam::Pose3 cached_pose_;
  small_gicp::PointCloud::Ptr cached_cloud_;
  small_gicp::PointCloud::Ptr cached_raw_cloud_;  ///< full-resolution body-frame scan of the cached match
  double cached_timestamp_ = 0.0;
  bool has_cached_result_ = false;
  mutable std::mutex result_mtx_;

  // ---- Subscriptions + publishers ----
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_incremental_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr submap_pub_;

  // ---- Last match tracking (for GICP initial guess), owned by the LiDAR thread while tracking ----
  gtsam::Pose3 last_matched_pose_;
  bool has_last_match_ = false;
  double last_match_time_ = 0.0;  ///< scan stamp of last_matched_pose_
  bool has_match_time_ = false;  ///< last_match_time_ is set (false until the session's first scan)
  std::optional<double> seed_stamp_;  ///< scan stamp the session's start pose refers to, if known
  liso::VelocityFilter velocity_filter_;  ///< base_link velocity, filtered over pairs of matches
  liso::MatchLevelWindow match_level_;  ///< fit of the last accepted matches, against the same submap chain
  bool session_seeded_ = false;  ///< the session starts from a seed pose (guarded by submap_mtx_)
  std::optional<double> newest_scan_stamp_;  ///< LiDAR thread: header stamp of the newest scan received
  /// LiDAR thread: the scan received before the current one (seedHandoffVelocity)
  sensor_msgs::msg::PointCloud2::SharedPtr previous_scan_msg_;
  std::atomic<std::uint64_t> session_{0};  ///< tracking session, bumped by onTrackingBegin under submap_mtx_
  std::atomic<std::uint64_t> activation_{0};  ///< bumped by deactivate() under publish_mtx_
  /// Serializes publishing a scan's odometry with the end of its activation and session. Taken after submap_mtx_
  /// (onTrackingBegin) or alone; no other lock is taken while holding it.
  std::mutex publish_mtx_;

  // ---- Tracking health (trackingLost) ----
  double tracking_lost_timeout_ = 2.0;  ///< s without a match before reporting lost (0 = never)
  liso::TrackingMonitor health_;  ///< guarded by health_mtx_
  mutable std::mutex health_mtx_;

  // ---- Optional odometry for the guess translation (guess.odom_topic) ----
  std::string guess_odom_topic_;  ///< empty: constant velocity from the matches only
  double guess_odom_max_gap_ = 0.5;  ///< s; an interval with a longer gap falls back to velocity
  bool guess_imu_acceleration_ = false;  ///< guess.imu_acceleration gravity_free: the guess integrates it
  double guess_max_gap_ = 10.0;  ///< s since the last match after which a guess from its velocity accepts no match
  /// guess.prior_sigma [rotation rad, translation m]: how far a match may leave the predicted pose (0: no prior)
  std::vector<double> guess_prior_sigma_ = {0.0, 0.0};
  /// guess.prior_sigma_per_motion: added in quadrature per rad / m of predicted motion
  std::vector<double> guess_prior_sigma_per_motion_ = {0.02, 0.1};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr guess_odom_sub_;
  OdometryBuffer guess_odom_{0.5, 60.0};  ///< guarded by guess_odom_mtx_
  std::mutex guess_odom_mtx_;
  std::condition_variable guess_odom_cv_;  ///< notified when a sample is buffered (waitForGuessOdomOnData)

  // ---- IMU buffer + warmup ----
  std::deque<liso::ImuSample> imu_buffer_;  ///< base-frame samples, time-ordered, kImuBufferSeconds long
  std::mutex imu_mtx_;  ///< guards imu_buffer_ and initial_gravity_orientation_
  std::condition_variable imu_cv_;  ///< notified when a gyro sample is buffered (waitForImuOnData)
  double imu_wait_gap_ = 0.2;  ///< s; waitForImuOnData's gap (liso::sampleWaitGap), set by onInitialize
  double guess_odom_wait_gap_ = 0.1;  ///< s; waitForGuessOdomOnData's gap, set by onInitialize
  rclcpp::CallbackGroup::SharedPtr imu_callback_group_;
  Eigen::Matrix3d R_base_imu_ = Eigen::Matrix3d::Identity();  ///< IMU thread only
  bool has_imu_tf_ = false;  ///< IMU thread only
  std::atomic<bool> imu_warmup_complete_{false};
  int imu_warmup_samples_ = 200;
  double imu_stationary_gyr_threshold_ = 0.005;
  double imu_max_still_wait_ = 1.0;  ///< s; then roll/pitch are estimated while moving (< 0: wait for stillness)
  liso::ImuWarmup warmup_;  ///< IMU thread only
  gtsam::Rot3 initial_gravity_orientation_;  ///< newest ImuSample::attitude, also once it has left the buffer
  std::atomic<std::size_t> imu_msgs_received_{0};
  mutable std::mutex warmup_status_mtx_;
  std::string warmup_status_;  ///< why warmup has not completed (guarded by warmup_status_mtx_)
  bool warmup_blocked_ = false;  ///< warmup_status_ is a blocking problem, not progress (same guard)
  std::size_t scans_before_tracking_ = 0;  ///< LiDAR scans dropped because the state was not TRACKING

  // ---- Incremental odometry (odom frame) ----
  gtsam::Pose3 incremental_pose_;
  gtsam::Pose3 prev_incremental_pose_;
  bool has_prev_incremental_ = false;
  double prev_odom_time_ = 0.0;
  /// LiDAR thread: incremental_pose_ was started by an earlier session; later sessions go on from it
  bool odom_started_ = false;
  /// LiDAR thread: the step from the last match to the next one is not a measured motion (re-acquired, or the scan
  /// clock went back): the next message starts a new segment
  bool segment_break_ = false;

  // ---- Pending map-frame correction from SLAM optimization ----
  // Written by installSubmap (SLAM thread), consumed by applyPendingCorrection (LiDAR thread).
  gtsam::Pose3 pending_correction_;
  bool has_pending_correction_ = false;
  std::mutex correction_mtx_;

  // ---- Factor tracking ----
  gtsam::Point3 last_factor_position_ = gtsam::Point3(0, 0, 0);  ///< guarded by result_mtx_
  gtsam::Rot3 last_factor_rotation_;  ///< guarded by result_mtx_
  bool has_last_factor_ = false;  ///< guarded by result_mtx_
  gtsam::Key prev_liso_key_ = 0;
  gtsam::Pose3 prev_liso_pose_;
  bool has_prev_liso_ = false;

  // ---- Failed matches and re-acquiring (reacquire.gap > 0) ----
  std::size_t consecutive_failures_ = 0;  ///< LiDAR thread
  std::size_t failures_since_warn_ = 0;  ///< LiDAR thread: failed scans since the last failure WARN
  std::size_t streaks_since_warn_ = 0;  ///< LiDAR thread: failure streaks begun since then
  /// LiDAR thread: failed scans since then by reason (not converged, too few inliers, slid, poor fit, off level,
  /// after guess.max_gap)
  std::array<std::size_t, 6> fail_reasons_since_warn_{};
  double last_fail_warn_ = -1e9;  ///< LiDAR thread: node time of the last failure WARN
  bool cached_reacquire_ = false;  ///< guarded by result_mtx_: the cached result is a re-acquired scan
  gtsam::SharedNoiseModel reacquire_noise_;  ///< guarded by result_mtx_: its BetweenFactor's noise
  std::atomic<bool> reacquire_pending_{false};  ///< until its state is optimized and the submap rebuilt
  gtsam::Key reacquire_key_ = 0;  ///< SLAM thread: that state
  /// SLAM thread: produceFactor() handed out the re-acquired state and no optimization has confirmed it yet
  bool reacquire_handed_out_ = false;
  gtsam::Key reacquire_prev_key_ = 0;  ///< SLAM thread: prev_liso_key_ before that state, restored if it is lost
  gtsam::Pose3 reacquire_prev_pose_;  ///< SLAM thread: prev_liso_pose_ before it
  bool reacquire_prev_has_ = false;  ///< SLAM thread: has_prev_liso_ before it
  /// The re-acquired state never reached the graph: the LiDAR thread re-acquires again with its next scan
  std::atomic<bool> reacquire_retry_{false};
  double last_reacquire_gap_ = 0.0;  ///< LiDAR thread: gap of the last re-acquire (added to a retry's)
  double last_reacquire_uncovered_ = 0.0;  ///< LiDAR thread: its time without IMU samples (added to a retry's)
  std::uint64_t segment_start_index_ = 0;  ///< SLAM thread: submaps only use states from this index on
  std::size_t reacquisitions_ = 0;  ///< LiDAR thread

  // ---- Localization submap ----
  std::mutex center_mtx_;  ///< guards the next two against a session started meanwhile (onTrackingBegin)
  Eigen::Vector3f submap_center_{0, 0, 0};  ///< where the prior-map submap was last built
  double last_submap_retry_time_ = 0.0;  ///< scan stamp of the last no-submap rebuild
  std::atomic<bool> prior_map_tracking_{false};  ///< tracking against the prior map has begun (submap_source prior_map)
  std::size_t scans_without_submap_ = 0;  ///< LiDAR thread
  std::thread submap_rebuild_thread_;  ///< guarded by submap_thread_mtx_
  std::atomic<bool> submap_rebuilding_{false};
  /// Serializes starting/joining submap_rebuild_thread_ with the active_ check, so no worker starts after
  /// deactivate() joined the last one.
  std::mutex submap_thread_mtx_;

  // ---- Extrinsics ----
  Eigen::Isometry3d T_base_lidar_ = Eigen::Isometry3d::Identity();
  bool has_tf_ = false;

  // ---- Config ----
  bool add_factors_ = true;  ///< Whether to cache GICP results for factor graph
  std::string submap_source_ = "recent_keyframes";  ///< "recent_keyframes" or "prior_map"
  double scan_ds_resolution_ = 0.5;
  double submap_ds_resolution_ = 0.5;
  int num_neighbors_ = 10;
  int planar_mode_ = 0;  ///< planar_scan: -1 auto, 0 false (default covariances), 1 true (line covariances)
  std::atomic<int> planar_input_{-1};  ///< whether the input is planar: -1 undecided, 0 no, 1 yes
  double submap_radius_ = 20.0;
  int max_submap_states_ = 10;
  double max_correspondence_distance_ = 2.0;
  int max_iterations_ = 20;
  double translation_eps_ = 1e-3;  ///< GICP convergence: last step below this translation (m) ...
  double rotation_eps_ = 0.1 * M_PI / 180.0;  ///< ... and this rotation (rad); small_gicp's defaults
  bool retry_unconverged_ = true;  ///< continue a match that ran out of iterations once
  /// [rot rad, trans m]: an unconverged second pass whose probe iterations stay this close counts as converged
  /// (translation 0: off)
  std::vector<double> settle_tolerance_ = {0.5 * M_PI / 180.0, 0.0};
  int num_threads_ = 16;
  int min_inliers_ = 50;
  double max_error_per_inlier_ = 0.0;  ///< reject matches with a larger GICP error per inlier (0 = off)
  double degeneracy_min_information_ = 1.0;  ///< translation information per inlier below which ...
  double degeneracy_sigma_ = 1.0;  ///< ... the keyframe factor gets this sigma (m) along that direction
  double min_scan_distance_ = 5.0;
  double min_scan_rotation_ = 0.0;  ///< rad; also cache a keyframe after this much rotation (0 = off)
  double reacquire_gap_ = 1.0;  ///< s without a match before an unmatched scan starts over (0: never)
  std::vector<double> reacquire_sigma_ = {0.02, 1.0};  ///< [rot rad, trans m] of the re-acquired BetweenFactor
  std::vector<double> reacquire_sigma_per_s_ = {0.01, 1.0};  ///< added per s of gap
  double reacquire_sigma_per_s_without_gyro_ = 0.3;  ///< rad/s; rotation sigma added per s the IMU did not cover
  double raw_cloud_leaf_size_ = 0.0;  ///< voxel size of the stored liso_factor/cloud (0 = full resolution)
  CloudRangeFilter range_filter_;  ///< min_range / max_range from the LiDAR, 0 = no limit
  PointTimeRequest time_request_;  ///< deskew.time_field / deskew.time_unit; empty field: no deskew
  bool azimuth_times_ = false;  ///< deskew.time_field "azimuth": per-point times from each point's azimuth
  double azimuth_period_ = 0.0;  ///< deskew.azimuth_period (s per turn); 0: measured from the header stamps
  liso::Rotation azimuth_rotation_ = liso::Rotation::kAuto;  ///< deskew.azimuth_rotation
  bool azimuth_stamp_at_end_ = true;  ///< deskew.azimuth_stamp: "end" (true) or "start" of the sweep
  liso::SweepPeriod sweep_period_;  ///< LiDAR thread: header-stamp intervals for azimuth_period_ 0
  int deskew_state_ = -1;  ///< LiDAR thread: last logged deskew state (-1 none yet, 0 off, 1 on)
  std::size_t empty_clouds_ = 0;  ///< scans dropped because nothing usable was left in them
  std::vector<double> odom_pose_cov_ = {0.01, 0.01, 0.005, 1e-6, 1e-6, 1e-3};
  std::vector<double> odom_twist_cov_ = {1e-4, 1e-4, 1e-8, 1e-10, 1e-10, 1e-6};
  std::string lidar_frame_ = "lidar";
  std::string imu_frame_ = "imu_link";
  std::string imu_topic_ = "/imu/data";
  std::string map_frame_ = "map";
  std::string odom_frame_ = "odom";  ///< frame_id of odometry_incremental_topic
  std::string base_link_frame_ = "base_link";
};

}  // namespace eidos
