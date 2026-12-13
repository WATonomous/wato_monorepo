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
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/registration/registration_result.hpp>

#include "eidos/plugins/base_relocalization_plugin.hpp"
#include "eidos/utils/gps_utils.hpp"
#include "eidos/utils/small_gicp_ros.hpp"
#include "eidos/utils/types.hpp"
#include "eidos/utils/utm.hpp"

namespace eidos
{

class GpsIcpRelocalizationTest;

/// @brief A converged GICP seed of one GPS-ICP attempt, as the acceptance judges it.
struct GpsIcpSeed
{
  gtsam::Pose3 pose;
  double score;  ///< GICP error per inlier (lower is better)
  double gps_deviation;  ///< horizontal distance from the GPS position (m)
  bool fits;  ///< error per inlier and tight inlier ratio pass
};

/// @brief judgeGpsIcpSeeds(): which seed was judged, within which distance from GPS, and the outcome.
struct GpsIcpVerdict
{
  size_t seed;
  double gps_tolerance;
  bool ambiguous;
  bool accepted;
};

/**
 * @brief Choose the seed result to judge, and accept or reject it.
 *
 * First among the seeds within @p gps_tolerance of GPS (gpsIcpSeedToJudge()); only those count for the
 * ambiguity. Only if none of them fits is the tolerance widened to @p candidate_radius, for a GPS bias,
 * which the covariance does not show: then the best result overall is judged, against all seeds.
 *
 * @param seeds Converged seeds, at least one.
 */
GpsIcpVerdict judgeGpsIcpSeeds(
  const std::vector<GpsIcpSeed> & seeds, double gps_tolerance, double candidate_radius, double ambiguity_ratio);

/**
 * @brief GPS + ICP relocalization against a prior map.
 *
 * Subscribes to live GPS, LiDAR, and IMU. Uses GPS to find candidate
 * keyframes in the prior map, assembles a world-frame submap from their
 * clouds, then aligns the live LiDAR scan against that submap via GICP.
 * The init_guess comes from GPS position + IMU gravity + the IMU's absolute heading
 * (or a sweep of yaw seeds when there is none).
 */
class GpsIcpRelocalization : public RelocalizationPlugin
{
public:
  GpsIcpRelocalization() = default;
  ~GpsIcpRelocalization() override = default;

  /// @brief Declare ROS parameters, create GPS/LiDAR/IMU subscriptions.
  void onInitialize() override;

  /// @brief Enable sensor subscriptions for relocalization.
  void activate() override;

  /// @brief Disable sensor subscriptions.
  void deactivate() override;

  /// @brief Release the subscriptions before EidosNode destroys the plugin.
  void onCleanup() override;

  /// @brief Tracking started: stop buffering scans/IMU and free the submap and the last scan. GPS fixes
  ///        are still kept, for canRelocalize().
  void onRelocalizationEnd() override;

  /// @brief Relocalization (re)starts: buffer sensor data again.
  void onRelocalizationBegin(const std::optional<gtsam::Pose3> & last_pose) override;

  /**
   * @brief Attempt GPS + ICP relocalization against the prior map.
   *
   * Uses the usable GPS fix nearest to the latest scan to find candidate keyframes in the prior map,
   * assembles a world-frame submap from their clouds, then aligns the latest
   * live LiDAR scan against it via GICP.
   *
   * @param timestamp Current SLAM cycle timestamp (seconds).
   * @return RelocalizationResult if GICP converges with acceptable fitness, std::nullopt otherwise.
   */
  std::optional<RelocalizationResult> tryRelocalize(double timestamp) override;

  /// @brief True if a usable fix that the prior map's anchor can place is at most max_fix_scan_dt old, so
  ///        that tryRelocalize() could pair it with a scan arriving now.
  bool canRelocalize() const override;

private:
  friend class GpsIcpRelocalizationTest;  // the tests drive the callbacks directly

  /**
   * @brief Buffer incoming GPS fixes for candidate keyframe lookup.
   * @param msg Incoming NavSatFix message.
   */
  void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);

  /**
   * @brief Keep the latest LiDAR message (see preprocessScan()).
   * @param msg Incoming PointCloud2 message.
   */
  void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Transform a scan to base_link and downsample it with covariances for GICP.
   * @return The preprocessed cloud, or nullptr if the lidar TF is missing or the scan is empty.
   */
  small_gicp::PointCloud::Ptr preprocessScan(const sensor_msgs::msg::PointCloud2 & msg);

  /**
   * @brief Extract roll/pitch from IMU orientation for gravity-aligned initial guess.
   * @param msg Incoming IMU message.
   */
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  /// @brief Drop the latest scan, the cached submap and the hint (not the queued fixes).
  void releaseRelocalizationData();

  /// @brief A fix in the prior map's frame, through the anchor the map stores.
  struct FixInMap
  {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();  ///< antenna position (map frame)
    double heading_offset = 0.0;  ///< add to an IMU true (ENU) heading at the fix to get its map heading
    double anchor_z = 0.0;  ///< anchor z offset; non-zero when the map's z is tied to GPS altitude
    int convention = kGpsAnchorUtmGrid;  ///< anchor convention the map stores (gps_utils.hpp)
  };

  /**
   * @brief Map the fix through the prior map's stored anchor (storedGpsAnchor()), as GpsFactor does.
   * @return std::nullopt if the map stores no usable anchor.
   */
  std::optional<FixInMap> fixInMap(const sensor_msgs::msg::NavSatFix & fix) const;

  /// @brief Whether a fix may place the vehicle: STATUS_FIX, valid lat/lon, and (if its covariance is
  ///        known) a 3-sigma horizontal error within gps_candidate_radius.
  bool usableFix(const sensor_msgs::msg::NavSatFix & fix) const;

  /// @brief What the usable fixes say about the motion since an earlier one.
  struct Shift
  {
    double distance;  ///< largest horizontal distance (m) of a later fix from it
    double stamp;  ///< the newest fix's stamp (s)
  };

  /**
   * @brief How far the GPS antenna got since the fix @p used.
   * @param used_position Position of @p used in the map.
   * @return The largest distance over every usable fix since. std::nullopt (motion unknown) if there is
   *         none, or the newest one is more than handoff.max_age old (GPS dropout).
   */
  std::optional<Shift> shiftSince(const sensor_msgs::msg::NavSatFix & used, const Eigen::Vector3d & used_position);

  /// @brief GICP result from one yaw seed.
  struct SeedResult
  {
    double yaw_seed;
    small_gicp::RegistrationResult result;
    double score;  ///< GICP error per inlier (lower is better)
  };

  /// @brief The prior map's keyframes (index-aligned arrays). Those a tracking session added are left out: a
  ///        lost tracker may have placed them.
  struct PriorKeyframes
  {
    std::vector<int> cloud_index;  ///< index in the map's keyframe arrays
    std::vector<Eigen::Vector2d> xy;
    pcl::PointCloud<PoseType> poses;
    std::vector<gtsam::Key> keys;
    std::uint64_t generation = 0;  ///< MapManager::generation() of the snapshot
  };

  PriorKeyframes priorKeyframes() const;

  /// @brief base_link's attitude at a scan, from the nearest IMU sample (level if there is none).
  struct ScanAttitude
  {
    double roll = 0.0;
    double pitch = 0.0;
    std::optional<double> yaw;  ///< ENU heading, if the sample is within imu_max_age of the scan
  };

  ScanAttitude attitudeAt(double scan_stamp);

  /// @brief What all GICP runs of one attempt share.
  struct Attempt
  {
    small_gicp::PointCloud::Ptr scan;  ///< downsampled live scan in base_link
    small_gicp::PointCloud::Ptr submap;  ///< map frame
    std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> submap_tree;
    Eigen::Vector3d map_guess;  ///< the fix in the map (antenna position)
    Eigen::Vector3d lever;  ///< lever arm of the map's anchor
    double roll;  ///< initial attitude and height
    double pitch;
    double z;
    double gps_tolerance;  ///< max(max_gps_deviation, 3 sigma of the fix) (m)
  };

  /// @brief The usable fix nearest to the scan (an unusable one does not hide it), or std::nullopt (logged).
  std::optional<sensor_msgs::msg::NavSatFix> fixNearestScan(double scan_stamp);

  /// @brief True if the attempt should be given up (requestCancel()); logs it. For use before costly steps.
  bool cancelled() const;

  /**
   * @brief Make cached_submap_ the submap around a position, reusing the cache if its keyframes are the same.
   * @param seed_keyframe Index into @p prior of a keyframe that must be in it.
   * @return False if cancelled or no keyframe has a cloud (logged).
   */
  bool updateSubmap(const PriorKeyframes & prior, const Eigen::Vector2d & position, int seed_keyframe);

  /// @brief GICP from one yaw seed, scan (base_link) -> submap (map frame). std::nullopt if it did not converge.
  std::optional<SeedResult> runSeed(const Attempt & attempt, double yaw) const;

  /**
   * @brief Run the seeds at heading -/+ spread if they can help (wantHeadingSpreadSeeds()).
   * @param on_reject Run them also if nothing was accepted so far.
   * @param yaw_seeds The seeds run so far; the new ones are appended.
   * @param seed_results Their results; the new ones go right after the heading seed's.
   * @return Whether they ran.
   */
  bool runSpreadSeeds(
    const Attempt & attempt,
    double heading_seed,
    bool on_reject,
    std::vector<double> & yaw_seeds,
    std::vector<SeedResult> & seed_results) const;

  /// @brief The map pose of base_link that a GICP result stands for.
  static gtsam::Pose3 poseOf(const SeedResult & sr);

  /// @brief Horizontal distance of a pose from the GPS position, with the lever arm at the pose's attitude.
  static double gpsDeviation(const Attempt & attempt, const gtsam::Pose3 & pose);

  /// @brief Whether the error per inlier and the tight inlier ratio pass.
  bool fits(const Attempt & attempt, const SeedResult & sr) const;

  /**
   * @brief Decide whether tracking can start from an accepted pose: it is fresh, or the vehicle has not moved
   *        since the scan.
   *
   * A yaw sweep takes seconds, after which a moving vehicle is tens of metres away. Then the yaw, which is what
   * took the time, is kept as hint_, and the next attempt runs on a newer scan with that seed alone.
   *
   * @param imu_yaw IMU heading at the scan, for the hint.
   * @param fix The fix the attempt used, at @p fix_position in the map.
   * @return The last time the vehicle is known to have been at @p pose, or std::nullopt: do not hand it over.
   */
  std::optional<double> handoffStamp(
    const gtsam::Pose3 & pose,
    double scan_stamp,
    const std::optional<double> & imu_yaw,
    const sensor_msgs::msg::NavSatFix & fix,
    const Eigen::Vector3d & fix_position);

  /**
   * @brief Merge the keyframes' clouds into a world-frame submap, preprocess it and cache it.
   * @param indices Keyframe indices into @p key_poses.
   * @param keys GTSAM keys of the same keyframes (cache key).
   * @param key_poses Keyframe poses (map frame).
   * @return False if no keyframe has a cloud under pointcloud_from (logged).
   */
  bool buildSubmap(
    const std::vector<int> & indices,
    const std::vector<gtsam::Key> & keys,
    const pcl::PointCloud<PoseType> & key_poses);

  /**
   * @brief Fraction of scan points with a submap point within inlier_distance at a pose.
   * @param scan Downsampled live scan in base_link.
   * @param tree KD-tree of the world-frame submap.
   * @param T_map_base Candidate pose.
   */
  double tightInlierRatio(
    const small_gicp::PointCloud & scan,
    const small_gicp::KdTree<small_gicp::PointCloud> & tree,
    const Eigen::Isometry3d & T_map_base) const;

  // Subscriptions
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  // Preprocessed submap of the last attempt, reused while its keyframe set is unchanged
  small_gicp::PointCloud::Ptr cached_submap_;
  std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> cached_submap_tree_;
  std::vector<gtsam::Key> cached_submap_keys_;
  std::uint64_t cached_submap_generation_ = 0;  ///< MapManager::generation() the cache was built under
  int imu_seed_failures_ = 0;  ///< Consecutive failed IMU-heading-only attempts (SLAM thread)

  /// The yaw of an accepted result that was too old to hand over (handoff.max_age). The next attempt runs
  /// GICP from it alone, turned by the IMU since (SLAM thread).
  struct YawHint
  {
    double yaw;  ///< map yaw of base_link at the scan
    std::optional<double> imu_yaw;  ///< IMU heading at the scan, if there was a sample near it
    double stamp;  ///< scan stamp
  };

  std::optional<YawHint> hint_;
  std::size_t last_yaw_seeds_ = 0;  ///< GICP seeds of the last attempt (tests)

  // Buffered sensor data
  std::deque<sensor_msgs::msg::NavSatFix> gps_queue_;
  mutable std::mutex gps_lock_;

  sensor_msgs::msg::PointCloud2::SharedPtr latest_scan_msg_;
  std::mutex scan_lock_;

  struct ImuAttitude
  {
    double stamp;
    double roll;
    double pitch;
    double yaw;  ///< base_link ENU heading
  };

  std::deque<ImuAttitude> imu_queue_;  ///< the last kImuHistory s: an attempt looks up its scan's stamp
  std::mutex imu_lock_;

  std::atomic<bool> active_{false};
  /// Relocalizing: buffer scans and the IMU attitude. The scan callback tests it under scan_lock_. Fixes
  /// are kept whenever active.
  std::atomic<bool> armed_{false};

  // base_link ← lidar TF (resolved once)
  Eigen::Isometry3d T_base_lidar_ = Eigen::Isometry3d::Identity();
  bool has_lidar_tf_ = false;

  // base_link ← imu TF (resolved once)
  Eigen::Matrix3d R_base_imu_ = Eigen::Matrix3d::Identity();
  bool has_imu_tf_ = false;

  std::string base_link_frame_;
  std::string imu_frame_;

  // Parameters
  double gps_candidate_radius_ = 30.0;  ///< Keyframes, and any accepted result, within this of the GPS position (m)
  double fitness_threshold_ = 1.0;  ///< Max GICP error per inlier to accept
  double inlier_distance_ = 0.5;  ///< Radius for the tight inlier recount (m)
  double min_inlier_ratio_ = 0.5;  ///< Min fraction of scan points within inlier_distance of the submap
  double max_gps_deviation_ = 10.0;  ///< Results this near GPS (m; 3 sigma if larger) go first, see judgeGpsIcpSeeds()
  double ambiguity_ratio_ = 1.5;  ///< Runner-up at a different pose must score worse than this x best
  int max_candidates_ = 40;  ///< Max keyframes merged into the submap
  double candidate_bin_size_ = 2.0;  ///< Keep one keyframe (the nearest) per cell of this size (m); <= 0 disables
  double max_scan_age_ = 1.0;  ///< Max age of the scan at the attempt (s); <= 0 disables
  double max_fix_scan_dt_ = 0.5;  ///< Max |fix stamp - scan stamp| (s); <= 0 disables
  double handoff_max_age_ = 0.5;  ///< A result older than this (s) is handed over only if not moved; <= 0: always
  double handoff_max_shift_ = 0.5;  ///< "Not moved": every fix since the one used is within this (m) of it
  int max_iterations_ = 100;
  double scan_ds_resolution_ = 0.5;
  double submap_leaf_size_ = 0.4;
  double max_correspondence_distance_ = 2.0;
  int num_threads_ = 4;
  int num_neighbors_ = 10;
  std::string pointcloud_from_;
  std::string gps_from_;
  bool use_imu_heading_ = true;  ///< Seed GICP yaw from the IMU's absolute ENU heading
  double imu_heading_spread_deg_ = 2.5;  ///< Also seed at the IMU heading -/+ this (deg); <= 0: heading alone
  /// The spread seeds run when the heading seed's accepted result scores above this error/inlier, or
  /// nothing is accepted (wantHeadingSpreadSeeds()); <= 0: on every IMU-seeded attempt
  double imu_heading_spread_error_ = 0.15;
  int num_yaw_seeds_ = 8;  ///< Yaw seeds (evenly spaced) when no IMU heading is available
  bool trust_flagged_orientation_ = false;  ///< Use IMU orientation even if orientation_covariance[0] < 0
  double imu_max_age_ = 0.5;  ///< Max |IMU stamp - scan stamp| for the heading seed (s); <= 0 disables
  std::string lidar_frame_;
  CloudRangeFilter range_filter_;  ///< min_range / max_range applied to the live scan, 0 = no limit
};

}  // namespace eidos
