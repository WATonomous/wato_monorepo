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

#include <atomic>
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
#include <utility>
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
 * The GICP initial guess is dead-reckoned from the last match: the IMU's rotation, and travel along
 * base_link +x at the filtered forward speed, changed by the IMU's forward acceleration when that is
 * gravity-compensated. It must not assume the vehicle held still: at 10 Hz and 12 m/s consecutive
 * scans are 1.2 m apart, and one skipped scan makes it more than the default
 * max_correspondence_distance. It keeps dead-reckoning for as long as no scan matches, so a match
 * after a lidar outage starts from where the vehicle went.
 *
 * Re-acquiring (reacquire.gap > 0): when a scan fails to match and nothing has matched for
 * reacquire.gap seconds, LISO gives up on the submap of the place of the last match. That scan
 * becomes a new state at the dead-reckoned pose, and the submap restarts from it alone. After a short gap it
 * is tied to the previous LISO state by a BetweenFactor whose sigma grows with the gap; across a longer one
 * that is left to the IMU factor, or to the SLAM loop's loose tie if there is none. If another plugin has made
 * states since the last match, the scan is dead-reckoned from the newest of those instead, and tied to it.
 *
 * Threading:
 * - LiDAR callback: GICP matching, writes lock-free poses, caches factors.
 * - IMU callback (own callback group, so samples keep arriving while a scan is matched): warmup
 *   detection, buffers base-frame gyro + forward accel for the initial guess.
 * - SLAM loop: reads produceFactor() (lock-free via AtomicSlot).
 * - Submap rebuild: synchronous in lidarCallback (fixed window, fast).
 */
class LisoFactor : public FactorPlugin
{
public:
  LisoFactor() = default;
  ~LisoFactor() override = default;

  /// @brief Declare ROS parameters, create LiDAR/IMU subscriptions and odometry publishers.
  void onInitialize() override;

  /// @brief Enable subscriptions and begin processing LiDAR/IMU data.
  void activate() override;

  /// @brief Disable subscriptions and stop processing.
  void deactivate() override;

  /// @brief Returns true once IMU warmup (stationary detection + gravity alignment) is complete.
  bool isReady() const override
  {
    return imu_warmup_complete_.load(std::memory_order_acquire);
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

  /**
   * @brief Initialize submap against the prior map at the given relocalized pose.
   * @param initial_pose The relocalized pose in map frame to seed the submap around.
   */
  void onTrackingBegin(const gtsam::Pose3 & initial_pose) override;

  /**
   * @brief Rebuild the submap after an ISAM2 update and move the tracking poses with it.
   * @param optimized_values Full optimized GTSAM values after ISAM2 update.
   * @param graph_corrected Whether a significant correction (loop closure or GPS) occurred.
   */
  void onOptimizationComplete(const gtsam::Values & optimized_values, bool graph_corrected) override;

private:
  friend struct LisoFactorTestPeer;  ///< the tests that drive LISO directly

  /**
   * @brief Process incoming LiDAR scan: downsample, GICP match, cache result.
   * @param msg Incoming PointCloud2 message.
   */
  void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  /**
   * @brief Process incoming IMU: warmup stationarity detection, then buffer it for dead-reckoning.
   * @param msg Incoming IMU message.
   */
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  /// Body motion between two times, dead-reckoned from the buffered IMU samples.
  struct Motion
  {
    gtsam::Pose3 delta;  ///< pose at t1 in the body frame at t0
    double speed;  ///< forward speed at t1 (m/s)
  };

  /**
   * @brief Dead-reckon from t0 to t1 with the buffered gyro and forward acceleration.
   *
   * Travel is along base_link +x only. Past the newest sample, and across gaps between samples longer
   * than kMaxImuStep, rotation rate and acceleration are taken as zero.
   *
   * @param t0 Start time (the last match).
   * @param t1 End time (the scan to guess).
   * @param speed Forward speed at t0 (m/s).
   */
  Motion predictMotion(double t0, double t1, double speed) const;

  /// A state of another plugin in the graph: where LISO starts over from.
  struct GraphState
  {
    gtsam::Key key;
    double stamp;
    gtsam::Pose3 pose;
    double speed;  ///< forward (m/s), from the state at least kGraphSpeedInterval before it
  };

  /// @brief SLAM thread: the other plugins' states since LISO's newest one, with their optimized poses. Newest first.
  std::vector<GraphState> newestGraphStates(const gtsam::Values & optimized_values) const;

  /**
   * @brief Start over from a scan that did not match after a gap (see reacquire.gap).
   *
   * The scan is cached as a new state at the dead-reckoned pose, with a BetweenFactor whose sigma grows
   * with the gap: from `from` if it is set, otherwise from the previous LISO state, but in neither case
   * across a gap longer than kMaxLinkedGap. Scans are skipped until that state is optimized and the submap is rebuilt
   * from it alone.
   * @param gap Seconds since `from`, or since the last match.
   */
  void reacquire(
    const small_gicp::PointCloud::Ptr & scan,
    const pcl::PointCloud<PointType>::Ptr & pcl_cloud,
    double scan_time,
    const gtsam::Pose3 & pose,
    double speed,
    double gap,
    const std::optional<GraphState> & from);

  /**
   * @brief Rebuild the submap from recent keyframes (SLAM mode) and install it.
   * @param correction See installSubmap(). It is applied even if no new submap can be built.
   */
  void rebuildSubmap(const gtsam::Pose3 & correction = gtsam::Pose3());

  /**
   * @brief Swap in a new submap together with the map-frame correction that goes with it.
   *
   * Both change under submap_mtx_, so the LiDAR thread never matches a guess from before a graph
   * correction against a submap from after it. The correction is also applied to a cached,
   * not yet consumed match.
   *
   * @param submap New submap, or nullptr to keep the current one.
   * @param tree KD-tree of the new submap.
   * @param correction How far optimization moved the newest LISO state, as a map-frame transform.
   */
  void installSubmap(
    const small_gicp::PointCloud::Ptr & submap,
    const std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> & tree,
    const gtsam::Pose3 & correction);

  /// @brief Move the LiDAR thread's poses by any pending correction. Call with submap_mtx_ held.
  void applyPendingCorrection();

  /**
   * @brief Rebuild the submap from prior map keyframes near the given position (localization mode).
   * @param position Center position for prior map submap assembly.
   */
  void rebuildSubmapAtPosition(const Eigen::Vector3f & position);

  /**
   * @brief Collect GTSAM keys of recent states within a spatial radius via BFS.
   * @param start Starting key for the BFS search.
   * @param radius Maximum Euclidean distance from the start key's position.
   * @return Vector of keys within the radius.
   */
  std::vector<gtsam::Key> collectRecentStates(gtsam::Key start, double radius);

  // ---- State flags ----
  std::atomic<bool> first_scan_{true};
  std::atomic<bool> active_{false};
  std::atomic<bool> scan_received_{false};
  std::atomic<bool> submap_stale_{false};

  // ---- Cached submap ----
  small_gicp::PointCloud::Ptr cached_submap_;
  std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> cached_submap_tree_;
  mutable std::shared_mutex submap_mtx_;
  std::vector<GraphState> graph_states_;  ///< guarded by submap_mtx_: in the same map frame as the submap
  std::vector<GraphState> next_graph_states_;  ///< SLAM thread: goes in with the next installSubmap()

  // ---- Cached GICP result for produceFactor ----
  small_gicp::RegistrationResult cached_result_;
  gtsam::Pose3 cached_pose_;
  small_gicp::PointCloud::Ptr cached_cloud_;
  pcl::PointCloud<PointType>::Ptr cached_pcl_cloud_;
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
  std::atomic<double> last_match_time_{0.0};  ///< scan stamp of last_matched_pose_ (or of the re-acquired scan)
  double forward_speed_ = 0.0;  ///< m/s along base_link +x at last_match_time_, filtered over matches
  bool has_forward_speed_ = false;  ///< false until a second scan matched: the first measurement is taken whole

  // ---- IMU buffer + warmup ----
  struct ImuSample
  {
    double t;
    Eigen::Vector3d gyro;  ///< base frame (rad/s)
    double accel_x;  ///< base_link +x specific force (m/s^2)
  };

  std::deque<ImuSample> imu_buffer_;  ///< time-ordered, since the last match but at most kImuBufferSeconds
  mutable std::mutex imu_mtx_;
  rclcpp::CallbackGroup::SharedPtr imu_callback_group_;
  Eigen::Matrix3d R_base_imu_ = Eigen::Matrix3d::Identity();  ///< IMU thread only
  bool has_imu_tf_ = false;  ///< IMU thread only
  std::atomic<bool> imu_warmup_complete_{false};
  std::atomic<bool> use_accel_{false};  ///< the IMU's acceleration is gravity-compensated (seen at warmup)
  int imu_warmup_count_ = 0;
  int imu_warmup_samples_ = 200;
  double imu_stationary_gyr_threshold_ = 0.005;
  double warmup_accel_norm_sum_ = 0.0;
  Eigen::Vector4d warmup_quat_sum_{0, 0, 0, 0};
  bool warmup_quat_hemisphere_set_ = false;
  Eigen::Quaterniond warmup_quat_reference_;
  gtsam::Rot3 initial_gravity_orientation_;

  // ---- Incremental odometry (odom frame) ----
  gtsam::Pose3 incremental_pose_;
  gtsam::Pose3 prev_incremental_pose_;
  bool has_prev_incremental_ = false;
  double prev_odom_time_ = 0.0;

  // ---- Pending map-frame correction from SLAM optimization ----
  // Written by installSubmap (SLAM thread), consumed by applyPendingCorrection (LiDAR thread).
  gtsam::Pose3 pending_correction_;
  bool has_pending_correction_ = false;
  std::mutex correction_mtx_;

  // ---- Factor tracking ----
  gtsam::Point3 last_factor_position_ = gtsam::Point3(0, 0, 0);
  bool has_last_factor_ = false;
  gtsam::Key prev_liso_key_ = 0;
  gtsam::Pose3 prev_liso_pose_;
  bool has_prev_liso_ = false;
  // Newest LISO state known to be in the graph, then the ones made after it, with their poses.
  std::deque<std::pair<gtsam::Key, gtsam::Pose3>> unoptimized_;

  // ---- Re-acquiring after a gap (reacquire.gap > 0) ----
  bool cached_reacquire_ = false;  ///< guarded by result_mtx_: the cached result is a re-acquired scan
  gtsam::SharedNoiseModel reacquire_noise_;  ///< guarded by result_mtx_: its BetweenFactor's noise
  bool reacquire_linked_ = false;  ///< guarded by result_mtx_: false if it starts without a BetweenFactor
  /// Guarded by result_mtx_: another plugin's state the re-acquired one starts from, and the motion since.
  std::optional<std::pair<gtsam::Key, gtsam::Pose3>> reacquire_from_;
  std::atomic<bool> reacquire_pending_{false};  ///< until its state is optimized and the submap rebuilt
  gtsam::Key reacquire_key_ = 0;  ///< SLAM thread: that state
  std::uint64_t segment_start_index_ = 0;  ///< SLAM thread: submaps only use states from this index on
  std::size_t reacquisitions_ = 0;  ///< LiDAR thread

  // ---- Localization submap ----
  Eigen::Vector3f submap_center_{0, 0, 0};
  bool prior_map_submap_initialized_ = false;
  std::thread submap_rebuild_thread_;
  std::atomic<bool> submap_rebuilding_{false};

  // ---- Extrinsics ----
  Eigen::Isometry3d T_base_lidar_ = Eigen::Isometry3d::Identity();
  bool has_tf_ = false;

  // ---- Config ----
  bool add_factors_ = true;  ///< Whether to cache GICP results for factor graph
  std::string submap_source_ = "recent_keyframes";  ///< "recent_keyframes" or "prior_map"
  double scan_ds_resolution_ = 0.5;
  double submap_ds_resolution_ = 0.5;
  int num_neighbors_ = 10;
  double submap_radius_ = 20.0;
  int max_submap_states_ = 10;
  double max_correspondence_distance_ = 2.0;
  int max_iterations_ = 20;
  int num_threads_ = 16;
  int min_inliers_ = 50;
  double min_noise_ = 0.01;
  double min_scan_distance_ = 5.0;
  std::vector<double> odom_pose_cov_ = {0.01, 0.01, 0.005, 1e-6, 1e-6, 1e-6};
  std::vector<double> odom_twist_cov_ = {1e-4, 1e-4, 1e-8, 1e-10, 1e-10, 1e-6};
  std::string lidar_frame_ = "lidar";
  std::string imu_frame_ = "imu_link";
  std::string imu_topic_ = "/imu/data";
  std::string map_frame_ = "map";
  std::string odom_frame_ = "odom";
  std::string base_link_frame_ = "base_link";
  double reacquire_gap_ = 1.0;  ///< s without a match before an unmatched scan starts over (0: never)
  double max_match_gap_ = 0.0;  ///< s without a match after which even a matching scan starts over (0: never)
  std::vector<double> reacquire_sigma_ = {0.02, 1.0};  ///< [rot rad, trans m] of the re-acquired BetweenFactor
  std::vector<double> reacquire_sigma_per_s_ = {0.01, 1.0};  ///< added per s of gap
};

}  // namespace eidos
