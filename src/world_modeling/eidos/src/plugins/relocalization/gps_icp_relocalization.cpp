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

#include "eidos/plugins/relocalization/gps_icp_relocalization.hpp"

#include <pcl/filters/voxel_grid.h>
#include <tf2_ros/buffer.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <small_gicp/registration/registration_helper.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/utils/conversions.hpp"
#include "eidos/utils/gps_utils.hpp"
#include "eidos/utils/small_gicp_ros.hpp"

namespace eidos
{

constexpr double kClockJumpBack = 1.0;  // s; a sample this much older than the newest one means time went back
constexpr double kGpsHistory = 10.0;  // s; recent fixes kept, for the scan's fix and the motion during the attempt
constexpr size_t kMaxQueuedFixes = 1000;  // bounds memory only

// Two results that differ by more than this are different poses (ambiguity check)
constexpr double kDistinctPoseDistance = 2.0;  // m
constexpr double kDistinctPoseAngle = 20.0 * M_PI / 180.0;  // rad

// Failed IMU-heading-seeded attempts before one attempt sweeps all yaw seeds
constexpr int kImuSeedFailuresBeforeSweep = 3;

// How long the yaw of a result that was too old to hand over may seed the next attempt (s): the relative IMU yaw
// drifts far less than the heading spread over this time.
constexpr double kHintLifetime = 10.0;
// IMU attitudes kept (s): the attitude at the scan is read only after the submap has been built, which takes seconds.
constexpr double kImuHistory = 10.0;

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------
void GpsIcpRelocalization::onInitialize()
{
  std::string prefix = name_;

  // declareParameterOnce: the node keeps its parameters when EidosNode re-creates the plugins on configure.
  const std::string gps_topic = declareParameterOnce(node_, prefix + ".gps_topic", "gps/fix");
  const std::string lidar_topic = declareParameterOnce(node_, prefix + ".lidar_topic", "velodyne_points");
  const std::string imu_topic = declareParameterOnce(node_, prefix + ".imu_topic", "/imu/data");
  lidar_frame_ = declareParameterOnce(node_, prefix + ".lidar_frame", "velodyne");
  imu_frame_ = declareParameterOnce(node_, prefix + ".imu_frame", "imu_link");
  gps_candidate_radius_ = declareParameterOnce(node_, prefix + ".gps_candidate_radius", gps_candidate_radius_);
  fitness_threshold_ = declareParameterOnce(node_, prefix + ".fitness_threshold", fitness_threshold_);
  max_iterations_ = declareParameterOnce(node_, prefix + ".max_icp_iterations", max_iterations_);
  scan_ds_resolution_ = declareParameterOnce(node_, prefix + ".scan_ds_resolution", scan_ds_resolution_);
  submap_leaf_size_ = declareParameterOnce(node_, prefix + ".submap_leaf_size", submap_leaf_size_);
  max_correspondence_distance_ =
    declareParameterOnce(node_, prefix + ".max_correspondence_distance", max_correspondence_distance_);
  num_threads_ = declareParameterOnce(node_, prefix + ".num_threads", num_threads_);
  num_neighbors_ = declareParameterOnce(node_, prefix + ".num_neighbors", num_neighbors_);
  pointcloud_from_ = declareParameterOnce(node_, prefix + ".pointcloud_from", "liso_factor/cloud");
  gps_from_ = declareParameterOnce(node_, prefix + ".gps_from", "gps_factor");
  use_imu_heading_ = declareParameterOnce(node_, prefix + ".use_imu_heading", use_imu_heading_);
  imu_heading_spread_deg_ = declareParameterOnce(node_, prefix + ".imu_heading_spread_deg", imu_heading_spread_deg_);
  imu_heading_spread_error_ =
    declareParameterOnce(node_, prefix + ".imu_heading_spread_error", imu_heading_spread_error_);
  max_candidates_ = declareParameterOnce(node_, prefix + ".max_candidates", max_candidates_);
  candidate_bin_size_ = declareParameterOnce(node_, prefix + ".candidate_bin_size", candidate_bin_size_);
  max_scan_age_ = declareParameterOnce(node_, prefix + ".max_scan_age", max_scan_age_);
  max_fix_scan_dt_ = declareParameterOnce(node_, prefix + ".max_fix_scan_dt", max_fix_scan_dt_);
  handoff_max_age_ = declareParameterOnce(node_, prefix + ".handoff.max_age", handoff_max_age_);
  handoff_max_shift_ = declareParameterOnce(node_, prefix + ".handoff.max_shift", handoff_max_shift_);
  inlier_distance_ = declareParameterOnce(node_, prefix + ".inlier_distance", inlier_distance_);
  min_inlier_ratio_ = declareParameterOnce(node_, prefix + ".min_inlier_ratio", min_inlier_ratio_);
  max_gps_deviation_ = declareParameterOnce(node_, prefix + ".max_gps_deviation", max_gps_deviation_);
  ambiguity_ratio_ = declareParameterOnce(node_, prefix + ".ambiguity_ratio", ambiguity_ratio_);
  num_yaw_seeds_ = declareParameterOnce(node_, prefix + ".yaw_seeds", num_yaw_seeds_);
  trust_flagged_orientation_ =
    declareParameterOnce(node_, prefix + ".trust_flagged_orientation", trust_flagged_orientation_);
  imu_max_age_ = declareParameterOnce(node_, prefix + ".imu_max_age", imu_max_age_);
  // Use LISO's range limits, so that the live scan sees what the map holds.
  range_filter_.min_range = declareParameterOnce(node_, prefix + ".min_range", range_filter_.min_range);
  range_filter_.max_range = declareParameterOnce(node_, prefix + ".max_range", range_filter_.max_range);
  node_->get_parameter("frames.base_link", base_link_frame_);

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = callback_group_;

  gps_sub_ = node_->create_subscription<sensor_msgs::msg::NavSatFix>(
    gps_topic,
    rclcpp::SensorDataQoS(),
    std::bind(&GpsIcpRelocalization::gpsCallback, this, std::placeholders::_1),
    sub_opts);

  lidar_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    lidar_topic,
    rclcpp::SensorDataQoS(),
    std::bind(&GpsIcpRelocalization::lidarCallback, this, std::placeholders::_1),
    sub_opts);

  imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
    imu_topic,
    rclcpp::SensorDataQoS(),
    std::bind(&GpsIcpRelocalization::imuCallback, this, std::placeholders::_1),
    sub_opts);

  RCLCPP_INFO(node_->get_logger(), "[%s] initialized (GPS+GICP, lidar=%s)", name_.c_str(), lidar_topic.c_str());
}

void GpsIcpRelocalization::activate()
{
  // A map may have been loaded while inactive.
  releaseRelocalizationData();
  {
    std::lock_guard<std::mutex> lock(gps_lock_);
    gps_queue_.clear();
  }
  armed_ = true;
  active_ = true;
  RCLCPP_INFO(node_->get_logger(), "[%s] activated", name_.c_str());
}

void GpsIcpRelocalization::deactivate()
{
  // The submap cache is dropped in activate(), not here, where a tick may still be running tryRelocalize().
  active_ = false;
  RCLCPP_INFO(node_->get_logger(), "[%s] deactivated", name_.c_str());
}

void GpsIcpRelocalization::onCleanup()
{
  // EidosNode destroys the plugin after this returns, so no callback may start from here on.
  gps_sub_.reset();
  lidar_sub_.reset();
  imu_sub_.reset();
}

void GpsIcpRelocalization::onRelocalizationEnd()
{
  // Frees the submap (up to max_candidates full keyframe clouds and its kd-tree) and the last scan. Runs on the SLAM
  // thread, like tryRelocalize().
  armed_ = false;
  releaseRelocalizationData();
  RCLCPP_INFO(node_->get_logger(), "[%s] relocalization over, buffers released", name_.c_str());
}

void GpsIcpRelocalization::onRelocalizationBegin(const std::optional<gtsam::Pose3> & /*last_pose*/)
{
  // The last pose is not used: the GPS fix already bounds the search.
  armed_ = true;
}

void GpsIcpRelocalization::releaseRelocalizationData()
{
  // The caller clears the flag first and the callback tests it under the same lock, so no scan is stored after this.
  {
    std::lock_guard<std::mutex> lock(scan_lock_);
    latest_scan_msg_.reset();
  }
  cached_submap_.reset();
  cached_submap_tree_.reset();
  cached_submap_keys_.clear();
  imu_seed_failures_ = 0;
  hint_.reset();
}

// ---------------------------------------------------------------------------
// Callbacks — buffer latest sensor data
// ---------------------------------------------------------------------------
void GpsIcpRelocalization::gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
{
  // Also while tracking: canRelocalize() needs the newest fixes.
  std::lock_guard<std::mutex> lock(gps_lock_);
  if (!active_) return;
  // Time went back (bag loop, clock reset): the older fixes would pass for the newest ones.
  if (
    !gps_queue_.empty() &&
    rclcpp::Time(msg->header.stamp).seconds() < rclcpp::Time(gps_queue_.back().header.stamp).seconds() - kClockJumpBack)
  {
    gps_queue_.clear();
  }
  gps_queue_.push_back(*msg);
  const rclcpp::Time newest(msg->header.stamp);
  while (gps_queue_.size() > kMaxQueuedFixes ||
         (newest - rclcpp::Time(gps_queue_.front().header.stamp)).seconds() > kGpsHistory)
  {
    gps_queue_.pop_front();
  }
}

void GpsIcpRelocalization::lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  // The scan is converted and preprocessed only in tryRelocalize(), so it costs nothing while tracking.
  std::lock_guard<std::mutex> lock(scan_lock_);
  if (!active_ || !armed_) return;
  latest_scan_msg_ = msg;
}

small_gicp::PointCloud::Ptr GpsIcpRelocalization::preprocessScan(const sensor_msgs::msg::PointCloud2 & msg)
{
  // base_link <- lidar TF, resolved once
  if (!has_lidar_tf_) {
    try {
      auto tf_msg = tf_->lookupTransform(base_link_frame_, lidar_frame_, tf2::TimePointZero);
      const auto & t = tf_msg.transform.translation;
      const auto & r = tf_msg.transform.rotation;
      T_base_lidar_ = Eigen::Isometry3d::Identity();
      T_base_lidar_.translation() = Eigen::Vector3d(t.x, t.y, t.z);
      T_base_lidar_.linear() = Eigen::Quaterniond(r.w, r.x, r.y, r.z).toRotationMatrix();
      has_lidar_tf_ = true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        5000,
        "[%s] no TF %s -> %s for the LiDAR scan: %s",
        name_.c_str(),
        base_link_frame_.c_str(),
        lidar_frame_.c_str(),
        e.what());
      return nullptr;
    }
  }

  std::string cloud_error;
  auto raw = fromRosMsg(msg, range_filter_, &cloud_error);
  if (!cloud_error.empty()) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] unusable LiDAR cloud: %s",
      name_.c_str(),
      cloud_error.c_str());
  }
  if (!raw || raw->empty()) return nullptr;

  for (size_t i = 0; i < raw->size(); i++) {
    Eigen::Vector4d & pt = raw->point(i);
    pt.head<3>() = T_base_lidar_ * pt.head<3>();
  }

  auto [ds, tree] = small_gicp::preprocess_points(*raw, scan_ds_resolution_, num_neighbors_, num_threads_);
  return ds;
}

void GpsIcpRelocalization::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  if (!active_ || !armed_) return;

  // base_link <- imu rotation, resolved once. No TF is needed if the orientation is already base_link's.
  if (!has_imu_tf_ && (imu_frame_.empty() || imu_frame_ == base_link_frame_)) {
    R_base_imu_ = Eigen::Matrix3d::Identity();
    has_imu_tf_ = true;
  }
  if (!has_imu_tf_) {
    try {
      auto tf_msg = tf_->lookupTransform(base_link_frame_, imu_frame_, tf2::TimePointZero);
      const auto & r = tf_msg.transform.rotation;
      R_base_imu_ = Eigen::Quaterniond(r.w, r.x, r.y, r.z).toRotationMatrix();
      has_imu_tf_ = true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        10000,
        "[%s] no TF %s -> %s for the IMU: %s",
        name_.c_str(),
        base_link_frame_.c_str(),
        imu_frame_.c_str(),
        e.what());
      return;
    }
  }

  // REP-145: a negative orientation_covariance[0] means "orientation not provided" (often sent as identity).
  if (msg->orientation_covariance[0] < 0.0 && !trust_flagged_orientation_) return;

  // IMU quaternion gives R_world_imu. Transform to body frame:
  // R_world_base = R_world_imu * R_imu_base = R_world_imu * inv(R_base_imu)
  Eigen::Quaterniond q_imu(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);
  if (q_imu.squaredNorm() < 0.5) return;
  q_imu.normalize();

  Eigen::Matrix3d R_world_base = q_imu.toRotationMatrix() * R_base_imu_.transpose();

  gtsam::Rot3 body_rot(R_world_base);

  std::lock_guard<std::mutex> lock(imu_lock_);
  const double stamp = rclcpp::Time(msg->header.stamp).seconds();
  if (!imu_queue_.empty() && stamp < imu_queue_.back().stamp - kClockJumpBack) imu_queue_.clear();
  imu_queue_.push_back({stamp, body_rot.roll(), body_rot.pitch(), headingOf(body_rot)});
  while (imu_queue_.front().stamp < stamp - kImuHistory) imu_queue_.pop_front();
}

// ---------------------------------------------------------------------------
// tryRelocalize — match live scan against prior map submap
// ---------------------------------------------------------------------------
std::optional<RelocalizationResult> GpsIcpRelocalization::tryRelocalize(  // NOLINT(readability/casting)
  double timestamp)
{
  if (!active_) return std::nullopt;

  const auto & map_manager = (*map_manager_);
  if (!map_manager.hasPriorMap()) {
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "[%s] no prior map loaded", name_.c_str());
    return std::nullopt;
  }

  // 1. The latest LiDAR scan. Its stamp is the time the result refers to. A scan left over from before a lidar dropout
  // must not be matched against fresh fixes.
  sensor_msgs::msg::PointCloud2::SharedPtr scan_msg;
  {
    std::lock_guard<std::mutex> lock(scan_lock_);
    scan_msg = latest_scan_msg_;
  }
  if (!scan_msg) {
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "[%s] waiting for LiDAR scan", name_.c_str());
    return std::nullopt;
  }
  const double scan_stamp = rclcpp::Time(scan_msg->header.stamp).seconds();
  if (max_scan_age_ > 0.0 && timestamp - scan_stamp > max_scan_age_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] latest LiDAR scan is %.2f s old (max_scan_age %.2f s)",
      name_.c_str(),
      timestamp - scan_stamp,
      max_scan_age_);
    return std::nullopt;
  }
  // This scan's result was already too old to hand over (step 9): keep the hint for a newer scan.
  if (hint_ && scan_stamp == hint_->stamp) return std::nullopt;

  // 2. The usable GPS fix nearest the scan
  const auto nearest_fix = fixNearestScan(scan_stamp);
  if (!nearest_fix) return std::nullopt;
  const sensor_msgs::msg::NavSatFix & latest_fix = *nearest_fix;

  // 3. The fix in the map frame, through the anchor the map stores.
  const auto fix_in_map = fixInMap(latest_fix);
  if (!fix_in_map) {
    RCLCPP_INFO_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 5000, "[%s] no utm_to_map offset in prior map", name_.c_str());
    return std::nullopt;
  }
  // The anchor maps a fix onto the point given by the lever arm it was made with. A map that stores none was anchored
  // without one: the fix maps onto base_link.
  const auto stored_lever = map_manager.retrieveGlobal<gtsam::Point3>(gps_from_ + "/anchor_lever");
  const Eigen::Vector3d lever =
    (stored_lever && stored_lever->allFinite()) ? Eigen::Vector3d(*stored_lever) : Eigen::Vector3d::Zero();
  const Eigen::Vector3d map_guess = fix_in_map->position;

  // 4. Prior keyframes near the GPS position, by horizontal distance only: GPS altitude is unrelated to map z when the
  // map was built without elevation.
  const PriorKeyframes prior = priorKeyframes();
  if (prior.xy.empty()) return std::nullopt;

  std::vector<int> candidate_indices = horizontalCandidates(prior.xy, map_guess.head<2>(), gps_candidate_radius_);

  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] GPS map_guess=(%.1f,%.1f) | %zu candidates within %.0fm | anchor lever arm (%.2f, %.2f, %.2f)%s, %s anchor",
    name_.c_str(),
    map_guess.x(),
    map_guess.y(),
    candidate_indices.size(),
    gps_candidate_radius_,
    lever.x(),
    lever.y(),
    lever.z(),
    stored_lever ? "" : " (none stored)",
    fix_in_map->convention == kGpsAnchorEnu ? "ENU" : "UTM grid");

  if (candidate_indices.empty()) {
    RCLCPP_INFO(node_->get_logger(), "[%s] no prior keyframes near GPS position", name_.c_str());
    return std::nullopt;
  }

  // Seed keyframe (initial z, and heading fallback): the horizontally nearest one. If the anchor carries elevation, the
  // nearest in 3D, so that a multi-level map picks the right level. Keyframes are base_link poses and the fix is the
  // antenna's, so compare at base_link's height.
  int best_candidate = candidate_indices[0];
  if (fix_in_map->anchor_z != 0.0 && std::isfinite(latest_fix.altitude)) {
    const Eigen::Vector3d base(map_guess.x(), map_guess.y(), map_guess.z() - lever.z());
    double best_d2 = std::numeric_limits<double>::max();
    for (int idx : candidate_indices) {
      const auto & kp = prior.poses.points[idx];
      const double d2 = (Eigen::Vector3d(kp.x, kp.y, kp.z) - base).squaredNorm();
      if (d2 < best_d2) {
        best_d2 = d2;
        best_candidate = idx;
      }
    }
  }

  if (cancelled()) return std::nullopt;

  small_gicp::PointCloud::Ptr live_scan = preprocessScan(*scan_msg);
  if (!live_scan || live_scan->empty()) return std::nullopt;

  // 5. Submap of the keyframes around the GPS position
  if (!updateSubmap(prior, map_guess.head<2>(), best_candidate)) return std::nullopt;

  // 6. Initial attitude: the IMU's roll/pitch, and yaw seeds. With an absolute IMU heading there is one seed, the map
  // heading it gives through the anchor. Without one, GICP runs from yaw_seeds evenly spaced yaws around the nearest
  // keyframe's (that yaw alone is only the direction the mapping run drove).
  const ScanAttitude attitude = attitudeAt(scan_stamp);
  std::optional<double> heading_seed;  // map yaw
  if (attitude.yaw && use_imu_heading_) heading_seed = wrapAngle(*attitude.yaw + fix_in_map->heading_offset);
  // After kImuSeedFailuresBeforeSweep failed attempts from the IMU heading, one attempt sweeps all yaws, in case the
  // IMU yaw is relative or magnetic or the map was anchored with a wrong heading.
  // A hint (step 9) replaces the heading for one attempt. If that attempt is rejected, the next goes on without it.
  const std::optional<YawHint> hint = std::exchange(hint_, std::nullopt);
  const bool hinted = hint && std::abs(scan_stamp - hint->stamp) <= kHintLifetime;
  if (hinted)
    heading_seed = wrapAngle(hint->yaw + (attitude.yaw && hint->imu_yaw ? *attitude.yaw - *hint->imu_yaw : 0.0));
  const bool sweep = !hinted && (!heading_seed || imu_seed_failures_ >= kImuSeedFailuresBeforeSweep);
  const bool spread_on_reject = hinted || sweep || imu_seed_failures_ == 0;
  std::vector<double> yaw_seeds =
    relocalizationYawSeeds(heading_seed, prior.poses.points[best_candidate].yaw, num_yaw_seeds_, sweep);
  if (!hinted) imu_seed_failures_ = sweep ? 0 : imu_seed_failures_ + 1;  // reset on success via onRelocalizationEnd()

  // 7. GICP from each seed
  const double cov_xy = std::max(latest_fix.position_covariance[0], latest_fix.position_covariance[4]);
  const bool cov_known = latest_fix.position_covariance_type != sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  const double gps_tolerance = (cov_known && std::isfinite(cov_xy) && cov_xy > 0.0)
                                 ? std::max(max_gps_deviation_, 3.0 * std::sqrt(cov_xy))
                                 : max_gps_deviation_;
  const Attempt attempt{
    live_scan,
    cached_submap_,
    cached_submap_tree_,
    map_guess,
    lever,
    attitude.roll,
    attitude.pitch,
    prior.poses.points[best_candidate].z,
    gps_tolerance};

  // The heading seed's result comes first (the order only breaks exact score ties).
  std::vector<SeedResult> seed_results;
  for (double yaw : yaw_seeds) {
    if (auto r = runSeed(attempt, yaw)) seed_results.push_back(*r);
  }
  const bool spread_run = heading_seed && imu_heading_spread_deg_ > 0.0 &&
                          runSpreadSeeds(attempt, *heading_seed, spread_on_reject, yaw_seeds, seed_results);

  last_yaw_seeds_ = yaw_seeds.size();
  if (cancelled()) return std::nullopt;
  if (seed_results.empty()) {
    RCLCPP_INFO(
      node_->get_logger(), "[%s] GICP did not converge from %zu yaw seed(s)", name_.c_str(), yaw_seeds.size());
    return std::nullopt;
  }
  std::vector<GpsIcpSeed> seeds;
  for (const auto & sr : seed_results) {
    const gtsam::Pose3 pose = poseOf(sr);
    seeds.push_back({pose, sr.score, gpsDeviation(attempt, pose), fits(attempt, sr)});
  }
  const GpsIcpVerdict verdict = judgeGpsIcpSeeds(seeds, gps_tolerance, gps_candidate_radius_, ambiguity_ratio_);
  const auto best_it = seed_results.begin() + static_cast<std::ptrdiff_t>(verdict.seed);
  const auto & result = best_it->result;
  const gtsam::Pose3 best_pose = poseOf(*best_it);

  // 8. Acceptance. GICP's own inlier count uses max_correspondence_distance, which ground and facade points satisfy
  // even for poses metres or tens of degrees off, so it does not separate right from wrong. All of these must hold:
  //  (a) GICP error per inlier <= fitness_threshold,
  //  (b) fraction of scan points with a submap point within inlier_distance >= min_inlier_ratio,
  //  (c) horizontal distance to GPS <= max(max_gps_deviation, 3 sigma), or, if no seed there passes (a) and (b),
  //      <= gps_candidate_radius: a GPS bias does not show in the covariance,
  //  (d) with several seeds, no clearly different pose scores within ambiguity_ratio of the best.
  const double tight_ratio = tightInlierRatio(*live_scan, *attempt.submap_tree, result.T_target_source);
  const double best_gps_dev = gpsDeviation(attempt, best_pose);

  std::string seeds_used = hinted          ? "yaw of the last result"
                           : !heading_seed ? "yaw sweep"
                                           : (sweep ? "IMU heading + yaw sweep" : "IMU heading");
  if (spread_run) {
    char spread_buf[48];
    std::snprintf(spread_buf, sizeof(spread_buf), ", heading -/+ %.1f deg", imu_heading_spread_deg_);
    seeds_used += spread_buf;
  }
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] GICP: converged (%zu/%zu seeds, %s, best seed %.1f deg, %s %.1f deg), error/inlier=%.3f "
    "(max %.3f), inliers within %.2fm=%.1f%% (min %.0f%%), GPS deviation=%.2fm (max %.2fm)%s",
    name_.c_str(),
    seed_results.size(),
    yaw_seeds.size(),
    seeds_used.c_str(),
    best_it->yaw_seed * 180.0 / M_PI,
    hinted ? "hint" : "IMU heading",
    heading_seed ? *heading_seed * 180.0 / M_PI : std::nan(""),
    best_it->score,
    fitness_threshold_,
    inlier_distance_,
    tight_ratio * 100.0,
    min_inlier_ratio_ * 100.0,
    best_gps_dev,
    verdict.gps_tolerance,
    verdict.ambiguous ? ", AMBIGUOUS" : "");

  if (!verdict.accepted) {
    RCLCPP_INFO(node_->get_logger(), "[%s] GICP result rejected", name_.c_str());
    return std::nullopt;
  }

  // 9. Hand it over only if tracking can start from it.
  const auto pose_stamp = handoffStamp(best_pose, scan_stamp, attitude.yaw, latest_fix, map_guess);
  if (!pose_stamp) return std::nullopt;

  // 10. The result
  const gtsam::Pose3 & relocalized_pose = best_pose;

  auto t = relocalized_pose.translation();
  auto rpy = relocalized_pose.rotation().rpy();
  RCLCPP_INFO(
    node_->get_logger(),
    "\033[32m[%s] RELOCALIZED: pos=(%.1f,%.1f,%.1f) rpy=(%.1f,%.1f,%.1f) "
    "error/inlier=%.3f inliers=%.0f%%\033[0m",
    name_.c_str(),
    t.x(),
    t.y(),
    t.z(),
    rpy(0) * 180.0 / M_PI,
    rpy(1) * 180.0 / M_PI,
    rpy(2) * 180.0 / M_PI,
    best_it->score,
    tight_ratio * 100.0);

  RelocalizationResult reloc_result;
  reloc_result.pose = relocalized_pose;
  reloc_result.fitness_score = best_it->score;
  // The keyframe nearest the result (not the GPS guess), as a map cloud index
  reloc_result.matched_keyframe_index = prior.cloud_index[horizontalCandidates(
    prior.xy, relocalized_pose.translation().head<2>(), std::numeric_limits<double>::max(), 0.0, 1)[0]];
  // The last time the vehicle is known to have been at this pose
  reloc_result.stamp = *pose_stamp;
  return reloc_result;
}

std::optional<sensor_msgs::msg::NavSatFix> GpsIcpRelocalization::fixNearestScan(double scan_stamp)
{
  std::lock_guard<std::mutex> lock(gps_lock_);
  if (gps_queue_.empty()) {
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "[%s] waiting for GPS", name_.c_str());
    return std::nullopt;
  }
  const sensor_msgs::msg::NavSatFix * nearest = nullptr;
  double nearest_dt = std::numeric_limits<double>::max();
  for (const auto & fix : gps_queue_) {
    if (!usableFix(fix)) continue;
    const double dt = std::abs(rclcpp::Time(fix.header.stamp).seconds() - scan_stamp);
    if (dt < nearest_dt) {
      nearest_dt = dt;
      nearest = &fix;
    }
  }
  if (!nearest) {
    RCLCPP_INFO_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] none of the last %zu GPS fixes is usable (newest: status %d, variance %.1f m^2; needs lat/lon in UTM "
      "range and 3 sigma within %.0f m)",
      name_.c_str(),
      gps_queue_.size(),
      gps_queue_.back().status.status,
      std::max(gps_queue_.back().position_covariance[0], gps_queue_.back().position_covariance[4]),
      gps_candidate_radius_);
    return std::nullopt;
  }
  if (max_fix_scan_dt_ > 0.0 && nearest_dt > max_fix_scan_dt_) {
    RCLCPP_INFO_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] nearest usable GPS fix is %.2f s from the scan (max_fix_scan_dt %.2f s)",
      name_.c_str(),
      nearest_dt,
      max_fix_scan_dt_);
    return std::nullopt;
  }
  return *nearest;
}

GpsIcpRelocalization::PriorKeyframes GpsIcpRelocalization::priorKeyframes() const
{
  // One snapshot, so that the indices of keys, poses and flags agree.
  const auto snap = map_manager_->getKeyframeSnapshot(false);
  PriorKeyframes prior;
  prior.generation = snap.generation;
  if (snap.poses_6d) {
    for (size_t i = 0; i < snap.keys.size() && i < snap.poses_6d->size(); ++i) {
      if (i < snap.is_prior.size() && !snap.is_prior[i]) continue;
      const auto & kp = snap.poses_6d->points[i];
      prior.cloud_index.push_back(static_cast<int>(i));
      prior.xy.emplace_back(kp.x, kp.y);
      prior.poses.push_back(kp);
      prior.keys.push_back(snap.keys[i]);
    }
  }
  return prior;
}

bool GpsIcpRelocalization::updateSubmap(
  const PriorKeyframes & prior, const Eigen::Vector2d & position, int seed_keyframe)
{
  // The nearest keyframe per candidate_bin_size cell (repeat passes over a place add nothing new), at most
  // max_candidates, plus the seed keyframe.
  std::vector<int> submap_indices =
    horizontalCandidates(prior.xy, position, gps_candidate_radius_, candidate_bin_size_, max_candidates_);
  if (std::find(submap_indices.begin(), submap_indices.end(), seed_keyframe) == submap_indices.end()) {
    submap_indices.push_back(seed_keyframe);
  }
  // In map order: with the noise of the fix, keyframes about equally far away swap places, which would needlessly
  // invalidate the cache below.
  std::sort(submap_indices.begin(), submap_indices.end());
  std::vector<gtsam::Key> submap_keys;
  submap_keys.reserve(submap_indices.size());
  for (int idx : submap_indices) submap_keys.push_back(prior.keys[idx]);

  // Failed attempts repeat from about the same place. A map load bumps the generation.
  if (cached_submap_ && submap_keys == cached_submap_keys_ && prior.generation == cached_submap_generation_) {
    RCLCPP_DEBUG(node_->get_logger(), "[%s] reusing the submap of %zu keyframes", name_.c_str(), submap_keys.size());
    return true;
  }
  if (cancelled() || !buildSubmap(submap_indices, submap_keys, prior.poses)) return false;
  cached_submap_generation_ = prior.generation;
  return true;
}

GpsIcpRelocalization::ScanAttitude GpsIcpRelocalization::attitudeAt(double scan_stamp)
{
  ScanAttitude attitude;
  std::lock_guard<std::mutex> lock(imu_lock_);
  // The sample at the scan, not the newest one: the submap build before this can take seconds.
  const auto at_scan =
    std::min_element(imu_queue_.begin(), imu_queue_.end(), [scan_stamp](const auto & a, const auto & b) {
      return std::abs(a.stamp - scan_stamp) < std::abs(b.stamp - scan_stamp);
    });
  if (at_scan != imu_queue_.end()) {
    attitude.roll = at_scan->roll;
    attitude.pitch = at_scan->pitch;
    if (imu_max_age_ <= 0.0 || std::abs(at_scan->stamp - scan_stamp) <= imu_max_age_) attitude.yaw = at_scan->yaw;
  }
  return attitude;
}

bool GpsIcpRelocalization::cancelled() const
{
  if (!cancelRequested()) return false;
  RCLCPP_INFO(node_->get_logger(), "[%s] relocalization attempt cancelled (deactivating)", name_.c_str());
  return true;
}

std::optional<GpsIcpRelocalization::SeedResult> GpsIcpRelocalization::runSeed(const Attempt & attempt, double yaw) const
{
  if (cancelRequested()) return std::nullopt;

  small_gicp::RegistrationSetting setting;
  setting.type = small_gicp::RegistrationSetting::GICP;
  setting.max_correspondence_distance = max_correspondence_distance_;
  setting.max_iterations = max_iterations_;
  setting.num_threads = num_threads_;

  // The fix is the antenna's position: move it to base_link at the guessed attitude.
  gtsam::Rot3 init_rot = gtsam::Rot3::RzRyRx(attempt.roll, attempt.pitch, yaw);
  Eigen::Vector3d base_guess = attempt.map_guess - init_rot.matrix() * attempt.lever;
  // z comes from the seed keyframe (a base_link pose in the map), not from GPS altitude.
  base_guess.z() = attempt.z;
  gtsam::Pose3 init_pose(init_rot, gtsam::Point3(base_guess.x(), base_guess.y(), base_guess.z()));
  Eigen::Isometry3d init_guess;
  init_guess.matrix() = init_pose.matrix();

  auto r = small_gicp::align(*attempt.submap, *attempt.scan, *attempt.submap_tree, init_guess, setting);
  RCLCPP_DEBUG(
    node_->get_logger(),
    "[%s] GICP seed yaw=%.1f deg: converged=%d inliers=%zu error=%.1f",
    name_.c_str(),
    yaw * 180.0 / M_PI,
    r.converged,
    r.num_inliers,
    r.error);
  if (!r.converged || r.num_inliers == 0) return std::nullopt;
  return SeedResult{yaw, r, r.error / static_cast<double>(r.num_inliers)};
}

bool GpsIcpRelocalization::runSpreadSeeds(
  const Attempt & attempt,
  double heading_seed,
  bool on_reject,
  std::vector<double> & yaw_seeds,
  std::vector<SeedResult> & seed_results) const
{
  const auto best_so_far =
    std::min_element(seed_results.begin(), seed_results.end(), [](const SeedResult & a, const SeedResult & b) {
      return a.score < b.score;
    });
  const bool have_best = best_so_far != seed_results.end();
  if (!wantHeadingSpreadSeeds(
        have_best,
        have_best && best_so_far->yaw_seed == heading_seed,
        have_best && gpsDeviation(attempt, poseOf(*best_so_far)) <= attempt.gps_tolerance &&
          fits(attempt, *best_so_far),
        have_best ? best_so_far->score : 0.0,
        imu_heading_spread_error_,
        on_reject))
    return false;
  const double spread = imu_heading_spread_deg_ * M_PI / 180.0;
  const bool heading_converged = !seed_results.empty() && seed_results.front().yaw_seed == heading_seed;
  auto insert_at = seed_results.begin() + (heading_converged ? 1 : 0);
  for (double yaw : {wrapAngle(heading_seed - spread), wrapAngle(heading_seed + spread)}) {
    yaw_seeds.push_back(yaw);
    if (auto r = runSeed(attempt, yaw)) insert_at = seed_results.insert(insert_at, *r) + 1;
  }
  return true;
}

gtsam::Pose3 GpsIcpRelocalization::poseOf(const SeedResult & sr)
{
  return gtsam::Pose3(
    gtsam::Rot3(sr.result.T_target_source.rotation()), gtsam::Point3(sr.result.T_target_source.translation()));
}

double GpsIcpRelocalization::gpsDeviation(const Attempt & attempt, const gtsam::Pose3 & pose)
{
  const Eigen::Vector3d gps_base = attempt.map_guess - pose.rotation().matrix() * attempt.lever;
  return (pose.translation().head<2>() - gps_base.head<2>()).norm();
}

bool GpsIcpRelocalization::fits(const Attempt & attempt, const SeedResult & sr) const
{
  return sr.score <= fitness_threshold_ &&
         tightInlierRatio(*attempt.scan, *attempt.submap_tree, sr.result.T_target_source) >= min_inlier_ratio_;
}

std::optional<double> GpsIcpRelocalization::handoffStamp(
  const gtsam::Pose3 & pose,
  double scan_stamp,
  const std::optional<double> & imu_yaw,
  const sensor_msgs::msg::NavSatFix & fix,
  const Eigen::Vector3d & fix_position)
{
  const double age = node_->now().seconds() - scan_stamp;
  double pose_stamp = scan_stamp;
  if (handoff_max_age_ > 0.0 && age > handoff_max_age_) {
    const auto shift = shiftSince(fix, fix_position);
    if (!shift || shift->distance > handoff_max_shift_) {
      hint_ = YawHint{pose.rotation().yaw(), imu_yaw, scan_stamp};
      RCLCPP_INFO(
        node_->get_logger(),
        "[%s] GICP result accepted but not handed over: its scan is %.2f s old (handoff.max_age %.2f s) and the "
        "vehicle %s; repeating on the newest scan from its yaw %.1f deg",
        name_.c_str(),
        age,
        handoff_max_age_,
        shift ? ("moved " + std::to_string(shift->distance) + " m").c_str() : "may have moved (no recent GPS fix)",
        hint_->yaw * 180.0 / M_PI);
      return std::nullopt;
    }
    // The pose still holds at that fix. With the scan's stamp, a vehicle that pulls away now would have its new velocity
    // applied to the whole time it stood still.
    pose_stamp = shift->stamp;
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] the scan is %.2f s old, but the vehicle has not moved since (%.2f m): the pose is stamped with the newest "
      "GPS fix, %.2f s later",
      name_.c_str(),
      age,
      shift->distance,
      pose_stamp - scan_stamp);
  }
  return pose_stamp;
}

GpsIcpVerdict judgeGpsIcpSeeds(
  const std::vector<GpsIcpSeed> & seeds, double gps_tolerance, double candidate_radius, double ambiguity_ratio)
{
  const bool near_fit =
    std::any_of(seeds.begin(), seeds.end(), [&](const auto & s) { return s.fits && s.gps_deviation <= gps_tolerance; });
  const bool widened = !near_fit && candidate_radius > gps_tolerance;
  std::vector<double> scores;
  std::vector<bool> plausible;
  std::vector<RelocHypothesis> competitors;
  for (const auto & s : seeds) {
    scores.push_back(s.score);
    plausible.push_back(widened || s.gps_deviation <= gps_tolerance);
    if (plausible.back()) competitors.push_back({s.pose, s.score});
  }
  GpsIcpVerdict verdict{};
  verdict.seed = gpsIcpSeedToJudge(scores, plausible, ambiguity_ratio);
  verdict.gps_tolerance = widened ? candidate_radius : gps_tolerance;
  verdict.ambiguous = isAmbiguousMatch(competitors, ambiguity_ratio, kDistinctPoseDistance, kDistinctPoseAngle);
  const GpsIcpSeed & judged = seeds[verdict.seed];
  verdict.accepted = judged.fits && judged.gps_deviation <= verdict.gps_tolerance && !verdict.ambiguous;
  return verdict;
}

bool GpsIcpRelocalization::usableFix(const sensor_msgs::msg::NavSatFix & fix) const
{
  if (fix.status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) return false;
  if (!isValidUtmLatLon(fix.latitude, fix.longitude)) return false;
  if (fix.position_covariance_type == sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN) return true;
  const double cov_xy = std::max(fix.position_covariance[0], fix.position_covariance[4]);
  return std::isfinite(cov_xy) && 3.0 * std::sqrt(std::max(cov_xy, 0.0)) <= gps_candidate_radius_;
}

bool GpsIcpRelocalization::canRelocalize() const
{
  if (!active_) return false;
  std::optional<sensor_msgs::msg::NavSatFix> newest;
  {
    std::lock_guard<std::mutex> lock(gps_lock_);
    const auto it =
      std::find_if(gps_queue_.rbegin(), gps_queue_.rend(), [this](const auto & fix) { return usableFix(fix); });
    if (it != gps_queue_.rend()) newest = *it;
  }
  if (!newest) return false;
  // It must pair with a scan still to come: scans are not buffered while tracking. A fix far ahead of the clock is from
  // before the clock went back.
  if (max_fix_scan_dt_ > 0.0) {
    const double age = node_->now().seconds() - rclcpp::Time(newest->header.stamp).seconds();
    if (std::abs(age) > max_fix_scan_dt_) return false;
  }
  return fixInMap(*newest).has_value();
}

std::optional<GpsIcpRelocalization::Shift> GpsIcpRelocalization::shiftSince(
  const sensor_msgs::msg::NavSatFix & used, const Eigen::Vector3d & used_position)
{
  const double used_stamp = rclcpp::Time(used.header.stamp).seconds();
  std::vector<sensor_msgs::msg::NavSatFix> since;
  {
    std::lock_guard<std::mutex> lock(gps_lock_);
    // If the used fix has left the queue (an attempt longer than kGpsHistory), those right after it may be gone too.
    const auto is_used = [&](const auto & fix) { return fix.header.stamp == used.header.stamp; };
    if (std::none_of(gps_queue_.begin(), gps_queue_.end(), is_used)) return std::nullopt;
    for (const auto & fix : gps_queue_) {
      if (rclcpp::Time(fix.header.stamp).seconds() > used_stamp && usableFix(fix)) since.push_back(fix);
    }
  }
  if (since.empty()) return std::nullopt;
  Shift shift{0.0, rclcpp::Time(since.back().header.stamp).seconds()};
  if (node_->now().seconds() - shift.stamp > handoff_max_age_) return std::nullopt;
  // All of them: one fix that jumps back to the old place does not make a moving vehicle a parked one.
  for (const auto & fix : since) {
    const auto in_map = fixInMap(fix);
    if (!in_map) return std::nullopt;
    shift.distance = std::max(shift.distance, (in_map->position - used_position).head<2>().norm());
  }
  return shift;
}

std::optional<GpsIcpRelocalization::FixInMap> GpsIcpRelocalization::fixInMap(
  const sensor_msgs::msg::NavSatFix & fix) const
{
  const auto & map_manager = (*map_manager_);
  std::string note;
  const auto origin = map_manager.retrieveGlobal<gtsam::Point3>(gps_from_ + "/enu_origin");
  const auto stored = storedGpsAnchor(
    map_manager.retrieveGlobal<std::array<double, 5>>(gps_from_ + "/utm_to_map"),
    map_manager.retrieveGlobal<std::array<double, 5>>(gps_from_ + "/enu_to_map"),
    origin ? std::optional<Eigen::Vector3d>(Eigen::Vector3d(*origin)) : std::nullopt,
    &note);
  if (!note.empty()) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      30000,
      "[%s] %s; using gps_factor/utm_to_map (UTM grid, only exact at the anchor)",
      name_.c_str(),
      note.c_str());
  }
  if (!stored) return std::nullopt;

  FixInMap out;
  out.convention = stored->frame.convention;
  out.anchor_z = stored->anchor.offset.z();
  // Without an altitude, project at the anchor's height (map z 0).
  const double altitude = std::isfinite(fix.altitude) ? fix.altitude : stored->anchor.offset.z();
  const Eigen::Vector3d local = stored->frame.project(fix.latitude, fix.longitude, altitude);
  out.position = utmToMapFrame(local, stored->anchor.yaw, stored->anchor.offset);
  out.heading_offset = stored->frame.headingCorrection(fix.latitude, fix.longitude) - stored->anchor.yaw;
  return out;
}

bool GpsIcpRelocalization::buildSubmap(
  const std::vector<int> & indices, const std::vector<gtsam::Key> & keys, const pcl::PointCloud<PoseType> & key_poses)
{
  cached_submap_.reset();
  cached_submap_tree_.reset();
  cached_submap_keys_.clear();

  // Collect the clouds first, so that the merged cloud is allocated once.
  std::vector<std::pair<pcl::PointCloud<PointType>::Ptr, Eigen::Isometry3d>> clouds;
  size_t missing_clouds = 0, wrong_type_clouds = 0, total_points = 0;
  for (size_t n = 0; n < indices.size(); ++n) {
    const int idx = indices[n];
    const gtsam::Key key = keys[n];
    if (key == 0 || idx < 0 || static_cast<size_t>(idx) >= key_poses.size()) continue;

    auto cloud = map_manager_->retrieve<pcl::PointCloud<PointType>::Ptr>(key, pointcloud_from_);
    if (!cloud) {
      // retrieve() is empty both for a missing key and for data of another type.
      (map_manager_->hasKeyframeData(key, pointcloud_from_) ? wrong_type_clouds : missing_clouds)++;
      continue;
    }
    if (!*cloud || (*cloud)->empty()) continue;

    Eigen::Isometry3d T;
    T.matrix() = poseTypeToAffine3f(key_poses.points[idx]).matrix().cast<double>();
    total_points += (*cloud)->size();
    clouds.emplace_back(*cloud, T);
  }

  if (clouds.empty()) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] assembled submap is empty: of %zu candidate keyframes, %zu have no data under pointcloud_from "
      "'%s' and %zu hold another type there (expected pcl::PointCloud<PointType>::Ptr, e.g. 'liso_factor/cloud')",
      name_.c_str(),
      indices.size(),
      missing_clouds,
      pointcloud_from_.c_str(),
      wrong_type_clouds);
    return false;
  }

  small_gicp::PointCloud submap_merged;
  submap_merged.points.reserve(total_points);
  for (const auto & [cloud, T] : clouds) {
    for (const auto & pt : cloud->points) {
      Eigen::Vector3d p = T * Eigen::Vector3d(pt.x, pt.y, pt.z);
      submap_merged.points.emplace_back(p.x(), p.y(), p.z(), 1.0);
    }
  }

  auto [submap, submap_tree] =
    small_gicp::preprocess_points(submap_merged, submap_leaf_size_, num_neighbors_, num_threads_);
  cached_submap_ = submap;
  cached_submap_tree_ = submap_tree;
  cached_submap_keys_ = keys;

  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] submap: %zu keyframes, %zu raw -> %zu preprocessed pts",
    name_.c_str(),
    clouds.size(),
    submap_merged.size(),
    submap->size());
  return true;
}

double GpsIcpRelocalization::tightInlierRatio(
  const small_gicp::PointCloud & scan,
  const small_gicp::KdTree<small_gicp::PointCloud> & tree,
  const Eigen::Isometry3d & T_map_base) const
{
  if (scan.empty()) return 0.0;
  const double max_sq = inlier_distance_ * inlier_distance_;
  size_t inliers = 0;
  for (size_t i = 0; i < scan.size(); ++i) {
    Eigen::Vector4d q = scan.point(i);
    q.head<3>() = T_map_base * q.head<3>();
    size_t k_index = 0;
    double k_sq_dist = 0.0;
    if (tree.nearest_neighbor_search(q, &k_index, &k_sq_dist) == 1 && k_sq_dist <= max_sq) ++inliers;
  }
  return static_cast<double>(inliers) / static_cast<double>(scan.size());
}

}  // namespace eidos

PLUGINLIB_EXPORT_CLASS(eidos::GpsIcpRelocalization, eidos::RelocalizationPlugin)
