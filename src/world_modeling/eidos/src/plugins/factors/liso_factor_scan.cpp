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

// The part of LisoFactor that handles one scan: reading and motion compensation, matching and judging the match, the
// first scan of a session that starts from a pose, and re-acquiring.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <string>

#include <small_gicp/registration/registration_helper.hpp>

#include "eidos/plugins/factors/liso_factor.hpp"
#include "eidos/utils/small_gicp_ros.hpp"

namespace eidos
{

constexpr int kDeskewIntervals = 32;  // the sweep's motion is sampled this often and interpolated in between
constexpr double kFailWarnSeconds = 5.0;  // at most one WARN summarizing failed matches per this many s
constexpr double kRecoveryInfoSeconds = 0.5;  // a match after a gap at least this long is logged at INFO
constexpr int kSettleProbeIterations = 4;  // retry_settle_tolerance: iterations probed (covers 2- and 4-cycles)
// SLAM on a prior map: the first scan is matched with this many times max_correspondence_distance, as the start pose
// has the error of the relocalization and of the motion predicted since
constexpr double kFirstScanCorrespondenceFactor = 2.0;
// planar_scan "auto": a scan within this RMS distance (m) of one plane is a 2D scan; a merged map, whose keyframes
// differ slightly in roll and pitch, within the second
constexpr double kPlanarScanRms = 1e-3;
constexpr double kPlanarMapRms = 0.05;
constexpr size_t kPlanarMinPoints = 100;  // smaller clouds do not decide planar_scan "auto"

// ==========================================================================
// Reading a scan
// ==========================================================================

small_gicp::PointCloud::Ptr LisoFactor::readScan(
  const sensor_msgs::msg::PointCloud2 & msg, PointTimes & times, std::string & error)
{
  small_gicp::PointCloud::Ptr cloud;
  if (!azimuth_times_) {
    cloud = fromRosMsg(msg, range_filter_, &error, time_request_, &times);
  } else {
    // Each point's time is derived from its azimuth in the LiDAR frame, so before the points are moved to base_link
    times = PointTimes();
    cloud = fromRosMsg(msg, range_filter_, &error);
    const double period = azimuth_period_ > 0.0 ? azimuth_period_ : sweep_period_.period();
    double swept = 0.0;
    std::string why;
    if (
      !cloud->empty() &&
      liso::azimuthTimes(cloud->points, period, azimuth_rotation_, azimuth_stamp_at_end_, times.values, why, &swept))
    {
      char buf[96];
      std::snprintf(
        buf, sizeof(buf), "%s, %.1f ms per turn", swept < 0.0 ? "clockwise" : "counterclockwise", period * 1e3);
      times.field = buf;
    } else if (!cloud->empty()) {
      times.error = "per-point times from the azimuth: " + why;
    }
  }
  for (auto & pt : cloud->points) pt.head<3>() = T_base_lidar_ * pt.head<3>();
  return cloud;
}

bool LisoFactor::deskew(
  small_gicp::PointCloud & cloud, const PointTimes & times, double header_stamp, double & scan_time)
{
  if (time_request_.field.empty()) return false;
  std::string off;
  liso::SweepTimes sweep;
  if (times.values.empty()) {
    const std::string fields =
      time_request_.field == "auto" ? std::string("t, time, timestamp, offset_time") : time_request_.field;
    off = !times.error.empty() ? times.error : "no per-point time field (" + fields + ")";
  } else if (!liso::resolveSweepTimes(times.values, header_stamp, kMaxSweepSeconds, sweep, off)) {
    off = "field '" + times.field + "': " + off;
  }
  const int state = off.empty() ? 1 : 0;
  if (state != deskew_state_) {
    deskew_state_ = state;
    if (state == 1 && azimuth_times_) {
      RCLCPP_INFO(
        node_->get_logger(),
        "[%s] motion-compensating scans with per-point times from the azimuth (%s, sweep %s at the header stamp, "
        "this sweep %.1f ms)",
        name_.c_str(),
        times.field.c_str(),
        azimuth_stamp_at_end_ ? "ending" : "starting",
        (sweep.t_ref - sweep.t_min) * 1e3);
    } else if (state == 1) {
      RCLCPP_INFO(
        node_->get_logger(),
        "[%s] motion-compensating scans with per-point times from field '%s' (%s, this sweep %.1f ms)",
        name_.c_str(),
        times.field.c_str(),
        sweep.absolute ? "absolute stamps" : "offsets from the header stamp",
        (sweep.t_ref - sweep.t_min) * 1e3);
    } else {
      RCLCPP_INFO(node_->get_logger(), "[%s] scans are not motion-compensated: %s", name_.c_str(), off.c_str());
    }
  }
  if (state == 0) return false;

  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  std::optional<Eigen::Vector3d> angular_velocity;
  {
    std::shared_lock lock(submap_mtx_);
    if (velocity_filter_.hasVelocity()) {
      velocity = velocity_filter_.velocity();
      angular_velocity = velocity_filter_.angularVelocity();
    }
  }
  const Eigen::Vector3d * fallback_rate = angular_velocity ? &*angular_velocity : nullptr;
  // The sweep may end after the header stamp, and its motion is integrated up to there
  waitForImuOnData(sweep.t_ref);
  liso::SweepMotion motion;
  {
    std::lock_guard lock(imu_mtx_);
    motion = liso::sweepMotion(sweep.t_min, sweep.t_ref, kDeskewIntervals, [&](double t) {
      return liso::constantVelocityMotion(
        liso::integrateGyro(imu_buffer_, t, sweep.t_ref, kMaxImuGap, fallback_rate), velocity, sweep.t_ref - t);
    });
  }
  liso::deskew(cloud.points, sweep.t, motion);
  scan_time = sweep.t_ref;
  return true;
}

bool LisoFactor::usePlanarCovariances(const small_gicp::PointCloud & cloud, bool is_scan)
{
  // Decided once, by the first cloud with enough points (a scan, or a prior-map submap built before the first scan),
  // and reported whatever planar_scan says
  int input = planar_input_.load();
  if (input < 0 && cloud.size() >= kPlanarMinPoints) {
    const double rms = planeRms(cloud);
    const int planar = rms < (is_scan ? kPlanarScanRms : kPlanarMapRms) ? 1 : 0;
    if (planar_input_.compare_exchange_strong(input, planar)) {
      input = planar;
      if (planar) {
        const bool has_prior = guess_prior_sigma_[0] > 0.0 || guess_prior_sigma_[1] > 0.0;
        if (planar_mode_ != 0 && has_prior) {
          RCLCPP_INFO(
            node_->get_logger(),
            "[%s] planar input (%s within %.1f mm RMS of one plane): using in-plane line covariances (planar_scan) "
            "with the motion prior (guess.prior_sigma)",
            name_.c_str(),
            is_scan ? "scan" : "map",
            rms * 1000.0);
        } else {
          RCLCPP_WARN(
            node_->get_logger(),
            "[%s] planar input (%s within %.1f mm RMS of one plane): %s. For a 2D scan set planar_scan auto "
            "together with guess.prior_sigma (liso_factor doc, 2D scans), or use Scan2DFactor, the plugin built "
            "for 2D lasers",
            name_.c_str(),
            is_scan ? "scan" : "map",
            rms * 1000.0,
            planar_mode_ == 0 ? "matched with small_gicp's default covariances, i.e. point-to-point within the plane "
                                "(planar_scan false): along walls the match sticks to where the last keyframe was"
                              : "using in-plane line covariances (planar_scan) without a motion prior "
                                "(guess.prior_sigma [0, 0]): along a corridor GICP then often does not converge");
        }
      }
    } else {
      input = planar_input_.load();
    }
  }
  // Scans and submaps always use the same covariance model
  if (planar_mode_ >= 0) return planar_mode_ == 1;
  return input == 1;
}

// ==========================================================================
// Matching
// ==========================================================================

small_gicp::RegistrationSetting LisoFactor::registrationSetting(double max_correspondence_distance) const
{
  small_gicp::RegistrationSetting setting;
  setting.type = small_gicp::RegistrationSetting::GICP;
  setting.max_correspondence_distance = max_correspondence_distance;
  setting.max_iterations = max_iterations_;
  setting.num_threads = num_threads_;
  setting.translation_eps = translation_eps_;
  setting.rotation_eps = rotation_eps_;
  return setting;
}

LisoFactor::ScanMatch LisoFactor::matchScan(
  const small_gicp::PointCloud & scan,
  const Eigen::Isometry3d & init_guess,
  const gtsam::Pose3 & motion,
  GuessSource guess_source,
  double gyro_uncovered,
  double since_match) const
{
  ScanMatch match;
  MotionPriorFactor prior;
  const small_gicp::RegistrationSetting setting = registrationSetting(max_correspondence_distance_);

  // Directions the scan does not constrain stay at the prediction
  if (since_match > 0.0) {
    prior.T_prior = init_guess;
    prior.information = liso::motionPriorInformation(
      motion,
      guess_source == GuessSource::kVelocity || guess_source == GuessSource::kOdometry,
      gyro_uncovered,
      guess_prior_sigma_,
      guess_prior_sigma_per_motion_,
      reacquire_sigma_per_s_without_gyro_);
  }
  const auto align = [&](const Eigen::Isometry3d & from, const small_gicp::RegistrationSetting & with) {
    return prior.active() ? alignWithPrior(*cached_submap_, scan, *cached_submap_tree_, from, with, prior)
                          : small_gicp::align(*cached_submap_, scan, *cached_submap_tree_, from, with);
  };

  small_gicp::RegistrationResult & result = match.result;
  result = align(init_guess, setting);
  if (stuckAtOptimum(result, init_guess, scan.size())) result.converged = true;
  // The iteration budget ran out while GICP was still moving. A result stuck at the guess converges after a few
  // iterations, so dropping these would favour stuck results over progressing ones: carry on once from where it
  // stopped, and accept only if that converges.
  if (retry_unconverged_ && !result.converged && static_cast<int>(result.iterations) + 1 >= max_iterations_) {
    match.retried = true;
    result = align(result.T_target_source, setting);
    // With tight wall-normal covariances (planar_scan, stacked 2D layers) the iterations can cycle between two to
    // four nearby poses forever, as correspondences switch between neighbouring points. If the next few iterations
    // stay within retry_settle_tolerance, accept where the pass stopped.
    if (!result.converged && settle_tolerance_[1] > 0.0) {
      small_gicp::RegistrationSetting probe = setting;
      probe.max_iterations = 1;
      Eigen::Isometry3d T = result.T_target_source;
      match.settled = true;
      for (int k = 0; k < kSettleProbeIterations && match.settled; ++k) {
        T = align(T, probe).T_target_source;
        const Eigen::Isometry3d moved = result.T_target_source.inverse() * T;
        match.settled = moved.translation().norm() <= settle_tolerance_[1] &&
                        Eigen::AngleAxisd(moved.linear()).angle() <= settle_tolerance_[0];
      }
      if (match.settled) result.converged = true;
    }
  }
  RCLCPP_DEBUG(
    node_->get_logger(),
    "[%s] GICP: converged=%d iterations=%zu%s error=%.6g inliers=%zu/%zu",
    name_.c_str(),
    result.converged,
    result.iterations + 1,
    match.settled   ? " (second pass, settled)"
    : match.retried ? " (second pass)"
                    : "",
    result.error,
    result.num_inliers,
    scan.size());
  return match;
}

void LisoFactor::judgeMatch(
  ScanMatch & match,
  const small_gicp::PointCloud & scan,
  const gtsam::Pose3 & predicted,
  GuessSource guess_source,
  double since_match,
  double scan_time) const
{
  const small_gicp::RegistrationResult & result = match.result;
  match.pose = liso::renormalized(
    gtsam::Pose3(gtsam::Rot3(result.T_target_source.rotation()), gtsam::Point3(result.T_target_source.translation())));
  // With a motion prediction, a match that ends farther than max_correspondence_distance from the guess most likely
  // slid (e.g. along a straight road). Without one the guess assumes standing still, so this is not checked.
  match.guess_offset = (match.pose.translation() - predicted.translation()).norm();
  // A hand-off velocity moves the guess too, but the seed pose it starts from has an error of its own, so only a
  // measured velocity counts
  const bool velocity_guess = guess_source == GuessSource::kVelocity && velocity_filter_.measured();
  const bool predicted_translation = velocity_guess || guess_source == GuessSource::kOdometry;
  match.error_per_inlier = result.num_inliers > 0 ? result.error / static_cast<double>(result.num_inliers) : 0.0;
  const bool poor_fit = max_error_per_inlier_ > 0.0 && match.error_per_inlier > max_error_per_inlier_;
  match.info = liso::analyzeMatch(
    result.H, result.num_inliers, gtsam::Vector6::Zero(), degeneracy_min_information_, degeneracy_sigma_);
  // After a gap the match must not fit much worse than the ones before (liso::isOffLevel), and after guess.max_gap
  // the guess is too uncertain to tell a right match from a false one near it
  match.fit = liso::MatchLevel{
    match.error_per_inlier,
    static_cast<double>(result.num_inliers) / static_cast<double>(std::max<size_t>(scan.size(), 1))};
  match.level = match_level_.level(scan_time);
  const bool off_level = liso::isOffLevel(since_match, velocity_guess, match.fit, match.level);
  const bool gap_too_long = velocity_guess && since_match > guess_max_gap_;
  const bool slid = predicted_translation && match.guess_offset > max_correspondence_distance_;
  // Every result, accepted or not: what the gates compare, with the recent level (-1: none yet)
  RCLCPP_DEBUG(
    node_->get_logger(),
    "[%s] match quality: stamp=%.6f since_match=%.4f guess=%s offset=%.4f gate=%.4f error/inlier=%.4g (level %.4g) "
    "inlier_fraction=%.4f (level %.4f) min_information=%.4g off_level=%d",
    name_.c_str(),
    scan_time,
    since_match,
    toString(guess_source),
    match.guess_offset,
    max_correspondence_distance_,
    match.error_per_inlier,
    match.level ? match.level->error_per_inlier : -1.0,
    match.fit.inlier_fraction,
    match.level ? match.level->inlier_fraction : -1.0,
    match.info.min_information,
    off_level);

  match.accepted = result.converged && static_cast<int>(result.num_inliers) >= min_inliers_ && !slid && !poor_fit &&
                   !off_level && !gap_too_long;
  // First failed test, in the order of fail_reasons_since_warn_
  match.fail_reason = !result.converged                                     ? 0
                      : static_cast<int>(result.num_inliers) < min_inliers_ ? 1
                      : slid                                                ? 2
                      : poor_fit                                            ? 3
                      : off_level                                           ? 4
                                                                            : 5;
}

void LisoFactor::reportFailedMatch(const ScanMatch & match, GuessSource guess_source, double since_match)
{
  ++consecutive_failures_;
  ++failures_since_warn_;
  if (consecutive_failures_ == 1) ++streaks_since_warn_;
  ++fail_reasons_since_warn_[match.fail_reason];
  // One WARN per kFailWarnSeconds at most, summarizing the failures since the previous one
  const double now = node_->now().seconds();
  const bool warn = now - last_fail_warn_ >= kFailWarnSeconds || now < last_fail_warn_;
  char failure[768];
  std::snprintf(
    failure,
    sizeof(failure),
    "[%s] GICP failed on %zu scans (%zu streaks; %zu not converged, %zu too few inliers, %zu slid from the guess, "
    "%zu poor fit, %zu off level, %zu after guess.max_gap) since the last such message; this one: converged=%d%s "
    "inliers=%zu (min=%d), moved %.2f m from the %s guess (max %.2f), error/inlier %.4f (max %.4f, recent %.4f), "
    "inlier fraction %.3f (recent %.3f); %zu in a "
    "row, %.2f s since the last match",
    name_.c_str(),
    failures_since_warn_,
    streaks_since_warn_,
    fail_reasons_since_warn_[0],
    fail_reasons_since_warn_[1],
    fail_reasons_since_warn_[2],
    fail_reasons_since_warn_[3],
    fail_reasons_since_warn_[4],
    fail_reasons_since_warn_[5],
    match.result.converged,
    match.retried ? " after a second pass" : "",
    match.result.num_inliers,
    min_inliers_,
    match.guess_offset,
    toString(guess_source),
    max_correspondence_distance_,
    match.error_per_inlier,
    max_error_per_inlier_,
    match.level ? match.level->error_per_inlier : 0.0,
    match.fit.inlier_fraction,
    match.level ? match.level->inlier_fraction : 0.0,
    consecutive_failures_,
    since_match);
  if (warn) {
    RCLCPP_WARN(node_->get_logger(), "%s", failure);
    last_fail_warn_ = now;
    failures_since_warn_ = 0;
    streaks_since_warn_ = 0;
    fail_reasons_since_warn_.fill(0);
  } else {
    RCLCPP_DEBUG(node_->get_logger(), "%s", failure);
  }
}

void LisoFactor::reportMatch(
  const ScanMatch & match, const Eigen::Isometry3d & init_guess, GuessSource guess_source, double since_match)
{
  if (consecutive_failures_ > 0) {
    char recovered[256];
    std::snprintf(
      recovered,
      sizeof(recovered),
      "[%s] matched again after %zu failed scans, %.2f s since the last match; the %s guess was off by %.2f m",
      name_.c_str(),
      consecutive_failures_,
      since_match,
      toString(guess_source),
      match.guess_offset);
    if (since_match >= kRecoveryInfoSeconds) {
      RCLCPP_INFO(node_->get_logger(), "%s", recovered);
    } else {
      RCLCPP_DEBUG(node_->get_logger(), "%s", recovered);
    }
    consecutive_failures_ = 0;
  }

  RCLCPP_DEBUG(
    node_->get_logger(),
    "[%s] GICP information: min %.3g per inlier along body (%.2f,%.2f,%.2f), error/inlier %.4g",
    name_.c_str(),
    match.info.min_information,
    match.info.min_direction.x(),
    match.info.min_direction.y(),
    match.info.min_direction.z(),
    match.error_per_inlier);
  if (match.info.degenerate_axes > 0) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      5000,
      "[%s] scan constrains %d translation direction(s) poorly (min information %.3g per inlier < %.3g, along "
      "body (%.2f,%.2f,%.2f)): factor sigma there raised to %.2f m",
      name_.c_str(),
      match.info.degenerate_axes,
      match.info.min_information,
      degeneracy_min_information_,
      match.info.min_direction.x(),
      match.info.min_direction.y(),
      match.info.min_direction.z(),
      degeneracy_sigma_);
  }

  RCLCPP_INFO_THROTTLE(
    node_->get_logger(),
    *node_->get_clock(),
    2000,
    "\033[36m[%s] GICP match: pos=(%.2f,%.2f,%.2f) yaw=%.2f° | "
    "guess (%s): pos=(%.2f,%.2f,%.2f) yaw=%.2f° | inliers=%zu\033[0m",
    name_.c_str(),
    match.pose.translation().x(),
    match.pose.translation().y(),
    match.pose.translation().z(),
    match.pose.rotation().yaw() * 180.0 / M_PI,
    toString(guess_source),
    init_guess.translation().x(),
    init_guess.translation().y(),
    init_guess.translation().z(),
    gtsam::Rot3(init_guess.rotation()).yaw() * 180.0 / M_PI,
    match.result.num_inliers);
}

// ==========================================================================
// Start from a pose and after a gap
// ==========================================================================

void LisoFactor::seedHandoffVelocity(
  const sensor_msgs::msg::PointCloud2 & previous,
  const small_gicp::PointCloud & scan,
  double scan_time,
  double since,
  std::uint64_t session)
{
  const double previous_stamp = rclcpp::Time(previous.header.stamp).seconds();
  if (!(scan_time - previous_stamp > 0.0 && scan_time - previous_stamp <= 2.0 * liso::kHandoffMaxDt)) return;
  // Motion-compensated by the gyro only: no velocity yet
  std::string error;
  PointTimes times;
  auto previous_cloud = readScan(previous, times, error);
  if (previous_cloud->empty()) return;
  double previous_time = previous_stamp;
  deskew(*previous_cloud, times, previous_stamp, previous_time);
  const double dt = scan_time - previous_time;
  if (!(dt >= liso::kHandoffMinDt && dt <= liso::kHandoffMaxDt)) return;
  auto [target, target_tree] = preprocessPoints(
    *previous_cloud, scan_ds_resolution_, num_neighbors_, num_threads_, usePlanarCovariances(*previous_cloud, true));
  if (target->empty()) return;

  // From standing still, turned by the gyro
  gtsam::Rot3 rotation;
  {
    std::lock_guard lock(imu_mtx_);
    rotation = liso::integrateGyro(imu_buffer_, previous_time, scan_time, kMaxImuGap, nullptr);
  }
  const small_gicp::RegistrationSetting setting = registrationSetting(max_correspondence_distance_);
  const Eigen::Isometry3d guess(gtsam::Pose3(rotation, gtsam::Point3(0, 0, 0)).matrix());
  auto result = small_gicp::align(*target, scan, *target_tree, guess, setting);
  if (retry_unconverged_ && !result.converged && static_cast<int>(result.iterations) + 1 >= max_iterations_) {
    result = small_gicp::align(*target, scan, *target_tree, result.T_target_source, setting);
  }
  const double error_per_inlier = result.num_inliers > 0 ? result.error / static_cast<double>(result.num_inliers) : 0.0;
  // Only a confident match with every translation direction constrained: along a featureless road the pair cannot
  // tell the speed
  const auto info = liso::analyzeMatch(
    result.H, result.num_inliers, gtsam::Vector6::Zero(), degeneracy_min_information_, degeneracy_sigma_);
  const bool ok = result.converged && static_cast<int>(result.num_inliers) >= min_inliers_ &&
                  !(max_error_per_inlier_ > 0.0 && error_per_inlier > max_error_per_inlier_) &&
                  info.degenerate_axes == 0;
  const gtsam::Pose3 moved(
    gtsam::Rot3(result.T_target_source.rotation()), gtsam::Point3(result.T_target_source.translation()));
  const liso::PairVelocity pair = liso::pairVelocity(moved, dt);
  const double speed = pair.velocity.norm();
  if (!ok || !liso::usableHandoff(dt, speed)) {
    RCLCPP_DEBUG(
      node_->get_logger(),
      "[%s] hand-off velocity not used: %s (pair %.3f s apart, %.2f m/s, converged=%d inliers=%zu error/inlier %.3f, "
      "%d poorly constrained direction(s))",
      name_.c_str(),
      ok ? "outside 0.5-40 m/s" : "not a confident match",
      dt,
      speed,
      result.converged,
      result.num_inliers,
      error_per_inlier,
      info.degenerate_axes);
    return;
  }
  // The pair's velocity is the one between its scans; the prediction starts at @p since, so take back what the
  // vehicle accelerated
  Eigen::Vector3d start_velocity;
  {
    std::lock_guard lock(imu_mtx_);
    const double middle = 0.5 * (previous_time + scan_time);
    const auto change = liso::integrateMotion(imu_buffer_, since, middle, kMaxImuGap, Eigen::Vector3d::Zero());
    start_velocity = change.carried.unrotate(gtsam::Point3(pair.velocity - change.velocity));
  }
  {
    std::shared_lock lock(submap_mtx_);
    if (session != session_.load() || velocity_filter_.hasVelocity()) return;
    velocity_filter_.seed(start_velocity, pair.angular_velocity);
  }
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] hand-off: %.2f m/s (body %.2f, %.2f, %.2f) from the scan %.3f s before (inliers %zu, error/inlier %.3f); "
    "the guesses move with it until two scans have matched",
    name_.c_str(),
    speed,
    pair.velocity.x(),
    pair.velocity.y(),
    pair.velocity.z(),
    dt,
    result.num_inliers,
    error_per_inlier);
}

bool LisoFactor::placeSeededScan(
  const small_gicp::PointCloud & scan,
  double scan_time,
  std::uint64_t session,
  std::optional<gtsam::Pose3> & first_pose,
  std::string & how,
  liso::ImuMotion & first_motion)
{
  std::optional<gtsam::Pose3> seed;
  std::optional<double> seed_stamp;
  GuessSource source = GuessSource::kNone;
  gtsam::Pose3 predicted;
  {
    std::shared_lock lock(submap_mtx_);
    first_motion.velocity = velocity_filter_.velocity();
    if (session == session_.load() && first_scan_ && has_last_match_) {
      seed = last_matched_pose_;
      seed_stamp = seed_stamp_;
      if (seed_stamp && scan_time - *seed_stamp >= 0.0 && scan_time - *seed_stamp <= kImuBufferSeconds) {
        predicted = predictMotion(*seed_stamp, scan_time, source, first_motion);
      }
    }
  }
  if (!seed) return true;
  first_pose = placeFirstScan(scan, *seed, seed_stamp, scan_time, predicted, source, how);
  if (first_pose) return true;
  // The first state is anchored by a prior factor, so a wrong pose there would stay: try the next scan
  {
    std::lock_guard lock(health_mtx_);
    health_.scanFailed(false);
  }
  RCLCPP_WARN_THROTTLE(
    node_->get_logger(), *node_->get_clock(), 2000, "[%s] first scan not used: %s", name_.c_str(), how.c_str());
  return false;
}

std::optional<gtsam::Pose3> LisoFactor::placeFirstScan(
  const small_gicp::PointCloud & scan,
  const gtsam::Pose3 & seed,
  const std::optional<double> & seed_stamp,
  double scan_time,
  const gtsam::Pose3 & motion,
  GuessSource source,
  std::string & how)
{
  char buf[320];
  gtsam::Pose3 predicted = seed;
  if (source != GuessSource::kNone) {
    predicted = liso::renormalized(seed * motion);
    std::snprintf(
      buf,
      sizeof(buf),
      "%.3f s after the scan the start pose refers to, moved %.2f m / %.2f deg by the prediction (%s)",
      scan_time - *seed_stamp,
      motion.translation().norm(),
      gtsam::Rot3::Logmap(motion.rotation()).norm() * 180.0 / M_PI,
      toString(source));
  } else {
    std::snprintf(
      buf,
      sizeof(buf),
      "start pose not moved (%s)",
      seed_stamp ? "its stamp is not before this scan or too old" : "its stamp is unknown");
  }
  how = buf;

  // A wider correspondence distance: the prediction carries no translation without guess.odom_topic
  const Eigen::Vector3f position = predicted.translation().cast<float>();
  small_gicp::PointCloud::Ptr submap;
  std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> tree;
  std::uint64_t generation = 0;
  std::string why;
  if (!buildPriorMapSubmap(position, submap, tree, generation, why)) {
    how += "; not matched against the prior map: " + why;
    return predicted;
  }
  const small_gicp::RegistrationSetting setting =
    registrationSetting(kFirstScanCorrespondenceFactor * max_correspondence_distance_);
  const Eigen::Isometry3d guess(predicted.matrix());
  auto result = small_gicp::align(*submap, scan, *tree, guess, setting);
  if (stuckAtOptimum(result, guess, scan.size())) result.converged = true;
  if (retry_unconverged_ && !result.converged && static_cast<int>(result.iterations) + 1 >= max_iterations_) {
    result = small_gicp::align(*submap, scan, *tree, result.T_target_source, setting);
  }
  const double error_per_inlier = result.num_inliers > 0 ? result.error / static_cast<double>(result.num_inliers) : 0.0;
  const bool ok = result.converged && static_cast<int>(result.num_inliers) >= min_inliers_ &&
                  !(max_error_per_inlier_ > 0.0 && error_per_inlier > max_error_per_inlier_);
  if (!ok) {
    std::snprintf(
      buf,
      sizeof(buf),
      "; the match against the prior map failed (converged=%d inliers=%zu error/inlier %.3f)",
      result.converged,
      result.num_inliers,
      error_per_inlier);
    how += buf;
    return std::nullopt;
  }
  const gtsam::Pose3 matched = liso::renormalized(
    gtsam::Pose3(gtsam::Rot3(result.T_target_source.rotation()), gtsam::Point3(result.T_target_source.translation())));
  const gtsam::Pose3 moved = predicted.between(matched);
  std::snprintf(
    buf,
    sizeof(buf),
    "; matched against the prior map %.2f m / %.2f deg from there (inliers %zu, error/inlier %.3f)",
    moved.translation().norm(),
    gtsam::Rot3::Logmap(moved.rotation()).norm() * 180.0 / M_PI,
    result.num_inliers,
    error_per_inlier);
  how += buf;
  return matched;
}

void LisoFactor::reacquire(
  const small_gicp::PointCloud::Ptr & scan,
  const small_gicp::PointCloud::Ptr & raw_cloud,
  double scan_time,
  const gtsam::Pose3 & pose,
  const Eigen::Vector3d & velocity,
  double gap,
  double gyro_uncovered)
{
  // Where the IMU did not cover the gap the rotation was only extrapolated: a turn that started or changed meanwhile
  // is unseen
  const double sr =
    reacquire_sigma_[0] + reacquire_sigma_per_s_[0] * gap + reacquire_sigma_per_s_without_gyro_ * gyro_uncovered;
  const double st = reacquire_sigma_[1] + reacquire_sigma_per_s_[1] * gap;
  // GTSAM Pose3 tangent order: [rot, trans]
  const auto noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << sr, sr, sr, st, st, st).finished());
  {
    // Replaces a match not yet in the graph, if any: the BetweenFactor still starts at the previous state
    std::lock_guard lock(result_mtx_);
    cached_result_ = small_gicp::RegistrationResult();
    cached_result_.converged = true;
    cached_result_.num_inliers = scan->size();
    cached_result_.H = Eigen::Matrix<double, 6, 6>::Identity() * kInitialHessianScale;
    cached_pose_ = pose;
    cached_cloud_ = scan;
    cached_raw_cloud_ = raw_cloud;
    cached_timestamp_ = scan_time;
    has_cached_result_ = true;
    cached_reacquire_ = true;
    reacquire_noise_ = noise;
  }
  reacquire_pending_ = true;

  const gtsam::Point3 from = last_matched_pose_.translation();
  last_matched_pose_ = pose;
  last_match_time_ = scan_time;
  last_reacquire_gap_ = gap;  // a retry (the state never reached the graph) spans this gap too
  last_reacquire_uncovered_ = gyro_uncovered;
  velocity_filter_.placed(velocity);  // a prediction, not a match
  match_level_.clear();  // the submap starts over from this scan: its matches may fit worse than the old one's
  ++reacquisitions_;
  const std::size_t failed = consecutive_failures_;
  consecutive_failures_ = 0;
  // The odom-frame reference stays at the last match, so the next match's odometry step carries the predicted travel.
  // That is no measurement: the message starts a new segment.
  segment_break_ = true;

  RCLCPP_WARN(
    node_->get_logger(),
    "\033[33m[%s] no match for %.2f s (%zu scans): re-acquiring (#%zu) at the predicted pose (%.2f,%.2f,%.2f), "
    "%.1f m from the last match (no IMU samples for %.2f s of it); BetweenFactor sigma %.2f m / %.3f rad\033[0m",
    name_.c_str(),
    gap,
    failed,
    reacquisitions_,
    pose.x(),
    pose.y(),
    pose.z(),
    (pose.translation() - from).norm(),
    gyro_uncovered,
    st,
    sr);
}

}  // namespace eidos
