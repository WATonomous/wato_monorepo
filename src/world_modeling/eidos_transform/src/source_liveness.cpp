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

/// EidosTransformNode: stale motion, velocity holds, map outages and resets.

#include <algorithm>
#include <array>
#include <mutex>
#include <vector>

#include "eidos_transform/eidos_transform_node.hpp"
#include "eidos_transform/source_checks.hpp"

namespace eidos_transform
{

/// A velocity stays live for twice the source's last message interval, at most this times odom_source_timeout: if it
/// were held before each message of a source about that slow (LISO: up to 0.52 s), odom would lose the motion of every
/// hold.
static constexpr double kSlowTwistMargin = 1.2;

// ---------------------------------------------------------------------------
// Which motion is observed
// ---------------------------------------------------------------------------

void EidosTransformNode::markObserved(
  MotionLiveness & live, const MeasurementRecord & rec, bool motion_only, double now_sec)
{
  const MeasurementSource & src = *rec.src;
  const bool twist = !rec.twist_unset;
  if (observesLinearMotion(src, motion_only, twist)) {
    live.linear = now_sec;
    live.linear_interval = rec.twist_interval;
    live.linear_stamp = std::max(live.linear_stamp, std::min(rec.time, now_sec));
  }
  if (observesAngularMotion(src, motion_only, twist)) {
    live.angular = now_sec;
    live.angular_interval = rec.twist_interval;
    live.angular_stamp = std::max(live.angular_stamp, std::min(rec.time, now_sec));
  }
  if (src.type == "imu") live.inertial = now_sec;
}

EidosTransformNode::MotionLiveness EidosTransformNode::byStamp(MotionLiveness live)
{
  live.linear = live.linear_stamp;
  live.angular = live.angular_stamp;
  return live;
}

double EidosTransformNode::observationTimeout(double interval) const
{
  return std::max(odom_source_timeout_, std::min(2.0 * interval, kSlowTwistMargin * odom_source_timeout_));
}

bool EidosTransformNode::linearStale(const MotionLiveness & live, double now_sec) const
{
  if (live.linear >= 0.0 && now_sec - live.linear <= observationTimeout(live.linear_interval)) return false;
  return linearMotionStale(now_sec, live.linear, live.inertial, odom_source_timeout_, dead_reckoning_timeout_);
}

bool EidosTransformNode::angularStale(const MotionLiveness & live, double now_sec) const
{
  return live.angular < 0.0 || now_sec - live.angular > observationTimeout(live.angular_interval);
}

// ---------------------------------------------------------------------------
// Velocity holds
// ---------------------------------------------------------------------------

std::array<bool, 6> EidosTransformNode::holdStaleVelocity(
  EKFModelPlugin & ekf, MotionLiveness & live, double now_sec, const char * label)
{
  const bool linear_stale = linearStale(live, now_sec);
  const bool angular_stale = angularStale(live, now_sec);
  if (!linear_stale && !angular_stale) {
    if (live.linear_held || live.angular_held) {
      RCLCPP_INFO(get_logger(), "\033[34m[Transform]\033[0m %s EKF: sources are live again", label);
    }
    live.linear_held = live.angular_held = false;
    return {false, false, false, false, false, false};
  }
  // Warn once when sources that were live time out; silence before the first message is normal start-up
  if (linear_stale && !live.linear_held && live.linear >= 0.0) {
    const bool inertial_live = live.inertial >= 0.0 && now_sec - live.inertial <= odom_source_timeout_;
    RCLCPP_WARN(
      get_logger(),
      "\033[34m[Transform]\033[0m %s EKF: no source observed linear motion for %.2fs (%s %.2fs); holding linear "
      "velocity at zero",
      label,
      now_sec - live.linear,
      inertial_live ? "dead_reckoning_timeout with a live IMU" : "odom_source_timeout, no live IMU",
      inertial_live ? dead_reckoning_timeout_ : odom_source_timeout_);
    live.linear_held = true;
  }
  if (angular_stale && !live.angular_held && live.angular >= 0.0) {
    RCLCPP_WARN(
      get_logger(),
      "\033[34m[Transform]\033[0m %s EKF: no source observed angular motion for %.2fs; holding angular velocity at "
      "zero",
      label,
      now_sec - live.angular);
    live.angular_held = true;
  }
  if (!linear_stale) live.linear_held = false;
  if (!angular_stale) live.angular_held = false;
  const std::array<bool, 6> held = {
    angular_stale, angular_stale, angular_stale, linear_stale, linear_stale, linear_stale};
  ekf.resetVelocity(held);
  return held;
}

void EidosTransformNode::holdLocalVelocity(double now_sec)
{
  holdStaleVelocity(*local_ekf_, local_liveness_, now_sec, "local");
  if (local_liveness_.linear_held) local_motion_history_.clear();
  local_motion_history_.push_back({now_sec, local_motion_});
  while (local_motion_history_.front().time < now_sec - kTwistVelocityHistory) local_motion_history_.pop_front();
  if (local_liveness_.linear_held) {
    // The velocity is unknown now, so the next record that observes the linear motion re-initialises it without the
    // gate: gated, a 10 m/s twist is a 10-sigma outlier against the reset velocity (sigma 1 m/s) and the pose slides
    // after the source for seconds
    for (auto & src : odom_sources_) {
      if (observesLinearMotion(src, false)) src.ungate_next = src.interrupted = true;
    }
  }
}

void EidosTransformNode::holdGlobalVelocity(double now_sec)
{
  const std::array<bool, 6> held = holdStaleVelocity(*global_ekf_, global_liveness_, now_sec, "global");
  if (held[0] || held[3]) {
    // Record the hold: every late IMU message rewinds to a snapshot from before it, and the replay would otherwise
    // bring the stale velocity back
    MeasurementRecord hold;
    hold.time = now_sec;
    hold.reset_velocity = held;
    hold.reset_to = local_ekf_->velocity();  // 0 unless odom poses alone keep the local EKF live
    applyMeasurement(global_ekf_, hold, true, 0.0);
    global_measurement_history_.push_back(hold);
  }
  if (global_liveness_.linear_held) global_velocity_valid_since_ = now_sec;
}

void EidosTransformNode::releaseRecordedHolds(double stamp, bool linear, bool angular)
{
  if (!linear && !angular) return;
  for (auto & rec : global_measurement_history_) {
    if (rec.src || rec.time < stamp) continue;
    for (size_t i = 0; i < 3; ++i) {
      if (angular) rec.reset_velocity[i] = false;
      if (linear) rec.reset_velocity[i + 3] = false;
    }
  }
}

// ---------------------------------------------------------------------------
// Map output
// ---------------------------------------------------------------------------

void EidosTransformNode::checkMapOutage(double now_sec)
{
  // Without fresh map-frame measurements the global pose is only dead reckoning: TF consumers must see that
  // localization is lost instead of a fresh-stamped, drifting transform
  const double since_map = now_sec - last_map_source_time_;
  if (!has_map_source_data_ || map_to_odom_withheld_) return;
  if (!(map_source_timeout_ > 0.0) || since_map <= map_source_timeout_) return;
  RCLCPP_WARN(
    get_logger(),
    "\033[34m[Transform]\033[0m No fresh map-source measurement for %.2fs (map_source_timeout %.2fs): "
    "withholding map->odom until one arrives",
    since_map,
    map_source_timeout_);
  withholdMap();
}

void EidosTransformNode::withholdMap()
{
  map_to_odom_withheld_ = true;
  map_poses_since_outage_ = 0;
  last_start_pose_.reset();
  map_reanchored_ = false;
}

void EidosTransformNode::noteMapPoses(const std::vector<MeasurementRecord> & records, double now_sec)
{
  const MeasurementRecord * newest = nullptr;
  for (const auto & rec : records) {
    if (rec.odom_frame || now_sec - rec.time > map_source_timeout_) continue;
    // Measured so long before the end of a stall that the global EKF was not predicted from it to now
    if (rec.time < stall_end_time_ - kMaxTickStep) continue;
    if (!newest || rec.time > newest->time) newest = &rec;
  }
  if (!newest) return;
  // By stamp, not arrival: a twist delivered late does not tell the velocity now
  if (!linearStale(byStamp(global_liveness_), now_sec)) map_reanchored_ = true;
  // A corrected re-publication (same stamp) replaces the pose and is not counted again
  const double stamp = std::min(newest->time, now_sec);
  if (!last_start_pose_ || stamp > last_start_pose_->time) ++map_poses_since_outage_;
  if (last_start_pose_ && stamp < last_start_pose_->time) return;
  last_start_pose_ = *newest;
  last_start_pose_->time = stamp;
}

bool EidosTransformNode::mapOutputQuiet(const std::vector<MeasurementRecord> & records, double now_sec)
{
  // After a stall that was predicted over, map->base_link may be speed x stall behind: no map output until a map pose
  // measured near its end is fused with the velocity known, or for odom_source_timeout. The filter itself goes on
  if (map_quiet_since_ >= 0.0) {
    const bool fresh = std::any_of(records.begin(), records.end(), [this](const auto & rec) {
      return !rec.odom_frame && rec.time >= map_quiet_since_ - odom_source_timeout_;
    });
    if ((fresh && !local_liveness_.linear_held) || now_sec - map_quiet_since_ > odom_source_timeout_) {
      map_quiet_since_ = -1.0;
    }
  }
  return map_quiet_since_ >= 0.0;
}

void EidosTransformNode::restartMapOutput()
{
  has_map_source_data_ = false;
  last_map_source_time_ = -1.0;
  stall_end_time_ = -1.0;
  map_quiet_since_ = -1.0;
  map_to_odom_withheld_ = false;
  map_poses_since_outage_ = 0;
  last_start_pose_.reset();
  map_reanchored_ = false;
  map_started_ = !(map_source_timeout_ > 0.0);
}

// ---------------------------------------------------------------------------
// Stalls, time jumps and resets
// ---------------------------------------------------------------------------

void EidosTransformNode::skipStalledTick(const rclcpp::Time & now, double dt)
{
  RCLCPP_WARN(
    get_logger(),
    "\033[34m[Transform]\033[0m Large dt=%.4f (tick stall or forward time jump): skipping it; the next record of "
    "every source re-initialises the state",
    dt);
  last_tick_time_ = now;
  // Neither EKF is predicted over the gap, so the first pose after it is speed x gap away: fused through the gate,
  // it would drag odom->base_link there for tens of seconds. Re-initialise instead
  {
    std::lock_guard<std::mutex> lock(sources_mutex_);
    ungateNextRecords(true);
    local_motion_history_.clear();
  }
  global_velocity_valid_since_ = now.seconds();
  // map->base_link is behind by speed x gap until a map pose measured after it
  if (has_map_source_data_ && map_source_timeout_ > 0.0) {
    withholdMap();
    publishMapValid(false);
  }
  stall_end_time_ = now.seconds();
}

void EidosTransformNode::resetAfterTimeJump(double jump_back)
{
  RCLCPP_WARN(
    get_logger(),
    "\033[34m[Transform]\033[0m ROS time jumped back by %.3fs (bag loop/seek or sim reset): resetting both EKFs",
    jump_back);
  resetEstimates();
  // The first tick re-initialises the clock and the global history
  first_tick_ = true;
}

void EidosTransformNode::resetEstimates()
{
  {
    std::lock_guard<std::mutex> lock(sources_mutex_);
    local_ekf_->reset(gtsam::Pose3());
    local_liveness_ = MotionLiveness{};
    pose_history_.clear();
    motion_cov_.setZero();
    local_motion_history_.clear();
    dropLocalPose();
    dropPendingMessages();
  }
  ungateNextRecords(true);
  global_ekf_->reset(gtsam::Pose3());
  global_liveness_ = MotionLiveness{};
  global_rate_liveness_ = MotionLiveness{};
  global_velocity_valid_since_ = -1.0;
  map_pose_drives_motion_ = false;
  map_pose_fallback_warned_ = false;
  restartMapOutput();
}

void EidosTransformNode::dropPendingMessages()
{
  for (auto * sources : {&odom_sources_, &map_sources_}) {
    for (auto & src : *sources) {
      src.has_new_data = false;
      src.latest_odom.reset();
      src.last_used_odom.reset();
      src.last_received_odom_stamp = -1.0;
      src.latest_odom_interval = 0.0;
      src.previous_odom_interval = 0.0;
      src.restart_latched = false;
      src.spike_dropped = src.follows_spike = false;
      src.twist_covariance_seen = false;
      src.latest_imu.reset();
      src.last_imu_time = 0.0;
      src.last_used_imu_stamp = -1.0;
      src.pose_outliers = ConsecutiveOutliers{};
    }
  }
}

void EidosTransformNode::ungateNextRecords(bool map_sources_too)
{
  // The reset state is no reference for an outlier test: after a bag seek the first pose can be hundreds of metres
  // away, and through the gate odom->base_link would slide there for seconds
  for (auto & src : odom_sources_) src.ungate_next = src.interrupted = true;
  if (!map_sources_too) return;
  for (auto & src : map_sources_) src.ungate_next = true;
}

void EidosTransformNode::dropLocalPose()
{
  local_pose_valid_ = false;
  for (auto & src : odom_sources_) src.odom_ref = gtsam::Pose3();
}

static bool finiteState(const EKFModelPlugin & ekf)
{
  return ekf.pose().matrix().allFinite() && ekf.velocity().allFinite() && ekf.accelBias().allFinite();
}

void EidosTransformNode::recoverNonFiniteState()
{
  {
    std::lock_guard<std::mutex> lock(sources_mutex_);
    if (!finiteState(*local_ekf_) || !motion_cov_.allFinite()) {
      RCLCPP_ERROR(get_logger(), "\033[34m[Transform]\033[0m local EKF state became non-finite; resetting it");
      local_ekf_->reset(gtsam::Pose3());
      // odom->base_link jumps back to the origin: no predicted motion may span the reset
      pose_history_.clear();
      motion_cov_.setZero();
      local_motion_history_.clear();
      dropLocalPose();
      ungateNextRecords(false);
    }
  }
  if (finiteState(*global_ekf_)) return;
  // Fall back to the newest finite snapshot, so that map->odom keeps its last good value
  while (!global_state_history_.empty()) {
    const StateSnapshot & snap = global_state_history_.back();
    if (
      snap.pose.matrix().allFinite() && snap.velocity.allFinite() && snap.accel_bias.allFinite() && snap.P.allFinite())
    {
      break;
    }
    global_state_history_.pop_back();
  }
  RCLCPP_ERROR(
    get_logger(),
    "\033[34m[Transform]\033[0m global EKF state became non-finite; %s",
    global_state_history_.empty() ? "resetting it" : "restoring the last finite snapshot");
  if (global_state_history_.empty()) {
    global_ekf_->reset(gtsam::Pose3());
    restartGlobalHistory(global_ekf_time_);
    ungateNextRecords(true);
    // Neither pose nor velocity is known: map->odom starts again
    global_liveness_ = MotionLiveness{};
    restartMapOutput();
  } else {
    StateSnapshot snap = global_state_history_.back();
    global_ekf_->restore(snap);
    snap.time = global_ekf_time_;
    global_state_history_.push_back(snap);
  }
  global_measurement_history_.clear();
  global_velocity_valid_since_ = global_ekf_time_;
}

}  // namespace eidos_transform
