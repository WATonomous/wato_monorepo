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

/// EidosTransformNode: how a new record is fused. Decided once, at arrival, and stored in the record for replays.

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "eidos_transform/eidos_transform_node.hpp"
#include "eidos_transform/measurement_utils.hpp"
#include "eidos_transform/source_checks.hpp"

namespace eidos_transform
{

/// Shortest interval (s) between two map poses whose difference is taken for a velocity.
static constexpr double kMinPosePairInterval = 0.02;

bool EidosTransformNode::decideOdomRecord(MeasurementSource & src, MeasurementRecord & rec, double now_sec)
{
  const bool reinitialise = std::exchange(src.ungate_next, false);
  rec.ungated = reinitialise;
  // A late twist does not tell the velocity now (a car that has stopped since would drive on): fuse only the pose,
  // the next record re-initialises the velocity
  const bool late =
    reinitialise && observesLinearTwist(src) && !rec.twist_unset && now_sec - rec.time > kMaxLatencyCompensation;
  if (late) {
    rec.twist_unset = true;
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      1000,
      "\033[34m[Transform]\033[0m Source '%s': twist at %.3f arrived %.2f s late after a reset or hold: not fused",
      src.name.c_str(),
      rec.time,
      now_sec - rec.time);
  }
  // If the source's pose is not connected to the one before it, or the EKF did not follow it there, reference it to
  // the EKF's pose instead of stepping odom->base_link to it.
  // Unmarked poses without a twist are connected and carry the motion. After an interruption they are re-referenced
  // only if the source fell silent (an interval over twice its previous one): a source whose messages are always
  // that far apart meets a hold before each of them, and odom would never move.
  const bool marked = std::exchange(src.restart_latched, false);
  const bool interrupted = std::exchange(src.interrupted, false);
  const bool cadence = src.latest_odom_interval <= 2.0 * src.previous_odom_interval;
  const bool lost = rec.twist_unset ? interrupted && (late || !cadence) : reinitialise;
  bool restart = src.type != "imu" && (marked || (lost && observesLinearTwist(src)));
  if (restart || reinitialise) {
    src.pose_outliers = ConsecutiveOutliers{};
  } else {
    restart = confirmsJump(src, rec, *local_ekf_, now_sec, "local");
  }
  rec.rereference = restart && local_pose_valid_ && fusesPose(src);
  rec.connected_pose = rec.twist_unset && !restart && local_pose_valid_;
  if (rec.ungated) {
    // No velocity is compared across the re-initialisation
    local_motion_history_.clear();
    if (observesLinearTwist(src) && !rec.twist_unset) {
      global_velocity_valid_since_ = std::max(global_velocity_valid_since_, rec.time);
    }
  }
  if (!reinitialise || !observesLinearTwist(src)) return false;
  if (rec.twist_unset) {
    // E.g. LISO's first message after a gap: the next record re-initialises the velocity
    src.ungate_next = true;
    return false;
  }
  // The global pose was extrapolated without this velocity, so the next map pose would fail the gate against it: let
  // that one re-anchor the global pose
  return true;
}

void EidosTransformNode::decideMapRecord(MeasurementSource & src, MeasurementRecord & rec)
{
  // A new segment is not connected to the pose before it: no velocity across it (velocityFromMapPoses)
  if (std::exchange(src.restart_latched, false) && last_start_pose_ && last_start_pose_->src == &src) {
    last_start_pose_->odom.reset();
  }
  // The dead-reckoned global pose is no reference for the outlier test after an outage, nor before map->odom starts
  // (the velocity since the first pose is unknown)
  rec.ungated = std::exchange(src.ungate_next, false) || map_to_odom_withheld_ || !map_started_;
  if (rec.ungated) {
    src.pose_outliers = ConsecutiveOutliers{};
  } else {
    // Against the global EKF as of the last tick; the tick predicts it to now later
    rec.ungated = confirmsJump(src, rec, *global_ekf_, global_ekf_time_, "global");
  }
}

bool EidosTransformNode::confirmsJump(
  MeasurementSource & src,
  const MeasurementRecord & rec,
  const EKFModelPlugin & ekf,
  double ekf_time,
  const char * label)
{
  if (!rec.odom || !(src.update_options.outlier_threshold > 0.0) || src.outlier_accept_after <= 0) return false;
  if (std::none_of(src.pose_mask.begin(), src.pose_mask.end(), [](bool b) { return b; })) return false;
  const double back = std::clamp(ekf_time - rec.time, -kMaxLatencyCompensation, kMaxLatencyCompensation);
  const gtsam::Pose3 state = propagatePose(ekf.pose(), ekf.velocity(), -back);
  // odom_ref is the identity for map sources
  const gtsam::Pose3 raw = odomMsgToPose3(*rec.odom);
  const gtsam::Pose3 meas = src.odom_ref.compose(raw);
  const gtsam::Vector6 noise =
    src.use_message_covariance
      ? sigmasFromRosCovariance(
          rec.odom->pose.covariance,
          (src.odom_ref.rotation().inverse() * withUnfusedFrom(meas, src.pose_mask, state).rotation()).matrix(),
          src.pose_noise)
      : src.pose_noise;
  gtsam::Vector6 innovation, sigmas;
  const double sigma =
    poseInnovationSigma(state, ekf.poseCovariance(), meas, src.pose_mask, noise, &innovation, &sigmas);
  const bool outlier = sigma > src.update_options.outlier_threshold;
  if (!src.pose_outliers.accept(outlier, src.outlier_accept_after, innovation, sigmas)) return false;
  RCLCPP_INFO_THROTTLE(
    get_logger(),
    *get_clock(),
    5000,
    "\033[34m[Transform]\033[0m Source '%s' disagreed with the %s EKF alike for %d consecutive poses (now %.1f sigma, "
    "%.2f m): taking its jump",
    src.name.c_str(),
    label,
    src.outlier_accept_after,
    sigma,
    (meas.translation() - state.translation()).norm());
  return true;
}

void EidosTransformNode::checkReset(
  MeasurementSource & src, const nav_msgs::msg::Odometry & previous, const nav_msgs::msg::Odometry & msg)
{
  std::array<bool, 6> use;
  for (size_t i = 0; i < use.size(); ++i) use[i] = src.pose_mask[i] && src.twist_mask[i];
  gtsam::Vector6 twist = odomMsgToTwist(msg);
  gtsam::Vector6 before = odomMsgToTwist(previous);
  const bool before_unset = twistUnset(before, previous.twist.covariance, src.twist_covariance_seen);
  if (src.follows_spike) {
    if (before_unset) return;  // no twist to judge the step by
    twist = before;
  } else if (before_unset) {
    before = twist;
  }
  const gtsam::Pose3 step = odomMsgToPose3(previous).between(odomMsgToPose3(msg));
  const double dt = (rclcpp::Time(msg.header.stamp) - rclcpp::Time(previous.header.stamp)).seconds();
  if (src.restart_latched || !contradictsTwist(step, before, twist, dt, use, src.pose_mask[2])) return;
  src.restart_latched = true;
  RCLCPP_WARN_THROTTLE(
    get_logger(),
    *get_clock(),
    1000,
    "\033[34m[Transform]\033[0m Source '%s' jumped by %.2f m, %.1f deg in %.3f s, its twist says %.2f m/s (source "
    "reset?): not taken as motion, its pose starts a new segment",
    src.name.c_str(),
    step.translation().norm(),
    step.rotation().yaw() * 180.0 / M_PI,
    dt,
    twist.tail<3>().norm());
}

void EidosTransformNode::checkFrames(MeasurementSource & src, const nav_msgs::msg::Odometry & msg, bool odom_frame)
{
  if (src.frame_warned) return;
  const bool pose = std::any_of(src.pose_mask.begin(), src.pose_mask.end(), [](bool b) { return b; });
  const bool twist = std::any_of(src.twist_mask.begin(), src.twist_mask.end(), [](bool b) { return b; });
  const std::string & parent = odom_frame ? odom_frame_ : map_frame_;
  // The pose is fused as parent<-base_link, the twist as a base_link-frame velocity
  const bool bad_parent = pose && !msg.header.frame_id.empty() && msg.header.frame_id != parent;
  const bool bad_child = (pose || twist) && !msg.child_frame_id.empty() && msg.child_frame_id != base_link_frame_;
  if (!bad_parent && !bad_child) return;
  RCLCPP_WARN(
    get_logger(),
    "Source '%s' publishes %s <- %s but is fused as %s <- %s; check its frames or the frames.* parameters",
    src.name.c_str(),
    msg.header.frame_id.c_str(),
    msg.child_frame_id.c_str(),
    parent.c_str(),
    base_link_frame_.c_str());
  src.frame_warned = true;
}

void EidosTransformNode::decideGlobalUpdates(std::vector<MeasurementRecord> & records, double now_sec)
{
  // Map-frame poses are fused pose_only, because graph corrections must not kick the velocity. Only while no twist or
  // gyro observes the motion (e.g. the wheel odometry died) are they fused with full gain and drive the global
  // velocity; otherwise the stale velocity would keep extrapolating between map poses.
  for (const auto & rec : records) {
    markObserved(global_rate_liveness_, rec, true, now_sec);
  }
  const bool linear_rates_live = !linearStale(global_rate_liveness_, now_sec);
  const bool angular_rates_live = !angularStale(global_rate_liveness_, now_sec);
  // A twist delivered late does not tell the velocity now
  const MotionLiveness rates_by_stamp = byStamp(global_rate_liveness_);
  for (auto & rec : records) {
    if (!rec.odom_frame && fusesPose(*rec.src)) {
      rec.pose_drives_motion = !linear_rates_live || !angular_rates_live;
      if (rec.pose_drives_motion && !map_pose_drives_motion_) {
        // Re-initialise the velocity the dead rate source left behind, as part of this record so that a replay does the
        // same. At the local EKF's velocity, which odom poses without a twist keep live: at zero, map->base_link would
        // stand still until the next map pose
        const bool lin = !linear_rates_live, ang = !angular_rates_live;
        rec.reset_velocity = {ang, ang, ang, lin, lin, lin};
        rec.reset_to = local_ekf_->velocity();
        global_velocity_valid_since_ = std::max(global_velocity_valid_since_, rec.time);
        // Silence before the first twist or gyro message is normal start-up
        map_pose_fallback_warned_ = global_rate_liveness_.linear >= 0.0 && global_rate_liveness_.angular >= 0.0;
        if (map_pose_fallback_warned_) {
          RCLCPP_WARN(
            get_logger(),
            "\033[34m[Transform]\033[0m global EKF: no twist/gyro observes its %s motion; map-source poses now drive "
            "the global velocity",
            lin && ang ? "linear and angular" : (lin ? "linear" : "angular"));
        }
      } else if (!rec.pose_drives_motion && map_pose_drives_motion_ && map_pose_fallback_warned_) {
        RCLCPP_INFO(
          get_logger(),
          "\033[34m[Transform]\033[0m global EKF: motion observed again; map-source poses correct the pose only");
      }
      map_pose_drives_motion_ = rec.pose_drives_motion;
      if (map_to_odom_withheld_ || !map_started_) {
        velocityFromMapPoses(rec, linearStale(rates_by_stamp, now_sec), angularStale(rates_by_stamp, now_sec));
      }
    }
    // A pose fused pose_only does not observe the motion
    const bool motion_only =
      rec.odom_frame || ((!rec.pose_drives_motion || rec.ungated) && !rec.pose_velocity.has_value());
    markObserved(global_liveness_, rec, motion_only, now_sec);
    releaseRecordedHolds(
      rec.time,
      observesLinearMotion(*rec.src, motion_only, !rec.twist_unset),
      observesAngularMotion(*rec.src, motion_only, !rec.twist_unset));
  }
  if (map_to_odom_withheld_ || !map_started_) noteMapPoses(records, now_sec);
}

void EidosTransformNode::velocityFromMapPoses(MeasurementRecord & rec, bool linear, bool angular)
{
  if (!last_start_pose_ || last_start_pose_->src != rec.src || !last_start_pose_->odom || !rec.odom) return;
  const auto & mask = rec.src->pose_mask;
  if (!linear || !mask[2] || !(mask[3] || mask[4])) return;
  const double dt =
    (rclcpp::Time(rec.odom->header.stamp) - rclcpp::Time(last_start_pose_->odom->header.stamp)).seconds();
  if (!(dt >= kMinPosePairInterval) || dt > map_source_timeout_) return;
  const gtsam::Vector6 v =
    gtsam::Pose3::Logmap(odomMsgToPose3(*last_start_pose_->odom).between(odomMsgToPose3(*rec.odom))) / dt;
  if (!(v.tail<3>().norm() <= kMaxLinearSpeed)) return;  // one of them is wrong
  rec.pose_velocity = v;
  for (size_t i = 0; i < 6; ++i) rec.reset_velocity[i] = rec.reset_velocity[i] || (i < 3 ? angular : linear);
  global_velocity_valid_since_ = std::max(global_velocity_valid_since_, rec.time);
}

bool EidosTransformNode::replaceRepublished(MeasurementRecord & rec)
{
  const auto same = std::find_if(
    global_measurement_history_.rbegin(), global_measurement_history_.rend(), [&rec](const MeasurementRecord & r) {
      return r.src == rec.src && r.time == rec.time;
    });
  if (same == global_measurement_history_.rend()) return false;
  for (size_t i = 0; i < rec.reset_velocity.size(); ++i) rec.reset_velocity[i] |= same->reset_velocity[i];
  if (rec.reset_to.isZero()) rec.reset_to = same->reset_to;
  rec.ungated = rec.ungated || same->ungated;
  if (!rec.pose_velocity) rec.pose_velocity = same->pose_velocity;
  *same = rec;
  return true;
}

}  // namespace eidos_transform
