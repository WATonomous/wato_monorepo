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

// The tracking-consistency check (consistency.*): tracked poses against GPS.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <optional>
#include <string>

#include "eidos/plugins/factors/gps_factor.hpp"
#include "eidos/utils/gps_utils.hpp"

namespace eidos
{

constexpr double kConsistencyFixSeconds = 3.0;  // fixes kept for the check, behind the newest
constexpr double kConsistencyPoseWait = 1.0;  // s a tracked pose waits for the fix after its stamp; longer: a GPS gap
constexpr size_t kMaxConsistencyPoses = 64;  // tracked poses waiting for their fixes
constexpr double kConsistencyResetDistance = 5.0;  // m of agreeing checks that end a disagreement streak
constexpr size_t kMinConsistencySamples = 5;  // disagreeing checks before tracking can be reported lost
// A relocalization that leaves the GPS offset within this fraction of consistency.max_deviation confirms the tracked
// pose: the offset is learned as a GPS bias.
constexpr double kBiasConfirmFraction = 0.5;

void GpsFactor::queueConsistencyFix(const sensor_msgs::msg::NavSatFix & msg, double stamp)
{
  const bool cov_known = msg.position_covariance_type != sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  const Eigen::Vector2d variance =
    cov_known ? Eigen::Vector2d(msg.position_covariance[0], msg.position_covariance[4]) : Eigen::Vector2d::Zero();
  // Time jumped back: the kept fixes are from another time line.
  if (!consistency_fixes_.empty() && stamp < consistency_fixes_.back().stamp - kConsistencyFixSeconds) {
    consistency_fixes_.clear();
  }
  if (
    msg.status.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX && isValidUtmLatLon(msg.latitude, msg.longitude) &&
    variance.allFinite() && variance.maxCoeff() <= max_cov_ &&
    (consistency_fixes_.empty() || stamp > consistency_fixes_.back().stamp))
  {
    consistency_fixes_.push_back(
      {stamp, msg.latitude, msg.longitude, std::isfinite(msg.altitude) ? msg.altitude : 0.0, variance});
    while (consistency_fixes_.front().stamp < stamp - kConsistencyFixSeconds) consistency_fixes_.pop_front();
    checkConsistency();
  }
}

void GpsFactor::consistencyPoseCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  // A pose from before a relocalization says nothing about the current tracking.
  if (!active_ || (state_ && state_->load(std::memory_order_acquire) != SlamState::TRACKING)) return;
  const auto & p = msg->pose.pose;
  const gtsam::Pose3 pose(
    gtsam::Rot3::Quaternion(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z),
    gtsam::Point3(p.position.x, p.position.y, p.position.z));
  if (!pose.translation().allFinite() || !pose.rotation().matrix().allFinite()) return;

  std::lock_guard<std::mutex> lock(gps_lock_);
  if (consistency_poses_.size() >= kMaxConsistencyPoses) consistency_poses_.pop_front();
  consistency_poses_.push_back({rclcpp::Time(msg->header.stamp).seconds(), pose});
  checkConsistency();
}

void GpsFactor::checkConsistency()
{
  // Nothing to compare against before the anchor exists, or while it is still provisional.
  if (!offset_initialized_ || refine_pending_) {
    consistency_poses_.clear();
    return;
  }
  while (!consistency_poses_.empty() && !consistency_fixes_.empty()) {
    const TrackedPose tracked = consistency_poses_.front();
    // Wait for a fix stamped at or after the pose (bounded: GPS may be out).
    if (consistency_fixes_.back().stamp < tracked.stamp) {
      if (consistency_poses_.back().stamp - tracked.stamp < kConsistencyPoseWait) return;
      consistency_poses_.pop_front();
      continue;
    }
    consistency_poses_.pop_front();

    // The fix at the pose's stamp: interpolated between its two neighbours, or the nearer one, each within
    // kGpsTimeWindow.
    const auto after = std::lower_bound(
      consistency_fixes_.begin(), consistency_fixes_.end(), tracked.stamp, [](const ConsistencyFix & f, double t) {
        return f.stamp < t;
      });
    const bool have_before =
      after != consistency_fixes_.begin() && tracked.stamp - std::prev(after)->stamp <= kGpsTimeWindow;
    const bool have_after = after->stamp - tracked.stamp <= kGpsTimeWindow;
    if (!have_before && !have_after) continue;
    auto localOf = [&](const ConsistencyFix & f) {
      PendingFix pf;
      pf.latitude = f.latitude;
      pf.longitude = f.longitude;
      pf.altitude = f.altitude;
      return localPosition(pf, projectFix(f.latitude, f.longitude, f.altitude));
    };
    Eigen::Vector3d local;
    Eigen::Vector2d variance;
    if (have_before && have_after && after->stamp > std::prev(after)->stamp) {
      const auto & b = *std::prev(after);
      const double w = (tracked.stamp - b.stamp) / (after->stamp - b.stamp);
      local = (1.0 - w) * localOf(b) + w * localOf(*after);
      variance = b.variance.cwiseMax(after->variance);
    } else {
      const auto & f = have_after ? *after : *std::prev(after);
      local = localOf(f);
      variance = f.variance;
    }

    // Only driving with GPS is evidence: otherwise the path of a GPS gap would turn two stale bursts on either side of
    // it into a lasting disagreement.
    if (last_check_ && tracked.stamp - last_check_->stamp <= kConsistencyPoseWait) {
      consistency_path_ += (tracked.pose.translation() - last_check_->pose.translation()).head<2>().norm();
    }
    last_check_ = tracked;

    // As the innovation gate, but without a drift allowance: the pose comes from a prior map, not dead reckoning.
    const Eigen::Vector2d antenna = tracked.pose.transformFrom(gtsam::Point3(anchor_lever_)).head<2>();
    const Eigen::Vector2d innovation = utmToMapFrame(local, anchor_.yaw, anchor_.offset).head<2>() - antenna;
    if (!innovation.allFinite()) continue;
    const double var_x = std::max(variance.x(), gps_cov_[0]);
    const double var_y = std::max(variance.y(), gps_cov_[1]);
    const double chi2 = gpsInnovationChi2(innovation, var_x, var_y, 0.0, 0.0);
    const double gate = innovation_gate_ > 0.0 ? innovation_gate_ : kRefineOutlierChi2;
    auto offBy = [&](const Eigen::Vector2d & d) {
      return d.norm() > consistency_max_deviation_ && gpsInnovationChi2(d, var_x, var_y, 0.0, 0.0) > gate;
    };
    const bool raw_disagrees = offBy(innovation);
    learnGpsBias(innovation, raw_disagrees);
    // With a learned bias a check must be off both from GPS and from GPS minus the bias: the bias may end at any time.
    const bool disagrees = raw_disagrees && (!gps_bias_ || offBy(innovation - *gps_bias_));
    const bool was_streak = disagreement_.since.has_value();
    disagreement_.update(consistency_path_, disagrees, kConsistencyResetDistance);
    if (!disagreement_.since) {
      // No streak: the next lost report has its own offset.
      streak_offset_sum_.setZero();
      streak_offset_n_ = 0;
      reported_offset_.reset();
    } else if (disagrees) {
      streak_offset_sum_ += innovation;
      ++streak_offset_n_;
    }
    if (
      !reported_offset_ && streak_offset_n_ > 0 &&
      disagreement_.lost(consistency_lost_distance_, kMinConsistencySamples))
    {
      reported_offset_ = streak_offset_sum_ / static_cast<double>(streak_offset_n_);
    }
    last_deviation_ = innovation.norm();
    last_deviation_chi2_ = chi2;
    if (disagrees && !was_streak) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        5000,
        "[%s] tracked pose is %.1f m from the GPS fix (chi2 %.1f > %.1f); tracking is reported lost if this lasts "
        "%.0f m",
        name_.c_str(),
        innovation.norm(),
        chi2,
        gate,
        consistency_lost_distance_);
    }
  }
}

void GpsFactor::learnGpsBias(const Eigen::Vector2d & offset, bool raw_disagrees)
{
  // The first checks after a relocalization that followed a lost report. The same offset as before means that the prior
  // map confirmed the tracked pose, so GPS is the one that is off.
  if (lost_offset_) {
    confirm_sum_ += offset;
    if (++confirm_n_ >= kMinConsistencySamples) {
      const Eigen::Vector2d mean = confirm_sum_ / static_cast<double>(confirm_n_);
      const double moved = (mean - *lost_offset_).norm();
      if (mean.norm() > consistency_max_deviation_ && moved <= kBiasConfirmFraction * consistency_max_deviation_) {
        gps_bias_ = mean;
        bias_agree_since_.reset();
        RCLCPP_WARN(
          node_->get_logger(),
          "[%s] the relocalization put the pose where tracking had it (GPS %.1f m off before, %.1f m after): GPS is "
          "taken as biased by (%.1f, %.1f) m; the consistency check now also accepts that offset",
          name_.c_str(),
          lost_offset_->norm(),
          mean.norm(),
          mean.x(),
          mean.y());
      } else {
        RCLCPP_INFO(
          node_->get_logger(),
          "[%s] the relocalization moved the pose %.1f m relative to GPS (now %.1f m off): no GPS bias learned",
          name_.c_str(),
          moved,
          mean.norm());
      }
      lost_offset_.reset();
    }
  }
  // The bias ends once the checks agree with GPS itself over kConsistencyResetDistance.
  if (!gps_bias_) return;
  if (raw_disagrees) {
    bias_agree_since_.reset();
    return;
  }
  if (!bias_agree_since_) bias_agree_since_ = consistency_path_;
  if (consistency_path_ - *bias_agree_since_ >= kConsistencyResetDistance) {
    RCLCPP_INFO(node_->get_logger(), "[%s] the tracked pose agrees with GPS again: GPS bias cleared", name_.c_str());
    gps_bias_.reset();
    bias_agree_since_.reset();
  }
}

std::optional<std::string> GpsFactor::trackingLost() const
{
  if (!active_ || consistency_pose_topic_.empty()) return std::nullopt;
  std::lock_guard<std::mutex> lock(gps_lock_);
  if (!disagreement_.lost(consistency_lost_distance_, kMinConsistencySamples)) return std::nullopt;
  char buf[192];
  std::snprintf(
    buf,
    sizeof(buf),
    "the tracked pose disagrees with GPS over the last %.0f m (now %.1f m apart, chi2 %.1f; consistency.max_deviation "
    "%.1f m)",
    disagreement_.length(),
    last_deviation_,
    last_deviation_chi2_,
    consistency_max_deviation_);
  return std::string(buf);
}

}  // namespace eidos
