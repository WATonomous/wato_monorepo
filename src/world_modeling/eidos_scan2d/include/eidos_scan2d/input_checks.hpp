// Copyright (c) 2025-present WATonomous. All rights reserved.
//
// This file is part of eidos_scan2d.
//
// eidos_scan2d is free software: you can redistribute it and/or modify it under the terms of the GNU Lesser General
// Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option)
// any later version.
//
// eidos_scan2d is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied
// warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License for more
// details.
//
// You should have received a copy of the GNU Lesser General Public License along with eidos_scan2d (COPYING.LESSER).
// If not, see <https://www.gnu.org/licenses/>.

#pragma once

#include <gtsam/geometry/Pose2.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <optional>
#include <string>
#include <utility>

namespace eidos::scan2d
{

/// Stamps this far (s) behind the newest one mean that time went back (looped bag, clock set back), not disorder.
constexpr double kTimeBackSec = 1.0;

/// Likewise for two odometry samples in a row (one alone is just late). The limit is tighter because dropped samples
/// hide the motion until the stamps catch up.
constexpr double kOdometryBackSec = 0.1;

/// Between odometry samples further apart than this (s) the motion is unknown: the source paused or samples were lost.
constexpr double kOdometryGapSec = 0.25;

/**
 * @brief Keeps an external planar odometry continuous across resets and jumps of its source.
 *
 * Scan2D only uses the motion between odometry poses. A source that restarts at its origin would enter as motion, far
 * outside the matcher's search window.
 *
 * - A step is a jump if it misses the motion expected from the last 0.2 s by more than max_jump plus the length of
 *   that expected motion (same for the heading).
 * - Over a gap (more than kOdometryGapSec) the vehicle may have sped up, braked or turned: what 4 m/s^2 and 5 rad/s^2
 *   for up to 1 s explain passes as well, unless the source is back at its origin, which means that it restarted.
 * - A jump is replaced by the expected motion (at most 2 s of it), and every later pose is moved rigidly along.
 *
 * Without a jump the poses pass through unchanged.
 */
class OdometryContinuity
{
public:
  enum class Event
  {
    kOk,
    kNonFinite,  ///< Not stored, no output pose
    kNotNewer,  ///< Not newer than the last sample: not stored
    kTimeBack,  ///< The stamps went back (see kOdometryBackSec, kTimeBackSec): a new time line starts here
    kJump  ///< The source jumped and was rebased
  };

  /// Jumps up to max_jump (m) and max_jump_angle (rad) pass as motion: the scan matcher can correct them.
  void configure(double max_jump, double max_jump_angle)
  {
    max_jump_ = max_jump;
    max_jump_angle_ = max_jump_angle;
  }

  void reset()
  {
    recent_.clear();
    last_raw_ = gtsam::Pose2();
    offset_.reset();
    behind_ = false;
    jump_ = gtsam::Pose2();
  }

  /**
   * @brief Add the source's pose at time t.
   * @param out The continuous pose; not set for kNonFinite.
   * @param max_gap Accept the step unchecked if the last sample is older than this (s).
   */
  Event add(double t, const gtsam::Pose2 & raw, gtsam::Pose2 & out, double max_gap = kNoLimit)
  {
    if (!std::isfinite(t) || !std::isfinite(raw.x()) || !std::isfinite(raw.y()) || !std::isfinite(raw.theta())) {
      return Event::kNonFinite;
    }
    Event event = Event::kOk;
    if (!recent_.empty()) {
      const double dt = t - recent_.back().first;
      if (dt <= 0.0 && dt >= -kTimeBackSec && !behind_) {
        behind_ = dt < -kOdometryBackSec;
        out = rebased(raw);
        return Event::kNotNewer;
      }
      behind_ = false;
      const bool back = dt <= 0.0;
      if (back) event = Event::kTimeBack;
      // The second sample has no motion to compare with. A step back in time hides how long the step took: as long as
      // the last ones, on average (a clock set back while driving). In a looped bag the source is back at its start.
      if (dt <= max_gap && (back || recent_.size() > 1)) {
        const gtsam::Pose2 expected = back ? motionOfOneStep() : motion(dt);
        const gtsam::Pose2 step = last_raw_.between(raw);
        const double miss = (step.translation() - expected.translation()).norm();
        const double miss_angle = std::abs(std::remainder(step.theta() - expected.theta(), 2.0 * M_PI));
        const bool gap = !back && dt > kOdometryGapSec;
        const double accelerating = std::min(dt, kMaxAccelerationSec);
        const double per_acceleration = gap ? accelerating * (dt - 0.5 * accelerating) : 0.0;  // s^2
        const bool restarted = gap && miss > max_jump_ && last_raw_.translation().norm() > max_jump_ && atOrigin(raw);
        if (
          restarted ||
          miss > max_jump_ + std::max(expected.translation().norm(), kMaxAcceleration * per_acceleration) ||
          miss_angle >
            max_jump_angle_ + std::max(std::abs(expected.theta()), kMaxAngularAcceleration * per_acceleration))
        {
          event = Event::kJump;
          jump_ = step;
          const gtsam::Pose2 bridge = back ? expected : motion(std::min(dt, kMaxExtrapolation));
          offset_ = recent_.back().second.compose(bridge).compose(raw.inverse());
        }
      }
      if (back) recent_.clear();
    }
    last_raw_ = raw;
    out = rebased(raw);
    recent_.emplace_back(t, out);
    while (recent_.size() > 2 && recent_[1].first <= t - kMotionWindow) recent_.pop_front();
    return event;
  }

  /// The source's step that was taken as the last jump, in the frame of the pose before it.
  const gtsam::Pose2 & jump() const
  {
    return jump_;
  }

private:
  static constexpr double kNoLimit = 1e18;  // s
  static constexpr double kMotionWindow = 0.2;  // s; the recent motion is taken over at least this long
  static constexpr double kMaxExtrapolation = 2.0;  // s
  static constexpr double kMaxAcceleration = 4.0;  // m/s^2, in a gap
  static constexpr double kMaxAngularAcceleration = 5.0;  // rad/s^2, in a gap
  static constexpr double kMaxAccelerationSec = 1.0;  // s; at most this much of a gap is spent changing speed

  /// The first sample of a source that just started (within 5 cm and 0.05 rad of zero).
  static bool atOrigin(const gtsam::Pose2 & raw)
  {
    return raw.translation().norm() < 0.05 && std::abs(raw.theta()) < 0.05;
  }

  gtsam::Pose2 rebased(const gtsam::Pose2 & raw) const
  {
    return offset_ ? offset_->compose(raw) : raw;
  }

  /// Motion over dt at the recent constant twist. Needs two samples.
  gtsam::Pose2 motion(double dt) const
  {
    const gtsam::Pose2 rel = recent_.front().second.between(recent_.back().second);
    const double scale = dt / (recent_.back().first - recent_.front().first);
    return gtsam::Pose2::Expmap(gtsam::Pose2::Logmap(rel) * scale);
  }

  /// Mean motion between two of the recent samples; none if there is only one.
  gtsam::Pose2 motionOfOneStep() const
  {
    if (recent_.size() < 2) return gtsam::Pose2();
    return motion((recent_.back().first - recent_.front().first) / static_cast<double>(recent_.size() - 1));
  }

  double max_jump_ = 0.25;
  double max_jump_angle_ = 0.349;
  std::deque<std::pair<double, gtsam::Pose2>> recent_;  // continuous poses
  gtsam::Pose2 last_raw_;
  std::optional<gtsam::Pose2> offset_;  // unset until the first jump
  bool behind_ = false;  // the sample before this one was dropped, more than kOdometryBackSec behind
  gtsam::Pose2 jump_;
};

/**
 * @brief Decides when Scan2D can no longer place the vehicle (FactorPlugin::trackingLost()).
 *
 * Lost once for `timeout` seconds of node time no scan arrived, no usable odometry arrived, or no scan was used. The
 * first two are watched on arrival, because the worker keeps placing queued scans after its input stopped. Matching
 * that is merely late is not a loss.
 *
 * Once lost, it holds until the last used scan is within kCurrentSec of the last received one. On a machine that always
 * runs further behind, it ends after `timeout` seconds of newer scans were used. Scan stamps are only compared with
 * each other, never with node time. Not thread-safe.
 */
class InputMonitor
{
public:
  /// @param timeout Seconds; <= 0: never lost.
  /// @param watch_odometry odometryReceived() is called for every usable sample.
  void configure(double timeout, bool watch_odometry)
  {
    timeout_ = timeout;
    watch_odometry_ = watch_odometry;
  }

  /// A tracking session starts at node time `now`; 0 (use_sim_time before /clock) starts at the first later call.
  void reset(double now)
  {
    last_used_ = last_scan_ = last_odometry_ = now;
    skip_reason_ = "";
    lost_ = false;
    recovery_stamp_.reset();
  }

  void scanReceived(double now, double stamp)
  {
    clockAt(now);
    last_scan_ = now;
    received_stamp_ = stamp;
  }

  void odometryReceived(double now)
  {
    clockAt(now);
    last_odometry_ = now;
  }

  /// The pose of the scan with this stamp is available.
  void scanUsed(double now, double stamp)
  {
    last_used_ = now;
    used_stamp_ = stamp;
    skip_reason_ = "";
  }

  /// The last scan was not used; `reason` must be a string literal.
  void scanSkipped(const char * reason)
  {
    skip_reason_ = reason;
  }

  /// Why the vehicle cannot be placed at node time `now`, or std::nullopt.
  std::optional<std::string> lost(double now)
  {
    clockAt(now);
    if (!(timeout_ > 0.0)) return std::nullopt;
    char buf[200];
    if (now - last_scan_ >= timeout_) {
      std::snprintf(buf, sizeof(buf), "no laser scan for %.1f s", now - last_scan_);
    } else if (watch_odometry_ && now - last_odometry_ >= timeout_) {
      std::snprintf(buf, sizeof(buf), "no odometry for %.1f s", now - last_odometry_);
    } else if (now - last_used_ >= timeout_) {
      std::snprintf(
        buf,
        sizeof(buf),
        "no scan used for %.1f s (%s)",
        now - last_used_,
        skip_reason_[0] != '\0' ? skip_reason_ : "not processed yet");
    } else {
      if (!lost_) return std::nullopt;
      if (!recovery_stamp_) recovery_stamp_ = received_stamp_;
      const double behind = received_stamp_ - used_stamp_;  // negative after a step back in time
      if (std::abs(behind) < kCurrentSec || (behind > 0.0 && used_stamp_ >= *recovery_stamp_ + timeout_)) {
        lost_ = false;
        return std::nullopt;
      }
      return "the pose is not current yet (catching up with the queued scans)";
    }
    lost_ = true;
    recovery_stamp_.reset();
    return std::string(buf);
  }

private:
  static constexpr double kCurrentSec = 0.5;  // s; normal matching stays within 0.1 s

  /// Start the times at the first call after a reset(0), and again from `now` if the node's clock went back.
  void clockAt(double now)
  {
    for (double * last : {&last_used_, &last_scan_, &last_odometry_}) {
      if (*last <= 0.0 || now < *last - kTimeBackSec) *last = now;
    }
  }

  double timeout_ = 0.0;
  bool watch_odometry_ = false;
  // Node times of the last scan used, scan received and odometry received, or of reset().
  double last_used_ = 0.0;
  double last_scan_ = 0.0;
  double last_odometry_ = 0.0;
  double received_stamp_ = 0.0;  // stamp of the last scan received
  double used_stamp_ = 0.0;  // stamp of the last scan used
  const char * skip_reason_ = "";
  bool lost_ = false;  // lost() gave a reason; held until the output is current
  std::optional<double> recovery_stamp_;  // received_stamp_ when scans were used again
};

}  // namespace eidos::scan2d
