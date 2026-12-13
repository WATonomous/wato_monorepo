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
#include <gtsam/geometry/Rot3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "eidos/utils/odometry_buffer.hpp"

/// ROS-free building blocks of LisoFactor, kept here so they can be unit-tested.
namespace eidos::liso
{

constexpr double kGravity = 9.80665;

/**
 * @brief Re-orthonormalize a pose's rotation.
 *
 * Graph corrections are built from earlier poses and multiplied into later ones, which compounds rounding until the
 * rotation is no longer one.
 */
inline gtsam::Pose3 renormalized(const gtsam::Pose3 & pose)
{
  return gtsam::Pose3(gtsam::Rot3(pose.rotation().toQuaternion().normalized()), pose.translation());
}

/**
 * @brief Map-frame correction that optimization applied to a state: corrected = C * before.
 *
 * Left-multiplying a later pose from the old frame by C moves it rigidly with that state. Right-multiplying by
 * before.between(corrected) does not: that correction is expressed in the state's own frame and only valid at the
 * state.
 */
inline gtsam::Pose3 leftCorrection(const gtsam::Pose3 & before, const gtsam::Pose3 & corrected)
{
  return renormalized(corrected * before.inverse());
}

/**
 * @brief The pose at the origin with @p pose's roll and pitch and no yaw.
 *
 * Where localization starts its odom-frame pose: map->odom is then a yaw and a translation only, so the odom frame
 * keeps the map's gravity-aligned z axis.
 */
inline gtsam::Pose3 levelled(const gtsam::Pose3 & pose)
{
  return gtsam::Pose3(
    gtsam::Rot3::RzRyRx(pose.rotation().roll(), pose.rotation().pitch(), 0.0), gtsam::Point3(0, 0, 0));
}

/// One IMU sample in base_link.
struct ImuSample
{
  double t;  ///< stamp (s)
  Eigen::Vector3d omega;  ///< body rate in base_link (rad/s)
  std::optional<Eigen::Vector3d> acceleration = std::nullopt;  ///< gravity-free, along base_link's axes (m/s^2)
  std::optional<gtsam::Rot3> attitude = std::nullopt;  ///< roll and pitch of base_link, where the IMU gave them
};

/// Motion predicted over an interval [t0, t1] (integrateMotion).
struct ImuMotion
{
  gtsam::Pose3 motion;  ///< the body at t1 in the body frame at t0
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  ///< body-frame velocity at t1
  gtsam::Rot3 carried;  ///< velocity = carried * (velocity at t0) + what the acceleration added
  double uncovered = 0.0;  ///< time (s) within [t0, t1] the samples did not cover
};

/**
 * @brief Integrate a body that moves at the body-frame @p velocity at @p t0 up to @p t1, from time-ordered IMU
 *        samples.
 *
 * Each sample's rate and acceleration cover the time since the sample before it (the first one after t0: since t0).
 * Past the newest sample they are held for at most @p max_gap. Time within a gap longer than @p max_gap, past that
 * hold, or without any sample is uncovered: there the rate is @p fallback_rate if given (e.g. the angular velocity of
 * the last scan matches), else zero.
 *
 * Over a sample with an acceleration the velocity changes by it alone: it keeps its direction in space while the body
 * turns. Without one (none measured, or time not covered) it is constant in the body frame, so it turns with the
 * body.
 */
inline ImuMotion integrateMotion(
  const std::deque<ImuSample> & samples,
  double t0,
  double t1,
  double max_gap,
  const Eigen::Vector3d & velocity,
  const Eigen::Vector3d * fallback_rate = nullptr)
{
  ImuMotion out;
  out.velocity = velocity;
  const auto hold = [&](const Eigen::Vector3d & omega, double dt) {
    out.motion = out.motion * gtsam::Pose3::Expmap((gtsam::Vector6() << omega * dt, out.velocity * dt).finished());
  };
  const auto cover = [&](const ImuSample & sample, double dt) {
    if (!sample.acceleration) return hold(sample.omega, dt);
    const gtsam::Rot3 half = gtsam::Rot3::Expmap(0.5 * dt * sample.omega);
    const gtsam::Rot3 turn = half * half;
    const Eigen::Vector3d gained = half.rotate(gtsam::Point3(*sample.acceleration * dt));
    out.motion = out.motion * gtsam::Pose3(turn, gtsam::Point3((out.velocity + 0.5 * gained) * dt));
    out.velocity = turn.unrotate(gtsam::Point3(out.velocity + gained));
    out.carried = turn.inverse() * out.carried;
  };
  const auto fill = [&](double dt) {
    if (!(dt > 0.0)) return;
    out.uncovered += dt;
    hold(fallback_rate ? *fallback_rate : Eigen::Vector3d(0.0, 0.0, 0.0), dt);
  };
  if (!(t1 > t0)) return out;
  auto it = std::upper_bound(samples.begin(), samples.end(), t0, [](double t, const ImuSample & s) { return t < s.t; });
  double t = t0;
  for (; it != samples.end() && t < t1; ++it) {
    const double end = std::min(it->t, t1);
    const double start = it == samples.begin() ? t0 : std::prev(it)->t;
    if (it->t - start <= max_gap) {
      cover(*it, end - t);
    } else {
      fill(end - t);
    }
    t = end;
  }
  if (t < t1 && !samples.empty()) {
    const double hold_end = std::min(t1, samples.back().t + max_gap);
    if (hold_end > t) {
      cover(samples.back(), hold_end - t);
      t = hold_end;
    }
  }
  fill(t1 - t);
  return out;
}

/// Body rotation from t0 to t1 (R_t0_t1): the rotation of integrateMotion().
inline gtsam::Rot3 integrateGyro(
  const std::deque<ImuSample> & samples,
  double t0,
  double t1,
  double max_gap,
  const Eigen::Vector3d * fallback_rate = nullptr)
{
  return integrateMotion(samples, t0, t1, max_gap, Eigen::Vector3d::Zero(), fallback_rate).motion.rotation();
}

/**
 * @brief Motion of an odometry source from @p t0 to @p t1 (T(t0)^-1 T(t1)) for the GICP guess.
 *
 * As OdometryBuffer::relative(), except that @p t1 may lie up to @p max_extrapolation past the newest sample: the
 * source's rate over its newest @p rate_window seconds is then held. A scan is typically stamped a few ms after the
 * last sample of a 50 Hz odometry, which would otherwise never cover it.
 *
 * @return kOk with @p out set, or the status of the plain relative() call.
 */
inline OdometryBuffer::Status odometryMotion(
  const OdometryBuffer & odometry,
  double t0,
  double t1,
  double max_extrapolation,
  double rate_window,
  gtsam::Pose3 & out)
{
  const OdometryBuffer::Status status = odometry.relative(t0, t1, out);
  if (status != OdometryBuffer::Status::kNotYetCovered || odometry.empty()) return status;
  const double newest = odometry.newest();
  const double ahead = t1 - newest;
  const double window = std::min(rate_window, newest - odometry.oldest());
  gtsam::Pose3 covered;
  gtsam::Pose3 last;
  if (
    !(newest > t0) || ahead > max_extrapolation || !(window > 0.0) ||
    odometry.relative(t0, newest, covered) != OdometryBuffer::Status::kOk ||
    odometry.relative(newest - window, newest, last) != OdometryBuffer::Status::kOk)
  {
    return status;
  }
  out = covered * gtsam::Pose3::Expmap(gtsam::Pose3::Logmap(last) * (ahead / window));
  return OdometryBuffer::Status::kOk;
}

/**
 * @brief Body-frame velocity that moves @p from to @p to in @p dt, taken at the mid-interval
 *        orientation (the inverse of constantVelocityMotion()).
 */
inline Eigen::Vector3d bodyVelocity(const gtsam::Pose3 & from, const gtsam::Pose3 & to, double dt)
{
  const gtsam::Pose3 rel = from.between(to);
  const gtsam::Rot3 mid = gtsam::Rot3::Expmap(0.5 * gtsam::Rot3::Logmap(rel.rotation()));
  return mid.unrotate(rel.translation()) / dt;
}

/**
 * @brief Motion over @p dt (pose at the end in the body frame at the start) for a body that turns by
 *        @p rotation while moving at the constant body-frame @p velocity: the translation follows the
 *        mid-interval orientation.
 */
inline gtsam::Pose3 constantVelocityMotion(const gtsam::Rot3 & rotation, const Eigen::Vector3d & velocity, double dt)
{
  const gtsam::Rot3 mid = gtsam::Rot3::Expmap(0.5 * gtsam::Rot3::Logmap(rotation));
  return gtsam::Pose3(rotation, gtsam::Point3(mid.rotate(gtsam::Point3(velocity * dt))));
}

/// Interval (s) over which a published twist is computed. The upper bound lies between whole scan periods at 10, 20
/// and 40 Hz, so stamp jitter does not decide; over longer intervals the mean velocity is too far off the velocity
/// now.
constexpr double kMaxTwistDt = 0.52;
constexpr double kMinTwistDt = 0.01;

/**
 * @brief Twist [angular; linear] in the body frame at the end of a scan interval, for the published odometry: the
 *        constant body twist that moves the previous match to the current one, Logmap(@p delta) / @p dt.
 *
 * On an arc its linear part points along the heading; the chord, delta's translation over dt, would lean into the
 * turn by v * w * dt / 2.
 * @return nullopt for an interval outside [@p min_dt, @p max_dt]: a gap's mean velocity is not the velocity now, and
 *        pose noise over a tiny interval is a spike.
 */
inline std::optional<gtsam::Vector6> scanTwist(const gtsam::Pose3 & delta, double dt, double min_dt, double max_dt)
{
  if (!(dt >= min_dt && dt <= max_dt && dt > 0.0)) return std::nullopt;
  return gtsam::Vector6(gtsam::Pose3::Logmap(delta) / dt);
}

/// Velocity and angular velocity (body frame) of a scan registered against the scan before it.
struct PairVelocity
{
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
};

/**
 * @brief Body velocity from the pose of a scan in the frame of the scan @p dt before it, in the conventions of
 *        bodyVelocity() and integrateGyro().
 */
inline PairVelocity pairVelocity(const gtsam::Pose3 & previous_to_current, double dt)
{
  PairVelocity out;
  if (!(dt > 0.0)) return out;
  out.velocity = bodyVelocity(gtsam::Pose3(), previous_to_current, dt);
  out.angular_velocity = gtsam::Rot3::Logmap(previous_to_current.rotation()) / dt;
  return out;
}

constexpr double kMaxSpeed =
  40.0;  ///< m/s; a velocity measured without a prediction to compare it with is at most this
constexpr double kHandoffMinDt = 0.02;  ///< s; over less, centimetres of match noise are metres per second
constexpr double kHandoffMaxDt = 0.25;  ///< s; the scans of a hand-off pair are at most this far apart
constexpr double kHandoffMinSpeed = 0.5;  ///< m/s; slower, a guess standing still costs less than a noisy velocity

/// Whether a pair of scans @p dt apart that shows @p speed gives a session its first velocity.
inline bool usableHandoff(double dt, double speed)
{
  return dt >= kHandoffMinDt && dt <= kHandoffMaxDt && speed >= kHandoffMinSpeed && speed <= kMaxSpeed;
}

/**
 * @brief base_link velocity and angular velocity for the GICP guess, low-pass filtered over scan matches.
 *
 * The velocity belongs to the current pose (the last match, or a re-acquired prediction). The next match moves it to
 * the velocity predicted there (integrateMotion()) and corrects that by the difference between the measured and the
 * predicted mean velocity over the interval. Without an acceleration both are the constant velocity itself.
 *
 * Measured only between two matched poses: an unmatched pose (a session's start pose, a re-acquired prediction) can
 * be off by an error e, and e divided by one scan interval would become a large velocity.
 *
 * A measurement that differs from the prediction (zero before the first) by more than max_step / dt is refused: it
 * lies farther from the guess than GICP can move a scan. Before the first measurement that would refuse a session
 * started at speed for good, so there two such measurements in a row that agree with each other, at a plausible
 * speed, are taken as the velocity.
 *
 * Before two scans matched, seed() can supply a velocity from two consecutive scans registered with each other; the
 * first matched pair replaces it.
 *
 * The angular velocity stands in for the gyro where the IMU samples do not cover an interval (fallback_rate).
 */
class VelocityFilter
{
public:
  /// @param time_constant Low-pass time constant (s); the first measurement is taken whole.
  /// @param min_dt Shorter intervals do not update the velocity (s).
  explicit VelocityFilter(double time_constant = 0.25, double min_dt = 1e-3)
  : time_constant_(time_constant)
  , min_dt_(min_dt)
  {}

  /// No velocity, and the current pose is not a match (start of a tracking session).
  void reset()
  {
    velocity_.setZero();
    angular_velocity_.setZero();
    has_velocity_ = false;
    measured_ = false;
    from_match_ = false;
    first_candidate_.reset();
  }

  /**
   * @brief Start from a velocity measured another way (two consecutive scans registered with each other) until
   *        matches measure it.
   */
  void seed(const Eigen::Vector3d & velocity, const Eigen::Vector3d & angular_velocity)
  {
    velocity_ = velocity;
    angular_velocity_ = angular_velocity;
    has_velocity_ = true;
  }

  /// The current pose, which the next measurement would start from, was not matched.
  void unmatched()
  {
    from_match_ = false;
    first_candidate_.reset();
  }

  /**
   * @brief The current pose was set to a prediction (a re-acquired state, or a session's first one).
   * @param velocity The velocity predicted there. Not measured(): as a reference for the plausibility test a wrong
   *        one would refuse every right match.
   */
  void placed(const Eigen::Vector3d & velocity)
  {
    unmatched();
    velocity_ = velocity;
    measured_ = false;
  }

  /**
   * @brief A scan matched at @p to, @p dt after the current pose @p from; @p to becomes the current pose.
   * @param max_step Largest plausible displacement from the guess (m), <= 0: no limit.
   * @param predicted The motion predicted from @p from over @p dt with velocity(); nullptr: constant velocity.
   * @return true if the measurement updated the velocity.
   */
  bool matched(
    const gtsam::Pose3 & from,
    const gtsam::Pose3 & to,
    double dt,
    double max_step,
    const ImuMotion * predicted = nullptr)
  {
    const bool from_match = from_match_;
    from_match_ = true;
    const Eigen::Vector3d predicted_mean =
      predicted && dt > min_dt_ ? bodyVelocity(gtsam::Pose3(), predicted->motion, dt) : velocity_;
    if (predicted) velocity_ = predicted->velocity;
    if (!from_match || !(dt > min_dt_)) return false;
    const Eigen::Vector3d v = bodyVelocity(from, to, dt);
    const auto candidate = std::exchange(first_candidate_, std::nullopt);
    if (max_step > 0.0 && (v - predicted_mean).norm() * dt > max_step) {
      if (measured_ || v.norm() > kMaxSpeed) return false;
      if (!candidate || (v - *candidate).norm() * dt > kCandidateAgreement * max_step) {
        first_candidate_ = v;
        return false;
      }
    }
    // Body rate R(t) = R_from * Exp(w t), the convention of integrateGyro()
    const Eigen::Vector3d w = gtsam::Rot3::Logmap(from.rotation().between(to.rotation())) / dt;
    // The first matched pair is taken whole, also over a seed(): matches measure it better
    const double gain = measured_ ? 1.0 - std::exp(-dt / time_constant_) : 1.0;
    velocity_ += gain * (v - predicted_mean);
    angular_velocity_ += gain * (w - angular_velocity_);
    has_velocity_ = true;
    measured_ = true;
    return true;
  }

  bool hasVelocity() const
  {
    return has_velocity_;
  }

  /// The velocity comes from matched pairs (not only from seed()).
  bool measured() const
  {
    return measured_;
  }

  /// Body-frame velocity (m/s); zero until hasVelocity().
  const Eigen::Vector3d & velocity() const
  {
    return velocity_;
  }

  /// Body-frame angular velocity (rad/s); zero until hasVelocity().
  const Eigen::Vector3d & angularVelocity() const
  {
    return angular_velocity_;
  }

private:
  /// A first velocity above max_step / dt repeats within this fraction of max_step (and is at most kMaxSpeed)
  static constexpr double kCandidateAgreement = 0.25;

  double time_constant_;
  double min_dt_;
  /// The last measurement, if it was refused for lying beyond max_step before there was a velocity
  std::optional<Eigen::Vector3d> first_candidate_;
  Eigen::Vector3d velocity_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular_velocity_ = Eigen::Vector3d::Zero();
  bool has_velocity_ = false;
  bool measured_ = false;
  bool from_match_ = false;
};

/**
 * @brief Decides when LISO can no longer place the vehicle (FactorPlugin::trackingLost()).
 *
 * Lost once no scan has matched for `timeout` seconds of scan time since the last match (or the session's first
 * scan), for whatever reason, or once no scan has arrived for `timeout` seconds of node time. Scan stamps and node
 * time are never compared with each other, so an unsynchronized LiDAR clock does not matter.
 * Not thread-safe: guard it with a mutex.
 */
class TrackingMonitor
{
public:
  /// @param timeout Seconds without a match (or a scan) before reporting lost; <= 0: never.
  void configure(double timeout)
  {
    timeout_ = timeout;
  }

  /// A tracking session starts at node time @p now.
  void reset(double now)
  {
    last_receipt_ = now;
    has_reference_ = false;
    latest_stamp_ = 0.0;
    reference_stamp_ = 0.0;
    failed_ = 0;
    no_submap_ = 0;
  }

  /// A scan stamped @p stamp arrived at node time @p now.
  void scanReceived(double stamp, double now)
  {
    last_receipt_ = now;
    latest_stamp_ = stamp;
    // From the session's first scan, or from here if the clock went back (bag loop)
    if (!has_reference_ || stamp < reference_stamp_ - kClockJumpBack) {
      reference_stamp_ = stamp;
      has_reference_ = true;
    }
  }

  /// The last received scan was not matched; @p no_submap: there was nothing to match it against.
  void scanFailed(bool no_submap)
  {
    ++(no_submap ? no_submap_ : failed_);
  }

  /// The scan stamped @p stamp placed the vehicle (a match, or the first scan of a SLAM session).
  void scanMatched(double stamp)
  {
    reference_stamp_ = stamp;
    has_reference_ = true;
    failed_ = 0;
    no_submap_ = 0;
  }

  /// Why the vehicle cannot be placed at node time @p now, or std::nullopt.
  std::optional<std::string> lost(double now) const
  {
    if (!(timeout_ > 0.0)) return std::nullopt;
    char buf[160];
    if (now - last_receipt_ >= timeout_) {
      std::snprintf(buf, sizeof(buf), "no LiDAR scan for %.1f s", now - last_receipt_);
      return std::string(buf);
    }
    const double unmatched = latest_stamp_ - reference_stamp_;
    if (has_reference_ && unmatched >= timeout_) {
      std::snprintf(
        buf,
        sizeof(buf),
        "no scan matched for %.1f s (%zu failed to match, %zu without a submap)",
        unmatched,
        failed_,
        no_submap_);
      return std::string(buf);
    }
    return std::nullopt;
  }

private:
  static constexpr double kClockJumpBack = 1.0;  // s
  double timeout_ = 0.0;
  double last_receipt_ = 0.0;  ///< node time of the last scan (or of reset())
  bool has_reference_ = false;
  double reference_stamp_ = 0.0;  ///< stamp of the last match, or of the session's first scan
  double latest_stamp_ = 0.0;
  std::size_t failed_ = 0;
  std::size_t no_submap_ = 0;
};

/// Turning direction of a rotating LiDAR seen from above (z up), for azimuthTimes().
enum class Rotation
{
  kAuto,  ///< from the order of the points
  kClockwise,  ///< azimuth atan2(y, x) decreases with time (Velodyne)
  kCounterClockwise
};

/**
 * @brief Per-point time offsets of a rotating LiDAR's sweep from each point's azimuth, for clouds without a usable
 *        time field.
 *
 * The points must be in firing order, as Velodyne, Hesai and RoboSense drivers publish them. The azimuth atan2(y, x)
 * in the LiDAR frame is unwrapped along that order, so a sweep may start anywhere and cover a little more or less
 * than one turn. Points within 0.3 m of the rotation axis (azimuth undefined) take the time of the point before them.
 *
 * @param points LiDAR-frame points (x and y are used), in firing order.
 * @param period Seconds per turn.
 * @param rotation Turning direction; kAuto takes the sign of the unwrapped sweep.
 * @param stamp_at_end The header stamp is the sweep's end (offsets <= 0), else its start (offsets >= 0).
 * @param times One offset (s) from the header stamp per point.
 * @param swept If not null, the signed unwrapped azimuth from the first to the last point (rad).
 * @return false, with @p why, for no period, too few points, an order that does not sweep one turn (span outside
 *        0.75-1.25 turns, e.g. points ordered ring by ring), or a direction other than @p rotation.
 */
inline bool azimuthTimes(
  const std::vector<Eigen::Vector4d> & points,
  double period,
  Rotation rotation,
  bool stamp_at_end,
  std::vector<double> & times,
  std::string & why,
  double * swept = nullptr)
{
  constexpr double kMinAxisDistance = 0.3;  // m; closer to the axis the azimuth is noise
  constexpr std::size_t kMinPoints = 100;
  constexpr double kTwoPi = 2.0 * M_PI;
  times.clear();
  if (!(period > 0.0) || !std::isfinite(period)) {
    why = "no sweep period yet (deskew.azimuth_period 0 measures it from the header stamps)";
    return false;
  }
  std::vector<double> unwrapped(points.size(), 0.0);
  std::size_t valid = 0;
  std::size_t first_index = 0;
  double first = 0.0;
  double last = 0.0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & p = points[i];
    if (std::hypot(p.x(), p.y()) >= kMinAxisDistance) {
      const double a = std::atan2(p.y(), p.x());
      if (valid == 0) {
        first = last = a;
        first_index = i;
      } else {
        last += std::remainder(a - last, kTwoPi);
      }
      ++valid;
    }
    unwrapped[i] = last;
  }
  if (valid < kMinPoints) {
    why = "too few points off the rotation axis to read the azimuth from";
    return false;
  }
  for (std::size_t i = 0; i < first_index; ++i) unwrapped[i] = first;
  const double span = last - first;
  if (swept) *swept = span;
  const double turns = std::abs(span) / kTwoPi;
  char buf[200];
  if (turns < 0.75 || turns > 1.25) {
    std::snprintf(
      buf,
      sizeof(buf),
      "the azimuth sweeps %.2f turns along the point order (one turn expected): the points are not in firing "
      "order",
      turns);
    why = buf;
    return false;
  }
  const bool clockwise = span < 0.0;
  if ((rotation == Rotation::kClockwise && !clockwise) || (rotation == Rotation::kCounterClockwise && clockwise)) {
    why = std::string("the points turn ") + (clockwise ? "clockwise" : "counterclockwise") +
          ", not as deskew.azimuth_rotation says";
    return false;
  }
  const double sign = clockwise ? -1.0 : 1.0;
  const double ref = stamp_at_end ? last : first;
  times.resize(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double t = sign * (unwrapped[i] - ref) / kTwoPi * period;
    // Lasers of the last (first) firing point a few degrees around it: not after the end (before the start)
    times[i] = stamp_at_end ? std::min(t, 0.0) : std::max(t, 0.0);
  }
  return true;
}

/// Sweep period of a rotating LiDAR from consecutive header stamps: the median of the last intervals,
/// so a dropped scan (a doubled interval) or a late one does not move it.
class SweepPeriod
{
public:
  /// Header stamp of the next scan.
  void add(double stamp)
  {
    if (has_last_) {
      const double d = stamp - last_;
      if (d < 0.0) {
        intervals_.clear();  // time went back
      } else if (d > kMinInterval && d <= kMaxInterval) {
        intervals_.push_back(d);
        if (intervals_.size() > kWindow) intervals_.pop_front();
      }
    }
    last_ = stamp;
    has_last_ = true;
  }

  /// Median interval (s); 0 until kMinIntervals were seen.
  double period() const
  {
    if (intervals_.size() < kMinIntervals) return 0.0;
    std::vector<double> sorted(intervals_.begin(), intervals_.end());
    std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
    return sorted[sorted.size() / 2];
  }

private:
  static constexpr double kMinInterval = 1e-3;
  static constexpr double kMaxInterval = 0.5;  // s; longer gaps are pauses, not sweeps
  static constexpr std::size_t kWindow = 15;
  static constexpr std::size_t kMinIntervals = 3;
  std::deque<double> intervals_;
  double last_ = 0.0;
  bool has_last_ = false;
};

/// Absolute per-point times of one sweep.
struct SweepTimes
{
  std::vector<double> t;  ///< absolute time of each point (s)
  double t_min = 0.0;  ///< oldest point
  double t_ref = 0.0;  ///< newest point: the time the deskewed sweep (and its state) refers to
  bool absolute = false;  ///< the field held absolute stamps (else offsets from the header stamp)
};

/**
 * @brief Turn a cloud's per-point time values (s, as stored in the field) into absolute times.
 *
 * Values all within @p max_sweep of zero are offsets from @p header_stamp (either sign: drivers stamp the start or
 * the end of the sweep); otherwise values within @p max_sweep of @p header_stamp are absolute stamps. With a clock
 * that starts at 0, absolute stamps of the first @p max_sweep seconds look like offsets; the sweep shape is still
 * right, its time off by the stamp.
 *
 * @return false, with @p why, when the values cannot describe a sweep: none, non-finite, all equal, spanning more
 *        than @p max_sweep (wrong unit), or neither offsets nor near the header stamp.
 */
inline bool resolveSweepTimes(
  const std::vector<double> & values, double header_stamp, double max_sweep, SweepTimes & out, std::string & why)
{
  if (values.empty()) {
    why = "no per-point times";
    return false;
  }
  double lo = values.front();
  double hi = values.front();
  for (double v : values) {
    if (!std::isfinite(v)) {
      why = "non-finite per-point time";
      return false;
    }
    lo = std::min(lo, v);
    hi = std::max(hi, v);
  }
  char buf[160];
  if (!(hi > lo)) {
    why = "every point has the same time (the field carries no per-point time)";
    return false;
  }
  if (hi - lo > max_sweep) {
    std::snprintf(
      buf, sizeof(buf), "the points span %.3g s, more than a sweep (%.3g s): wrong time unit?", hi - lo, max_sweep);
    why = buf;
    return false;
  }
  double offset = 0.0;
  if (std::abs(lo) <= max_sweep && std::abs(hi) <= max_sweep) {
    offset = header_stamp;
    out.absolute = false;
  } else if (std::abs(lo - header_stamp) <= max_sweep && std::abs(hi - header_stamp) <= max_sweep) {
    out.absolute = true;
  } else {
    std::snprintf(
      buf, sizeof(buf), "times [%.6f, %.6f] s are neither offsets nor near the stamp %.6f s", lo, hi, header_stamp);
    why = buf;
    return false;
  }
  out.t.resize(values.size());
  for (std::size_t i = 0; i < values.size(); ++i) out.t[i] = values[i] + offset;
  out.t_min = lo + offset;
  out.t_ref = hi + offset;
  return true;
}

/// Body motion across a sweep, sampled for deskew(): entry k maps a point measured at t0 + k * dt
/// into the body frame at the sweep's reference time.
struct SweepMotion
{
  double t0 = 0.0;
  double dt = 0.0;
  std::vector<Eigen::Matrix<double, 3, 4>> to_ref;
};

/**
 * @brief Sample the body motion over [@p t_min, @p t_ref] at @p intervals + 1 times.
 * @param motion Callable double t -> gtsam::Pose3: the body pose at t_ref in the body frame at t,
 *        T(t)^-1 T(t_ref) (what the GICP guess predicts over that interval).
 */
template <typename Motion>
SweepMotion sweepMotion(double t_min, double t_ref, int intervals, Motion && motion)
{
  SweepMotion out;
  intervals = std::max(intervals, 1);
  out.t0 = t_min;
  out.dt = (t_ref - t_min) / intervals;
  out.to_ref.reserve(intervals + 1);
  for (int k = 0; k <= intervals; ++k) {
    const double t = k == intervals ? t_ref : t_min + k * out.dt;
    out.to_ref.push_back(motion(t).inverse().matrix().template topRows<3>());
  }
  return out;
}

/**
 * @brief Motion-compensate a sweep: move every point from the body frame at its own time to the body
 *        frame at the reference time, interpolating linearly between the samples of @p motion.
 * @param points Points (x, y, z, 1), modified in place; e.g. small_gicp::PointCloud::points.
 * @param times Absolute time of each point (s), same order.
 */
template <typename Points>
void deskew(Points & points, const std::vector<double> & times, const SweepMotion & motion)
{
  const std::size_t n = motion.to_ref.size();
  if (n == 0 || times.size() != points.size()) return;
  for (std::size_t i = 0; i < points.size(); ++i) {
    double u = motion.dt > 0.0 ? (times[i] - motion.t0) / motion.dt : 0.0;
    u = std::clamp(u, 0.0, static_cast<double>(n - 1));
    const std::size_t k = std::min(static_cast<std::size_t>(u), n >= 2 ? n - 2 : 0);
    const double a = n >= 2 ? u - static_cast<double>(k) : 0.0;
    const Eigen::Matrix<double, 3, 4> M =
      n >= 2 ? Eigen::Matrix<double, 3, 4>((1.0 - a) * motion.to_ref[k] + a * motion.to_ref[k + 1]) : motion.to_ref[0];
    auto & p = points[i];
    const Eigen::Vector3d q = M.template leftCols<3>() * p.template head<3>() + M.col(3);
    p.template head<3>() = q;
  }
}

/// What a scan callback waiting (tick_mode on_data) for a sample stamped at or after its scan should do.
enum class SampleWait
{
  kReady,  ///< the sample is there
  kNotLive,  ///< nothing buffered, or the newest sample is older than the scan by more than max_gap: none is coming
  kDataDeadline,  ///< the data clock is max_gap past the scan: the sample was lost or never sent
  kWallCap,  ///< waited wall_cap of wall time: the data clock stands still (paused or finished bag)
  kWait
};

/**
 * @brief tick_mode on_data: whether to keep waiting for a sample of a stream (gyro, odometry) stamped at or after @p
 *        scan_time, so that a replay integrates the same samples whatever its rate and the arrival order.
 *
 * The wait is bounded in data time (@p now, the node's ROS time), not wall time: at half speed a sample arrives twice
 * as late. @p waited_wall, the wall time since ROS time last advanced, only ends a wait when ROS time stands still.
 *
 * @param newest Stamp of the newest buffered sample, if any.
 * @param max_gap (s) The stream counts as live while its newest sample is within this of the scan, and the wait ends
 *        once ROS time is this much past the scan.
 */
inline SampleWait sampleWaitState(
  const std::optional<double> & newest,
  double scan_time,
  double now,
  double waited_wall,
  double max_gap,
  double wall_cap)
{
  if (!newest) return SampleWait::kNotLive;
  if (*newest >= scan_time) return SampleWait::kReady;
  if (*newest < scan_time - max_gap) return SampleWait::kNotLive;
  if (now >= scan_time + max_gap) return SampleWait::kDataDeadline;
  if (waited_wall >= wall_cap) return SampleWait::kWallCap;
  return SampleWait::kWait;
}

/**
 * @brief The gap a tick_mode on_data wait allows a stream (sampleWaitState's max_gap).
 *
 * sensor_data QoS: @p base_gap; a sample later than that is lost. reliable QoS: samples are never lost, only delayed
 * by transport stalls of up to a few seconds, so the wait allows kReliableSampleMaxGap, but less than @p
 * tracking_lost_timeout (> 0), so a scan held in the wait does not make the plugin report tracking lost.
 */
constexpr double kReliableSampleMaxGap = 3.0;
constexpr double kReliableSampleLostShare = 0.9;

inline double sampleWaitGap(bool reliable, double base_gap, double tracking_lost_timeout)
{
  if (!reliable) return base_gap;
  double gap = kReliableSampleMaxGap;
  if (tracking_lost_timeout > 0.0) gap = std::min(gap, kReliableSampleLostShare * tracking_lost_timeout);
  return std::max(gap, base_gap);
}

/**
 * @brief Information matrix ([rot, trans], body frame) of the motion prior of a scan match: how far the match may
 *        leave the predicted pose.
 *
 * The standard deviations are sqrt(sigma^2 + (sigma_per_motion * predicted motion)^2): a floor per scan and a share
 * of the predicted motion, so a prediction over a longer time or a faster motion is held less tightly. @p
 * rotation_sigma_per_s_without_gyro times @p gyro_uncovered is added to the rotation's, as that part of the
 * prediction is not from the gyro.
 *
 * No rotation prior when sigma[0] <= 0; no translation prior when sigma[1] <= 0 or @p translation_predicted is false
 * (the guess then assumes standing still, which is not a prediction). Zero matrix: no prior at all.
 *
 * @param motion Predicted motion since the last match.
 * @param sigma [rotation rad, translation m]
 * @param sigma_per_motion [rad per rad, m per m]
 */
inline Eigen::Matrix<double, 6, 6> motionPriorInformation(
  const gtsam::Pose3 & motion,
  bool translation_predicted,
  double gyro_uncovered,
  const std::vector<double> & sigma,
  const std::vector<double> & sigma_per_motion,
  double rotation_sigma_per_s_without_gyro)
{
  Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
  if (sigma.size() != 2 || sigma_per_motion.size() != 2) return information;
  if (sigma[0] > 0.0) {
    const double angle = gtsam::Rot3::Logmap(motion.rotation()).norm();
    const double s = std::hypot(sigma[0], sigma_per_motion[0] * angle) +
                     rotation_sigma_per_s_without_gyro * std::max(0.0, gyro_uncovered);
    information.topLeftCorner<3, 3>().diagonal().setConstant(1.0 / (s * s));
  }
  if (sigma[1] > 0.0 && translation_predicted) {
    const double s = std::hypot(sigma[1], sigma_per_motion[1] * motion.translation().norm());
    information.bottomRightCorner<3, 3>().diagonal().setConstant(1.0 / (s * s));
  }
  return information;
}

/// How well a scan match constrains the translation, and the factor covariance that follows from it.
struct MatchInformation
{
  double min_information = 0.0;  ///< smallest translation information per inlier (1/m^2)
  Eigen::Vector3d min_direction = Eigen::Vector3d::UnitX();  ///< its direction, body frame
  int degenerate_axes = 0;  ///< translation directions below the threshold
  Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Identity();  ///< [rot, trans]
};

/**
 * @brief Analyse a GICP information matrix and build a degeneracy-aware factor covariance.
 *
 * @p H is small_gicp's Gauss-Newton information of T_target_source for a right (body-frame) perturbation in [rot,
 *        trans] order, the GTSAM Pose3 tangent of the matched pose. The rotation is marginalized out (Schur
 *        complement) and the 3x3 translation information divided by the inlier count, which makes it comparable
 *        across scans: with small_gicp's covariances a surface point contributes about 500 across the surface and 0.5
 *        along it, so a direction near 0.5 is constrained by almost no point (a corridor or a straight road).
 *
 * The covariance is diag(@p base_variances) plus @p degenerate_sigma^2 along every translation direction whose
 * information per inlier is below @p min_information_per_inlier (<= 0: no inflation).
 */
inline MatchInformation analyzeMatch(
  const Eigen::Matrix<double, 6, 6> & H,
  std::size_t num_inliers,
  const Eigen::Matrix<double, 6, 1> & base_variances,
  double min_information_per_inlier,
  double degenerate_sigma)
{
  MatchInformation out;
  out.covariance = base_variances.asDiagonal();
  if (num_inliers == 0) return out;

  const Eigen::Matrix3d Hrr = H.topLeftCorner<3, 3>();
  const Eigen::Matrix3d Hrt = H.topRightCorner<3, 3>();
  const Eigen::Matrix3d Htt = H.bottomRightCorner<3, 3>();
  const Eigen::Matrix3d S = Htt - Hrt.transpose() * Hrr.ldlt().solve(Hrt);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(0.5 * (S + S.transpose()));
  const Eigen::Vector3d per_inlier = eig.eigenvalues() / static_cast<double>(num_inliers);  // ascending
  out.min_information = per_inlier(0);
  out.min_direction = eig.eigenvectors().col(0);

  if (min_information_per_inlier <= 0.0) return out;
  for (int i = 0; i < 3; ++i) {
    if (per_inlier(i) >= min_information_per_inlier) continue;
    const Eigen::Vector3d v = eig.eigenvectors().col(i);
    out.covariance.bottomRightCorner<3, 3>() += degenerate_sigma * degenerate_sigma * v * v.transpose();
    ++out.degenerate_axes;
  }
  return out;
}

/// How well accepted matches fitted: GICP error per inlier, and inliers / scan points.
struct MatchLevel
{
  double error_per_inlier = 0.0;
  double inlier_fraction = 0.0;
};

constexpr double kGapMinFractionRatio = 0.85;  ///< x the recent inlier fraction
/// x the recent error per inlier: a match beyond both this and the inlier limit is a misfit
constexpr double kMisfitErrorRatio = 3.0;
/// The recent error counts as at least this: below it the ratio measures noise
constexpr double kMisfitMinErrorLevel = 0.10;
constexpr double kGapMaxLevelAge = 10.0;  ///< s after which a level that no accepted match confirmed refuses nothing

/// Fits much worse than the recent matches in both respects.
inline bool isMisfit(const MatchLevel & match, const MatchLevel & level)
{
  return match.inlier_fraction < kGapMinFractionRatio * level.inlier_fraction &&
         match.error_per_inlier > kMisfitErrorRatio * std::max(level.error_per_inlier, kMisfitMinErrorLevel);
}

/**
 * @brief Recent level of the fit: medians over the last kSize accepted matches; none below kMinSize.
 *
 * A misfit is not added, or the matches of a wrong lock would become the level and nothing would refuse them any
 * more. If the scene really changed, every match is left out: after kGapMaxLevelAge of that the level starts over.
 */
class MatchLevelWindow
{
public:
  static constexpr std::size_t kSize = 20;
  static constexpr std::size_t kMinSize = 5;

  void clear()
  {
    matches_.clear();
    left_out_ = false;
  }

  /// @param stamp Scan stamp (s) of the accepted match.
  void add(const MatchLevel & accepted, double stamp)
  {
    if (const auto recent = level(stamp); recent && isMisfit(accepted, *recent)) {
      left_out_ = true;
      return;
    }
    if (outdated(stamp)) matches_.clear();
    matches_.push_back(accepted);
    if (matches_.size() > kSize) matches_.pop_front();
    last_added_ = stamp;
    left_out_ = false;
  }

  std::optional<MatchLevel> level(double stamp) const
  {
    if (matches_.size() < kMinSize || outdated(stamp)) return std::nullopt;
    return MatchLevel{median(&MatchLevel::error_per_inlier), median(&MatchLevel::inlier_fraction)};
  }

private:
  /// Only matches that were left out since the last one added; a gap without any match does not outdate the level.
  bool outdated(double stamp) const
  {
    return left_out_ && stamp - last_added_ > kGapMaxLevelAge;
  }

  double median(double MatchLevel::* field) const
  {
    std::vector<double> v;
    v.reserve(matches_.size());
    for (const auto & m : matches_) v.push_back(m.*field);
    std::sort(v.begin(), v.end());
    const std::size_t n = v.size();
    return n % 2 == 1 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
  }

  std::deque<MatchLevel> matches_;
  double last_added_ = 0.0;
  bool left_out_ = false;
};

/// s since the last match; a longer interval is a gap. Lies between whole scan periods at 10, 20 and 40 Hz, so stamp
/// jitter does not decide.
constexpr double kMatchGapSeconds = 0.33;

/**
 * @brief Whether a match after a gap is refused because it fits much worse than the ones before: a false optimum,
 *        however close to the guess.
 *
 * A safety net. On recorded drives, wrong matches after a gap had at least 3.7 x the recent error per inlier and at
 * most 0.81 x the recent inlier fraction; right ones were not beyond both limits (one exception in 2439). Fewer
 * inliers alone are no misfit: a truck alongside lowers the inlier fraction of a right match, but the rest of the
 * scan still fits.
 *
 * @param since_match s since the last match; up to kMatchGapSeconds nothing is refused.
 * @param velocity_guess The guess is the last matches' velocity (not an odometry's motion, nor standing still).
 * @param level Fit of the recent matches, if known.
 */
inline bool isOffLevel(
  double since_match, bool velocity_guess, const MatchLevel & match, const std::optional<MatchLevel> & level)
{
  return since_match > kMatchGapSeconds && velocity_guess && level && isMisfit(match, *level);
}

/**
 * @brief IMU warm-up: roll and pitch of base_link from a window of IMU samples, preferably while the IMU is still,
 *        but also while it moves (a node restarted while driving).
 *
 * Still: the RMS of the gyro norm over the window is below `gyr_threshold`, so a single noisy sample does not restart
 * the wait. Not bias-compensated: an IMU whose gyro bias exceeds the threshold needs a higher one. Roll and pitch
 * come from the mean orientation output when every sample has one, else from the mean accelerometer reading (gravity
 * reaction) if it is within 0.5-1.5 g, else base_link is taken as level.
 *
 * Moving: once the window is full and the IMU has not been still for `max_still_wait` seconds, roll and pitch come
 * from the newest orientation output when every sample has one, else from the mean accelerometer reading while it is
 * close to 1 g and the gyro RMS is below kMovingMaxGyroRms (a tilt of a few degrees remains possible), else level if
 * the acceleration is gravity-compensated. moving() tells which.
 */
class ImuWarmup
{
public:
  enum class Source
  {
    kNone,
    kOrientation,
    kAccelerometer,
    kLevel
  };

  /// Moving accelerometer estimate: gyro RMS limit (rad/s; centripetal acceleration v * w tilts it) ...
  static constexpr double kMovingMaxGyroRms = 0.05;
  /// ... and largest deviation of the mean |accel| from 1 g (fraction; linear acceleration tilts it)
  static constexpr double kMovingMaxAccelDeviation = 0.05;

  /**
   * @param samples Window length (clamped to >= 1).
   * @param gyr_threshold Gyro RMS limit (rad/s) for still.
   * @param max_still_wait Seconds (IMU stamps) to wait for a still window once the window is full before
   *        estimating while moving; < 0: wait for a still window however long it takes.
   */
  void configure(int samples, double gyr_threshold, double max_still_wait = -1.0)
  {
    samples_ = samples < 1 ? 1 : static_cast<std::size_t>(samples);
    gyr_threshold_ = gyr_threshold;
    max_still_wait_ = max_still_wait;
    reset();
  }

  void reset()
  {
    window_.clear();
    gyro_sq_sum_ = 0.0;
    complete_ = false;
    moving_ = false;
    full_since_.reset();
    moving_blocker_.clear();
    source_ = Source::kNone;
  }

  /**
   * @brief Add one IMU sample (IMU frame).
   * @param t Sample stamp (s), for max_still_wait.
   * @param R_base_imu Rotation from the IMU frame to base_link.
   * @param orientation The IMU's orientation output (world <- imu), if it reports one.
   * @return true when this sample completes the warmup.
   */
  bool add(
    double t,
    const Eigen::Vector3d & gyro,
    const Eigen::Vector3d & accel,
    const std::optional<Eigen::Quaterniond> & orientation,
    const Eigen::Matrix3d & R_base_imu)
  {
    if (complete_) return false;
    Sample s{gyro.squaredNorm(), accel, orientation};
    window_.push_back(s);
    gyro_sq_sum_ += s.gyro_sq;
    while (window_.size() > samples_) {
      gyro_sq_sum_ -= window_.front().gyro_sq;
      window_.pop_front();
    }
    if (window_.size() < samples_) return false;
    if (gyroRms() < gyr_threshold_) {
      estimate(R_base_imu);
      complete_ = true;
      return true;
    }

    // Not still: after max_still_wait, estimate while moving where the data allow it
    if (max_still_wait_ < 0.0 || !std::isfinite(t)) return false;
    if (!full_since_ || t < *full_since_) full_since_ = t;  // (or the clock went back)
    if (t - *full_since_ < max_still_wait_) return false;
    if (!estimateMoving(R_base_imu)) return false;
    complete_ = true;
    moving_ = true;
    return true;
  }

  bool complete() const
  {
    return complete_;
  }

  /// The estimate was made while the IMU was moving (see the class comment), valid once complete().
  bool moving() const
  {
    return moving_;
  }

  /// Roll and pitch of base_link (yaw 0), valid once complete().
  const gtsam::Rot3 & orientation() const
  {
    return orientation_;
  }

  Source source() const
  {
    return source_;
  }

  /// Mean |accel| over the window, valid once complete().
  double accelNorm() const
  {
    return accel_norm_;
  }

  std::size_t count() const
  {
    return window_.size();
  }

  std::size_t samples() const
  {
    return samples_;
  }

  /// RMS of the gyro norm over the current window (rad/s).
  double gyroRms() const
  {
    if (window_.empty()) return 0.0;
    return std::sqrt(std::max(0.0, gyro_sq_sum_) / static_cast<double>(window_.size()));
  }

  /// Why the warmup has not completed yet (empty once complete).
  std::string status() const
  {
    if (complete_) return "";
    char buf[320];
    if (window_.size() < samples_) {
      std::snprintf(buf, sizeof(buf), "collecting still IMU samples (%zu/%zu)", window_.size(), samples_);
    } else if (max_still_wait_ < 0.0) {
      std::snprintf(
        buf,
        sizeof(buf),
        "IMU not still: gyro RMS %.4f rad/s >= stationary_gyr_threshold %.4f (moving, vibrating or gyro bias; "
        "raise the threshold if the vehicle is parked; max_still_wait < 0 waits for stillness)",
        gyroRms(),
        gyr_threshold_);
    } else if (moving_blocker_.empty()) {
      std::snprintf(
        buf,
        sizeof(buf),
        "IMU not still: gyro RMS %.4f rad/s >= stationary_gyr_threshold %.4f; estimating while moving after "
        "max_still_wait %.1f s",
        gyroRms(),
        gyr_threshold_,
        max_still_wait_);
    } else {
      std::snprintf(
        buf,
        sizeof(buf),
        "IMU not still (gyro RMS %.4f rad/s >= %.4f) and no estimate while moving yet: %s",
        gyroRms(),
        gyr_threshold_,
        moving_blocker_.c_str());
    }
    return buf;
  }

private:
  struct Sample
  {
    double gyro_sq;
    Eigen::Vector3d accel;
    std::optional<Eigen::Quaterniond> orientation;
  };

  /// Roll and pitch while moving; false (with moving_blocker_) when the window does not allow it.
  bool estimateMoving(const Eigen::Matrix3d & R_base_imu)
  {
    bool all_orientation = true;
    Eigen::Vector3d accel_sum = Eigen::Vector3d::Zero();
    for (const auto & s : window_) {
      all_orientation = all_orientation && s.orientation.has_value();
      accel_sum += s.accel;
    }
    accel_norm_ = (accel_sum / static_cast<double>(window_.size())).norm();
    if (all_orientation) {
      // The newest output: the IMU's own filter already smooths it, and a mean over a turning window
      // would mix headings
      const gtsam::Rot3 R_world_base(
        window_.back().orientation->normalized().toRotationMatrix() * R_base_imu.transpose());
      orientation_ = gtsam::Rot3::RzRyRx(R_world_base.roll(), R_world_base.pitch(), 0.0);
      source_ = Source::kOrientation;
      return true;
    }
    if (accel_norm_ < 0.5 * kGravity) {
      // Gravity-compensated and no orientation: nothing tells the tilt, moving or not
      orientation_ = gtsam::Rot3();
      source_ = Source::kLevel;
      return true;
    }
    char buf[192];
    if (std::abs(accel_norm_ / kGravity - 1.0) > kMovingMaxAccelDeviation) {
      std::snprintf(
        buf,
        sizeof(buf),
        "mean |accel| %.2f m/s^2 is not within %.0f %% of 1 g (accelerating)",
        accel_norm_,
        100.0 * kMovingMaxAccelDeviation);
      moving_blocker_ = buf;
      return false;
    }
    if (gyroRms() >= kMovingMaxGyroRms) {
      std::snprintf(buf, sizeof(buf), "gyro RMS %.3f rad/s >= %.2f (turning)", gyroRms(), kMovingMaxGyroRms);
      moving_blocker_ = buf;
      return false;
    }
    moving_blocker_.clear();
    estimate(R_base_imu);
    return true;
  }

  void estimate(const Eigen::Matrix3d & R_base_imu)
  {
    bool all_orientation = true;
    Eigen::Vector3d accel_sum = Eigen::Vector3d::Zero();
    for (const auto & s : window_) {
      all_orientation = all_orientation && s.orientation.has_value();
      accel_sum += s.accel;
    }
    const Eigen::Vector3d accel_mean = accel_sum / static_cast<double>(window_.size());
    accel_norm_ = accel_mean.norm();

    double roll = 0.0;
    double pitch = 0.0;
    if (all_orientation) {
      // Quaternion mean, each sample on the first one's hemisphere
      const Eigen::Quaterniond ref = window_.front().orientation->normalized();
      Eigen::Vector4d sum = Eigen::Vector4d::Zero();
      for (const auto & s : window_) {
        Eigen::Quaterniond q = s.orientation->normalized();
        if (q.dot(ref) < 0.0) q.coeffs() = -q.coeffs();
        sum += Eigen::Vector4d(q.w(), q.x(), q.y(), q.z());
      }
      Eigen::Quaterniond q_avg(sum(0), sum(1), sum(2), sum(3));
      q_avg.normalize();
      const gtsam::Rot3 R_world_base(q_avg.toRotationMatrix() * R_base_imu.transpose());
      roll = R_world_base.roll();
      pitch = R_world_base.pitch();
      source_ = Source::kOrientation;
    } else if (accel_norm_ > 0.5 * kGravity && accel_norm_ < 1.5 * kGravity) {
      // At rest the accelerometer reads the reaction to gravity: +g along world z, seen in base_link
      const Eigen::Vector3d f = R_base_imu * accel_mean;
      roll = std::atan2(f.y(), f.z());
      pitch = std::atan2(-f.x(), std::sqrt(f.y() * f.y() + f.z() * f.z()));
      source_ = Source::kAccelerometer;
    } else {
      source_ = Source::kLevel;
    }
    orientation_ = gtsam::Rot3::RzRyRx(roll, pitch, 0.0);
  }

  std::size_t samples_ = 200;
  double gyr_threshold_ = 0.005;
  double max_still_wait_ = -1.0;
  std::deque<Sample> window_;
  double gyro_sq_sum_ = 0.0;
  bool complete_ = false;
  bool moving_ = false;
  std::optional<double> full_since_;  ///< stamp from which the window was full and not still
  std::string moving_blocker_;  ///< why no estimate while moving could be made yet
  Source source_ = Source::kNone;
  gtsam::Rot3 orientation_;
  double accel_norm_ = 0.0;
};

}  // namespace eidos::liso
