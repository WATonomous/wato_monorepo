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
#include <gtsam/inference/Key.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <iterator>
#include <utility>

namespace eidos
{

/**
 * @brief Time-indexed buffer of poses from an external odometry source (ROS-free).
 *
 * Two kinds of discontinuity are never bridged:
 * - a gap between consecutive samples longer than max_gap (tracking loss), and
 * - a jump: a reset or relocalisation published without a gap. A step between consecutive samples is a jump if it
 *   implies a speed above max_speed (or max_angular_speed), or if neither neighbouring step, scaled to its duration,
 *   predicts it within max_jump (or max_jump_angle). The second test does not depend on the platform's speed: a 1 m
 *   reset is a 1 m discrepancy whether the vehicle stands or drives at 30 m/s.
 */
class OdometryBuffer
{
public:
  /// Defaults of the jump bounds (OdometryFactor's parameter defaults).
  static constexpr double kDefaultMaxSpeed = 50.0;  ///< m/s
  static constexpr double kDefaultMaxAngularSpeed = 10.0;  ///< rad/s
  static constexpr double kDefaultMaxJump = 0.5;  ///< m
  static constexpr double kDefaultMaxJumpAngle = 0.2;  ///< rad

  enum class Status
  {
    kOk,  ///< Relative pose computed
    kNotYetCovered,  ///< t_b is newer than the newest sample; try again later
    kOutOfRange,  ///< t_a is older than the oldest sample (or the buffer is empty)
    kGap,  ///< A gap > max_gap lies inside [t_a, t_b]
    kJump  ///< Consecutive samples inside [t_a, t_b] jump faster than max_speed / max_angular_speed
  };

  /**
   * @param max_gap Longest time between consecutive samples that is interpolated across (s).
   * @param duration Seconds of history kept.
   * @param max_speed Consecutive samples further apart than max_speed * dt are a jump (m/s); <= 0 disables.
   * @param max_angular_speed Same for the rotation angle between consecutive samples (rad/s); <= 0 disables.
   * @param max_jump Largest translation discrepancy (m) between a step and its neighbours' motion scaled to it;
   *        <= 0 disables the translation half of the neighbour test.
   * @param max_jump_angle Same for the rotation (rad); <= 0 disables the rotation half. Both <= 0: no neighbour test.
   */
  OdometryBuffer(
    double max_gap,
    double duration,
    double max_speed = kDefaultMaxSpeed,
    double max_angular_speed = kDefaultMaxAngularSpeed,
    double max_jump = kDefaultMaxJump,
    double max_jump_angle = kDefaultMaxJumpAngle)
  : max_gap_(max_gap)
  , duration_(duration)
  , max_speed_(max_speed)
  , max_angular_speed_(max_angular_speed)
  , max_jump_(max_jump)
  , max_jump_angle_(max_jump_angle)
  {}

  /// @brief Append a sample. Samples must be strictly increasing in time; others are ignored.
  /// @return true if the sample was stored.
  bool push(double t, const gtsam::Pose3 & pose)
  {
    if (!samples_.empty() && t <= samples_.back().first) return false;
    samples_.emplace_back(t, pose);
    while (samples_.size() > 2 && samples_.back().first - samples_.front().first > duration_) {
      samples_.pop_front();
    }
    return true;
  }

  void clear()
  {
    samples_.clear();
  }

  bool empty() const
  {
    return samples_.empty();
  }

  std::size_t size() const
  {
    return samples_.size();
  }

  double oldest() const
  {
    return samples_.front().first;
  }

  double newest() const
  {
    return samples_.back().first;
  }

  /**
   * @brief Relative pose T(t_a)^-1 * T(t_b) of the source, interpolated at both times.
   * @param t_a Start time (s).
   * @param t_b End time (s), t_b >= t_a.
   * @param out Relative pose, set only when kOk is returned.
   */
  Status relative(double t_a, double t_b, gtsam::Pose3 & out) const
  {
    if (samples_.empty() || t_a < samples_.front().first) return Status::kOutOfRange;
    if (t_b > samples_.back().first) return Status::kNotYetCovered;
    // Samples bracketing [t_a, t_b]: ia = last sample <= t_a, ib = first sample >= t_b.
    auto after_a =
      std::upper_bound(samples_.begin(), samples_.end(), t_a, [](double t, const Sample & s) { return t < s.first; });
    auto ia = static_cast<std::size_t>(std::distance(samples_.begin(), after_a)) - 1;
    auto at_b =
      std::lower_bound(samples_.begin(), samples_.end(), t_b, [](const Sample & s, double t) { return s.first < t; });
    auto ib = static_cast<std::size_t>(std::distance(samples_.begin(), at_b));
    // Stamp jitter (arrival-time stamps) compresses a step's dt without changing its motion: the speed bounds judge a
    // step shorter than the mean sample period as one period
    const double mean_period =
      samples_.size() > 1 ? (newest() - oldest()) / static_cast<double>(samples_.size() - 1) : 0.0;
    for (std::size_t i = ia; i < ib; ++i) {
      if (samples_[i + 1].first - samples_[i].first > max_gap_) return Status::kGap;
      if (isJump(i, mean_period)) return Status::kJump;
    }
    out = interpolateAt(ia, t_a).between(interpolateAt(ib == 0 ? 0 : ib - 1, t_b));
    return Status::kOk;
  }

private:
  using Sample = std::pair<double, gtsam::Pose3>;

  /// Motion of the step from sample i to sample i + 1, in the frame of sample i.
  struct Step
  {
    double dt;
    gtsam::Vector3 trans;
    gtsam::Vector3 rot;  ///< rotation vector
  };

  Step step(std::size_t i) const
  {
    const gtsam::Pose3 rel = samples_[i].second.between(samples_[i + 1].second);
    return {samples_[i + 1].first - samples_[i].first, rel.translation(), gtsam::Rot3::Logmap(rel.rotation())};
  }

  /// Whether the step from sample i to sample i + 1 is a discontinuity (see the class comment). `period` is the
  /// buffer's mean sample period.
  bool isJump(std::size_t i, double period) const
  {
    const Step s = step(i);
    const double dt_floored = std::max(s.dt, period);
    if (max_speed_ > 0.0 && s.trans.norm() > max_speed_ * dt_floored) return true;
    if (max_angular_speed_ > 0.0 && s.rot.norm() > max_angular_speed_ * dt_floored) return true;

    // Neighbour test. The duration is read from the stamps (exact stamps, any rate) or as a whole number of sample
    // periods (lost messages; arrival-time stamps, where a late sample stretches one step by up to a period and
    // compresses the next): at least one, between the stamped duration minus one period and plus 0.8 of one, so a
    // regular step is exactly one period. A reset disagrees with both neighbours under every reading; the step after
    // it still agrees with the one after that.
    if (max_jump_ <= 0.0 && max_jump_angle_ <= 0.0) return false;
    const auto explains = [&](const Step & n, double scale) {
      const bool trans_ok = max_jump_ <= 0.0 || (s.trans - scale * n.trans).norm() <= max_jump_;
      const bool rot_ok = max_jump_angle_ <= 0.0 || (s.rot - scale * n.rot).norm() <= max_jump_angle_;
      return trans_ok && rot_ok;
    };
    const auto counts = [period](double dt) {  // [first, last] whole periods the step may span (at least 1)
      const double r = period > 0.0 ? dt / period : 1.0;
      return std::make_pair(std::max(1.0, std::ceil(r - 1.0)), std::max(1.0, std::floor(r + 0.8)));
    };
    const auto [s_first, s_last] = counts(s.dt);
    bool has_neighbour = false;
    for (const bool next : {false, true}) {
      if (next ? i + 2 >= samples_.size() : i == 0) continue;
      const Step n = step(next ? i + 1 : i - 1);
      if (n.dt > max_gap_) continue;  // across a tracking gap: not a reference
      has_neighbour = true;
      if (explains(n, s.dt / n.dt)) return false;
      const auto [n_first, n_last] = counts(n.dt);
      for (double cs = s_first; cs <= s_last; cs += 1.0) {
        for (double cn = n_first; cn <= n_last; cn += 1.0) {
          if (explains(n, cs / cn)) return false;
        }
      }
    }
    return has_neighbour;  // a lone step (no usable neighbour) is judged by the absolute bounds only
  }

  /// Pose at time t, given i such that samples_[i].first <= t <= samples_[i + 1].first (or t == samples_[i].first).
  gtsam::Pose3 interpolateAt(std::size_t i, double t) const
  {
    const auto & a = samples_[i];
    if (i + 1 >= samples_.size() || t <= a.first) return a.second;
    const auto & b = samples_[i + 1];
    if (t >= b.first) return b.second;
    double alpha = (t - a.first) / (b.first - a.first);
    return a.second.interpolateRt(b.second, alpha);  // SLERP rotation, linear translation
  }

  std::deque<Sample> samples_;
  double max_gap_;
  double duration_;
  double max_speed_;
  double max_angular_speed_;
  double max_jump_;
  double max_jump_angle_;
};

/**
 * @brief Express a relative motion measured for a child frame (e.g. the camera rig) as the
 *        relative motion of a rigidly attached body frame.
 * @param T_body_child Extrinsic: pose of the child frame in the body frame.
 * @param rel_child Child-frame motion T_child(a)^-1 * T_child(b).
 * @return Body-frame motion T_body(a)^-1 * T_body(b).
 */
inline gtsam::Pose3 conjugateMotion(const gtsam::Pose3 & T_body_child, const gtsam::Pose3 & rel_child)
{
  return T_body_child * rel_child * T_body_child.inverse();
}

/**
 * @brief Queue of consecutive keyframe pairs waiting to be measured (ROS-free).
 *
 * Every new state forms a pair with the previous one. Pairs are consumed in order by the owner,
 * which decides per pair whether it is ready (odometry covers it and the graph has estimates for
 * both states), should wait, or should be dropped.
 */
class KeyframePairQueue
{
public:
  struct State
  {
    gtsam::Key key;
    double t;
  };

  struct Pair
  {
    State from;
    State to;
  };

  /// @brief Add a new state; pairs it with the previous state (states must arrive in time order).
  void addState(gtsam::Key key, double t)
  {
    if (has_last_ && t <= last_.t) return;
    if (has_last_) pairs_.push_back({last_, {key, t}});
    last_ = {key, t};
    has_last_ = true;
  }

  bool empty() const
  {
    return pairs_.empty();
  }

  /// @brief Oldest pending pair. Requires !empty().
  const Pair & front() const
  {
    return pairs_.front();
  }

  void pop()
  {
    pairs_.pop_front();
  }

  std::size_t size() const
  {
    return pairs_.size();
  }

  const std::deque<Pair> & pending() const
  {
    return pairs_;
  }

  void clear()
  {
    pairs_.clear();
    has_last_ = false;
  }

private:
  std::deque<Pair> pairs_;
  State last_{0, 0.0};
  bool has_last_{false};
};

}  // namespace eidos
