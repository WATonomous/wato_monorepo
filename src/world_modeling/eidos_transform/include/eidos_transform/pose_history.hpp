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

#include <gtsam/base/Matrix.h>
#include <gtsam/geometry/Pose3.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <iterator>

namespace eidos_transform
{

/**
 * @brief Time-indexed history of the local EKF pose, used to answer PredictRelativeTransform.
 *
 * One sample per tick. Each records whether the EKF's linear motion was observed at that time; the relative motion
 * between two times is only reported if every sample spanning them was observed and no two consecutive samples are more
 * than max_gap apart (node inactive, skipped ticks, time jump). Up to max_extrapolation past the newest sample the
 * motion of the last tick is continued, because a caller asking for "now" is ahead of the newest sample.
 *
 * A sample may also carry the cumulative motion covariance up to its time: the running sum of the pose uncertainty
 * the EKF's motion model added each tick, in odom-frame (left-perturbation) coordinates. Its difference between two
 * times is the uncertainty of the motion between them.
 */
class PoseHistory
{
public:
  enum class Status
  {
    kOk,  ///< Relative pose computed
    kOutOfRange,  ///< t_from is older than the oldest sample (or the history is empty)
    kNotYetCovered,  ///< t_to is newer than the newest sample by more than max_extrapolation
    kGap,  ///< Two consecutive samples inside the interval are more than max_gap apart
    kStale  ///< The EKF was dead-reckoning without a motion source somewhere inside the interval
  };

  PoseHistory(double duration, double max_gap, double max_extrapolation = 0.0)
  : duration_(duration)
  , max_gap_(max_gap)
  , max_extrapolation_(max_extrapolation)
  {}

  /**
   * @brief Append a sample; times must strictly increase, and non-finite samples are ignored (a gap).
   * @param motion_cov Cumulative motion covariance up to t, odom-frame left-perturbation [rot, trans] (non-decreasing).
   */
  void push(
    double t, const gtsam::Pose3 & pose, bool observed, const gtsam::Matrix6 & motion_cov = gtsam::Matrix6::Zero())
  {
    if (!samples_.empty() && t <= samples_.back().t) return;
    if (!std::isfinite(t) || !pose.matrix().allFinite() || !motion_cov.allFinite()) return;
    samples_.push_back({t, pose, observed, motion_cov});
    while (samples_.size() > 2 && samples_.back().t - samples_.front().t > duration_) {
      samples_.pop_front();
    }
  }

  void clear()
  {
    samples_.clear();
  }

  double oldest() const
  {
    return samples_.front().t;
  }

  double newest() const
  {
    return samples_.back().t;
  }

  /**
   * @brief Motion T(t_from)^-1 * T(t_to), with both poses interpolated (SLERP rotation, linear translation).
   * @param out Set only when kOk is returned.
   * @param cov If given, set (with kOk) to the covariance of out as a left perturbation in the frame at t_from,
   *        out_true = Exp(xi) * out with xi = [rot, trans]: the motion covariance accumulated between the two times.
   */
  Status relative(double t_from, double t_to, gtsam::Pose3 & out, gtsam::Matrix6 * cov = nullptr) const
  {
    if (samples_.empty() || t_from < samples_.front().t) return Status::kOutOfRange;
    const double newest = samples_.back().t;
    if (t_to > newest && (t_to > newest + max_extrapolation_ || !canExtrapolate())) return Status::kNotYetCovered;
    // ia = last sample <= t_from, ib = first sample >= t_to (both clamped to the newest sample)
    const double from_in = std::min(t_from, newest), to_in = std::min(t_to, newest);
    const auto after_from =
      std::upper_bound(samples_.begin(), samples_.end(), from_in, [](double t, const Sample & s) { return t < s.t; });
    const auto ia = static_cast<std::size_t>(std::distance(samples_.begin(), after_from)) - 1;
    const auto at_to =
      std::lower_bound(samples_.begin(), samples_.end(), to_in, [](const Sample & s, double t) { return s.t < t; });
    const auto ib = static_cast<std::size_t>(std::distance(samples_.begin(), at_to));
    for (std::size_t i = ia; i <= ib; ++i) {
      if (!samples_[i].observed) return Status::kStale;
      if (i < ib && samples_[i + 1].t - samples_[i].t > max_gap_) return Status::kGap;
    }
    const std::size_t i_to = ib == 0 ? 0 : ib - 1;
    const gtsam::Pose3 from = poseAt(ia, t_from);
    out = from.between(poseAt(i_to, t_to));
    if (cov) {
      // Express the odom-frame covariance of the interval in the frame at t_from
      const gtsam::Matrix6 Ad = from.inverse().AdjointMap();
      const gtsam::Matrix6 interval = covAt(i_to, t_to) - covAt(ia, t_from);
      *cov = Ad * (0.5 * (interval + interval.transpose())) * Ad.transpose();
    }
    return Status::kOk;
  }

private:
  struct Sample
  {
    double t;
    gtsam::Pose3 pose;
    bool observed;
    Eigen::Matrix<double, 6, 6, Eigen::DontAlign> motion_cov;  ///< Unaligned: stored in a std::deque
  };

  /// The last two samples are close enough to continue their motion past the newest one.
  bool canExtrapolate() const
  {
    const std::size_t n = samples_.size();
    return n >= 2 && samples_[n - 1].t - samples_[n - 2].t <= max_gap_;
  }

  /// Pose at t: interpolated or, past the newest sample, the last tick's motion continued.
  gtsam::Pose3 poseAt(std::size_t i, double t) const
  {
    const std::size_t n = samples_.size();
    if (t <= samples_.back().t) return interpolate(i, t);
    const Sample & a = samples_[n - 2];
    const Sample & b = samples_[n - 1];
    const gtsam::Vector6 per_tick = gtsam::Pose3::Logmap(a.pose.between(b.pose));
    return b.pose.compose(gtsam::Pose3::Expmap(per_tick * ((t - b.t) / (b.t - a.t))));
  }

  /// Cumulative motion covariance at t, as poseAt (linear past the newest sample).
  gtsam::Matrix6 covAt(std::size_t i, double t) const
  {
    const std::size_t n = samples_.size();
    if (t <= samples_.back().t) return interpolateCov(i, t);
    const Sample & a = samples_[n - 2];
    const Sample & b = samples_[n - 1];
    return gtsam::Matrix6(b.motion_cov + (b.motion_cov - a.motion_cov) * ((t - b.t) / (b.t - a.t)));
  }

  /// Pose at t, given samples_[i].t <= t (and t <= samples_[i + 1].t if it exists).
  gtsam::Pose3 interpolate(std::size_t i, double t) const
  {
    const Sample & a = samples_[i];
    if (i + 1 >= samples_.size() || t <= a.t) return a.pose;
    const Sample & b = samples_[i + 1];
    if (t >= b.t) return b.pose;
    return a.pose.interpolateRt(b.pose, (t - a.t) / (b.t - a.t));
  }

  /// Cumulative motion covariance at t, same preconditions as interpolate() (linear between samples).
  gtsam::Matrix6 interpolateCov(std::size_t i, double t) const
  {
    const Sample & a = samples_[i];
    if (i + 1 >= samples_.size() || t <= a.t) return a.motion_cov;
    const Sample & b = samples_[i + 1];
    if (t >= b.t) return b.motion_cov;
    return gtsam::Matrix6(a.motion_cov + (b.motion_cov - a.motion_cov) * ((t - a.t) / (b.t - a.t)));
  }

  std::deque<Sample> samples_;
  double duration_;
  double max_gap_;
  double max_extrapolation_;
};

}  // namespace eidos_transform
