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
#include <gtsam/linear/NoiseModel.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <string>
#include <utility>
#include <vector>

namespace eidos
{

// ROS-free checks used by the relative-motion factor plugins (MotionModelFactor, ImuFactor).

/// Outcome of checking a relative motion predicted by eidos_transform before it becomes a factor.
enum class PredictionCheck
{
  kOk,
  kNonFinite,  ///< a position or quaternion component, or dt, is NaN/inf
  kBadQuaternion,  ///< quaternion norm differs from 1 by more than 1e-3
  kTooFast  ///< the implied mean speed exceeds the plausibility bound
};

inline const char * toString(PredictionCheck c)
{
  switch (c) {
    case PredictionCheck::kOk:
      return "ok";
    case PredictionCheck::kNonFinite:
      return "non-finite pose";
    case PredictionCheck::kBadQuaternion:
      return "quaternion not normalised";
    case PredictionCheck::kTooFast:
      return "implausible speed";
  }
  return "unknown";
}

/**
 * @brief Validate a predicted relative pose and convert it to a gtsam::Pose3.
 * @param t Translation (x, y, z) in metres.
 * @param q_wxyz Rotation quaternion (w, x, y, z); renormalised when accepted.
 * @param dt Interval the motion covers (s), > 0.
 * @param max_speed Largest plausible mean speed |t| / dt (m/s); <= 0 disables the check.
 * @param out Set only when kOk is returned.
 */
inline PredictionCheck checkPredictedMotion(
  const Eigen::Vector3d & t, const Eigen::Vector4d & q_wxyz, double dt, double max_speed, gtsam::Pose3 & out)
{
  if (!t.allFinite() || !q_wxyz.allFinite() || !std::isfinite(dt)) return PredictionCheck::kNonFinite;
  const double q_norm = q_wxyz.norm();
  if (std::abs(q_norm - 1.0) > 1e-3) return PredictionCheck::kBadQuaternion;
  if (max_speed > 0.0 && t.norm() > max_speed * dt) return PredictionCheck::kTooFast;
  const Eigen::Vector4d q = q_wxyz / q_norm;
  out = gtsam::Pose3(gtsam::Rot3::Quaternion(q(0), q(1), q(2), q(3)), gtsam::Point3(t));
  return PredictionCheck::kOk;
}

/**
 * @brief Wrap a noise model in a robust kernel.
 * @param base Gaussian noise model.
 * @param kernel "none", "huber" or "cauchy" (callers validate the name; anything else gives huber).
 * @param k Kernel parameter, in units of whitened error (sigmas).
 */
inline gtsam::SharedNoiseModel makeRobust(const gtsam::SharedNoiseModel & base, const std::string & kernel, double k)
{
  if (kernel == "none") return base;
  if (kernel == "cauchy") {
    return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(k), base);
  }
  return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(k), base);
}

/// Sigmas of a relative-motion factor that grow with the distance travelled.
struct DistanceNoise
{
  double rot_sigma = 0.01;  ///< rad
  double rot_sigma_per_m = 0.01;  ///< rad per metre travelled
  double trans_sigma = 0.05;  ///< m
  double trans_sigma_per_m = 0.05;  ///< m per metre travelled
};

/**
 * @brief Check DistanceNoise values read from parameters.
 * @return An empty string if the base sigmas are finite and > 0 and the per-metre terms finite and >= 0,
 *         otherwise what is wrong.
 */
inline std::string validateDistanceNoise(const DistanceNoise & n)
{
  if (!std::isfinite(n.rot_sigma) || n.rot_sigma <= 0.0) return "rot_sigma must be finite and > 0";
  if (!std::isfinite(n.trans_sigma) || n.trans_sigma <= 0.0) return "trans_sigma must be finite and > 0";
  if (!std::isfinite(n.rot_sigma_per_m) || n.rot_sigma_per_m < 0.0) return "rot_sigma_per_m must be finite and >= 0";
  if (!std::isfinite(n.trans_sigma_per_m) || n.trans_sigma_per_m < 0.0) {
    return "trans_sigma_per_m must be finite and >= 0";
  }
  return "";
}

/**
 * @brief Noise model of a relative-motion between-factor.
 *
 * The error of a motion integrated over an interval grows with the distance driven (wheel slip, scale, heading
 * error), not with the time it took.
 *
 * @param n Base sigmas and their growth per metre.
 * @param distance Length of the measured translation (m).
 * @param kernel Robust kernel name, see makeRobust().
 * @param k Robust kernel parameter.
 * @return Sigmas [rot3, trans3] (GTSAM Pose3 tangent order) in a robust kernel.
 */
inline gtsam::SharedNoiseModel motionModelNoise(
  const DistanceNoise & n, double distance, const std::string & kernel, double k)
{
  const double sr = n.rot_sigma + n.rot_sigma_per_m * distance;
  const double st = n.trans_sigma + n.trans_sigma_per_m * distance;
  return makeRobust(
    gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << sr, sr, sr, st, st, st).finished()), kernel, k);
}

/// What a PredictRelativeTransform response covariance holds.
enum class ResponseCovariance
{
  kNotEstimated,  ///< all zeros: the server does not estimate it
  kOk,
  kInvalid  ///< not finite, or not positive definite
};

/**
 * @brief Convert a PredictRelativeTransform response covariance to the covariance of a BetweenFactor<Pose3>.
 *
 * The response is a row-major 6x6 matrix in the geometry_msgs/PoseWithCovariance order [x, y, z, rot_x, rot_y,
 * rot_z], with position and rotation errors along the axes of the frame at timestamp_from. A BetweenFactor<Pose3>
 * on the measured relative pose T (rotation R) perturbs it on the right, T * Exp([w; v]), so its errors are along
 * the axes of the frame at timestamp_to: w = R^T * dtheta, v = R^T * dt. The result is in GTSAM's [rot3, trans3]
 * order.
 *
 * @param ros_cov The response's covariance field.
 * @param R_rel Rotation of the measured relative pose.
 * @param out Set when kOk is returned.
 */
inline ResponseCovariance relativeCovarianceToGtsam(
  const std::array<double, 36> & ros_cov, const gtsam::Rot3 & R_rel, Eigen::Matrix<double, 6, 6> & out)
{
  const Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> ros(ros_cov.data());
  if (!ros.allFinite()) return ResponseCovariance::kInvalid;
  if ((ros.array() == 0.0).all()) return ResponseCovariance::kNotEstimated;

  static constexpr int kFromRos[6] = {3, 4, 5, 0, 1, 2};  // GTSAM index -> ROS index
  Eigen::Matrix<double, 6, 6> permuted;
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) permuted(i, j) = ros(kFromRos[i], kFromRos[j]);
  }
  Eigen::Matrix<double, 6, 6> J = Eigen::Matrix<double, 6, 6>::Zero();
  const Eigen::Matrix3d Rt = R_rel.matrix().transpose();
  J.topLeftCorner<3, 3>() = Rt;
  J.bottomRightCorner<3, 3>() = Rt;
  Eigen::Matrix<double, 6, 6> cov = J * permuted * J.transpose();
  cov = 0.5 * (cov + cov.transpose());
  if (Eigen::LLT<Eigen::Matrix<double, 6, 6>>(cov).info() != Eigen::Success) return ResponseCovariance::kInvalid;
  out = cov;
  return ResponseCovariance::kOk;
}

/// Outcome of checking a preintegrated IMU window before it becomes a factor.
enum class ImuWindowCheck
{
  kOk,
  kTooFewSamples,  ///< fewer than two samples integrated (or none with a positive dt)
  kPoorCoverage,  ///< the integrated samples leave too much of the interval uncovered
  kBadCovariance  ///< the covariance is not finite and positive definite
};

inline const char * toString(ImuWindowCheck c)
{
  switch (c) {
    case ImuWindowCheck::kOk:
      return "ok";
    case ImuWindowCheck::kTooFewSamples:
      return "too few IMU samples";
    case ImuWindowCheck::kPoorCoverage:
      return "IMU samples do not cover the interval";
    case ImuWindowCheck::kBadCovariance:
      return "covariance not positive definite";
  }
  return "unknown";
}

/**
 * @brief Decide whether a preintegrated IMU window between two states can become a factor.
 *
 * An empty or one-sample window has a zero covariance, which GTSAM turns into an infinitely confident constraint. A
 * window with a sensor dropout covers only part of the interval and silently claims the rest had no motion.
 *
 * @param n_samples Samples integrated.
 * @param integrated_dt Time the integrated samples cover (PreintegratedImuMeasurements::deltaTij), s.
 * @param interval Time between the two states, s.
 * @param cov Covariance the factor would carry (e.g. preintMeasCov(), any size).
 * @param max_sample_dt Largest single IMU step the integrator accepts (s). An uncovered stretch up to max(10 % of the
 *        interval, max_sample_dt) is tolerated.
 */
inline ImuWindowCheck checkImuWindow(
  int n_samples, double integrated_dt, double interval, const Eigen::MatrixXd & cov, double max_sample_dt)
{
  if (n_samples < 2 || !(integrated_dt > 0.0)) return ImuWindowCheck::kTooFewSamples;
  if (!(interval - integrated_dt <= std::max(0.1 * interval, max_sample_dt))) return ImuWindowCheck::kPoorCoverage;
  if (cov.size() == 0 || !cov.allFinite() || Eigen::LLT<Eigen::MatrixXd>(cov).info() != Eigen::Success) {
    return ImuWindowCheck::kBadCovariance;
  }
  return ImuWindowCheck::kOk;
}

/**
 * @brief Flags IMU windows that hold far more samples than the IMU's rate allows for their length.
 *
 * Such a window is a burst of late samples stamped on arrival (a driver or transport catching up): its readings
 * belong to other moments, so its preintegrated rotation is wrong. The reference rate is learnt from the last
 * `history` accepted windows, so it needs no rate parameter; until `min_windows` were accepted nothing is flagged.
 */
class ImuSampleRateCheck
{
public:
  /**
   * @param burst_ratio A window with more than burst_ratio x reference rate x its integrated time samples is a
   *        burst. 0 disables the check.
   * @param min_windows Accepted windows needed before the check acts.
   * @param history Accepted windows the reference rate is taken over.
   */
  explicit ImuSampleRateCheck(double burst_ratio = 1.5, std::size_t min_windows = 5, std::size_t history = 20)
  : burst_ratio_(burst_ratio)
  , min_windows_(std::max<std::size_t>(min_windows, 1))
  , history_(std::max(history, min_windows_))
  {}

  void setBurstRatio(double burst_ratio)
  {
    burst_ratio_ = burst_ratio;
  }

  /// Reference rate (samples/s) of the accepted windows, 0 while fewer than min_windows were accepted.
  double rate() const
  {
    if (windows_.size() < min_windows_ || !(sum_dt_ > 0.0)) return 0.0;
    return sum_n_ / sum_dt_;
  }

  /// Samples a window of integrated_dt s should hold at the reference rate (0 while unknown).
  double expected(double integrated_dt) const
  {
    return rate() * integrated_dt;
  }

  /// Whether a window of n_samples over integrated_dt s is a burst (never while the check is off or the rate unknown).
  bool isBurst(int n_samples, double integrated_dt) const
  {
    if (!(burst_ratio_ > 0.0)) return false;
    const double exp = expected(integrated_dt);
    return exp > 0.0 && static_cast<double>(n_samples) > burst_ratio_ * exp;
  }

  /// Add a window that became a factor to the reference rate.
  void accept(int n_samples, double integrated_dt)
  {
    if (n_samples <= 0 || !(integrated_dt > 0.0) || !std::isfinite(integrated_dt)) return;
    windows_.push_back({static_cast<double>(n_samples), integrated_dt});
    sum_n_ += n_samples;
    sum_dt_ += integrated_dt;
    while (windows_.size() > history_) {
      sum_n_ -= windows_.front().first;
      sum_dt_ -= windows_.front().second;
      windows_.pop_front();
    }
  }

private:
  double burst_ratio_;
  std::size_t min_windows_;
  std::size_t history_;
  std::deque<std::pair<double, double>> windows_;  ///< (samples, integrated time) of the accepted windows
  double sum_n_ = 0.0;
  double sum_dt_ = 0.0;
};

}  // namespace eidos
