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
#include <array>
#include <cmath>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <iterator>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>

namespace eidos_transform
{

/// Linear speed (m/s) no vehicle drives, 2.5 x the fastest motion assumed anywhere in the stack. An odometry message
/// with such a twist is dropped, and HolonomicEKF::predict does not integrate such a velocity. The bound is on the
/// speed and not on a step, because the node predicts over tick stalls of up to 1 s.
constexpr double kMaxLinearSpeed = 100.0;

/**
 * @brief Remove gravity from a raw accelerometer reading.
 *
 * Follows REP-145: an accelerometer at rest reports the specific force, +g along the world up axis,
 * so the reading in the body frame is R_world_body^T * (0, 0, +g) plus the true acceleration.
 *
 * @param acc_body Raw accelerometer reading rotated into the body frame (m/s^2).
 * @param R_world_body Current body orientation in the world frame.
 * @param gravity Gravity magnitude (m/s^2).
 * @return Gravity-free body-frame acceleration.
 */
inline Eigen::Vector3d removeGravity(
  const Eigen::Vector3d & acc_body, const Eigen::Matrix3d & R_world_body, double gravity)
{
  const Eigen::Vector3d specific_force_at_rest = R_world_body.transpose() * Eigen::Vector3d(0.0, 0.0, gravity);
  return acc_body - specific_force_at_rest;
}

/**
 * @brief Replace the yaw of a measured orientation with a reference yaw, keeping its roll and pitch.
 *
 * Used for IMU orientation when the IMU's absolute heading is not in the frame of the EKF it feeds
 * (e.g. an ENU heading against an odom frame that starts at yaw 0): only roll and pitch are fused.
 */
inline gtsam::Rot3 withYaw(const gtsam::Rot3 & measured, double yaw)
{
  return gtsam::Rot3::Ypr(yaw, measured.pitch(), measured.roll());
}

/**
 * @brief Carry a pose measured `latency` seconds ago forward to now along a constant body twist.
 *
 * A scan-matcher pose stamped at scan time describes where the vehicle was one processing latency ago.
 *
 * @param meas Measured pose at the measurement stamp.
 * @param twist Body twist [angular; linear] over the latency (the EKF's velocity).
 * @param latency Seconds from the measurement stamp to now; negative moves the pose back.
 */
inline gtsam::Pose3 propagatePose(const gtsam::Pose3 & meas, const gtsam::Vector6 & twist, double latency)
{
  return meas.compose(gtsam::Pose3::Expmap(twist * latency));
}

/**
 * @brief Replace a pose measurement's unfused DOF group (all rotation or all translation masked out) with the
 *        reference pose's.
 *
 * The pose innovation is the SE(3) Logmap of ref^-1 * meas, whose translation part depends on the rotation error
 * too. A position-only source (e.g. GPS as Odometry with an identity or arbitrary orientation) would otherwise
 * get its translation innovation rotated and scaled by an orientation that is not fused. Masks that select part
 * of a group are left as they are (they act on body-frame tangent axes).
 *
 * @param mask [rx, ry, rz, tx, ty, tz]
 */
inline gtsam::Pose3 withUnfusedFrom(
  const gtsam::Pose3 & meas, const std::array<bool, 6> & mask, const gtsam::Pose3 & ref)
{
  const bool rotation = mask[0] || mask[1] || mask[2];
  const bool translation = mask[3] || mask[4] || mask[5];
  if (!rotation) return gtsam::Pose3(ref.rotation(), meas.translation());
  if (!translation) return gtsam::Pose3(meas.rotation(), ref.translation());
  return meas;
}

/**
 * @brief Why a configured noise list (standard deviations) cannot be used, or "" if it can.
 *
 * It must have used.size() entries, and every entry on an axis the source fuses (used[i]) must be finite and > 0
 * (a zero sigma makes the Kalman update singular, a negative or non-finite one is a typo). Entries on unused axes
 * are never read.
 */
inline std::string invalidNoiseList(const std::vector<double> & values, const std::vector<bool> & used)
{
  if (values.size() != used.size()) {
    return "must have " + std::to_string(used.size()) + " entries, got " + std::to_string(values.size());
  }
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (used[i] && !(std::isfinite(values[i]) && values[i] > 0.0)) {
      return "[" + std::to_string(i) + "] = " + std::to_string(values[i]) +
             " must be finite and > 0 (the source fuses that axis)";
    }
  }
  return "";
}

/**
 * @brief Transform from an odometry source's frame to the EKF's that puts a measured pose on the state's position and
 *        yaw while keeping the measurement's roll and pitch: T = (Rz(a), p_state - Rz(a) * p_meas).
 *
 * Used where the source's pose starts a new segment (restart, relocalisation, outage), from where on only its motion is
 * to move the odom frame. A rotation about z keeps the source's gravity direction, so roll and pitch stay absolute.
 *
 * @param fuse_yaw False if the source's yaw is not fused: its axes are then taken as the odom frame's (a = 0).
 */
inline gtsam::Pose3 yawTranslationOffset(const gtsam::Pose3 & state, const gtsam::Pose3 & meas, bool fuse_yaw = true)
{
  const gtsam::Rot3 Rz = gtsam::Rot3::Yaw(fuse_yaw ? state.rotation().yaw() - meas.rotation().yaw() : 0.0);
  return gtsam::Pose3(Rz, state.translation() - Rz.rotate(meas.translation()));
}

/**
 * @brief Whether an EKF's linear velocity is stale and is to be held at zero (bounded dead reckoning).
 *
 * The velocity is live for odom_timeout after the last observation of the linear motion (pose translation, linear
 * twist). While an IMU is live (fused within odom_timeout) it carries the velocity up to dead_reckoning_timeout
 * instead, so that a short stall of the odometry front end does not stop a moving vehicle.
 *
 * @param last_linear Time of the last linear-motion observation (< 0: never).
 * @param last_inertial Time of the last fused IMU message (< 0: never).
 */
inline bool linearMotionStale(
  double now, double last_linear, double last_inertial, double odom_timeout, double dead_reckoning_timeout)
{
  if (last_linear < 0.0) return true;
  const double age = now - last_linear;
  if (age <= odom_timeout) return false;
  const bool inertial_live = last_inertial >= 0.0 && now - last_inertial <= odom_timeout;
  return !inertial_live || age > dead_reckoning_timeout;
}

/**
 * @brief Largest normalised innovation |innov_i| / sqrt(P_ii + sigma_i^2) over the fused DOFs of a pose measurement:
 *        the statistic an EKF's outlier_threshold tests (tangent order [rot, trans]).
 *
 * @param innovation,sigmas If given: the innovation (0 on unfused DOFs) and the sqrt it is divided by (1 there).
 * @param state EKF pose at the measurement's stamp.
 * @param P EKF pose covariance (6x6, [rot, trans]; zero if the plugin does not report one).
 * @param mask Fused DOFs; an entirely unfused rotation or translation is taken from the state (withUnfusedFrom).
 * @param noise Measurement standard deviations.
 */
inline double poseInnovationSigma(
  const gtsam::Pose3 & state,
  const gtsam::Matrix6 & P,
  const gtsam::Pose3 & meas,
  const std::array<bool, 6> & mask,
  const gtsam::Vector6 & noise,
  gtsam::Vector6 * innovation = nullptr,
  gtsam::Vector6 * sigmas = nullptr)
{
  if (innovation) innovation->setZero();
  if (sigmas) sigmas->setOnes();
  const gtsam::Vector6 innov = gtsam::Pose3::Logmap(state.inverse().compose(withUnfusedFrom(meas, mask, state)));
  double worst = 0.0;
  for (int i = 0; i < 6; ++i) {
    if (!mask[static_cast<size_t>(i)]) continue;
    const double S = P(i, i) + noise(i) * noise(i);
    if (!(S > 0.0)) continue;
    worst = std::max(worst, std::abs(innov(i)) / std::sqrt(S));
    if (innovation) (*innovation)(i) = innov(i);
    if (sigmas) (*sigmas)(i) = std::sqrt(S);
  }
  return worst;
}

/**
 * @brief Consecutive-outlier rule of a gated pose source (outlier_threshold with outlier_accept_after).
 *
 * The Huber update bounds a single outlier, but a source that has really jumped (loop-closure correction,
 * relocalisation, front-end re-anchoring) keeps disagreeing with the state. After accept_after consecutive
 * outliers its measurement is fused without the gate, so the state takes the jump at once instead of sliding
 * towards it over many updates. Outliers that contradict each other (+1 m, +1 m, -5 m) are no jump: one that differs
 * from the one before by more than half the larger of the two starts the count again. Half leaves room for the Huber
 * update, which moves the state towards a real jump meanwhile.
 */
struct ConsecutiveOutliers
{
  int count = 0;
  gtsam::Vector6 last = gtsam::Vector6::Zero();  ///< Innovation of the last outlier of the run

  /// Record one measurement; true if it is to be fused without the gate. accept_after <= 0: never.
  /// innovation, sigmas: as from poseInnovationSigma; without them all outliers agree.
  bool accept(
    bool outlier,
    int accept_after,
    const gtsam::Vector6 & innovation = gtsam::Vector6::Zero(),
    const gtsam::Vector6 & sigmas = gtsam::Vector6::Ones())
  {
    if (!outlier) {
      count = 0;
      return false;
    }
    const auto size = [&](const gtsam::Vector6 & v) { return v.cwiseQuotient(sigmas).norm(); };
    if (size(innovation - last) > 0.5 * std::max(size(innovation), size(last))) count = 0;
    last = innovation;
    if (accept_after <= 0 || ++count < accept_after) return false;
    count = 0;
    return true;
  }
};

/**
 * @brief Whether a twist covariance carries the marker "no twist, and the pose starts a new segment" (covariance[0] =
 *        -2), which eidos LISO sets on a session's first match.
 *
 * -1, the sensor_msgs/Imu convention for "no estimate", only says that there is no twist: the pose is connected to the
 * previous one and carries motion.
 */
inline bool startsNewSegment(const std::array<double, 36> & twist_covariance)
{
  return twist_covariance[0] < -1.5;
}

/// Largest pose step of an odometry source beyond the motion its twists allow (contradictsTwist). The same values as
/// in Scan2DFactor's OdometryContinuity, so that both take the same step for a reset.
constexpr double kMaxPoseJump = 0.25;  // m
constexpr double kMaxYawJump = 0.349;  // rad

/**
 * @brief Whether the pose step between two odometry messages is a jump (the source was reset) and not motion: it misses
 *        the motion of the twists in the two messages by more than kMaxPoseJump (kMaxYawJump) plus the motion at the
 *        larger of them.
 *
 * The second term lets any change of speed during a gap pass. A twist that is itself the pose difference (LISO) agrees
 * with every step, so such a source has to mark its new segments (startsNewSegment).
 *
 * @param step Later pose in the frame of the earlier one.
 * @param twist_before,twist_after Twists [ang, lin] of the two messages.
 * @param dt Time between them (s).
 * @param use DOFs [rx, ry, rz, tx, ty, tz] whose pose and twist are both fused; only these translations and the yaw
 *        are compared.
 * @param orientation The source's yaw is fused, i.e. its orientation is valid. Otherwise the direction of the step in
 *        the body frame is unknown and only its length is compared with the motion at the larger twist.
 */
inline bool contradictsTwist(
  const gtsam::Pose3 & step,
  const gtsam::Vector6 & twist_before,
  const gtsam::Vector6 & twist_after,
  double dt,
  const std::array<bool, 6> & use,
  bool orientation = true)
{
  gtsam::Vector6 used;
  for (int i = 0; i < 6; ++i) used(i) = i >= 2 && use[static_cast<size_t>(i)] ? 1.0 : 0.0;
  const gtsam::Vector6 before = twist_before.cwiseProduct(used), after = twist_after.cwiseProduct(used);
  const gtsam::Pose3 expected = gtsam::Pose3::Expmap(0.5 * (before + after) * dt);
  const Eigen::Vector3d motion = orientation ? Eigen::Vector3d(expected.translation()) : Eigen::Vector3d::Zero();
  const Eigen::Vector3d miss = (step.translation() - motion).cwiseProduct(used.tail<3>());
  const double speed = std::max(before.tail<3>().norm(), after.tail<3>().norm());
  if (miss.norm() > kMaxPoseJump + speed * std::abs(dt)) return true;
  if (!use[2]) return false;
  const double yaw_miss = std::remainder(step.rotation().yaw() - expected.rotation().yaw(), 2.0 * M_PI);
  return std::abs(yaw_miss) > kMaxYawJump + std::max(std::abs(before(2)), std::abs(after(2))) * std::abs(dt);
}

/**
 * @brief Whether an odometry message's twist is unset rather than measured: it is marked so (covariance[0] < 0), or
 *        every twist value and every covariance entry is exactly zero, from a source that has filled its twist
 *        covariance before.
 *
 * The all-zero rule is for front ends that leave the fields zero-initialised when they have no twist; fused, that zero
 * would pin the velocity at zero. A driver that never fills the covariance (e.g. F1TENTH wheel odometry) is not
 * affected: its zero twist is a measured standstill.
 *
 * @param twist [ang_x, ang_y, ang_z, lin_x, lin_y, lin_z]
 * @param covariance The message's twist covariance (ROS, row-major 6x6).
 * @param covariance_seen The source has published a twist covariance with a non-zero entry before.
 */
inline bool twistUnset(const gtsam::Vector6 & twist, const std::array<double, 36> & covariance, bool covariance_seen)
{
  if (covariance[0] < 0.0) return true;
  if (!covariance_seen) return false;
  if (std::any_of(covariance.begin(), covariance.end(), [](double c) { return c != 0.0; })) return false;
  for (int i = 0; i < 6; ++i) {
    if (twist(i) != 0.0) return false;
  }
  return true;
}

/**
 * @brief Standard deviations of a 3x3 covariance block, expressed in other axes (use_message_covariance).
 *
 * @param block Row-major 3x3 covariance in the message's axes.
 * @param R Rotation from the axes the EKF applies the noise in to the message's axes (cov_ekf = R^T * cov * R).
 * @param fallback Configured standard deviations, used for the whole block unless its diagonal is finite and > 0
 *        (ROS marks an unknown covariance with zeros or -1).
 */
inline Eigen::Vector3d sigmasFromCovariance(
  const Eigen::Matrix3d & block, const Eigen::Matrix3d & R, const Eigen::Vector3d & fallback)
{
  const Eigen::Vector3d diag = block.diagonal();
  if (!block.allFinite() || !(diag.minCoeff() > 0.0)) return fallback;
  return (R.transpose() * block * R).diagonal().cwiseMax(0.0).cwiseSqrt();
}

/**
 * @brief EKF noise [rx, ry, rz, tx, ty, tz] (standard deviations) from a ROS 6x6 covariance (row-major,
 *        [x, y, z, rot_x, rot_y, rot_z]), each 3x3 block rotated as in sigmasFromCovariance.
 */
inline gtsam::Vector6 sigmasFromRosCovariance(
  const std::array<double, 36> & cov, const Eigen::Matrix3d & R, const gtsam::Vector6 & fallback)
{
  const Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> C(cov.data());
  gtsam::Vector6 out;
  out.head<3>() = sigmasFromCovariance(C.block<3, 3>(3, 3), R, fallback.head<3>());
  out.tail<3>() = sigmasFromCovariance(C.block<3, 3>(0, 0), R, fallback.tail<3>());
  return out;
}

/**
 * @brief Positive semi-definite part of a symmetric matrix (negative eigenvalues clamped to zero).
 *
 * The growth of the EKF's pose covariance in one predict step can have negative directions, when the pose and velocity
 * errors are anti-correlated after an update.
 */
inline gtsam::Matrix6 psdPart(const gtsam::Matrix6 & m)
{
  const gtsam::Matrix6 sym = 0.5 * (m + m.transpose());
  const Eigen::SelfAdjointEigenSolver<gtsam::Matrix6> es(sym);
  if (es.info() != Eigen::Success) return gtsam::Matrix6::Zero();
  return es.eigenvectors() * es.eigenvalues().cwiseMax(0.0).asDiagonal() * es.eigenvectors().transpose();
}

/**
 * @brief Convert the covariance of a pose given as a left perturbation, pose_true = Exp(xi) * pose with
 *        xi = [rot, trans] in the parent frame (GTSAM order), to the geometry_msgs/PoseWithCovariance convention.
 *
 * ROS: position error dp and rotation error dtheta about the fixed parent axes (R_true = Exp(dtheta) * R,
 * p_true = p + dp), row-major 6x6 in the order [x, y, z, rot_x, rot_y, rot_z]. Since Exp(xi) moves the pose's
 * position p by v + w x p: dtheta = w, dp = v - [p]x w.
 */
inline std::array<double, 36> leftCovarianceToRos(const gtsam::Matrix6 & left_cov, const gtsam::Pose3 & pose)
{
  gtsam::Matrix6 J = gtsam::Matrix6::Zero();  // [dp; dtheta] = J * [w; v]
  J.block<3, 3>(0, 0) = -gtsam::skewSymmetric(pose.translation());
  J.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
  J.block<3, 3>(3, 0) = Eigen::Matrix3d::Identity();
  const gtsam::Matrix6 ros = J * left_cov * J.transpose();
  std::array<double, 36> out{};
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) out[static_cast<size_t>(6 * r + c)] = ros(r, c);
  }
  return out;
}

/// Velocity of an EKF at a time.
struct VelocitySample
{
  double time = 0.0;
  gtsam::Vector6 velocity = gtsam::Vector6::Zero();
};

/**
 * @brief Velocity at time t, linearly interpolated from samples ordered by time (anything with .time and
 *        .velocity: VelocitySample, StateSnapshot).
 * @return false if t is outside the samples (nothing written).
 */
template <class Samples>
bool interpolateVelocity(const Samples & samples, double t, gtsam::Vector6 & out)
{
  if (samples.empty() || t < samples.front().time || t > samples.back().time) return false;
  const auto after =
    std::lower_bound(samples.begin(), samples.end(), t, [](const auto & s, double time) { return s.time < time; });
  if (after == samples.begin() || after->time == t) {
    out = after->velocity;
    return true;
  }
  const auto before = std::prev(after);
  const double span = after->time - before->time;
  const double f = span > 0.0 ? (t - before->time) / span : 1.0;
  out = before->velocity + f * (after->velocity - before->velocity);
  return true;
}

/**
 * @brief Change of a velocity-like quantity from time t to now: now_value minus its value at t interpolated from
 *        samples ordered by time (anything with .time and .velocity).
 *
 * @param max_linear_change Bound on the linear part (m/s): a larger change is a velocity reset or hold in between,
 *        not motion.
 * @return false (nothing written) if t is outside the samples or the change exceeds the bound.
 */
template <class Samples>
bool motionChange(
  const Samples & samples,
  double t,
  const gtsam::Vector6 & now_value,
  double max_linear_change,
  gtsam::Vector6 & change)
{
  gtsam::Vector6 then;
  if (!interpolateVelocity(samples, t, then)) return false;
  const gtsam::Vector6 c = now_value - then;
  if (!c.allFinite() || c.tail<3>().norm() > max_linear_change) return false;
  change = c;
  return true;
}

/// What a message on the utm->map topic (eidos GpsFactor) asks for.
enum class UtmToMapMessage
{
  kAnchor,  ///< A finite utm->map transform: broadcast it
  kWithdraw,  ///< GpsFactor's marker "no utm->map" (empty child_frame_id): the session has no anchor yet
  kNonFinite  ///< Non-finite transform or degenerate rotation: unusable, withdraws utm->map
};

/// Classify a message of the utm->map topic.
inline UtmToMapMessage classifyUtmToMap(const geometry_msgs::msg::TransformStamped & msg)
{
  if (msg.child_frame_id.empty()) return UtmToMapMessage::kWithdraw;
  const auto & t = msg.transform.translation;
  const auto & q = msg.transform.rotation;
  const bool finite = std::isfinite(t.x) && std::isfinite(t.y) && std::isfinite(t.z) && std::isfinite(q.x) &&
                      std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
  const double norm2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return finite && norm2 > 0.5 ? UtmToMapMessage::kAnchor : UtmToMapMessage::kNonFinite;
}

}  // namespace eidos_transform
