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

// From a matched fix to a factor: innovation gate, height gate, loose links and re-acquisition.

#include <gtsam/inference/Symbol.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/gps_factor.hpp"
#include "eidos/utils/gps_utils.hpp"

namespace eidos
{

constexpr double kElevationLockedNoise = 1e6;
// Rejected fixes kept for re-acquisition. They span the default 300 m only if states are at least 1.2 m apart.
constexpr size_t kMaxRejectedFixes = 256;
constexpr size_t kRejectionsBeforeError = 5;  // consecutive rejections before GPS loss is logged as an ERROR
constexpr size_t kMinReacquireFixes = 3;  // a rigid 2D fit of fewer fixes says little
// Driving without a fix that counts as an outage: this, or a quarter of innovation_reacquire_distance if longer.
constexpr double kMinRejectionGap = 50.0;
constexpr double kRejectionGapFraction = 0.25;
// After a loose link: the fixes in a row that must agree before one is used, and the most the links may widen the
// innovation gate (variance per axis, m^2; 23 m plus the drift allowance at a fix variance of 2 m^2).
constexpr size_t kLooseLinkFixes = 5;
constexpr double kMaxLooseLinkVariance = 36.0;

namespace
{

/// A horizontal vector in map axes, turned into the east/north axes the fix variances are given in.
Eigen::Vector2d alongFixAxes(const Eigen::Vector2d & v, double anchor_yaw)
{
  return mapFromEnuRotation(anchor_yaw).transpose() * v;
}

}  // namespace

void GpsFactor::processFix(const PendingFix & fix, const gtsam::Pose3 & T_map_base, const gtsam::Values & values)
{
  UtmCoordinate utm = projectFix(fix.latitude, fix.longitude, fix.altitude);

  // Before any return: a fix that min_radius skips also shows that there is no outage.
  endRejectionStreakAfterGap(odometer_ - last_fix_odometer_);
  last_fix_odometer_ = odometer_;

  const bool anchoring = !offset_initialized_;
  if (anchoring && (!fix.has_enu_heading || !anchorAt(fix, utm, T_map_base))) return;
  const Eigen::Vector3d local_pos = localPosition(fix, utm);
  // Until the anchor is fitted the fixes are only recorded: a factor built with the provisional anchor would pull the
  // graph toward a rotated and shifted frame.
  if (refine_pending_ && !refineAnchor(fix, local_pos, values)) return;

  const bool fix_uses_elevation = use_elevation_ && anchor_has_elevation_ && fix.has_altitude;
  const Eigen::Vector3d & lever = anchor_lever_;
  if (!lever_mismatch_warned_ && (fix.lever - lever).norm() > 0.01) {
    lever_mismatch_warned_ = true;
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] utm->map was anchored with lever arm (%.3f, %.3f, %.3f), the fix frame gives (%.3f, %.3f, %.3f); "
      "using the anchor's",
      name_.c_str(),
      lever.x(),
      lever.y(),
      lever.z(),
      fix.lever.x(),
      fix.lever.y(),
      fix.lever.z());
  }
  const Eigen::Vector3d antenna_pos = T_map_base.transformFrom(gtsam::Point3(lever));
  Eigen::Vector3d gps_measurement = utmToMapFrame(local_pos, anchor_.yaw, anchor_.offset);
  // Without elevation, z is held at the state's own antenna height, with a huge variance below.
  if (!fix_uses_elevation) gps_measurement.z() = antenna_pos.z();
  if (!gps_measurement.allFinite()) return;

  GpsMeasurement m;
  m.key = fix.key;
  m.measurement = gps_measurement;
  m.lever = lever;
  m.noise = Eigen::Vector3d(
    std::max(fix.variance.x(), gps_cov_[0]),
    std::max(fix.variance.y(), gps_cov_[1]),
    fix_uses_elevation ? std::max(fix.variance.z(), gps_cov_[2]) : kElevationLockedNoise);
  m.utm_data = Eigen::Vector4d(
    utm.easting, utm.northing, utm.altitude, static_cast<double>(utm.zone * 10 + (utm.is_north ? 1 : 0)));
  m.antenna_xy = antenna_pos.head<2>();
  m.path = path_since_accept_;
  m.anchor_yaw = anchor_.yaw;

  const bool confirms_loose_link = confirmsLooseLink(m);

  // A height that passes its gate ends the streak of dropped ones, also if min_radius skips the fix: spikes with good
  // heights between them are not a lasting offset.
  const bool height_gate = fix_uses_elevation && innovation_gate_ > 0.0;
  const double dz = m.measurement.z() - antenna_pos.z();
  const double z_drift_sd = innovation_drift_ratio_ * m.path;
  const double z_variance = m.noise.z() + z_drift_sd * z_drift_sd;
  const double chi2_z = dz * dz / z_variance;
  const bool height_passes = chi2_z <= innovation_gate_;
  if (height_gate && height_passes) {
    height_gated_.clear();
    height_offset_.reset();
  }

  // Spacing by path driven, not by distance from the last accepted fix: on laps near that fix the drift allowance
  // keeps growing, so fixes must be used (or rejected) there too.
  if (!confirms_loose_link && has_last_gps_ && m.path < min_radius_) return;

  // Height gate: GNSS heights are noisier than x/y and jump (bridges, tall buildings, after an outage). A fix whose
  // height fails keeps its x/y. Heights up to a re-acquired offset (onHeightGated()) are used until one passes again.
  const double raw_z = m.measurement.z();
  const double raw_z_variance = m.noise.z();
  bool height_dropped = false;
  if (height_gate && !height_passes) {
    const bool within_offset = height_offset_ && dz * *height_offset_ > 0.0 &&
                               std::abs(dz) <= std::abs(*height_offset_) + std::sqrt(innovation_gate_ * z_variance);
    if (!within_offset) {
      height_dropped = true;
      gtsam::Symbol sym(m.key);
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        5000,
        "[%s] GPS fix at (%c,%lu): height innovation %.2f m (chi2 %.1f > %.1f); its x/y are used, its height is not",
        name_.c_str(),
        sym.chr(),
        sym.index(),
        dz,
        chi2_z,
        innovation_gate_);
      m.measurement.z() = antenna_pos.z();
      m.noise.z() = kElevationLockedNoise;
    }
  }

  // Innovation gate: reject a fix too far from the state's predicted antenna position, given the fix variance and the
  // drift allowed for the path since the last accepted fix (held by gate_path_hold_ during a streak).
  // onGateRejected() re-acquires a lasting offset.
  if (!confirms_loose_link && innovation_gate_ > 0.0) {
    const Eigen::Vector2d innovation = m.measurement.head<2>() - m.antenna_xy;
    const double gate_path = gate_path_hold_ ? std::min(m.path, *gate_path_hold_) : m.path;
    const double chi2 = gpsInnovationChi2(
      alongFixAxes(innovation, m.anchor_yaw), m.noise.x(), m.noise.y(), innovation_drift_ratio_, gate_path);
    if (chi2 > innovation_gate_) {
      onGateRejected(m, innovation.norm(), chi2);
      return;
    }
  }

  if (height_dropped && onHeightGated(m, dz, raw_z_variance)) {
    m.measurement.z() = raw_z;
    m.noise.z() = raw_z_variance;
  }
  acceptFix(m);
}

bool GpsFactor::confirmsLooseLink(const GpsMeasurement & m)
{
  if (innovation_gate_ <= 0.0) return false;
  const Eigen::Vector2d innovation = alongFixAxes(m.measurement.head<2>() - m.antenna_xy, m.anchor_yaw);
  const double gate_path = gate_path_hold_ ? std::min(m.path, *gate_path_hold_) : m.path;
  const double loose = std::min(loose_variance_, kMaxLooseLinkVariance);
  const double chi2 =
    gpsInnovationChi2(innovation, m.noise.x() + loose, m.noise.y() + loose, innovation_drift_ratio_, gate_path);
  last_fix_passed_ = chi2 <= innovation_gate_;
  if (!last_fix_passed_) loose_fixes_.clear();
  if (!last_fix_passed_ || loose_variance_ <= 0.0) return false;
  loose_fixes_.push_back({innovation, m.noise.head<2>()});
  if (loose_fixes_.size() > kLooseLinkFixes) loose_fixes_.pop_front();
  if (loose_fixes_.size() < kLooseLinkFixes) return false;

  // A wrong guess shifts all fixes after the link by the same offset, so they agree with each other. An isolated
  // outlier is not within one sigma of its neighbours' mean.
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const auto & f : loose_fixes_) mean += f.innovation / static_cast<double>(loose_fixes_.size());
  for (const auto & f : loose_fixes_) {
    if ((f.innovation - mean).cwiseAbs2().cwiseQuotient(f.variance).sum() > 1.0) return false;
  }
  gtsam::Symbol sym(m.key);
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] GPS fix at (%c,%lu) used after a loose link (sigma %.1f m): the last %zu fixes agree on an offset of "
    "%.2f m, %.0f m driven since the last fix",
    name_.c_str(),
    sym.chr(),
    sym.index(),
    std::sqrt(loose_variance_),
    loose_fixes_.size(),
    innovation.norm(),
    m.path);
  return true;
}

bool GpsFactor::onHeightGated(const GpsMeasurement & m, double dz, double variance)
{
  if (height_gated_.size() >= kMaxRejectedFixes) height_gated_.pop_front();
  height_gated_.push_back({odometer_, dz, variance});
  if (innovation_reacquire_distance_ <= 0.0 || height_gated_.size() < kMinReacquireFixes) return false;
  const double span = height_gated_.back().odometer - height_gated_.front().odometer;
  if (span < innovation_reacquire_distance_) return false;

  double sum_w = 0.0, sum_wdz = 0.0;
  for (const auto & h : height_gated_) {
    sum_w += 1.0 / h.variance;
    sum_wdz += h.dz / h.variance;
  }
  const double offset = sum_wdz / sum_w;
  const double drift_sd = innovation_drift_ratio_ * 0.5 * span;
  double max_chi2 = 0.0;
  for (const auto & h : height_gated_) {
    max_chi2 = std::max(max_chi2, (h.dz - offset) * (h.dz - offset) / (h.variance + drift_sd * drift_sd));
  }
  if (max_chi2 > innovation_gate_) {
    // The heights do not agree with each other: slide the window.
    while (height_gated_.size() > 1 &&
           height_gated_.back().odometer - height_gated_.front().odometer >= innovation_reacquire_distance_)
    {
      height_gated_.pop_front();
    }
    return false;
  }
  gtsam::Symbol sym(m.key);
  RCLCPP_WARN(
    node_->get_logger(),
    "[%s] re-acquiring GPS heights at (%c,%lu): %zu fixes over %.0f m agree on a height offset of %.2f m "
    "(max chi2 %.1f); heights up to that offset are used again",
    name_.c_str(),
    sym.chr(),
    sym.index(),
    height_gated_.size(),
    span,
    offset,
    max_chi2);
  height_offset_ = offset;
  height_gated_.clear();
  return true;
}

void GpsFactor::restartGate()
{
  has_last_gps_ = true;
  path_since_accept_ = 0.0;
  rejected_.clear();
  gate_path_hold_.reset();
  loose_variance_ = 0.0;
  loose_fixes_.clear();
  last_fix_passed_ = true;
}

bool GpsFactor::isOutage(double gap) const
{
  return gap > std::max(kMinRejectionGap, kRejectionGapFraction * innovation_reacquire_distance_);
}

void GpsFactor::endRejectionStreakAfterGap(double gap)
{
  if (isOutage(gap)) {
    // Fixes from before the outage do not confirm one after it.
    loose_fixes_.clear();
    height_gated_.clear();
    last_fix_passed_ = true;
  }
  if (!gate_path_hold_ || !isOutage(gap)) return;
  // Drop the fixes from before the gap: a rigid fit of one old outlier and a few neighbouring new fixes always
  // succeeds and would add the outlier to the graph. The held allowance grows by the gap only, not by the length of
  // the streak, or a jump that spans the gap would pass.
  const size_t dropped = rejected_.size();
  rejected_.clear();
  *gate_path_hold_ += gap;
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] %.0f m driven without a GPS fix: the %zu fixes rejected before are dropped, drift "
    "allowance now held at %.0f m",
    name_.c_str(),
    gap,
    dropped,
    *gate_path_hold_);
}

void GpsFactor::onGateRejected(const GpsMeasurement & m, double innovation, double chi2)
{
  if (!gate_path_hold_) gate_path_hold_ = m.path;
  gtsam::Symbol sym(m.key);
  RCLCPP_WARN(
    node_->get_logger(),
    "[%s] rejecting GPS fix at (%c,%lu): innovation %.2f m (chi2 %.1f > %.1f, %.0f m driven since the last fix, "
    "drift allowance held at %.0f m)",
    name_.c_str(),
    sym.chr(),
    sym.index(),
    innovation,
    chi2,
    innovation_gate_,
    m.path,
    *gate_path_hold_);

  if (rejected_.size() >= kMaxRejectedFixes) rejected_.pop_front();
  rejected_.push_back(m);
  const double span = rejected_.back().path - rejected_.front().path;
  if (rejected_.size() >= kRejectionsBeforeError) {
    RCLCPP_ERROR_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      30000,
      "[%s] the innovation gate rejected the last %zu GPS fixes (%.0f m of driving): GPS is not used. A wrong "
      "utm->map anchor heading or a lasting GPS bias does this; %s",
      name_.c_str(),
      rejected_.size(),
      span,
      innovation_reacquire_distance_ > 0.0 ? "fixes that agree with each other are re-acquired"
                                           : "re-acquisition is off (innovation_reacquire_distance <= 0)");
  }
  if (innovation_reacquire_distance_ <= 0.0 || rejected_.size() < kMinReacquireFixes) return;
  if (span < innovation_reacquire_distance_) return;

  // The rejected fixes cover innovation_reacquire_distance and agree with the odometry up to one rigid 2D motion (an
  // anchor heading error is a rotation, accumulated drift a shift): it is the graph that is off, not GPS. Accept them,
  // spaced by min_radius of path.
  std::vector<Eigen::Vector2d> src, dst, var;
  const double drift_sd = innovation_drift_ratio_ * 0.5 * span;
  for (const auto & r : rejected_) {
    // In the axes of the variances; rotating both sides keeps the fit a rigid motion.
    src.push_back(alongFixAxes(r.antenna_xy, r.anchor_yaw));
    dst.push_back(alongFixAxes(r.measurement.head<2>(), r.anchor_yaw));
    var.emplace_back(r.noise.x() + drift_sd * drift_sd, r.noise.y() + drift_sd * drift_sd);
  }
  const double max_chi2 = rigidFit2DMaxChi2(src, dst, var);
  if (max_chi2 > innovation_gate_) {
    // Not one consistent motion: slide the window.
    while (rejected_.size() > 1 && rejected_.back().path - rejected_.front().path >= innovation_reacquire_distance_) {
      rejected_.pop_front();
    }
    // The held allowance follows the window's first fix; otherwise fixes could stay locked out for good.
    if (gate_path_hold_) gate_path_hold_ = std::max(*gate_path_hold_, rejected_.front().path);
    return;
  }

  std::vector<GpsMeasurement> chosen;
  for (auto it = rejected_.rbegin(); it != rejected_.rend(); ++it) {
    if (chosen.empty() || chosen.back().path - it->path >= min_radius_) chosen.push_back(*it);
  }
  RCLCPP_WARN(
    node_->get_logger(),
    "[%s] re-acquiring GPS: %zu rejected fixes over %.0f m agree with the odometry up to a rigid motion "
    "(max chi2 %.1f); adding %zu of them",
    name_.c_str(),
    rejected_.size(),
    span,
    max_chi2,
    chosen.size());
  // Oldest first, as they were driven.
  for (auto it = chosen.rbegin(); it != chosen.rend(); ++it) acceptFix(*it);
}

}  // namespace eidos
