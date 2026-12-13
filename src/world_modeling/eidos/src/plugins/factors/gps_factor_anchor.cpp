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

// The anchor (GPS -> map transform): made from a fix, fitted to the track, stored, loaded and published.

#include <gtsam/inference/Symbol.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/gps_factor.hpp"
#include "eidos/utils/gps_utils.hpp"

namespace eidos
{

constexpr size_t kMaxRefineSamples = 512;  // fixes kept for the anchor fit
constexpr size_t kMinRefineSamples = 3;  // fewer fixes say little about the track direction

bool GpsFactor::loadStoredOffset()
{
  const auto utm_to_map = map_manager_->retrieveGlobal<std::array<double, 5>>("gps_factor/utm_to_map");
  const auto origin = map_manager_->retrieveGlobal<gtsam::Point3>("gps_factor/enu_origin");
  std::string note;
  const auto stored = storedGpsAnchor(
    utm_to_map,
    map_manager_->retrieveGlobal<std::array<double, 5>>("gps_factor/enu_to_map"),
    origin ? std::optional<Eigen::Vector3d>(Eigen::Vector3d(*origin)) : std::nullopt,
    &note);
  if (!note.empty()) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] %s; using gps_factor/utm_to_map (UTM grid, only exact at the anchor)",
      name_.c_str(),
      note.c_str());
  }
  if (!stored) {
    if (utm_to_map) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] stored utm->map offset is not finite; ignoring it", name_.c_str());
    }
    return false;
  }
  anchor_frame_ = stored->frame;
  anchor_ = stored->anchor;
  utm_zone_ = stored->frame.utm_zone;
  utm_is_north_ = stored->frame.utm_north;
  if (utm_zone_ < 1 || utm_zone_ > 60) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] prior offset has no valid UTM zone (%d); projecting each fix in its own zone",
      name_.c_str(),
      utm_to_map ? static_cast<int>((*utm_to_map)[3]) : 0);
    utm_zone_ = 0;
  }
  // For ENU, utm->map is the approximation stored with the anchor (derived again if the map lacks it).
  utm_anchor_ = anchor_;
  if (anchor_frame_.convention == kGpsAnchorEnu) {
    if (utm_to_map) {
      utm_anchor_.offset = Eigen::Vector3d((*utm_to_map)[0], (*utm_to_map)[1], (*utm_to_map)[2]);
      utm_anchor_.yaw = (*utm_to_map)[4];
    } else {
      utm_anchor_ = utmApproximationOf(anchor_);
    }
  }
  offset_initialized_ = true;
  // Offset 0: the map was made without elevation, so its z is unrelated to GPS altitude.
  anchor_has_elevation_ = anchor_.offset.z() != 0.0;
  if (use_elevation_ && !anchor_has_elevation_) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] use_elevation is set but the prior map was anchored without elevation: GPS heights are not used",
      name_.c_str());
  }
  // A map that stores no lever arm was anchored without one (base_link at the fix).
  const auto lever = map_manager_->retrieveGlobal<gtsam::Point3>("gps_factor/anchor_lever");
  anchor_lever_ = (lever && lever->allFinite()) ? Eigen::Vector3d(*lever) : Eigen::Vector3d::Zero();
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] loaded prior offset (%s, zone %d%c, yaw=%.3f): [%.1f, %.1f, %.1f], lever arm (%.3f, %.3f, %.3f)%s",
    name_.c_str(),
    anchor_frame_.convention == kGpsAnchorEnu ? "ENU tangent plane" : "UTM grid",
    utm_zone_,
    utm_is_north_ ? 'N' : 'S',
    anchor_.yaw,
    anchor_.offset.x(),
    anchor_.offset.y(),
    anchor_.offset.z(),
    anchor_lever_.x(),
    anchor_lever_.y(),
    anchor_lever_.z(),
    lever ? "" : " (none stored)");
  return true;
}

bool GpsFactor::anchorAt(const PendingFix & fix, const UtmCoordinate & utm, const gtsam::Pose3 & T_map_base)
{
  // The anchor's yaw is base_link's heading in the local frame's axes (the IMU's true heading plus the frame's
  // convergence at the fix) minus its heading in the map.
  GpsAnchorFrame frame;
  frame.convention = anchor_convention_;
  frame.utm_zone = utm.zone;
  frame.utm_north = utm.is_north;
  frame.lat0 = fix.latitude;
  frame.lon0 = fix.longitude;
  frame.h0 = 0.0;  // up is then the height above the ellipsoid, as the grid's altitude
  const Eigen::Vector3d local_pos = frame.convention == kGpsAnchorEnu
                                      ? frame.project(fix.latitude, fix.longitude, fix.altitude)
                                      : Eigen::Vector3d(utm.easting, utm.northing, utm.altitude);
  const double convergence = frame.headingCorrection(fix.latitude, fix.longitude);
  GpsAnchor anchor = computeGpsAnchor(T_map_base, fix.lever, fix.enu_heading + convergence, local_pos, use_elevation_);
  if (!std::isfinite(anchor.yaw) || !anchor.offset.allFinite()) {
    RCLCPP_ERROR(node_->get_logger(), "[%s] non-finite utm->map offset, not anchoring", name_.c_str());
    return false;
  }

  anchor_frame_ = frame;
  utm_zone_ = utm.zone;
  utm_is_north_ = utm.is_north;
  anchor_lever_ = fix.lever;
  setAnchor(anchor);

  // The headings can each be off by a degree or more (IMU mounting, LiDAR extrinsics), the first fix by metres:
  // optionally fit the anchor to the track.
  refine_samples_.clear();
  refine_pending_ = anchor_refine_distance_ > 0.0;
  if (refine_pending_) restartGate();

  gtsam::Symbol sym(fix.key);
  RCLCPP_INFO(
    node_->get_logger(),
    "\033[35m[%s] offset initialized at (%c,%lu): ENU heading=%.1f deg, map heading=%.1f deg, yaw=%.1f deg, "
    "offset=(%.1f, %.1f, %.1f), %s, grid convergence %+.2f deg%s\033[0m",
    name_.c_str(),
    sym.chr(),
    sym.index(),
    fix.enu_heading * 180.0 / M_PI,
    headingOf(T_map_base.rotation()) * 180.0 / M_PI,
    anchor_.yaw * 180.0 / M_PI,
    anchor_.offset.x(),
    anchor_.offset.y(),
    anchor_.offset.z(),
    frame.convention == kGpsAnchorEnu ? "ENU tangent plane at this fix" : "UTM grid",
    utmGridConvergence(fix.latitude, fix.longitude, utm.zone) * 180.0 / M_PI,
    refine_pending_ ? "; provisional, to be fitted to the GPS track; no GPS factors until then" : "");
  return true;
}

void GpsFactor::setAnchor(const GpsAnchor & anchor)
{
  anchor_ = anchor;
  utm_anchor_ = anchor_frame_.convention == kGpsAnchorEnu ? utmApproximationOf(anchor_) : anchor_;
  offset_initialized_ = true;
  publishUtmToMap();

  double zone_encoded = static_cast<double>(utm_zone_ * 10 + (utm_is_north_ ? 1 : 0));
  map_manager_->storeGlobal(
    "gps_factor/utm_to_map",
    std::array<double, 5>{
      utm_anchor_.offset.x(), utm_anchor_.offset.y(), utm_anchor_.offset.z(), zone_encoded, utm_anchor_.yaw});
  if (anchor_frame_.convention == kGpsAnchorEnu) {
    // The anchor the factors use. utm_to_map above is its approximation, for the utm->map TF and for readers that know
    // only that key.
    map_manager_->storeGlobal(
      "gps_factor/enu_to_map",
      std::array<double, 5>{
        anchor_.offset.x(), anchor_.offset.y(), anchor_.offset.z(), static_cast<double>(kGpsAnchorEnu), anchor_.yaw});
    map_manager_->storeGlobal(
      "gps_factor/enu_origin", gtsam::Point3(anchor_frame_.lat0, anchor_frame_.lon0, anchor_frame_.h0));
  } else {
    // An ENU anchor left by an earlier session must not be saved with a UTM-grid anchor.
    map_manager_->removeGlobal("gps_factor/enu_to_map");
    map_manager_->removeGlobal("gps_factor/enu_origin");
  }
  // GPS-ICP needs the lever arm the anchor was made with, to remove the same one.
  map_manager_->storeGlobal("gps_factor/anchor_lever", gtsam::Point3(anchor_lever_));
}

GpsAnchor GpsFactor::utmApproximationOf(const GpsAnchor & enu_anchor) const
{
  const UtmCoordinate origin = (utm_zone_ >= 1 && utm_zone_ <= 60)
                                 ? latLonToUtm(anchor_frame_.lat0, anchor_frame_.lon0, 0.0, utm_zone_, utm_is_north_)
                                 : latLonToUtm(anchor_frame_.lat0, anchor_frame_.lon0, 0.0);
  return utmApproximation(
    enu_anchor,
    Eigen::Vector2d(origin.easting, origin.northing),
    utmGridConvergence(anchor_frame_.lat0, anchor_frame_.lon0, origin.zone));
}

Eigen::Vector3d GpsFactor::localPosition(const PendingFix & fix, const UtmCoordinate & utm) const
{
  if (anchor_frame_.convention == kGpsAnchorEnu)
    return anchor_frame_.project(fix.latitude, fix.longitude, fix.altitude);
  return Eigen::Vector3d(utm.easting, utm.northing, utm.altitude);
}

UtmCoordinate GpsFactor::projectFix(double lat_deg, double lon_deg, double alt)
{
  // Before the map has a zone, use the fix's own: this fix becomes the anchor.
  if (utm_zone_ < 1 || utm_zone_ > 60) return latLonToUtm(lat_deg, lon_deg, alt);

  // Afterwards all fixes go into the map's zone, so that crossing a zone border or the equator causes no jump.
  if (utmZoneForLongitude(lon_deg) != utm_zone_ || (lat_deg >= 0.0) != utm_is_north_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      60000,
      "[%s] fix at (%.5f, %.5f) is outside the map's UTM zone %d%c; projecting into that zone",
      name_.c_str(),
      lat_deg,
      lon_deg,
      utm_zone_,
      utm_is_north_ ? 'N' : 'S');
  }
  return latLonToUtm(lat_deg, lon_deg, alt, utm_zone_, utm_is_north_);
}

bool GpsFactor::refineAnchor(const PendingFix & fix, const Eigen::Vector3d & local_pos, const gtsam::Values & values)
{
  RefineSample sample;
  sample.key = fix.key;
  sample.local_pos = local_pos;
  sample.has_altitude = fix.has_altitude;
  sample.variance = Eigen::Vector2d(std::max(fix.variance.x(), gps_cov_[0]), std::max(fix.variance.y(), gps_cov_[1]));
  // Full: drop the second-oldest, so that the track still grows from its first sample.
  if (refine_samples_.size() >= kMaxRefineSamples) refine_samples_.erase(refine_samples_.begin() + 1);
  refine_samples_.push_back(sample);

  // The length is measured on the states' track, so that no outlier fix ends the window early.
  std::vector<Eigen::Vector2d> gps, map, var;
  std::vector<double> dz;  // height offset of the anchor, NaN without an altitude
  auto longEnough = [this](const std::vector<Eigen::Vector2d> & track) {
    if (track.size() < kMinRefineSamples) return false;
    return std::any_of(track.begin(), track.end(), [&](const Eigen::Vector2d & p) {
      return (p - track.front()).norm() >= anchor_refine_distance_;
    });
  };
  for (const auto & r : refine_samples_) {
    if (!values.exists(r.key)) continue;
    const Eigen::Vector3d antenna = values.at<gtsam::Pose3>(r.key).transformFrom(gtsam::Point3(anchor_lever_));
    gps.push_back(r.local_pos.head<2>());
    map.push_back(antenna.head<2>());
    var.push_back(r.variance);
    dz.push_back(r.has_altitude ? r.local_pos.z() - antenna.z() : std::numeric_limits<double>::quiet_NaN());
  }
  if (!longEnough(map)) return false;

  // One outlier pass: drop fixes far off the fitted track and refit.
  const size_t total = gps.size();
  const double gate = innovation_gate_ > 0.0 ? innovation_gate_ : kRefineOutlierChi2;
  const RigidMotion2D all = fitRigidMotion2D(gps, map, var);
  std::vector<Eigen::Vector2d> gps_in, map_in, var_in;
  std::vector<double> dz_in;
  for (size_t i = 0; i < total; ++i) {
    if (all.chi2(gps[i], map[i], var[i]) > gate) continue;
    gps_in.push_back(gps[i]);
    map_in.push_back(map[i]);
    var_in.push_back(var[i]);
    if (std::isfinite(dz[i])) dz_in.push_back(dz[i]);
  }
  if (!longEnough(map_in)) return false;
  const RigidMotion2D motion = fitRigidMotion2D(gps_in, map_in, var_in);

  GpsAnchor refined;  // p_map = Rot(-yaw) * p_local - offset
  refined.yaw = wrapAngle(-motion.theta);
  refined.offset = Eigen::Vector3d(-motion.t.x(), -motion.t.y(), anchor_.offset.z());
  if (use_elevation_ && !dz_in.empty()) {
    // The median: the outlier pass sees x/y only, and a height can spike alone.
    const auto mid = dz_in.begin() + dz_in.size() / 2;
    std::nth_element(dz_in.begin(), mid, dz_in.end());
    refined.offset.z() = *mid;
  }
  if (!std::isfinite(refined.yaw) || !refined.offset.allFinite()) return false;
  const double yaw_change = wrapAngle(refined.yaw - anchor_.yaw);
  setAnchor(refined);
  refine_pending_ = false;
  refine_samples_.clear();

  RCLCPP_INFO(
    node_->get_logger(),
    "\033[35m[%s] anchor fitted to the GPS track: yaw %+.2f deg (%zu of %zu fixes), yaw=%.2f deg, "
    "offset=(%.1f, %.1f, %.1f)\033[0m",
    name_.c_str(),
    yaw_change * 180.0 / M_PI,
    gps_in.size(),
    total,
    anchor_.yaw * 180.0 / M_PI,
    anchor_.offset.x(),
    anchor_.offset.y(),
    anchor_.offset.z());
  return true;
}

}  // namespace eidos
