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
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <Eigen/Core>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "eidos/utils/utm.hpp"

/// @file gps_utils.hpp
/// @brief Pure helpers shared by GpsFactor and GpsIcpRelocalization (no ROS dependencies).
///
/// A fix reaches the map through a local frame and an anchor (yaw, offset b):
///   p_local = the fix in the local frame (GpsAnchorFrame::project()): (east, north, up) in metres,
///   yaw     = rotation from the map to the local axes: a heading in the local frame minus the same
///             heading in the map,
///   p_map   = Rz(-yaw) * p_local - b   (x/y through the 2x2 rotation, z = up - bz).
///
/// There are two local frames. A map stores which one it was anchored in, and keeps it:
///   kGpsAnchorUtmGrid (anchor_frame "utm", the default): UTM grid coordinates (easting, northing,
///     altitude) in one zone and hemisphere. Stored as gps_factor/utm_to_map =
///     [bx, by, bz, zone * 10 + is_north, yaw]. It shares the grid of UTM-projected lanelet maps, but
///     grid distances differ from true ones by the point scale and the height (up to about 0.1 %).
///   kGpsAnchorEnu (anchor_frame "enu"): the tangent plane at the anchoring fix, in true metres.
///     Stored as gps_factor/enu_to_map = [bx, by, bz, 2, yaw] and gps_factor/enu_origin =
///     (lat0, lon0, h0). gps_factor/utm_to_map then holds the UTM-grid anchor that matches it exactly
///     at the origin (utmApproximation()), for the utm->map TF and for readers that know only that key.

namespace eidos
{

/// @brief Wrap an angle to [-pi, pi].
inline double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

/// @brief Heading (rad) of a rotation: the angle of its x axis projected on the horizontal plane.
inline double headingOf(const gtsam::Rot3 & R)
{
  const gtsam::Matrix3 m = R.matrix();
  return std::atan2(m(1, 0), m(0, 0));
}

/// @brief 2x2 map <- local frame rotation for an anchor yaw.
inline Eigen::Matrix2d mapFromEnuRotation(double anchor_yaw)
{
  const double c = std::cos(-anchor_yaw);
  const double s = std::sin(-anchor_yaw);
  Eigen::Matrix2d R;
  R << c, -s, s, c;
  return R;
}

/**
 * @brief Local-frame position (east, north, up; see the file comment) to the map frame.
 *
 * x/y do not depend on z, so a non-finite altitude cannot leak into them.
 */
inline Eigen::Vector3d utmToMapFrame(const Eigen::Vector3d & utm, double anchor_yaw, const Eigen::Vector3d & offset)
{
  const Eigen::Vector2d xy = mapFromEnuRotation(anchor_yaw) * utm.head<2>() - offset.head<2>();
  return Eigen::Vector3d(xy.x(), xy.y(), utm.z() - offset.z());
}

/// @brief Local frame -> map transform: yaw and offset b (see the file comment).
struct GpsAnchor
{
  double yaw = 0.0;
  Eigen::Vector3d offset = Eigen::Vector3d::Zero();
};

/**
 * @brief The anchor that maps a fix onto the antenna position of a state.
 *
 * @param T_map_base Map-frame pose of the state the fix is matched to.
 * @param lever Antenna (fix reference point) position in base_link.
 * @param enu_heading_base Heading of base_link at the state's time in the local frame's axes (the IMU's
 *        true heading plus GpsAnchorFrame::headingCorrection()).
 * @param utm The fix in the local frame (GpsAnchorFrame::project()).
 * @param use_elevation If false the z offset is 0 (map z is not tied to GPS altitude).
 */
inline GpsAnchor computeGpsAnchor(
  const gtsam::Pose3 & T_map_base,
  const Eigen::Vector3d & lever,
  double enu_heading_base,
  const Eigen::Vector3d & utm,
  bool use_elevation)
{
  GpsAnchor anchor;
  anchor.yaw = wrapAngle(enu_heading_base - headingOf(T_map_base.rotation()));
  const Eigen::Vector3d antenna = T_map_base.transformFrom(gtsam::Point3(lever));
  const Eigen::Vector2d xy = mapFromEnuRotation(anchor.yaw) * utm.head<2>() - antenna.head<2>();
  anchor.offset = Eigen::Vector3d(xy.x(), xy.y(), use_elevation ? utm.z() - antenna.z() : 0.0);
  return anchor;
}

/// Local frames of an anchor (the value is stored in gps_factor/enu_to_map[3])
constexpr int kGpsAnchorUtmGrid = 1;  ///< UTM grid coordinates (maps without enu_to_map)
constexpr int kGpsAnchorEnu = 2;  ///< tangent plane at the anchoring fix (true metres)

/// @brief The local frame a fix is expressed in before the anchor maps it into the map frame.
struct GpsAnchorFrame
{
  int convention = kGpsAnchorUtmGrid;
  int utm_zone = 0;  ///< UTM grid: zone the fixes are projected into (1-60; 0 = each fix in its own)
  bool utm_north = true;  ///< UTM grid: hemisphere convention (true = no false northing)
  double lat0 = 0.0;  ///< ENU: origin latitude (deg)
  double lon0 = 0.0;  ///< ENU: origin longitude (deg)
  double h0 = 0.0;  ///< ENU: origin height above the ellipsoid (m)

  /**
   * @brief A fix in this frame: (east, north, up) in metres for ENU, (easting, northing,
   *        altitude) for the UTM grid. A non-finite altitude leaves x/y finite (ENU then uses
   *        height 0 for them) and gives a non-finite z.
   */
  Eigen::Vector3d project(double lat_deg, double lon_deg, double alt) const
  {
    if (convention == kGpsAnchorEnu) {
      Eigen::Vector3d p = geodeticToEnu(lat_deg, lon_deg, std::isfinite(alt) ? alt : 0.0, lat0, lon0, h0);
      if (!std::isfinite(alt)) p.z() = alt;
      return p;
    }
    const UtmCoordinate u = (utm_zone >= 1 && utm_zone <= 60) ? latLonToUtm(lat_deg, lon_deg, alt, utm_zone, utm_north)
                                                              : latLonToUtm(lat_deg, lon_deg, alt);
    return Eigen::Vector3d(u.easting, u.northing, u.altitude);
  }

  /// @brief Yaw (rad) to add to a true ENU heading at a fix to get the heading in this frame's axes.
  double headingCorrection(double lat_deg, double lon_deg) const
  {
    if (convention == kGpsAnchorEnu) return enuHeadingCorrection(lon_deg, lat0, lon0);
    return utmGridConvergence(
      lat_deg, lon_deg, (utm_zone >= 1 && utm_zone <= 60) ? utm_zone : utmZoneForLongitude(lon_deg));
  }
};

/**
 * @brief The UTM-grid anchor (gps_factor/utm_to_map) that matches an ENU anchor exactly at the
 *        ENU origin.
 *
 * Away from the origin it is off by the grid scale and the change of convergence (about 0.4 m per km),
 * so it is only for the utm->map TF and for readers that know only that key.
 *
 * @param enu_anchor The anchor of the ENU frame.
 * @param origin_utm_xy UTM (easting, northing) of the ENU origin, in the map's zone and hemisphere.
 * @param origin_convergence utmGridConvergence() at the origin.
 */
inline GpsAnchor utmApproximation(
  const GpsAnchor & enu_anchor, const Eigen::Vector2d & origin_utm_xy, double origin_convergence)
{
  GpsAnchor out;
  out.yaw = wrapAngle(enu_anchor.yaw + origin_convergence);
  const Eigen::Vector2d origin_map = -enu_anchor.offset.head<2>();
  const Eigen::Vector2d xy = mapFromEnuRotation(out.yaw) * origin_utm_xy - origin_map;
  out.offset = Eigen::Vector3d(xy.x(), xy.y(), enu_anchor.offset.z());
  return out;
}

/// @brief An anchor as a map stores it: its local frame and the frame -> map transform.
struct StoredGpsAnchor
{
  GpsAnchorFrame frame;
  GpsAnchor anchor;
};

/**
 * @brief The anchor a map stores, from its gps_factor globals.
 *
 * The ENU anchor if the map has one, else the UTM-grid anchor. An enu_to_map of an unknown convention
 * or without a usable origin falls back to utm_to_map (then only approximate).
 *
 * @param utm_to_map gps_factor/utm_to_map, if stored.
 * @param enu_to_map gps_factor/enu_to_map, if stored.
 * @param enu_origin gps_factor/enu_origin (lat0 deg, lon0 deg, h0 m), if stored.
 * @param note Set to a reason when an ENU anchor is present but not used.
 * @return std::nullopt if no usable (finite) anchor is stored.
 */
inline std::optional<StoredGpsAnchor> storedGpsAnchor(
  const std::optional<std::array<double, 5>> & utm_to_map,
  const std::optional<std::array<double, 5>> & enu_to_map,
  const std::optional<Eigen::Vector3d> & enu_origin,
  std::string * note = nullptr)
{
  auto setUtmZone = [](GpsAnchorFrame & frame, const std::array<double, 5> & a) {
    const int zone_code = static_cast<int>(a[3]);
    if (zone_code / 10 >= 1 && zone_code / 10 <= 60) {
      frame.utm_zone = zone_code / 10;
      frame.utm_north = zone_code % 10 != 0;
    }
  };
  auto finite = [](const std::array<double, 5> & a) {
    for (double v : a) {
      if (!std::isfinite(v)) return false;
    }
    return true;
  };
  if (enu_to_map) {
    const int code = static_cast<int>(std::lround((*enu_to_map)[3]));
    if (code != kGpsAnchorEnu) {
      if (note) *note = "gps_factor/enu_to_map has an unknown convention " + std::to_string(code);
    } else if (!finite(*enu_to_map) || !enu_origin || !enu_origin->allFinite()) {
      if (note) *note = "gps_factor/enu_to_map is not finite or gps_factor/enu_origin is missing";
    } else {
      StoredGpsAnchor s;
      s.frame.convention = kGpsAnchorEnu;
      s.frame.lat0 = enu_origin->x();
      s.frame.lon0 = enu_origin->y();
      s.frame.h0 = enu_origin->z();
      s.anchor.offset = Eigen::Vector3d((*enu_to_map)[0], (*enu_to_map)[1], (*enu_to_map)[2]);
      s.anchor.yaw = (*enu_to_map)[4];
      if (utm_to_map && finite(*utm_to_map)) setUtmZone(s.frame, *utm_to_map);
      return s;
    }
  }
  if (!utm_to_map || !finite(*utm_to_map)) return std::nullopt;
  StoredGpsAnchor s;
  s.frame.convention = kGpsAnchorUtmGrid;
  setUtmZone(s.frame, *utm_to_map);
  s.anchor.offset = Eigen::Vector3d((*utm_to_map)[0], (*utm_to_map)[1], (*utm_to_map)[2]);
  s.anchor.yaw = (*utm_to_map)[4];
  return s;
}

/**
 * @brief Keyframes within a horizontal radius of a point, nearest first.
 *
 * z is ignored: GPS altitude is unrelated to map z when the map was built without elevation, and GPS
 * vertical error is large anyway.
 *
 * @param xy Keyframe positions (x, y), indexed like the map's keyframe arrays.
 * @param query Point to search around (x, y).
 * @param radius Horizontal search radius (m).
 * @param bin_size If > 0, keep only the nearest keyframe in each bin_size x bin_size cell, so that
 *        repeated passes over the same place do not multiply the submap.
 * @param max_count If > 0, return at most this many (the nearest).
 * @return Indices into @p xy.
 */
inline std::vector<int> horizontalCandidates(
  const std::vector<Eigen::Vector2d> & xy,
  const Eigen::Vector2d & query,
  double radius,
  double bin_size = 0.0,
  int max_count = 0)
{
  std::vector<std::pair<double, int>> in_range;
  const double r2 = radius * radius;
  for (size_t i = 0; i < xy.size(); ++i) {
    const double d2 = (xy[i] - query).squaredNorm();
    if (d2 <= r2) in_range.emplace_back(d2, static_cast<int>(i));
  }
  std::sort(in_range.begin(), in_range.end());

  std::vector<int> out;
  std::set<std::pair<int64_t, int64_t>> used_bins;
  for (const auto & [d2, i] : in_range) {
    if (bin_size > 0.0) {
      const auto bin = std::make_pair(
        static_cast<int64_t>(std::floor(xy[i].x() / bin_size)), static_cast<int64_t>(std::floor(xy[i].y() / bin_size)));
      if (!used_bins.insert(bin).second) continue;
    }
    out.push_back(i);
    if (max_count > 0 && static_cast<int>(out.size()) >= max_count) break;
  }
  return out;
}

/// @brief A relocalization hypothesis: pose and score (lower is better).
struct RelocHypothesis
{
  gtsam::Pose3 pose;
  double score;
};

/**
 * @brief Whether the best hypothesis is ambiguous: another one at a clearly different pose (more
 * than min_distance or min_angle away) scores within @p ratio of it.
 */
inline bool isAmbiguousMatch(
  const std::vector<RelocHypothesis> & hyps, double ratio, double min_distance, double min_angle)
{
  if (hyps.size() < 2 || ratio <= 1.0) return false;
  const auto best = std::min_element(
    hyps.begin(), hyps.end(), [](const RelocHypothesis & a, const RelocHypothesis & b) { return a.score < b.score; });
  for (auto it = hyps.begin(); it != hyps.end(); ++it) {
    if (it == best) continue;
    const gtsam::Pose3 delta = best->pose.between(it->pose);
    const bool distinct =
      delta.translation().norm() > min_distance || gtsam::Rot3::Logmap(delta.rotation()).norm() > min_angle;
    if (distinct && it->score < ratio * best->score) return true;
  }
  return false;
}

/**
 * @brief Squared Mahalanobis distance of a horizontal GPS innovation.
 *
 * The prediction uncertainty grows with the distance travelled since the last accepted fix
 * (drift_ratio * distance per axis), so after a long outage the gate opens instead of locking out.
 *
 * @param innovation Measured minus predicted antenna position (x, y), map frame.
 * @param var_x, var_y Measurement variances (m^2).
 * @param drift_ratio Odometry drift standard deviation per metre travelled.
 * @param distance Distance travelled since the last accepted fix (m).
 */
inline double gpsInnovationChi2(
  const Eigen::Vector2d & innovation, double var_x, double var_y, double drift_ratio, double distance)
{
  const double drift_sd = drift_ratio * distance;
  const double drift_var = drift_sd * drift_sd;
  return innovation.x() * innovation.x() / (var_x + drift_var) + innovation.y() * innovation.y() / (var_y + drift_var);
}

/// @brief A 2D rigid motion: dst = Rot(theta) * src + t.
struct RigidMotion2D
{
  double theta = 0.0;
  Eigen::Vector2d t = Eigen::Vector2d::Zero();

  /// Squared Mahalanobis distance between the moved @p src and @p dst (variances @p var per axis).
  double chi2(const Eigen::Vector2d & src, const Eigen::Vector2d & dst, const Eigen::Vector2d & var) const
  {
    return (Eigen::Rotation2Dd(theta) * src + t - dst).cwiseAbs2().cwiseQuotient(var).sum();
  }
};

/**
 * @brief The 2D rigid motion that best maps @p src onto @p dst (weighted Procrustes, weights 1 / mean
 *        variance).
 *
 * @param src Positions (x, y).
 * @param dst Their counterparts, same order and size as @p src.
 * @param var Per-point variances (x, y) in m^2, all > 0.
 */
inline RigidMotion2D fitRigidMotion2D(
  const std::vector<Eigen::Vector2d> & src,
  const std::vector<Eigen::Vector2d> & dst,
  const std::vector<Eigen::Vector2d> & var)
{
  RigidMotion2D motion;
  const size_t n = std::min({src.size(), dst.size(), var.size()});
  if (n == 0) return motion;
  double w_sum = 0.0;
  Eigen::Vector2d src_c = Eigen::Vector2d::Zero();
  Eigen::Vector2d dst_c = Eigen::Vector2d::Zero();
  for (size_t i = 0; i < n; ++i) {
    const double w = 2.0 / var[i].sum();
    w_sum += w;
    src_c += w * src[i];
    dst_c += w * dst[i];
  }
  src_c /= w_sum;
  dst_c /= w_sum;
  double dot = 0.0, cross = 0.0;
  for (size_t i = 0; i < n; ++i) {
    const double w = 2.0 / var[i].sum();
    const Eigen::Vector2d a = src[i] - src_c;
    const Eigen::Vector2d b = dst[i] - dst_c;
    dot += w * a.dot(b);
    cross += w * (a.x() * b.y() - a.y() * b.x());
  }
  motion.theta = std::atan2(cross, dot);
  motion.t = dst_c - Eigen::Rotation2Dd(motion.theta) * src_c;
  return motion;
}

/**
 * @brief Largest squared Mahalanobis residual after fitRigidMotion2D().
 *
 * Small when the two tracks differ only by a rotation and a shift (an anchor heading error, accumulated
 * drift), large for an outlier burst or a stale position.
 * @return 0 for fewer than 2 points.
 */
inline double rigidFit2DMaxChi2(
  const std::vector<Eigen::Vector2d> & src,
  const std::vector<Eigen::Vector2d> & dst,
  const std::vector<Eigen::Vector2d> & var)
{
  const size_t n = std::min({src.size(), dst.size(), var.size()});
  if (n < 2) return 0.0;
  const RigidMotion2D motion = fitRigidMotion2D(src, dst, var);
  double max_chi2 = 0.0;
  for (size_t i = 0; i < n; ++i) max_chi2 = std::max(max_chi2, motion.chi2(src[i], dst[i], var[i]));
  return max_chi2;
}

/**
 * @brief Yaw seeds for one GPS-ICP attempt.
 *
 * With a usable heading and @p sweep false, only that heading. Otherwise the full sweep of
 * @p num_sweep yaws spaced evenly around @p base_yaw, after the heading if there is one.
 *
 * @param heading Map heading from the IMU, if usable.
 * @param base_yaw Yaw the sweep is centred on (nearest keyframe's).
 * @param num_sweep Number of sweep seeds (>= 1).
 * @param sweep Run the sweep although a heading exists.
 */
inline std::vector<double> relocalizationYawSeeds(
  const std::optional<double> & heading, double base_yaw, int num_sweep, bool sweep)
{
  std::vector<double> seeds;
  if (heading) seeds.push_back(*heading);
  if (heading && !sweep) return seeds;
  const int n = std::max(1, num_sweep);
  for (int k = 0; k < n; ++k) seeds.push_back(wrapAngle(base_yaw + 2.0 * M_PI * k / n));
  return seeds;
}

/**
 * @brief Whether a GPS-ICP attempt with an IMU heading also runs the heading -/+ spread seeds,
 *        given the best result of the seeds it ran first (the heading, and in a sweep the sweep yaws).
 *
 * The map's keyframe yaws (LiDAR odometry) can sit a degree or two off the IMU heading, and from a seed
 * on the wrong side of such an offset GICP can stop in a local minimum. Each spread seed costs a GICP,
 * so they run only when
 *  - the heading seed's own result is accepted but scores above @p spread_error: it may sit in a local
 *    minimum next to the right pose, or
 *  - nothing is accepted so far and @p on_reject is set: a fix metres off can leave the heading seed in a
 *    wrong basin that a neighbouring seed escapes. Not on every attempt, because GICP from a heading that
 *    contradicts the scan is slow.
 * If a sweep seed's result is accepted, the heading is wrong and its neighbours cannot help.
 *
 * @param have_best Some seed so far converged.
 * @param best_is_heading The best result so far is the heading seed's.
 * @param best_accepted It passes the fitness, inlier-ratio and GPS-deviation checks.
 * @param best_score Its error per inlier.
 * @param spread_error imu_heading_spread_error; <= 0: always run them.
 * @param on_reject Run them when nothing is accepted.
 */
inline bool wantHeadingSpreadSeeds(
  bool have_best, bool best_is_heading, bool best_accepted, double best_score, double spread_error, bool on_reject)
{
  if (spread_error <= 0.0) return true;
  if (!have_best || !best_accepted) return on_reject;
  return best_is_heading && best_score > spread_error;
}

/**
 * @brief GPS-ICP: the seed result the acceptance checks judge (index into @p scores).
 *
 * The best-scoring (lowest error per inlier) result within the GPS tolerance: a seed that slid along
 * the road to a pose GPS rules out must not hide a plausible one. Exception: an implausible result that
 * scores better than @p ratio times every plausible one is judged (and then rejected by the GPS check),
 * because the scan clearly fits elsewhere. Without a plausible result, or with @p ratio <= 1, the best
 * overall is judged.
 *
 * @param scores Error per inlier of each converged seed.
 * @param plausible Whether each result is within the GPS tolerance.
 * @param ratio ambiguity_ratio.
 * @return Index of the result to judge; scores.size() if @p scores is empty.
 */
inline size_t gpsIcpSeedToJudge(const std::vector<double> & scores, const std::vector<bool> & plausible, double ratio)
{
  size_t best = scores.size(), best_plausible = scores.size();
  for (size_t i = 0; i < scores.size(); ++i) {
    if (best == scores.size() || scores[i] < scores[best]) best = i;
    if (i < plausible.size() && plausible[i] && (best_plausible == scores.size() || scores[i] < scores[best_plausible]))
    {
      best_plausible = i;
    }
  }
  if (best_plausible == scores.size() || best_plausible == best) return best;
  return scores[best] * std::max(ratio, 1.0) < scores[best_plausible] ? best : best_plausible;
}

/**
 * @brief GpsFactor's tracking-consistency check: how far the tracked pose has disagreed with GPS.
 *
 * Fed one check per tracked pose (update()), with the path the tracked pose has driven so far. A
 * streak starts at the first disagreeing check and ends once checks that agree cover @p reset_distance
 * of path, so a single check near the threshold neither causes nor hides a loss. Standing still neither
 * extends nor ends a streak.
 */
struct GpsDisagreementStreak
{
  std::optional<double> since;  ///< path at the first disagreeing check of the streak
  double last_disagree = 0.0;  ///< path at the latest disagreeing check
  std::optional<double> agree_since;  ///< path at the first check of the current run of agreeing ones
  size_t samples = 0;  ///< disagreeing checks in the streak

  void update(double path, bool disagrees, double reset_distance)
  {
    if (disagrees) {
      if (!since) {
        since = path;
        samples = 0;
      }
      last_disagree = path;
      ++samples;
      agree_since.reset();
      return;
    }
    if (!since) return;
    if (!agree_since) agree_since = path;
    if (path - *agree_since >= reset_distance) clear();
  }

  /// Path covered by the streak's disagreeing checks (0 without a streak).
  double length() const
  {
    return since ? last_disagree - *since : 0.0;
  }

  bool lost(double lost_distance, size_t min_samples) const
  {
    return since && samples >= min_samples && length() >= lost_distance;
  }

  void clear()
  {
    since.reset();
    agree_since.reset();
    last_disagree = 0.0;
    samples = 0;
  }
};

/**
 * @brief Unary GPS position factor with an antenna lever arm.
 *
 * error = T_map_base * lever - measurement: gtsam::GPSFactor applied to the antenna instead of the
 * base_link origin.
 */
class GpsLeverArmFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3>
{
public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Pose3>;

  /**
   * @param key Pose3 key of the state.
   * @param measured Antenna position in the map frame.
   * @param lever Antenna position in base_link.
   * @param model 3D noise model.
   */
  GpsLeverArmFactor(
    gtsam::Key key, const gtsam::Point3 & measured, const gtsam::Point3 & lever, const gtsam::SharedNoiseModel & model)
  : Base(model, key)
  , measured_(measured)
  , lever_(lever)
  {}

  gtsam::Vector evaluateError(
    const gtsam::Pose3 & pose, boost::optional<gtsam::Matrix &> H = boost::none) const override
  {
    gtsam::Matrix36 H_pose;
    const gtsam::Point3 antenna = pose.transformFrom(lever_, H ? &H_pose : nullptr);
    if (H) *H = H_pose;
    return antenna - measured_;
  }

  gtsam::NonlinearFactor::shared_ptr clone() const override
  {
    return boost::static_pointer_cast<gtsam::NonlinearFactor>(
      gtsam::NonlinearFactor::shared_ptr(new GpsLeverArmFactor(*this)));
  }

  const gtsam::Point3 & lever() const
  {
    return lever_;
  }

private:
  gtsam::Point3 measured_;
  gtsam::Point3 lever_;
};

}  // namespace eidos
