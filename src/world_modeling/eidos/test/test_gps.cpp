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

#include <gtest/gtest.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/navigation/GPSFactor.h>

#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "eidos/utils/gps_utils.hpp"
#include "eidos/utils/utm.hpp"

namespace eidos
{
namespace
{

// ---- UTM projection ----

TEST(Utm, MeridianArcReference)
{
  // On the central meridian the northing is k0 * meridian arc; the WGS84 arc to 45 deg is
  // 4,984,944.378 m, so N = 0.9996 * 4,984,944.378 = 4,982,950.40 m.
  auto u = latLonToUtm(45.0, -81.0, 0.0);
  EXPECT_EQ(u.zone, 17);
  EXPECT_TRUE(u.is_north);
  EXPECT_NEAR(u.easting, 500000.0, 1e-6);
  EXPECT_NEAR(u.northing, 4982950.40, 0.01);
}

TEST(Utm, AutoZoneJumpsAtBorderButForcedZoneIsContinuous)
{
  // 78 W is the border between zones 17 and 18.
  auto west = latLonToUtm(43.47, -78.0001, 0.0);
  auto east = latLonToUtm(43.47, -77.9999, 0.0);
  EXPECT_EQ(west.zone, 17);
  EXPECT_EQ(east.zone, 18);
  EXPECT_GT(std::abs(east.easting - west.easting), 400000.0);  // each in its own zone: ~485 km apart

  auto east_in_17 = latLonToUtm(43.47, -77.9999, 0.0, 17, true);
  EXPECT_EQ(east_in_17.zone, 17);
  // 0.0002 deg of longitude at 43.47 N is ~16.18 m on the ground.
  double d = std::hypot(east_in_17.easting - west.easting, east_in_17.northing - west.northing);
  EXPECT_NEAR(d, 16.19, 0.02);
}

TEST(Utm, ForcedZoneMatchesAutoInsideZone)
{
  auto a = latLonToUtm(43.4723, -80.5449, 330.0);
  auto b = latLonToUtm(43.4723, -80.5449, 330.0, a.zone, a.is_north);
  EXPECT_NEAR(a.easting, b.easting, 1e-6);
  EXPECT_NEAR(a.northing, b.northing, 1e-6);
  EXPECT_DOUBLE_EQ(b.altitude, 330.0);
}

TEST(Utm, SymmetricAboutZoneBorder)
{
  // Transverse Mercator is symmetric about the central meridian: a point d east of the 17/18
  // border in zone 17 mirrors a point d west of it in zone 18.
  const double d = 0.37;
  auto p = latLonToUtm(43.47, -78.0 + d, 0.0, 17, true);
  auto q = latLonToUtm(43.47, -78.0 - d, 0.0, 18, true);
  EXPECT_NEAR(p.easting + q.easting, 1000000.0, 1e-6);
  EXPECT_NEAR(p.northing, q.northing, 1e-6);
}

TEST(Utm, ForcedHemisphereIsContinuousAcrossEquator)
{
  auto south_auto = latLonToUtm(-0.001, -80.5, 0.0);
  EXPECT_FALSE(south_auto.is_north);
  EXPECT_GT(south_auto.northing, 9.99e6);  // false northing

  auto south_in_north = latLonToUtm(-0.001, -80.5, 0.0, south_auto.zone, true);
  auto north = latLonToUtm(0.001, -80.5, 0.0);
  EXPECT_NEAR(south_in_north.northing, south_auto.northing - 1e7, 1e-6);
  EXPECT_NEAR(south_in_north.northing, -north.northing, 1e-6);
  EXPECT_NEAR(north.northing - south_in_north.northing, 221.1, 0.1);  // 0.002 deg of latitude
}

TEST(Utm, LongitudeNormalisationAndZoneRange)
{
  EXPECT_EQ(utmZoneForLongitude(180.0), 1);
  EXPECT_EQ(utmZoneForLongitude(-180.0), 1);
  EXPECT_EQ(utmZoneForLongitude(179.999), 60);
  EXPECT_EQ(utmZoneForLongitude(-80.5), 17);
  EXPECT_EQ(utmZoneForLongitude(279.5), 17);  // = -80.5
  EXPECT_NEAR(normalizeLongitude(540.0), -180.0, 1e-12);
  EXPECT_NEAR(normalizeLongitude(-181.0), 179.0, 1e-12);

  // Projecting across the antimeridian stays continuous when the zone is forced.
  auto a = latLonToUtm(10.0, 179.9999, 0.0, 60, true);
  auto b = latLonToUtm(10.0, -179.9999, 0.0, 60, true);
  EXPECT_NEAR(std::hypot(b.easting - a.easting, b.northing - a.northing), 21.9, 0.2);
}

TEST(Utm, Validity)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(isValidUtmLatLon(43.47, -80.54));
  EXPECT_TRUE(isValidUtmLatLon(-80.0, 0.0));
  EXPECT_TRUE(isValidUtmLatLon(84.0, 0.0));
  EXPECT_FALSE(isValidUtmLatLon(84.5, 0.0));
  EXPECT_FALSE(isValidUtmLatLon(-80.5, 0.0));
  EXPECT_FALSE(isValidUtmLatLon(nan, 0.0));
  EXPECT_FALSE(isValidUtmLatLon(43.0, nan));
  EXPECT_FALSE(isValidUtmLatLon(43.0, std::numeric_limits<double>::infinity()));
}

TEST(Utm, GridConvergenceMatchesProjection)
{
  // A short step along true north, projected: its grid yaw must be 90 deg + convergence.
  struct Case
  {
    double lat, lon;
    int zone;
    bool north;
  };

  for (const Case & c :
       {Case{43.47, -80.54, 17, true},  // ~0.3 deg
        Case{43.47, -78.1, 17, true},  // near the zone edge: ~2 deg
        Case{-33.9, 151.2, 56, false},  // southern hemisphere, east of the meridian
        Case{60.0, 2.0, 31, true}})
  {  // west of the meridian
    const auto a = latLonToUtm(c.lat, c.lon, 0.0, c.zone, c.north);
    const auto b = latLonToUtm(c.lat + 1e-5, c.lon, 0.0, c.zone, c.north);
    const double grid_yaw_of_north = std::atan2(b.northing - a.northing, b.easting - a.easting);
    const double gamma = utmGridConvergence(c.lat, c.lon, c.zone);
    EXPECT_NEAR(wrapAngle(grid_yaw_of_north - M_PI / 2 - gamma), 0.0, 1e-5) << c.lat << ", " << c.lon;
  }
  EXPECT_NEAR(utmGridConvergence(43.47, -80.54, 17) * 180.0 / M_PI, 0.317, 0.005);
  EXPECT_DOUBLE_EQ(utmGridConvergence(10.0, -81.0, 17), 0.0);  // on the central meridian
}

// ---- utm->map anchoring ----

// Synthetic world: the map frame is the x0 frame, whose x axis points at ENU heading theta0. The
// UTM of a map point p is Rz(theta0) p + t0.
struct SyntheticWorld
{
  double theta0 = 0.7;
  Eigen::Vector3d t0{631000.0, 4815000.0, 320.0};

  Eigen::Vector3d utmOf(const Eigen::Vector3d & p_map) const
  {
    Eigen::Matrix3d R = Eigen::AngleAxisd(theta0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return R * p_map + t0;
  }

  // ENU heading of the base at a map pose
  double enuHeading(const gtsam::Pose3 & T_map_base) const
  {
    return wrapAngle(theta0 + headingOf(T_map_base.rotation()));
  }
};

TEST(GpsUtils, AnchorAfterTurnRecoversTrack)
{
  // The car drives 40 m, turns 90 deg left and drives on; the first fix is only accepted at x_k.
  SyntheticWorld w;
  std::vector<gtsam::Pose3> track;
  for (int i = 0; i <= 8; ++i) track.emplace_back(gtsam::Rot3::Ypr(0, 0, 0), gtsam::Point3(5.0 * i, 0, 0));
  for (int i = 1; i <= 8; ++i) {
    track.emplace_back(gtsam::Rot3::Ypr(M_PI / 2, 0.02, -0.01), gtsam::Point3(40.0, 5.0 * i, 0.3));
  }
  const gtsam::Pose3 & x_k = track[12];

  GpsAnchor anchor =
    computeGpsAnchor(x_k, Eigen::Vector3d::Zero(), w.enuHeading(x_k), w.utmOf(x_k.translation()), true);
  EXPECT_NEAR(wrapAngle(anchor.yaw - w.theta0), 0.0, 1e-9);  // ENU heading minus map heading at x_k

  for (const auto & T : track) {
    Eigen::Vector3d p = utmToMapFrame(w.utmOf(T.translation()), anchor.yaw, anchor.offset);
    EXPECT_LT((p - T.translation()).norm(), 1e-6);
  }

  // The raw IMU yaw as the anchor yaw would rotate the rest of the track by x_k's map heading (90 deg) about x_k.
  GpsAnchor raw;
  raw.yaw = w.enuHeading(x_k);
  raw.offset = utmToMapFrame(w.utmOf(x_k.translation()), raw.yaw, Eigen::Vector3d::Zero()) - x_k.translation();
  Eigen::Vector3d p0 = utmToMapFrame(w.utmOf(track[0].translation()), raw.yaw, raw.offset);
  EXPECT_GT((p0 - track[0].translation()).norm(), 50.0);
}

TEST(GpsUtils, AnchorWithoutElevationHasZeroZ)
{
  SyntheticWorld w;
  gtsam::Pose3 x_k(gtsam::Rot3::Ypr(-1.0, 0, 0), gtsam::Point3(12.0, -3.0, 1.5));
  GpsAnchor anchor =
    computeGpsAnchor(x_k, Eigen::Vector3d::Zero(), w.enuHeading(x_k), w.utmOf(x_k.translation()), false);
  EXPECT_DOUBLE_EQ(anchor.offset.z(), 0.0);
  Eigen::Vector3d p = utmToMapFrame(w.utmOf(x_k.translation()), anchor.yaw, anchor.offset);
  EXPECT_LT((p.head<2>() - x_k.translation().head<2>()).norm(), 1e-6);
}

TEST(GpsUtils, RigidMotionFitRecoversTheAnchor)
{
  // The motion that maps the GPS track (UTM coordinates, millions of metres) onto the map track is the anchor.
  SyntheticWorld w;
  std::vector<Eigen::Vector2d> gps, map, var;
  for (int i = 0; i <= 20; ++i) {
    const Eigen::Vector3d p(3.0 + 5.0 * i * std::cos(0.2), -2.0 + 5.0 * i * std::sin(0.2) + 0.1 * (i % 3), 0.0);
    gps.push_back(w.utmOf(p).head<2>());
    map.push_back(p.head<2>());
    var.emplace_back(2.0, 2.0);
  }
  const RigidMotion2D motion = fitRigidMotion2D(gps, map, var);
  EXPECT_NEAR(wrapAngle(-motion.theta - w.theta0), 0.0, 1e-6);
  const Eigen::Vector3d far(200.0, 40.0, 0.0);
  EXPECT_LT(motion.chi2(w.utmOf(far).head<2>(), far.head<2>(), Eigen::Vector2d::Ones()), 1e-6);

  // An imprecise fix counts less: 5 m off with 100 times the variance
  gps[0].y() += 5.0;
  const double equal = std::abs(wrapAngle(fitRigidMotion2D(gps, map, var).theta - motion.theta));
  var[0] *= 100.0;
  EXPECT_LT(std::abs(wrapAngle(fitRigidMotion2D(gps, map, var).theta - motion.theta)), 0.05 * equal);
  EXPECT_EQ(fitRigidMotion2D({}, {}, {}).theta, 0.0);
}

TEST(GpsUtils, UtmToMapIgnoresNaNAltitude)
{
  Eigen::Vector3d utm(500000.0, 4800000.0, std::numeric_limits<double>::quiet_NaN());
  Eigen::Vector3d p = utmToMapFrame(utm, 0.4, Eigen::Vector3d(1.0, 2.0, 0.0));
  EXPECT_TRUE(std::isfinite(p.x()));
  EXPECT_TRUE(std::isfinite(p.y()));
  EXPECT_FALSE(std::isfinite(p.z()));
}

// ---- lever arm ----

TEST(GpsUtils, LeverArmFactorJacobianMatchesNumerical)
{
  auto model = gtsam::noiseModel::Isotropic::Sigma(3, 1.0);
  GpsLeverArmFactor f(1, gtsam::Point3(3.0, -2.0, 1.0), gtsam::Point3(-1.02, -0.15, 1.6), model);
  gtsam::Pose3 x(gtsam::Rot3::Ypr(0.8, -0.05, 0.1), gtsam::Point3(4.0, -1.0, 0.2));

  gtsam::Matrix H;
  gtsam::Vector e = f.evaluateError(x, H);
  gtsam::Matrix H_num = gtsam::numericalDerivative11<gtsam::Vector, gtsam::Pose3>(
    [&f](const gtsam::Pose3 & p) { return f.evaluateError(p); }, x, 1e-6);
  EXPECT_TRUE(gtsam::assert_equal(H_num, H, 1e-6));
  EXPECT_TRUE(gtsam::assert_equal(
    gtsam::Vector(x.transformFrom(gtsam::Point3(-1.02, -0.15, 1.6)) - gtsam::Point3(3.0, -2.0, 1.0)), e, 1e-12));
}

TEST(GpsUtils, ZeroLeverArmEqualsGpsFactor)
{
  auto model = gtsam::noiseModel::Isotropic::Sigma(3, 1.0);
  GpsLeverArmFactor f(1, gtsam::Point3(3.0, -2.0, 1.0), gtsam::Point3(0, 0, 0), model);
  gtsam::GPSFactor g(1, gtsam::Point3(3.0, -2.0, 1.0), model);
  gtsam::Pose3 x(gtsam::Rot3::Ypr(0.8, -0.05, 0.1), gtsam::Point3(4.0, -1.0, 0.2));
  gtsam::Matrix Hf, Hg;
  EXPECT_TRUE(gtsam::assert_equal(g.evaluateError(x, Hg), f.evaluateError(x, Hf), 1e-12));
  EXPECT_TRUE(gtsam::assert_equal(Hg, Hf, 1e-12));
}

TEST(GpsUtils, LeverArmOutAndBackHasNoResidual)
{
  // Antenna 1 m ahead of base_link. Driving out (heading 0) and back (heading pi) over the same
  // ground positions, fixes report the antenna. With the lever arm the residuals vanish; without
  // it they are +-1 m along the road (2 m inconsistency at the same place).
  SyntheticWorld w;
  const Eigen::Vector3d lever(1.0, 0.0, 0.0);
  gtsam::Pose3 x0;  // anchor state
  GpsAnchor anchor =
    computeGpsAnchor(x0, lever, w.enuHeading(x0), w.utmOf(x0.transformFrom(gtsam::Point3(lever))), true);
  auto model = gtsam::noiseModel::Isotropic::Sigma(3, 1.0);
  for (double heading : {0.0, M_PI}) {
    gtsam::Pose3 x(gtsam::Rot3::Ypr(heading, 0, 0), gtsam::Point3(50.0, 0.0, 0.0));
    Eigen::Vector3d meas = utmToMapFrame(w.utmOf(x.transformFrom(gtsam::Point3(lever))), anchor.yaw, anchor.offset);
    GpsLeverArmFactor f(1, gtsam::Point3(meas), gtsam::Point3(lever), model);
    EXPECT_LT(f.evaluateError(x).norm(), 1e-6);
    gtsam::GPSFactor g(1, gtsam::Point3(meas), model);
    EXPECT_NEAR(g.evaluateError(x).norm(), 1.0, 1e-6);
  }
}

// ---- innovation gate ----

TEST(GpsUtils, InnovationGateSeparatesJumpFromDrift)
{
  const double gate = 13.8;  // chi2, 2 DOF, 99.9 %
  const double var = 2.0;
  const double ratio = 0.01;
  // A 12.19 m multipath jump 150 m after the previous fix is rejected ...
  EXPECT_GT(gpsInnovationChi2(Eigen::Vector2d(12.19, 0.0), var, var, ratio, 150.0), gate);
  // ... ordinary drift and GPS noise are not ...
  EXPECT_LT(gpsInnovationChi2(Eigen::Vector2d(1.5, -1.0), var, var, ratio, 150.0), gate);
  // ... and after a 1 km outage an 8 m correction is accepted (no lock-out).
  EXPECT_LT(gpsInnovationChi2(Eigen::Vector2d(8.0, 0.0), var, var, ratio, 1000.0), gate);
  // Per-axis variances
  EXPECT_NEAR(gpsInnovationChi2(Eigen::Vector2d(2.0, 3.0), 4.0, 9.0, 0.0, 100.0), 2.0, 1e-12);
}

TEST(GpsUtils, ImuHeadingSeedRecoversMapHeading)
{
  // GPS-ICP seeds yaw = wrap(IMU ENU heading - anchor yaw). With the anchor taken at a turned
  // state, that is the vehicle's map heading at any later pose, including facing the other way.
  SyntheticWorld w;
  gtsam::Pose3 x_k(gtsam::Rot3::Ypr(2.5, 0, 0), gtsam::Point3(30.0, 12.0, 0.0));
  GpsAnchor anchor =
    computeGpsAnchor(x_k, Eigen::Vector3d::Zero(), w.enuHeading(x_k), w.utmOf(x_k.translation()), true);
  for (double map_heading : {0.0, 1.0, M_PI, -2.0}) {
    gtsam::Pose3 x(gtsam::Rot3::Ypr(map_heading, 0, 0), gtsam::Point3(5.0, 5.0, 0.0));
    EXPECT_NEAR(wrapAngle(wrapAngle(w.enuHeading(x) - anchor.yaw) - map_heading), 0.0, 1e-9);
  }
}

// ---- relocalization candidates ----

TEST(GpsUtils, CandidatesIgnoreGpsAltitude)
{
  // A map built without elevation: keyframes at z ~ 0 and anchor z = 0, so the map-frame GPS guess carries the raw
  // altitude (300 m). The horizontal search finds the keyframes near the fix, nearest first.
  std::vector<Eigen::Vector2d> xy;
  for (int i = 0; i < 40; ++i) xy.emplace_back(5.0 * i, 0.0);
  Eigen::Vector3d guess =
    utmToMapFrame(Eigen::Vector3d(500052.0, 4800001.0, 300.0), 0.0, Eigen::Vector3d(500000.0, 4800000.0, 0.0));
  EXPECT_NEAR(guess.z(), 300.0, 1e-9);

  auto c = horizontalCandidates(xy, guess.head<2>(), 30.0);
  ASSERT_FALSE(c.empty());
  EXPECT_EQ(c.front(), 10);  // (50, 0) is nearest to (52, 1)
  EXPECT_EQ(c.size(), 12u);  // x in [25, 80]
  for (int i : c) EXPECT_LE((xy[i] - guess.head<2>()).norm(), 30.0);
  for (size_t k = 1; k < c.size(); ++k) {
    EXPECT_LE((xy[c[k - 1]] - guess.head<2>()).norm(), (xy[c[k]] - guess.head<2>()).norm());
  }
}

TEST(GpsUtils, AmbiguityCheck)
{
  const double ratio = 1.5, dist = 2.0, angle = 20.0 * M_PI / 180.0;
  gtsam::Pose3 a(gtsam::Rot3::Ypr(0.1, 0, 0), gtsam::Point3(10, 5, 0));
  gtsam::Pose3 a_near(gtsam::Rot3::Ypr(0.12, 0, 0), gtsam::Point3(10.3, 5.1, 0));  // same pose, other seed
  gtsam::Pose3 rotated(gtsam::Rot3::Ypr(0.1 + M_PI, 0, 0), gtsam::Point3(10.5, 5, 0));
  gtsam::Pose3 shifted(gtsam::Rot3::Ypr(0.1, 0, 0), gtsam::Point3(13.5, 5, 0));

  EXPECT_FALSE(isAmbiguousMatch({{a, 0.2}}, ratio, dist, angle));
  EXPECT_FALSE(isAmbiguousMatch({{a, 0.2}, {a_near, 0.21}}, ratio, dist, angle));  // converged to the same pose
  EXPECT_FALSE(isAmbiguousMatch({{a, 0.2}, {rotated, 3.1}}, ratio, dist, angle));  // clear winner
  EXPECT_TRUE(isAmbiguousMatch({{a, 0.2}, {rotated, 0.25}}, ratio, dist, angle));  // corridor: both fit
  EXPECT_TRUE(isAmbiguousMatch({{shifted, 0.25}, {a, 0.2}}, ratio, dist, angle));
}

TEST(GpsUtils, CandidatesBinnedAndCapped)
{
  // 20 passes over the same 60 m of road, keyframes every 5 m with a per-pass offset: the radius
  // holds ~240 keyframes, binning keeps one per 2 m cell and the cap bounds the submap.
  std::vector<Eigen::Vector2d> xy;
  for (int lap = 0; lap < 20; ++lap) {
    for (int i = 0; i < 13; ++i) xy.emplace_back(5.0 * i + 0.13 * lap, 0.05 * lap);
  }
  const Eigen::Vector2d q(30.0, 0.0);
  auto all = horizontalCandidates(xy, q, 30.0);
  auto binned = horizontalCandidates(xy, q, 30.0, 2.0);
  auto capped = horizontalCandidates(xy, q, 30.0, 2.0, 10);
  EXPECT_GT(all.size(), 200u);
  EXPECT_LT(binned.size(), 50u);
  EXPECT_EQ(capped.size(), 10u);
  EXPECT_EQ(capped.front(), all.front());  // the nearest keyframe is always kept
  for (size_t a = 0; a < binned.size(); ++a) {
    for (size_t b = a + 1; b < binned.size(); ++b) {
      const bool same_bin = std::floor(xy[binned[a]].x() / 2.0) == std::floor(xy[binned[b]].x() / 2.0) &&
                            std::floor(xy[binned[a]].y() / 2.0) == std::floor(xy[binned[b]].y() / 2.0);
      EXPECT_FALSE(same_bin);
    }
  }
}

TEST(GpsUtils, RigidFitSeparatesHeadingErrorFromOutliers)
{
  // Odometry positions along a straight 60 m drive; GPS = the same track rotated 10 deg about the
  // anchor and shifted (anchor heading error + drift): consistent up to a rigid motion.
  std::vector<Eigen::Vector2d> odom, gps, var;
  const double eps = 10.0 * M_PI / 180.0;
  for (int k = 0; k < 13; ++k) {
    const double d = 25.0 + 5.0 * k;
    odom.emplace_back(d, 0.0);
    gps.emplace_back(d * std::cos(eps) + 3.0, d * std::sin(eps) - 2.0);
    var.emplace_back(1.0, 1.0);
  }
  EXPECT_LT(rigidFit2DMaxChi2(odom, gps, var), 1e-9);

  // One 12 m multipath jump inside the window breaks the fit.
  auto jumped = gps;
  jumped[6].x() += 12.0;
  EXPECT_GT(rigidFit2DMaxChi2(odom, jumped, var), 13.8);

  // A stale position repeated while the vehicle drives on is not a rigid motion of the track.
  std::vector<Eigen::Vector2d> stale(gps.size(), gps.front());
  EXPECT_GT(rigidFit2DMaxChi2(odom, stale, var), 13.8);

  EXPECT_EQ(rigidFit2DMaxChi2({odom[0]}, {gps[0]}, {var[0]}), 0.0);  // too few points
}

TEST(GpsUtils, YawSeedsFallBackToTheSweep)
{
  const double heading = 1.0;
  const double base = -0.5;
  auto imu_only = relocalizationYawSeeds(heading, base, 8, false);
  ASSERT_EQ(imu_only.size(), 1u);
  EXPECT_DOUBLE_EQ(imu_only[0], heading);

  auto with_sweep = relocalizationYawSeeds(heading, base, 8, true);
  ASSERT_EQ(with_sweep.size(), 9u);
  EXPECT_DOUBLE_EQ(with_sweep[0], heading);  // the heading stays a candidate
  EXPECT_DOUBLE_EQ(with_sweep[1], base);

  auto no_heading = relocalizationYawSeeds(std::nullopt, base, 8, false);
  ASSERT_EQ(no_heading.size(), 8u);
  EXPECT_NEAR(wrapAngle(no_heading[4] - base), M_PI, 1e-12);
  EXPECT_EQ(relocalizationYawSeeds(std::nullopt, base, 0, false).size(), 1u);
}

}  // namespace

TEST(GpsUtils, HeadingSpreadSeedsRunOnlyWhenTheyCanHelp)
{
  // The heading -/+ spread seeds run when the heading seed's accepted result scores badly, or when nothing is accepted
  // on the first IMU attempt of a series or in a sweep. Not after a good heading-seed result, not when a sweep seed is
  // accepted, and not again on the repeated attempts of a wrong heading.
  const double e = 0.15;
  EXPECT_FALSE(wantHeadingSpreadSeeds(true, true, true, 0.123, e, true));  // good heading-seed fit
  EXPECT_TRUE(wantHeadingSpreadSeeds(true, true, true, 0.207, e, false));  // accepted, but maybe a local minimum
  EXPECT_TRUE(wantHeadingSpreadSeeds(true, true, false, 3.8, e, true));  // rejected, first attempt
  EXPECT_FALSE(wantHeadingSpreadSeeds(true, true, false, 12.4, e, false));  // rejected again (wrong heading)
  EXPECT_TRUE(wantHeadingSpreadSeeds(false, false, false, 0.0, e, true));  // nothing converged, first attempt
  EXPECT_FALSE(wantHeadingSpreadSeeds(false, false, false, 0.0, e, false));
  EXPECT_FALSE(wantHeadingSpreadSeeds(true, false, true, 0.195, e, true));  // a sweep seed is accepted
  EXPECT_TRUE(wantHeadingSpreadSeeds(true, false, false, 2.5, e, true));  // sweep, nothing accepted
  EXPECT_TRUE(wantHeadingSpreadSeeds(true, true, true, 0.05, 0.0, false));  // <= 0: always
}

TEST(GpsUtils, GpsIcpJudgesTheBestGpsPlausibleSeed)
{
  // A seed that slid 12 m along the road (outside the GPS tolerance) scores 0.18, the heading seed at the right pose
  // 0.22: the right one is judged.
  EXPECT_EQ(gpsIcpSeedToJudge({0.22, 0.18}, {true, false}, 1.5), 0u);
  // A GPS-implausible result that fits clearly better than every plausible one is judged, so that the GPS check rejects
  // the attempt.
  EXPECT_EQ(gpsIcpSeedToJudge({0.40, 0.18}, {true, false}, 1.5), 1u);
  // All plausible, or none: the best overall; ties keep the first.
  EXPECT_EQ(gpsIcpSeedToJudge({0.30, 0.20, 0.20}, {true, true, true}, 1.5), 1u);
  EXPECT_EQ(gpsIcpSeedToJudge({0.30, 0.20}, {false, false}, 1.5), 1u);
  // ambiguity_ratio <= 1: the best overall.
  EXPECT_EQ(gpsIcpSeedToJudge({0.22, 0.18}, {true, false}, 1.0), 1u);
  EXPECT_EQ(gpsIcpSeedToJudge({}, {}, 1.5), 0u);
}

TEST(GpsUtils, DisagreementStreakNeedsDistanceAndSurvivesShortAgreement)
{
  // Lost once disagreeing checks cover lost_distance (and min_samples). A few agreeing checks (< reset_distance) do not
  // end the streak, sustained agreement does. Standing still adds no length.
  GpsDisagreementStreak s;
  const double reset = 5.0, lost = 50.0;
  for (double path = 0.0; path <= 40.0; path += 1.0) s.update(path, true, reset);
  EXPECT_FALSE(s.lost(lost, 5));
  for (int i = 0; i < 100; ++i) s.update(40.0, true, reset);  // stopped: no length
  EXPECT_DOUBLE_EQ(s.length(), 40.0);
  for (double path = 41.0; path <= 44.0; path += 1.0) s.update(path, false, reset);  // 3 m of agreement
  for (double path = 45.0; path <= 50.0; path += 1.0) s.update(path, true, reset);
  EXPECT_TRUE(s.lost(lost, 5));
  EXPECT_FALSE(s.lost(lost, 1000));  // too few checks
  for (double path = 51.0; path <= 56.0; path += 1.0) s.update(path, false, reset);  // 5 m of agreement
  EXPECT_FALSE(s.since.has_value());
  EXPECT_FALSE(s.lost(lost, 5));
  EXPECT_DOUBLE_EQ(s.length(), 0.0);
}

TEST(Utm, EnuIsTrueMetresWhereTheGridIsNot)
{
  // 43.47 N, 36 km east of zone 17's central meridian, ~300 m above the ellipsoid: UTM grid distances are 0.043 % short
  // of the true ones; the tangent plane keeps them.
  const double lat0 = 43.4722624, lon0 = -80.5488512, h = 306.0;
  EXPECT_LT(geodeticToEnu(lat0, lon0, 0.0, lat0, lon0, 0.0).norm(), 1e-9);
  for (const auto & [dlat, dlon] :
       std::vector<std::pair<double, double>>{{0.0, 0.0124}, {0.009, 0.0}, {-0.006, -0.009}})
  {
    const Eigen::Vector3d a = geodeticToEcef(lat0, lon0, h), b = geodeticToEcef(lat0 + dlat, lon0 + dlon, h);
    const Eigen::Vector3d enu = geodeticToEnu(lat0 + dlat, lon0 + dlon, h, lat0, lon0, h);
    EXPECT_NEAR(enu.norm(), (b - a).norm(), 1e-6);  // exact: a rotation of the ECEF difference
    const auto ua = latLonToUtm(lat0, lon0, h, 17, true), ub = latLonToUtm(lat0 + dlat, lon0 + dlon, h, 17, true);
    const double grid = std::hypot(ub.easting - ua.easting, ub.northing - ua.northing);
    const double horizontal = enu.head<2>().norm();
    EXPECT_GT(horizontal, 700.0);
    EXPECT_NEAR(grid / horizontal, 0.99957, 0.00002);  // point scale 0.99962 x height factor 0.99995
  }
}

TEST(Utm, EnuHeadingCorrectionFollowsTheMeridians)
{
  const double lat0 = 43.47, lon0 = -80.54;
  EXPECT_DOUBLE_EQ(enuHeadingCorrection(lon0, lat0, lon0), 0.0);
  // 1.2 km east: the local east axis, seen in the origin's frame, is turned by ~sin(lat) * dlon.
  const double lat = 43.471, lon = -80.525;
  const Eigen::Vector3d p = geodeticToEnu(lat, lon, 0.0, lat0, lon0, 0.0);
  const Eigen::Vector3d q = geodeticToEnu(lat, lon + 1e-4, 0.0, lat0, lon0, 0.0);
  const double east_axis_yaw = std::atan2(q.y() - p.y(), q.x() - p.x());
  EXPECT_NEAR(enuHeadingCorrection(lon, lat0, lon0), east_axis_yaw, 2e-6);
  EXPECT_NEAR(enuHeadingCorrection(lon, lat0, lon0) * 180.0 / M_PI, 0.015 * std::sin(lat0 * M_PI / 180.0), 1e-4);
}

TEST(GpsUtils, StoredAnchorIsEnuWhenPresentAndTheGridOtherwise)
{
  const std::array<double, 5> utm{-552094.0, 4811594.8, 304.4, 171.0, -0.2};
  const std::array<double, 5> enu{-0.58, 0.01, 304.4, 2.0, -0.205};
  const Eigen::Vector3d origin(43.4722624, -80.5488512, 0.0);

  // Only utm_to_map stored: the UTM grid.
  auto old_map = storedGpsAnchor(utm, std::nullopt, std::nullopt);
  ASSERT_TRUE(old_map.has_value());
  EXPECT_EQ(old_map->frame.convention, kGpsAnchorUtmGrid);
  EXPECT_EQ(old_map->frame.utm_zone, 17);
  EXPECT_TRUE(old_map->frame.utm_north);
  EXPECT_DOUBLE_EQ(old_map->anchor.yaw, -0.2);
  EXPECT_DOUBLE_EQ(old_map->anchor.offset.x(), -552094.0);

  auto new_map = storedGpsAnchor(utm, enu, origin);
  ASSERT_TRUE(new_map.has_value());
  EXPECT_EQ(new_map->frame.convention, kGpsAnchorEnu);
  EXPECT_DOUBLE_EQ(new_map->frame.lat0, origin.x());
  EXPECT_DOUBLE_EQ(new_map->frame.lon0, origin.y());
  EXPECT_DOUBLE_EQ(new_map->anchor.yaw, -0.205);
  EXPECT_DOUBLE_EQ(new_map->anchor.offset.x(), -0.58);
  EXPECT_EQ(new_map->frame.utm_zone, 17);

  // An unknown convention or a missing origin falls back to the grid anchor, with a reason.
  std::string note;
  std::array<double, 5> future = enu;
  future[3] = 3.0;
  auto fallback = storedGpsAnchor(utm, future, origin, &note);
  ASSERT_TRUE(fallback.has_value());
  EXPECT_EQ(fallback->frame.convention, kGpsAnchorUtmGrid);
  EXPECT_FALSE(note.empty());
  note.clear();
  EXPECT_EQ(storedGpsAnchor(utm, enu, std::nullopt, &note)->frame.convention, kGpsAnchorUtmGrid);
  EXPECT_FALSE(note.empty());

  std::array<double, 5> bad = utm;
  bad[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(storedGpsAnchor(bad, std::nullopt, std::nullopt).has_value());
  EXPECT_FALSE(storedGpsAnchor(std::nullopt, std::nullopt, std::nullopt).has_value());
}

TEST(GpsUtils, UtmApproximationMatchesTheEnuAnchorAtItsOrigin)
{
  // The utm->map TF and readers of utm_to_map get the grid anchor that agrees with the ENU anchor
  // at the origin; 1 km away they differ by the grid scale (~0.4 m).
  GpsAnchorFrame frame;
  frame.convention = kGpsAnchorEnu;
  frame.lat0 = 43.4722624;
  frame.lon0 = -80.5488512;
  const double alt = 306.0;
  const gtsam::Pose3 state(gtsam::Rot3::Yaw(0.3), gtsam::Point3(12.0, -4.0, 0.5));
  const double heading = 0.3 + 0.2;  // true heading at the origin
  const GpsAnchor enu_anchor =
    computeGpsAnchor(state, Eigen::Vector3d::Zero(), heading, frame.project(frame.lat0, frame.lon0, alt), true);
  const UtmCoordinate o = latLonToUtm(frame.lat0, frame.lon0, alt, 17, true);
  const double conv = utmGridConvergence(frame.lat0, frame.lon0, 17);
  const GpsAnchor utm_anchor = utmApproximation(enu_anchor, Eigen::Vector2d(o.easting, o.northing), conv);
  EXPECT_NEAR(utm_anchor.yaw, enu_anchor.yaw + conv, 1e-12);

  auto mapOf = [&](double lat, double lon, bool grid) {
    if (!grid) return utmToMapFrame(frame.project(lat, lon, alt), enu_anchor.yaw, enu_anchor.offset);
    const UtmCoordinate u = latLonToUtm(lat, lon, alt, 17, true);
    return utmToMapFrame(Eigen::Vector3d(u.easting, u.northing, u.altitude), utm_anchor.yaw, utm_anchor.offset);
  };
  const Eigen::Vector3d at_origin_enu = mapOf(frame.lat0, frame.lon0, false);
  EXPECT_LT((at_origin_enu - state.translation()).norm(), 1e-6);
  EXPECT_LT((mapOf(frame.lat0, frame.lon0, true) - at_origin_enu).norm(), 1e-6);
  const double away =
    (mapOf(frame.lat0 + 0.006, frame.lon0 + 0.009, true) - mapOf(frame.lat0 + 0.006, frame.lon0 + 0.009, false))
      .head<2>()
      .norm();
  EXPECT_GT(away, 0.25);  // ~0.43 m per km, 0.95 km away
  EXPECT_LT(away, 0.6);
}

}  // namespace eidos
