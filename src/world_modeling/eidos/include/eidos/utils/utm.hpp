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

#include <cmath>
#include <Eigen/Core>

namespace eidos
{

/// @brief UTM coordinate produced by WGS84-to-UTM conversion.
struct UtmCoordinate
{
  double easting;  ///< UTM easting in meters.
  double northing;  ///< UTM northing in meters (includes 10,000,000 m offset for southern hemisphere).
  double altitude;  ///< Altitude in meters (pass-through from input).
  int zone;  ///< UTM zone number (1--60).
  bool is_north;  ///< True if the coordinate is in the northern hemisphere.
};

/// @brief Normalise a longitude in degrees to [-180, 180).
inline double normalizeLongitude(double lon_deg)
{
  double lon = std::fmod(lon_deg + 180.0, 360.0);
  if (lon < 0.0) lon += 360.0;
  return lon - 180.0;
}

/**
 * @brief Whether a WGS84 latitude/longitude can be projected to UTM.
 * @return True if both are finite and the latitude is inside the UTM band [-80, 84] degrees.
 */
inline bool isValidUtmLatLon(double lat_deg, double lon_deg)
{
  return std::isfinite(lat_deg) && std::isfinite(lon_deg) && lat_deg >= -80.0 && lat_deg <= 84.0;
}

/// @brief UTM zone (1--60) that contains a longitude in degrees.
inline int utmZoneForLongitude(double lon_deg)
{
  int zone = static_cast<int>((normalizeLongitude(lon_deg) + 180.0) / 6.0) + 1;
  return zone < 1 ? 1 : (zone > 60 ? 60 : zone);
}

/// @brief Central meridian of a UTM zone, in degrees.
inline double utmCentralMeridian(int zone)
{
  return (zone - 1) * 6.0 - 180.0 + 3.0;
}

/**
 * @brief UTM grid convergence at a point, as the yaw (rad, counter-clockwise) to add to a true ENU
 *        heading to get the same direction in the zone's grid (easting, northing) axes.
 *
 * Grid north is parallel to the zone's central meridian, true north points along the local
 * meridian; they differ by atan(tan(lon - lon0) * sin(lat)), up to about 2-3 deg at a zone edge.
 * An IMU heading is relative to true north, UTM fixes are in grid axes.
 *
 * @param lat_deg Latitude in degrees.
 * @param lon_deg Longitude in degrees.
 * @param zone UTM zone (1--60) whose grid the heading is wanted in.
 */
inline double utmGridConvergence(double lat_deg, double lon_deg, int zone)
{
  constexpr double deg2rad = M_PI / 180.0;
  const double dlon = normalizeLongitude(lon_deg - utmCentralMeridian(zone)) * deg2rad;
  return std::atan(std::tan(dlon) * std::sin(lat_deg * deg2rad));
}

/**
 * @brief WGS84 geodetic position to Earth-centred, Earth-fixed coordinates (m).
 * @param lat_deg Latitude in degrees.
 * @param lon_deg Longitude in degrees.
 * @param h Height above the ellipsoid (m).
 */
inline Eigen::Vector3d geodeticToEcef(double lat_deg, double lon_deg, double h)
{
  constexpr double a = 6378137.0;
  constexpr double f = 1.0 / 298.257223563;
  constexpr double e2 = 2.0 * f - f * f;
  constexpr double deg2rad = M_PI / 180.0;
  const double sl = std::sin(lat_deg * deg2rad), cl = std::cos(lat_deg * deg2rad);
  const double so = std::sin(lon_deg * deg2rad), co = std::cos(lon_deg * deg2rad);
  const double n = a / std::sqrt(1.0 - e2 * sl * sl);
  return Eigen::Vector3d((n + h) * cl * co, (n + h) * cl * so, (n * (1.0 - e2) + h) * sl);
}

/**
 * @brief Position (east, north, up) in metres in the local tangent frame at an origin.
 *
 * Exact: the ECEF difference rotated into the origin's east/north/up axes, so horizontal distances are
 * true distances at the points' height. UTM grid distances are not: the point scale is 0.9996 on the
 * central meridian and up to ~1.001 at a zone edge, and the grid ignores the height.
 * Up drops below the height by the Earth's curvature (~d^2 / 2R: 0.08 m at 1 km).
 *
 * @param lat_deg, lon_deg, h Point (deg, deg, m above the ellipsoid).
 * @param lat0_deg, lon0_deg, h0 Origin of the frame.
 */
inline Eigen::Vector3d geodeticToEnu(
  double lat_deg, double lon_deg, double h, double lat0_deg, double lon0_deg, double h0)
{
  constexpr double deg2rad = M_PI / 180.0;
  const Eigen::Vector3d d = geodeticToEcef(lat_deg, lon_deg, h) - geodeticToEcef(lat0_deg, lon0_deg, h0);
  const double sl = std::sin(lat0_deg * deg2rad), cl = std::cos(lat0_deg * deg2rad);
  const double so = std::sin(lon0_deg * deg2rad), co = std::cos(lon0_deg * deg2rad);
  return Eigen::Vector3d(
    -so * d.x() + co * d.y(),
    -sl * co * d.x() - sl * so * d.y() + cl * d.z(),
    cl * co * d.x() + cl * so * d.y() + sl * d.z());
}

/**
 * @brief Yaw (rad, counter-clockwise) to add to a true ENU heading at a point to get the same
 *        direction in the axes of the tangent frame at an origin (geodeticToEnu()).
 *
 * The meridians converge: the point's east axis is turned by atan2(sin(lat0) sin(dlon), cos(dlon))
 * in the origin's frame (about 0.01 deg per km east-west at 45 deg latitude).
 */
inline double enuHeadingCorrection(double lon_deg, double lat0_deg, double lon0_deg)
{
  constexpr double deg2rad = M_PI / 180.0;
  const double dlon = normalizeLongitude(lon_deg - lon0_deg) * deg2rad;
  return std::atan2(std::sin(lat0_deg * deg2rad) * std::sin(dlon), std::cos(dlon));
}

/**
 * @brief Convert WGS84 lat/lon/alt to UTM coordinates in a given zone and hemisphere.
 *
 * Standard Transverse Mercator projection using WGS84 ellipsoid constants, projected about the
 * central meridian of @p zone even when the point lies outside that zone (the series stays at
 * centimetre accuracy a few degrees past the zone edge). This keeps one map in one frame when a
 * route crosses a zone border or the equator.
 *
 * @param lat_deg Latitude in degrees (positive = north). Check with isValidUtmLatLon() first.
 * @param lon_deg Longitude in degrees (positive = east), any range.
 * @param alt Altitude in meters (passed through unchanged).
 * @param zone UTM zone (1--60) to project into.
 * @param is_north Hemisphere convention: true = no false northing (southern points get a
 *        negative northing), false = 10,000,000 m false northing.
 * @return UtmCoordinate with easting, northing, altitude, and the given zone and hemisphere.
 */
inline UtmCoordinate latLonToUtm(double lat_deg, double lon_deg, double alt, int zone, bool is_north)
{
  // WGS84 ellipsoid constants
  constexpr double a = 6378137.0;  // semi-major axis (m)
  constexpr double f = 1.0 / 298.257223563;  // flattening
  constexpr double e2 = 2.0 * f - f * f;  // first eccentricity squared
  constexpr double e_prime2 = e2 / (1.0 - e2);  // second eccentricity squared
  constexpr double k0 = 0.9996;  // scale factor

  constexpr double deg2rad = M_PI / 180.0;

  double lat_rad = lat_deg * deg2rad;
  // Longitude relative to the zone's central meridian, wrapped to [-180, 180)
  double dlon_rad = normalizeLongitude(lon_deg - utmCentralMeridian(zone)) * deg2rad;

  double sin_lat = std::sin(lat_rad);
  double cos_lat = std::cos(lat_rad);
  double tan_lat = std::tan(lat_rad);

  double N = a / std::sqrt(1.0 - e2 * sin_lat * sin_lat);
  double T = tan_lat * tan_lat;
  double C = e_prime2 * cos_lat * cos_lat;
  double A = cos_lat * dlon_rad;

  double M = a * ((1.0 - e2 / 4.0 - 3.0 * e2 * e2 / 64.0 - 5.0 * e2 * e2 * e2 / 256.0) * lat_rad -
                  (3.0 * e2 / 8.0 + 3.0 * e2 * e2 / 32.0 + 45.0 * e2 * e2 * e2 / 1024.0) * std::sin(2.0 * lat_rad) +
                  (15.0 * e2 * e2 / 256.0 + 45.0 * e2 * e2 * e2 / 1024.0) * std::sin(4.0 * lat_rad) -
                  (35.0 * e2 * e2 * e2 / 3072.0) * std::sin(6.0 * lat_rad));

  double A2 = A * A;
  double A3 = A2 * A;
  double A4 = A3 * A;
  double A5 = A4 * A;
  double A6 = A5 * A;

  double easting =
    k0 * N * (A + (1.0 - T + C) * A3 / 6.0 + (5.0 - 18.0 * T + T * T + 72.0 * C - 58.0 * e_prime2) * A5 / 120.0) +
    500000.0;

  double northing = k0 * (M + N * tan_lat *
                                (A2 / 2.0 + (5.0 - T + 9.0 * C + 4.0 * C * C) * A4 / 24.0 +
                                 (61.0 - 58.0 * T + T * T + 600.0 * C - 330.0 * e_prime2) * A6 / 720.0));

  if (!is_north) {
    northing += 10000000.0;  // southern hemisphere false northing
  }

  return {easting, northing, alt, zone, is_north};
}

/**
 * @brief Convert WGS84 lat/lon/alt to UTM coordinates.
 *
 * Standard Transverse Mercator projection using WGS84 ellipsoid constants.
 * Zone is auto-determined from longitude and the hemisphere from the latitude sign, so two
 * fixes on either side of a zone border or the equator land in different frames. Code that
 * keeps a map frame should use the overload with an explicit zone and hemisphere.
 *
 * @param lat_deg Latitude in degrees (positive = north, negative = south).
 * @param lon_deg Longitude in degrees (positive = east, negative = west).
 * @param alt Altitude in meters (passed through unchanged).
 * @return UtmCoordinate with easting, northing, altitude, zone, and hemisphere.
 * @note Southern hemisphere northing values include the 10,000,000 m offset.
 */
inline UtmCoordinate latLonToUtm(double lat_deg, double lon_deg, double alt)
{
  return latLonToUtm(lat_deg, lon_deg, alt, utmZoneForLongitude(lon_deg), lat_deg >= 0.0);
}

}  // namespace eidos
