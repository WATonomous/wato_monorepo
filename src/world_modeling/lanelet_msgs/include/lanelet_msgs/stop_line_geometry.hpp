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

#ifndef LANELET_MSGS__STOP_LINE_GEOMETRY_HPP_
#define LANELET_MSGS__STOP_LINE_GEOMETRY_HPP_

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "lanelet_msgs/msg/regulatory_element.hpp"

namespace lanelet_msgs::geometry
{
using Point = geometry_msgs::msg::Point;

struct Crossing
{
  double arc_m{0};
  Point point;
};

inline bool finite(const Point & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

// Return positive geometric intersections with the selected approach centerline.
// Labels on a shared relation are not evidence that every ref_line belongs to
// every associated lanelet. Reject longitudinal/degenerate/elevated lines.
inline std::vector<Crossing> referenceLineCrossings(const std::vector<Point> & centerline, const msg::Way & line)
{
  if (
    centerline.size() < 2 || line.points.size() < 2 || !std::all_of(centerline.begin(), centerline.end(), finite) ||
    !std::all_of(line.points.begin(), line.points.end(), finite))
    return {};
  double line_length = 0;
  for (size_t i = 1; i < line.points.size(); ++i) {
    line_length += std::hypot(line.points[i].x - line.points[i - 1].x, line.points[i].y - line.points[i - 1].y);
  }
  if (line_length < 0.5) return {};
  std::vector<Crossing> crossings;
  double arc = 0;
  for (size_t i = 1; i < centerline.size(); ++i) {
    const auto & p = centerline[i - 1];
    const auto & q = centerline[i];
    const double rx = q.x - p.x, ry = q.y - p.y;
    const double length = std::hypot(rx, ry);
    if (length < 1e-6) continue;
    for (size_t j = 1; j < line.points.size(); ++j) {
      const auto & a = line.points[j - 1];
      const auto & b = line.points[j];
      const double sx = b.x - a.x, sy = b.y - a.y;
      const double width = std::hypot(sx, sy);
      const double determinant = rx * sy - ry * sx;
      if (width < 1e-6 || std::abs(determinant) < 0.5 * length * width) continue;
      const double dx = a.x - p.x, dy = a.y - p.y;
      const double t = (dx * sy - dy * sx) / determinant;
      const double u = (dx * ry - dy * rx) / determinant;
      constexpr double epsilon = 1e-6;
      if (t < -epsilon || t > 1 + epsilon || u < -epsilon || u > 1 + epsilon) continue;
      const double z = p.z + t * (q.z - p.z);
      if (std::abs(z - (a.z + u * (b.z - a.z))) > 0.5) continue;
      Crossing crossing;
      crossing.arc_m = arc + std::clamp(t, 0.0, 1.0) * length;
      crossing.point.x = p.x + t * rx;
      crossing.point.y = p.y + t * ry;
      crossing.point.z = z;
      // Shared vertices can appear in two adjacent segments of either polyline.
      if (std::none_of(crossings.begin(), crossings.end(), [&](const auto & previous) {
            return std::abs(previous.arc_m - crossing.arc_m) < 1e-4;
          }))
        crossings.push_back(crossing);
    }
    arc += length;
  }
  return crossings;
}

enum class StopLineStatus
{
  Missing,
  Valid,
  Ambiguous
};

struct StopLineResolution
{
  StopLineStatus status{StopLineStatus::Missing};
  std::optional<msg::Way> line;
  Crossing crossing;
};

inline StopLineResolution resolveStopLine(
  const std::vector<Point> & approach, const msg::RegulatoryElement & regulatory)
{
  StopLineResolution result;
  for (const auto & reference : regulatory.ref_lines) {
    const auto crossings = referenceLineCrossings(approach, reference.way);
    if (crossings.empty()) continue;
    if (crossings.size() != 1 || result.line) {
      result.status = StopLineStatus::Ambiguous;
      result.line.reset();
      return result;
    }
    result.line = reference.way;
    result.crossing = crossings[0];
    result.status = StopLineStatus::Valid;
  }
  return result;
}
}  // namespace lanelet_msgs::geometry

#endif  // LANELET_MSGS__STOP_LINE_GEOMETRY_HPP_
