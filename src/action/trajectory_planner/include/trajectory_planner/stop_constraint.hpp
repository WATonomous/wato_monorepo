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

#ifndef TRAJECTORY_PLANNER__STOP_CONSTRAINT_HPP_
#define TRAJECTORY_PLANNER__STOP_CONSTRAINT_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "behaviour_msgs/msg/motion_constraint.hpp"
#include "lanelet_msgs/stop_line_geometry.hpp"
#include "nav_msgs/msg/path.hpp"

namespace trajectory_planner
{
struct StopProjection
{
  bool valid{false};
  std::optional<double> arc;
  std::string reason;
};

// All geometry is already in the same frame. Context validation establishes the
// road/deck; the existing local planner and its velocity profile operate in XY.
inline StopProjection projectStopConstraint(
  const nav_msgs::msg::Path & path,
  const std::vector<int64_t> & path_lanelets,
  const std::vector<int64_t> & route,
  const behaviour_msgs::msg::MotionConstraint & constraint,
  double front_extent)
{
  lanelet_msgs::msg::Way line;
  line.id = constraint.stop_line_id;
  line.points = constraint.stop_line;
  std::vector<geometry_msgs::msg::Point> points;
  double path_length = 0, anchor_s = 0, best = std::numeric_limits<double>::infinity();
  for (const auto & pose : path.poses) {
    auto point = pose.pose.position;
    point.z = 0;
    if (!points.empty()) {
      const auto & a = points.back();
      const double dx = point.x - a.x, dy = point.y - a.y, length = std::hypot(dx, dy);
      if (length > 1e-6) {
        const double t = std::clamp(
          ((constraint.front_position.x - a.x) * dx + (constraint.front_position.y - a.y) * dy) / (length * length),
          0.0,
          1.0);
        const double distance =
          std::hypot(constraint.front_position.x - a.x - t * dx, constraint.front_position.y - a.y - t * dy);
        if (distance < best) {
          best = distance;
          anchor_s = path_length + t * length;
        }
      }
      path_length += length;
    }
    points.push_back(point);
  }
  for (auto & point : line.points) point.z = 0;
  if (
    points.size() < 2 || path_lanelets.empty() || line.points.size() < 2 ||
    !std::isfinite(constraint.signed_distance_m) || !std::isfinite(front_extent) || front_extent <= 0 ||
    std::abs(front_extent - constraint.front_offset_m) > 0.05)
    return {false, std::nullopt, "CONSTRAINT_GEOMETRY_OR_FOOTPRINT_INVALID"};
  const auto approach = std::find(route.begin(), route.end(), constraint.approach_lanelet_id);
  const auto last = std::find(route.begin(), route.end(), path_lanelets.back());
  if (approach == route.end() || last == route.end()) return {false, std::nullopt, "CONSTRAINT_ROUTE_SCOPE_INVALID"};
  const bool upstream = last < approach;
  if (upstream) return {true, std::max(0.0, path_length - front_extent - 0.5), "CONSTRAINT_BEYOND_LOCAL_HORIZON"};
  const auto crossings = lanelet_msgs::geometry::referenceLineCrossings(points, line);
  if (crossings.size() > 1) return {false, std::nullopt, "CONSTRAINT_PATH_AMBIGUOUS"};
  if (crossings.size() == 1) return {true, crossings[0].arc_m - front_extent - 0.5, "READY"};
  const bool ends_on_approach = path_lanelets.back() == constraint.approach_lanelet_id;
  if (ends_on_approach && best < 4.5 && anchor_s + constraint.signed_distance_m > path_length + 0.25) {
    // The receding horizon is wholly before the mapped target. Keep a bounded
    // stop at its end until the actual line enters the local path.
    return {true, std::max(0.0, path_length - front_extent - 0.5), "CONSTRAINT_BEYOND_LOCAL_HORIZON"};
  }
  return {false, std::nullopt, "CONSTRAINT_PATH_MISMATCH"};
}
}  // namespace trajectory_planner

#endif  // TRAJECTORY_PLANNER__STOP_CONSTRAINT_HPP_
