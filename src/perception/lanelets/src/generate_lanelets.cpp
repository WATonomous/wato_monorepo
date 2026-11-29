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

#include "lanelets/generate_lanelets.hpp"

#include <lanelet2_core/LaneletMap.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <Eigen/Core>
#include <limits>
#include <vector>

namespace wato::perception::lanelets
{

namespace
{
// An ordered polyline of {x, y} points in the rear axle frame.
using Line = std::vector<std::array<float, 2>>;

// How far to the side of a centerline an edge may be and still bound that lane, in meters.
constexpr float kMinHalfWidth = 0.5f;
constexpr float kMaxHalfWidth = 3.5f;

// Distance from a centerline to an edge, averaged over the centerline's points.
// Positive when the edge is on the left of the driving direction, negative on the right.
float lateralOffset(const Line & centerline, const Line & edge)
{
  float distance_sum = 0.0f;
  float side_sum = 0.0f;
  for (std::size_t i = 0; i < centerline.size(); ++i) {
    const Eigen::Vector2f point(centerline[i].data());
    Eigen::Vector2f to_closest = Eigen::Vector2f::Constant(std::numeric_limits<float>::max());
    float closest_distance = std::numeric_limits<float>::max();

    for (std::size_t j = 1; j < edge.size(); ++j) {
      const Eigen::Vector2f start(edge[j - 1].data());
      const Eigen::Vector2f segment = Eigen::Vector2f(edge[j].data()) - start;
      const float length_sq = segment.squaredNorm();
      const float t = length_sq > 0.0f ? std::clamp((point - start).dot(segment) / length_sq, 0.0f, 1.0f) : 0.0f;
      const Eigen::Vector2f offset = start + t * segment - point;

      if (offset.norm() < closest_distance) {
        closest_distance = offset.norm();
        to_closest = offset;
      }
    }

    const std::size_t next = std::min(i + 1, centerline.size() - 1);
    const std::size_t previous = next - 1;
    const Eigen::Vector2f heading =
      Eigen::Vector2f(centerline[next].data()) - Eigen::Vector2f(centerline[previous].data());
    distance_sum += closest_distance;
    side_sum += heading.x() * to_closest.y() - heading.y() * to_closest.x();  // 2D cross product
  }
  return std::copysign(distance_sum / centerline.size(), side_sum);
}

// The edge nearest to the centerline on one side (+1 left, -1 right), or nullptr if there is none.
const Line * nearestEdge(const Line & centerline, const std::vector<Line> & edges, float side)
{
  const Line * nearest = nullptr;
  float nearest_distance = kMaxHalfWidth;
  for (const auto & edge : edges) {
    if (edge.size() < 2) continue;

    const float distance = side * lateralOffset(centerline, edge);
    if (distance >= kMinHalfWidth && distance <= nearest_distance) {
      nearest = &edge;
      nearest_distance = distance;
    }
  }
  return nearest;
}

// Returns the edge ordered in the same direction as the centerline, as Lanelet2 expects.
Line alignWith(const Line & centerline, Line edge)
{
  const Eigen::Vector2f lane = Eigen::Vector2f(centerline.back().data()) - Eigen::Vector2f(centerline.front().data());
  const Eigen::Vector2f bound = Eigen::Vector2f(edge.back().data()) - Eigen::Vector2f(edge.front().data());
  if (lane.dot(bound) < 0.0f) std::reverse(edge.begin(), edge.end());
  return edge;
}

lanelet::LineString3d toMapLineString(const Line & line, const Matrix4 & ego_to_map)
{
  lanelet::LineString3d line_string(lanelet::utils::getId());
  for (const auto & point : line)
    line_string.push_back(
      lanelet::Point3d(lanelet::utils::getId(), LaneletsCore::toMap(point[0], point[1], ego_to_map)));
  return line_string;
}
}  // namespace

lanelet::Lanelets generateLanelets(
  const std::vector<semvecnet::postprocessing::Polyline> & polylines, const Matrix4 & ego_to_map)
{
  std::vector<Line> centerlines;
  std::vector<Line> edges;  // Boundaries and dividers: either can bound a lane.

  for (const auto & polyline : polylines) {
    // Model frame (x right, y forward, origin at lidar) -> rear axle frame (x forward, y left)
    const auto points = LaneletsCore::toRearAxlePoints(polyline.points);
    const Line line(points.begin(), points.end());

    switch (polyline.label) {
      case 0:  // divider
      case 2:  // boundary
        edges.push_back(line);
        break;
      case 3:  // centerline
        centerlines.push_back(line);
        break;
      default:  // pedestrian crossings are ignored for now
        break;
    }
  }

  // One lanelet per centerline that has an edge on both sides, in the map frame. The
  // centerline's point order is taken as the driving direction.
  lanelet::Lanelets lanelets;
  for (const auto & centerline : centerlines) {
    const Line * left = nearestEdge(centerline, edges, 1.0f);
    const Line * right = nearestEdge(centerline, edges, -1.0f);
    if (left == nullptr || right == nullptr) continue;

    lanelet::Lanelet lanelet(
      lanelet::utils::getId(),
      toMapLineString(alignWith(centerline, *left), ego_to_map),
      toMapLineString(alignWith(centerline, *right), ego_to_map));

    // Keep the model's centerline instead of the one Lanelet2 would derive from the bounds.
    lanelet.setCenterline(toMapLineString(centerline, ego_to_map));
    lanelets.push_back(lanelet);
  }
  return lanelets;
}

}  // namespace wato::perception::lanelets
