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

#include "world_model/lanelet_handler.hpp"

#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_routing/Route.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <queue>
#include <set>
#include <string>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "lanelet_msgs/stop_line_geometry.hpp"

namespace world_model
{

bool LaneletHandler::loadMap(
  const std::string & osm_path,
  const MapConfig & config,
  const std::optional<geometry_msgs::msg::Transform> & projected_to_map)
{
  try {
    auto projector = std::make_unique<MapProjector>(config, projected_to_map);
    auto map = lanelet::load(osm_path, *projector);
    if (!map || map->laneletLayer.empty()) {
      return false;
    }

    // Create traffic rules for vehicles
    auto traffic_rules =
      lanelet::traffic_rules::TrafficRulesFactory::create(lanelet::Locations::Germany, lanelet::Participants::Vehicle);

    // Build routing graph
    auto routing_graph = lanelet::routing::RoutingGraph::build(*map, *traffic_rules);

    // Publish a complete map only after projection, alignment, and routing succeed.
    projector_ = std::move(projector);
    traffic_rules_ = std::move(traffic_rules);
    routing_graph_ = std::move(routing_graph);
    map_ = std::move(map);
    {
      std::lock_guard<std::mutex> lock(route_mutex_);
      ++map_revision_;
      ++route_revision_;
      active_route_.clear();
      goal_lanelet_id_ = -1;
      route_candidate_.reset();
      candidate_lanelets_.clear();
      committed_candidate_id_.clear();
    }

    return true;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("lanelet_handler"), "Map load exception: %s", e.what());
    return false;
  }
}

std::optional<lanelet::ConstLanelet> LaneletHandler::findNearestLanelet(const geometry_msgs::msg::Point & point) const
{
  if (!map_) {
    return std::nullopt;
  }

  lanelet::BasicPoint2d search_point(point.x, point.y);
  double min_dist = std::numeric_limits<double>::max();
  std::optional<lanelet::ConstLanelet> nearest;

  for (const auto & ll : map_->laneletLayer) {
    double dist = lanelet::geometry::distance2d(ll, search_point);
    if (dist < min_dist) {
      min_dist = dist;
      nearest = ll;
    }
  }

  return nearest;
}

std::optional<int64_t> LaneletHandler::findNearestLaneletId(const geometry_msgs::msg::Point & point) const
{
  auto nearest = findNearestLanelet(point);
  if (nearest.has_value()) {
    return nearest->id();
  }
  return std::nullopt;
}

std::optional<int64_t> LaneletHandler::findCurrentLaneletId(
  const geometry_msgs::msg::Point & point,
  double heading_rad,
  double route_priority_threshold_m,
  double heading_search_radius_m,
  std::optional<int64_t> previous_lanelet_id,
  bool use_ego_route) const
{
  if (!map_) {
    return std::nullopt;
  }

  lanelet::BasicPoint2d search_point(point.x, point.y);

  // Compute ego heading vector (shared by BFS and brute-force scoring)
  double ego_dx = std::cos(heading_rad);
  double ego_dy = std::sin(heading_rad);

  // Helper lambda: score a lanelet by heading alignment weighted by distance
  auto scoreLanelet = [&](const lanelet::ConstLanelet & ll) -> double {
    auto centerline = ll.centerline2d();
    if (centerline.size() < 2) {
      return -1.0;
    }

    double min_dist = std::numeric_limits<double>::max();
    size_t closest_idx = 0;
    for (size_t i = 0; i < centerline.size(); ++i) {
      double dx = centerline[i].x() - point.x;
      double dy = centerline[i].y() - point.y;
      double dist = dx * dx + dy * dy;
      if (dist < min_dist) {
        min_dist = dist;
        closest_idx = i;
      }
    }

    size_t next_idx = std::min(closest_idx + 1, centerline.size() - 1);
    size_t prev_idx = closest_idx > 0 ? closest_idx - 1 : 0;
    double tangent_dx = centerline[next_idx].x() - centerline[prev_idx].x();
    double tangent_dy = centerline[next_idx].y() - centerline[prev_idx].y();
    double tangent_len = std::sqrt(tangent_dx * tangent_dx + tangent_dy * tangent_dy);
    if (tangent_len < 1e-6) {
      return -1.0;
    }
    tangent_dx /= tangent_len;
    tangent_dy /= tangent_len;

    double alignment = std::abs(ego_dx * tangent_dx + ego_dy * tangent_dy);
    double dist_weight = 1.0 / (1.0 + std::sqrt(min_dist));
    return alignment * dist_weight;
  };

  // 1. If route exists, find the closest route lanelet to ego
  std::vector<lanelet::ConstLanelet> active_route_snapshot;
  {
    std::lock_guard<std::mutex> lock(route_mutex_);
    active_route_snapshot = active_route_;
  }

  if (use_ego_route && !active_route_snapshot.empty()) {
    int64_t best_id = -1;
    double best_dist = std::numeric_limits<double>::max();
    for (const auto & ll : active_route_snapshot) {
      double dist = lanelet::geometry::distanceToCenterline2d(ll, search_point);
      if (dist < best_dist) {
        best_dist = dist;
        best_id = ll.id();
      }
    }

    // Route preference must not hide a completed legal lane change.
    if (
      best_id >= 0 && best_dist <= route_priority_threshold_m &&
      lanelet::geometry::distance2d(*getLaneletById(best_id), search_point) < 0.1)
    {
      return best_id;
    }
  }

  // 2. BFS from previous lanelet: check self + 1-level neighbors
  if (previous_lanelet_id.has_value() && routing_graph_) {
    auto prev_ll = getLaneletById(*previous_lanelet_id);
    if (prev_ll.has_value()) {
      // Collect BFS candidates: previous lanelet + following + left + right
      std::vector<lanelet::ConstLanelet> bfs_candidates;
      bfs_candidates.push_back(*prev_ll);

      for (const auto & successor : routing_graph_->following(*prev_ll)) {
        bfs_candidates.push_back(successor);
      }
      auto left = routing_graph_->left(*prev_ll);
      if (left) {
        bfs_candidates.push_back(*left);
      }
      auto right = routing_graph_->right(*prev_ll);
      if (right) {
        bfs_candidates.push_back(*right);
      }

      // Filter by distance threshold and score by heading alignment
      int64_t best_bfs_id = -1;
      double best_bfs_score = -1.0;

      for (const auto & ll : bfs_candidates) {
        double dist = lanelet::geometry::distance2d(ll, search_point);
        if (dist > heading_search_radius_m) {
          continue;
        }
        double score = scoreLanelet(ll);
        if (score > best_bfs_score) {
          best_bfs_score = score;
          best_bfs_id = ll.id();
        }
      }

      if (best_bfs_id >= 0) {
        return best_bfs_id;
      }
    }
  }

  // 3. Fallback: brute-force radius search with heading alignment
  auto nearby = getLaneletsInRadius(point, heading_search_radius_m);
  if (nearby.empty()) {
    return findNearestLaneletId(point);  // Ultimate fallback
  }

  int64_t best_id = -1;
  double best_score = -1.0;

  for (const auto & ll : nearby) {
    double score = scoreLanelet(ll);
    if (score > best_score) {
      best_score = score;
      best_id = ll.id();
    }
  }

  if (best_id >= 0) {
    return best_id;
  }
  return findNearestLaneletId(point);  // Ultimate fallback
}

std::optional<lanelet::ConstLanelet> LaneletHandler::getLaneletById(int64_t id) const
{
  if (!map_) {
    return std::nullopt;
  }

  try {
    return map_->laneletLayer.get(id);
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

std::vector<lanelet::ConstLanelet> LaneletHandler::getLaneletsInRadius(
  const geometry_msgs::msg::Point & center, double radius) const
{
  std::vector<lanelet::ConstLanelet> result;

  if (!map_) {
    return result;
  }

  lanelet::BasicPoint2d center_pt(center.x, center.y);

  for (const auto & ll : map_->laneletLayer) {
    double dist = lanelet::geometry::distance2d(ll, center_pt);
    if (dist <= radius) {
      result.push_back(ll);
    }
  }

  return result;
}

std::vector<lanelet::ConstLanelet> LaneletHandler::getAllLanelets() const
{
  std::vector<lanelet::ConstLanelet> result;

  if (!map_) {
    return result;
  }

  result.reserve(map_->laneletLayer.size());
  for (const auto & ll : map_->laneletLayer) {
    result.push_back(ll);
  }

  return result;
}

// Route Caching Implementation

bool LaneletHandler::setActiveRoute(int64_t from_id, int64_t to_id)
{
  if (!map_ || !routing_graph_) {
    return false;
  }

  auto from_ll = getLaneletById(from_id);
  auto to_ll = getLaneletById(to_id);

  if (!from_ll.has_value() || !to_ll.has_value()) {
    return false;
  }

  auto route = routing_graph_->getRoute(*from_ll, *to_ll, 0);
  if (!route) {
    return false;
  }

  auto shortest_path = route->shortestPath();

  std::lock_guard<std::mutex> lock(route_mutex_);
  active_route_.clear();
  for (const auto & ll : shortest_path) {
    active_route_.push_back(ll);
  }
  goal_lanelet_id_ = to_id;
  ++route_revision_;
  committed_candidate_id_.clear();

  return true;
}

bool LaneletHandler::hasActiveRoute() const
{
  std::lock_guard<std::mutex> lock(route_mutex_);
  return !active_route_.empty();
}

void LaneletHandler::clearActiveRoute()
{
  std::lock_guard<std::mutex> lock(route_mutex_);
  active_route_.clear();
  goal_lanelet_id_ = -1;
  ++route_revision_;
  committed_candidate_id_.clear();
}

int64_t LaneletHandler::getGoalLaneletId() const
{
  std::lock_guard<std::mutex> lock(route_mutex_);
  return goal_lanelet_id_;
}

lanelet_msgs::srv::GetShortestRoute::Response LaneletHandler::getShortestRoute(
  const geometry_msgs::msg::Point & current_pos) const
{
  lanelet_msgs::srv::GetShortestRoute::Response response;
  response.success = false;
  response.total_length_m = 0.0;

  if (!map_ || !routing_graph_) {
    response.error_message = "map_not_loaded";
    return response;
  }

  std::vector<lanelet::ConstLanelet> active_route_snapshot;
  {
    std::lock_guard<std::mutex> lock(route_mutex_);
    if (active_route_.empty()) {
      response.error_message = "no_active_route";
      return response;
    }
    active_route_snapshot = active_route_;
  }

  // Find the nearest lanelet to current position on the route
  lanelet::BasicPoint2d search_point(current_pos.x, current_pos.y);
  double min_dist = std::numeric_limits<double>::max();
  size_t current_idx = 0;

  for (size_t i = 0; i < active_route_snapshot.size(); ++i) {
    double dist = lanelet::geometry::distance2d(active_route_snapshot[i], search_point);
    if (dist < min_dist) {
      min_dist = dist;
      current_idx = i;
    }
  }

  // If too far from the route, return error
  if (min_dist > 50.0) {  // 50m threshold
    response.error_message = "ego_not_on_route";
    return response;
  }

  // Calculate total distance to goal and collect ALL lanelets from current position
  double total_dist = 0.0;
  response.lanelets.reserve(active_route_snapshot.size() - current_idx);
  response.transitions.reserve(active_route_snapshot.size() - current_idx - 1);
  for (size_t i = current_idx; i < active_route_snapshot.size(); ++i) {
    response.lanelets.push_back(toLaneletMsg(active_route_snapshot[i]));
    total_dist += lanelet::geometry::length2d(active_route_snapshot[i]);

    // Calculate transition type to next lanelet
    if (i + 1 < active_route_snapshot.size()) {
      // Check if next lanelet is left, right, or successor
      auto left = routing_graph_->left(active_route_snapshot[i]);
      auto right = routing_graph_->right(active_route_snapshot[i]);

      if (left && left->id() == active_route_snapshot[i + 1].id()) {
        response.transitions.push_back(lanelet_msgs::srv::GetShortestRoute::Response::TRANSITION_LEFT);
      } else if (right && right->id() == active_route_snapshot[i + 1].id()) {
        response.transitions.push_back(lanelet_msgs::srv::GetShortestRoute::Response::TRANSITION_RIGHT);
      } else {
        response.transitions.push_back(lanelet_msgs::srv::GetShortestRoute::Response::TRANSITION_SUCCESSOR);
      }
    }
  }

  response.total_length_m = total_dist;
  response.success = true;
  return response;
}

lanelet_msgs::msg::RouteAhead LaneletHandler::getRouteAhead(
  const geometry_msgs::msg::Point & current_pos, double lookahead_distance_m) const
{
  lanelet_msgs::msg::RouteAhead msg;
  msg.has_active_route = false;
  msg.distance_to_first_m = 0.0;
  msg.total_distance_m = 0.0;

  if (!map_ || !routing_graph_) {
    return msg;
  }

  std::vector<lanelet::ConstLanelet> active_route_snapshot;
  {
    std::lock_guard<std::mutex> lock(route_mutex_);
    msg.route_revision = route_revision_;
    msg.map_revision = map_revision_;
    if (active_route_.empty()) {
      return msg;
    }
    active_route_snapshot = active_route_;
  }

  msg.has_active_route = true;

  // Find the nearest lanelet to current position on the route
  lanelet::BasicPoint2d search_point(current_pos.x, current_pos.y);
  double min_dist = std::numeric_limits<double>::max();
  size_t current_idx = 0;

  for (size_t i = 0; i < active_route_snapshot.size(); ++i) {
    double dist = lanelet::geometry::distance2d(active_route_snapshot[i], search_point);
    if (dist < min_dist) {
      min_dist = dist;
      current_idx = i;
    }
  }

  // If too far from the route, return empty result
  if (min_dist > 50.0) {  // 50m threshold
    msg.has_active_route = false;
    return msg;
  }

  // Set distance to first lanelet start (approximate)
  msg.distance_to_first_m = min_dist;

  const double current_lanelet_remaining_m =
    getRemainingDistanceToLaneletEnd(active_route_snapshot[current_idx], current_pos);

  // Collect lanelets within the lookahead distance
  double accumulated_dist = 0.0;
  msg.ids.reserve(active_route_snapshot.size() - current_idx);
  msg.lanelets.reserve(active_route_snapshot.size() - current_idx);
  for (size_t i = current_idx; i < active_route_snapshot.size() && accumulated_dist < lookahead_distance_m; ++i) {
    msg.ids.push_back(active_route_snapshot[i].id());
    msg.lanelets.push_back(toLaneletMsg(active_route_snapshot[i]));
    if (i == current_idx) {
      accumulated_dist += current_lanelet_remaining_m;
    } else {
      accumulated_dist += lanelet::geometry::length2d(active_route_snapshot[i]);
    }
  }

  msg.total_distance_m = accumulated_dist;
  return msg;
}

double LaneletHandler::getRemainingDistanceToLaneletEnd(
  const lanelet::ConstLanelet & lanelet, const geometry_msgs::msg::Point & point) const
{
  const auto & centerline = lanelet.centerline();
  if (centerline.size() < 2) {
    return 0.0;
  }

  double best_dist_sq = std::numeric_limits<double>::max();
  size_t best_i = 0;
  double best_t = 0.0;

  for (size_t i = 0; i + 1 < centerline.size(); ++i) {
    const double ax = centerline[i].x();
    const double ay = centerline[i].y();
    const double bx = centerline[i + 1].x();
    const double by = centerline[i + 1].y();

    const double abx = bx - ax;
    const double aby = by - ay;
    const double apx = point.x - ax;
    const double apy = point.y - ay;

    const double ab_len_sq = abx * abx + aby * aby;
    double t = ab_len_sq > 0.0 ? (apx * abx + apy * aby) / ab_len_sq : 0.0;
    t = std::clamp(t, 0.0, 1.0);

    const double qx = ax + t * abx;
    const double qy = ay + t * aby;
    const double dx = point.x - qx;
    const double dy = point.y - qy;
    const double dist_sq = dx * dx + dy * dy;

    if (dist_sq < best_dist_sq) {
      best_dist_sq = dist_sq;
      best_i = i;
      best_t = t;
    }
  }

  double remaining = 0.0;

  const double qx = centerline[best_i].x() + best_t * (centerline[best_i + 1].x() - centerline[best_i].x());
  const double qy = centerline[best_i].y() + best_t * (centerline[best_i + 1].y() - centerline[best_i].y());
  const double dx_to_segment_end = centerline[best_i + 1].x() - qx;
  const double dy_to_segment_end = centerline[best_i + 1].y() - qy;
  remaining += std::sqrt(dx_to_segment_end * dx_to_segment_end + dy_to_segment_end * dy_to_segment_end);

  for (size_t i = best_i + 1; i + 1 < centerline.size(); ++i) {
    const double dx = centerline[i + 1].x() - centerline[i].x();
    const double dy = centerline[i + 1].y() - centerline[i].y();
    remaining += std::sqrt(dx * dx + dy * dy);
  }

  return remaining;
}

lanelet_msgs::msg::LaneletAhead LaneletHandler::getLaneletAhead(
  const geometry_msgs::msg::Point & current_pos,
  double heading_rad,
  double radius_m,
  std::optional<int64_t> previous_lanelet_id,
  double route_priority_threshold_m,
  double heading_search_radius_m,
  bool use_ego_route) const
{
  lanelet_msgs::msg::LaneletAhead msg;
  msg.current_lanelet_id = -1;
  msg.radius_m = radius_m;

  if (!map_) {
    return msg;
  }

  // Find current lanelet using heading-based selection (with BFS hint if available)
  auto current_id = findCurrentLaneletId(
    current_pos, heading_rad, route_priority_threshold_m, heading_search_radius_m, previous_lanelet_id, use_ego_route);
  if (!current_id.has_value()) {
    return msg;  // Can't determine reachability without a starting point
  }

  msg.current_lanelet_id = *current_id;

  auto current_lanelet = getLaneletById(*current_id);
  if (!current_lanelet.has_value()) {
    return msg;
  }

  // If no routing graph, fall back to just the current lanelet
  if (!routing_graph_) {
    msg.lanelets.push_back(toLaneletMsg(*current_lanelet));
    return msg;
  }

  // BFS through routing graph to find reachable lanelets within radius
  lanelet::BasicPoint2d center(current_pos.x, current_pos.y);
  auto reachable = getReachableLaneletsInRadius(*current_lanelet, center, radius_m);

  for (const auto & ll : reachable) {
    msg.lanelets.push_back(toLaneletMsg(ll));
  }

  return msg;
}

std::vector<lanelet::ConstLanelet> LaneletHandler::getReachableLaneletsInRadius(
  const lanelet::ConstLanelet & start, const lanelet::BasicPoint2d & center, double radius) const
{
  std::vector<lanelet::ConstLanelet> result;
  std::queue<lanelet::ConstLanelet> queue;
  std::unordered_set<int64_t> visited;

  queue.push(start);
  visited.insert(start.id());

  while (!queue.empty()) {
    auto current = queue.front();
    queue.pop();

    // Skip lanelets outside the radius (don't expand further from them)
    if (lanelet::geometry::distance2d(current, center) > radius) {
      continue;
    }

    result.push_back(current);

    // Expand to successors
    for (const auto & successor : routing_graph_->following(current)) {
      if (visited.find(successor.id()) == visited.end()) {
        visited.insert(successor.id());
        queue.push(successor);
      }
    }

    // Expand to left neighbor (legal lane change)
    auto left = routing_graph_->left(current);
    if (left && visited.find(left->id()) == visited.end()) {
      visited.insert(left->id());
      queue.push(*left);
    }

    // Expand to right neighbor (legal lane change)
    auto right = routing_graph_->right(current);
    if (right && visited.find(right->id()) == visited.end()) {
      visited.insert(right->id());
      queue.push(*right);
    }
  }

  return result;
}

std::optional<LaneletHandler::TrafficLightMatch> LaneletHandler::findNearestTrafficLightMatch(
  const geometry_msgs::msg::Point & point) const
{
  const auto result = associateTrafficLight(point);
  if (result.status != result.MATCHED) return std::nullopt;
  return TrafficLightMatch{result.way_id, result.regulatory_id};
}

world_model_msgs::msg::SignalAssociation LaneletHandler::associateTrafficLight(
  const geometry_msgs::msg::Point & point, double max_distance_m, double ambiguity_margin_m) const
{
  using Association = world_model_msgs::msg::SignalAssociation;
  Association result;
  result.map_position = point;
  result.distance_m = result.competing_distance_m = std::numeric_limits<double>::infinity();
  if (!map_) {
    result.status = Association::MAP_MISSING;
    return result;
  }
  if (
    !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) || !std::isfinite(max_distance_m) ||
    max_distance_m <= 0 || !std::isfinite(ambiguity_margin_m) || ambiguity_margin_m < 0)
  {
    result.status = Association::SOURCE_INVALID;
    return result;
  }

  // Distances are to entire 3D primitives, not just vertices. Several relations
  // may refer to the same head; distinct parents are still ambiguous ownership.
  struct Match
  {
    int64_t way;
    int64_t regulatory;
    double distance;
  };

  std::vector<Match> matches;
  const lanelet::BasicPoint3d query(point.x, point.y, point.z);
  for (const auto & reg_elem : map_->regulatoryElementLayer) {
    if (
      !reg_elem->hasAttribute(lanelet::AttributeName::Subtype) ||
      reg_elem->attribute(lanelet::AttributeName::Subtype).value() != "traffic_light")
      continue;
    for (const auto & line : reg_elem->getParameters<lanelet::ConstLineString3d>("refers")) {
      double distance = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < line.size(); ++i) {
        const auto a = line[i].basicPoint();
        if (i + 1 == line.size()) {
          distance = std::min(distance, (query - a).norm());
        } else {
          const auto delta = (line[i + 1].basicPoint() - a).eval();
          const double length_sq = delta.squaredNorm();
          const double t = length_sq > 0 ? std::clamp((query - a).dot(delta) / length_sq, 0.0, 1.0) : 0.0;
          distance = std::min(distance, (query - (a + t * delta)).norm());
        }
      }
      if (std::isfinite(distance)) matches.push_back({line.id(), reg_elem->id(), distance});
    }
    for (const auto & head : reg_elem->getParameters<lanelet::ConstPoint3d>("refers")) {
      const double distance = (query - head.basicPoint()).norm();
      if (std::isfinite(distance)) matches.push_back({head.id(), reg_elem->id(), distance});
    }
  }
  std::sort(matches.begin(), matches.end(), [](const auto & a, const auto & b) {
    if (a.distance != b.distance) return a.distance < b.distance;
    return std::tie(a.way, a.regulatory) < std::tie(b.way, b.regulatory);
  });
  if (!matches.empty()) {
    result.distance_m = matches[0].distance;
    result.candidate_way_id = matches[0].way;
    result.candidate_regulatory_id = matches[0].regulatory;
    if (matches.size() > 1) {
      result.competing_way_id = matches[1].way;
      result.competing_regulatory_id = matches[1].regulatory;
      result.competing_distance_m = matches[1].distance;
    }
  }
  if (matches.empty() || result.distance_m > max_distance_m) {
    result.status = Association::TOO_FAR;
  } else if (result.competing_distance_m - result.distance_m <= ambiguity_margin_m) {
    result.status = Association::AMBIGUOUS;
  } else {
    result.status = Association::MATCHED;
    result.way_id = matches[0].way;
    result.regulatory_id = matches[0].regulatory;
  }
  return result;
}

std::optional<lanelet_msgs::msg::RegulatoryElement> LaneletHandler::getRegulatoryElementMsg(int64_t reg_elem_id) const
{
  if (!map_) {
    return std::nullopt;
  }

  try {
    auto reg_elem = map_->regulatoryElementLayer.get(reg_elem_id);

    lanelet_msgs::msg::RegulatoryElement re_msg;
    re_msg.id = reg_elem->id();

    // Subtype
    if (reg_elem->hasAttribute(lanelet::AttributeName::Subtype)) {
      re_msg.subtype = reg_elem->attribute(lanelet::AttributeName::Subtype).value();
    } else {
      re_msg.subtype = "unknown";
    }

    // Referred primitives (traffic lights, signs) as Ways
    auto refers = reg_elem->getParameters<lanelet::ConstLineString3d>("refers");
    for (const auto & refer_ls : refers) {
      if (!refer_ls.empty()) {
        lanelet_msgs::msg::Way way_msg;
        way_msg.id = refer_ls.id();
        for (const auto & pt : refer_ls) {
          geometry_msgs::msg::Point p;
          p.x = pt.x();
          p.y = pt.y();
          p.z = pt.z();
          way_msg.points.push_back(p);
        }
        re_msg.refers.push_back(way_msg);
      }
    }

    // Point-based refers
    auto refers_points = reg_elem->getParameters<lanelet::ConstPoint3d>("refers");
    for (const auto & pt : refers_points) {
      lanelet_msgs::msg::Way way_msg;
      way_msg.id = pt.id();
      geometry_msgs::msg::Point p;
      p.x = pt.x();
      p.y = pt.y();
      p.z = pt.z();
      way_msg.points.push_back(p);
      re_msg.refers.push_back(way_msg);
    }

    // Reference lines (stop lines) — no lanelet context
    auto ref_lines = reg_elem->getParameters<lanelet::ConstLineString3d>("ref_line");
    for (const auto & ref_ls : ref_lines) {
      lanelet_msgs::msg::LaneletWay lanelet_way_msg;
      lanelet_way_msg.way.id = ref_ls.id();

      for (const auto & pt : ref_ls) {
        geometry_msgs::msg::Point p;
        p.x = pt.x();
        p.y = pt.y();
        p.z = pt.z();
        lanelet_way_msg.way.points.push_back(p);
      }

      if (!lanelet_way_msg.way.points.empty()) {
        re_msg.ref_lines.push_back(lanelet_way_msg);
      }
    }

    // Yield relationships for right_of_way elements
    if (re_msg.subtype == "right_of_way" || re_msg.subtype == "all_way_stop") {
      auto yield_lanelets = reg_elem->getParameters<lanelet::ConstLanelet>("yield");
      for (const auto & yield_ll : yield_lanelets) {
        re_msg.yield_lanelet_ids.push_back(yield_ll.id());
      }
      auto row_lanelets = reg_elem->getParameters<lanelet::ConstLanelet>("right_of_way");
      for (const auto & row_ll : row_lanelets) {
        re_msg.right_of_way_lanelet_ids.push_back(row_ll.id());
      }
    }

    // Generic attributes
    for (const auto & attr : reg_elem->attributes()) {
      re_msg.attribute_keys.push_back(attr.first);
      re_msg.attribute_values.push_back(attr.second.value());
    }

    return re_msg;
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

lanelet_msgs::srv::GetLaneletsByRegElem::Response LaneletHandler::getLaneletsByRegElem(int64_t reg_elem_id) const
{
  lanelet_msgs::srv::GetLaneletsByRegElem::Response response;
  response.success = false;

  if (!map_) {
    response.error_message = "Map not loaded";
    return response;
  }

  try {
    auto reg_elem = map_->regulatoryElementLayer.get(reg_elem_id);

    for (const auto & ll : map_->laneletLayer) {
      for (const auto & re : ll.regulatoryElements()) {
        if (re->id() == reg_elem_id) {
          response.lanelets.push_back(toLaneletMsg(ll));
          break;
        }
      }
    }

    response.success = true;
  } catch (const std::exception & e) {
    response.error_message = std::string("Regulatory element not found: ") + e.what();
  }

  return response;
}

lanelet_msgs::msg::Lanelet LaneletHandler::toLaneletMsg(const lanelet::ConstLanelet & ll) const
{
  lanelet_msgs::msg::Lanelet msg;
  msg.id = ll.id();

  // Left boundary
  for (const auto & pt : ll.leftBound()) {
    geometry_msgs::msg::Point p;
    p.x = pt.x();
    p.y = pt.y();
    p.z = pt.z();
    msg.left_boundary.push_back(p);
  }

  // Right boundary
  for (const auto & pt : ll.rightBound()) {
    geometry_msgs::msg::Point p;
    p.x = pt.x();
    p.y = pt.y();
    p.z = pt.z();
    msg.right_boundary.push_back(p);
  }

  // Centerline
  for (const auto & pt : ll.centerline()) {
    geometry_msgs::msg::Point p;
    p.x = pt.x();
    p.y = pt.y();
    p.z = pt.z();
    msg.centerline.push_back(p);
  }

  // Curvature at each centerline point via Menger curvature (signed)
  {
    const auto & cl = msg.centerline;
    size_t n = cl.size();
    msg.centerline_curvature.resize(n, 0.0);
    for (size_t i = 1; i + 1 < n; ++i) {
      double ax = cl[i].x - cl[i - 1].x;
      double ay = cl[i].y - cl[i - 1].y;
      double bx = cl[i + 1].x - cl[i].x;
      double by = cl[i + 1].y - cl[i].y;
      double cx = cl[i + 1].x - cl[i - 1].x;
      double cy = cl[i + 1].y - cl[i - 1].y;
      double cross = ax * by - ay * bx;  // signed: positive = curving left
      double la = std::sqrt(ax * ax + ay * ay);
      double lb = std::sqrt(bx * bx + by * by);
      double lc = std::sqrt(cx * cx + cy * cy);
      double denom = la * lb * lc;
      if (denom > 1e-9) {
        msg.centerline_curvature[i] = 2.0 * cross / denom;
      }
    }
    // Copy neighbor values to endpoints
    if (n >= 3) {
      msg.centerline_curvature[0] = msg.centerline_curvature[1];
      msg.centerline_curvature[n - 1] = msg.centerline_curvature[n - 2];
    }
  }

  // Boundary attributes (type and color)
  msg.left_boundary_type = getBoundaryTypeForVisualization(ll.leftBound());
  msg.left_boundary_color = getBoundaryColor(ll.leftBound());
  msg.right_boundary_type = getBoundaryTypeForVisualization(ll.rightBound());
  msg.right_boundary_color = getBoundaryColor(ll.rightBound());

  populateLaneletSemantics(msg, ll);
  populateLaneletConnectivity(msg, ll);
  populateLaneletRegulatoryElements(msg, ll);

  return msg;
}

void LaneletHandler::populateLaneletSemantics(lanelet_msgs::msg::Lanelet & msg, const lanelet::ConstLanelet & ll) const
{
  // Get lanelet type from attributes
  if (ll.hasAttribute(lanelet::AttributeName::Subtype)) {
    msg.lanelet_type = ll.attribute(lanelet::AttributeName::Subtype).value();
  }

  if (ll.hasAttribute("turn_direction")) {
    msg.turn_direction = ll.attribute("turn_direction").value();
  }

  msg.is_intersection = isIntersectionLanelet(ll);

  // Speed limit
  if (traffic_rules_) {
    auto speed = traffic_rules_->speedLimit(ll);
    msg.speed_limit_mps = speed.speedLimit.value();
  }
}

bool LaneletHandler::isIntersectionLanelet(const lanelet::ConstLanelet & ll) const
{
  if (ll.hasAttribute("turn_direction") && !ll.attribute("turn_direction").value().empty()) {
    return true;
  }

  if (
    ll.hasAttribute(lanelet::AttributeName::Subtype) &&
    ll.attribute(lanelet::AttributeName::Subtype).value() == "intersection")
  {
    return true;
  }

  if (routing_graph_) {
    return !routing_graph_->conflicting(ll).empty();
  }

  return false;
}

void LaneletHandler::populateLaneletConnectivity(
  lanelet_msgs::msg::Lanelet & msg, const lanelet::ConstLanelet & ll) const
{
  if (!routing_graph_) {
    return;
  }

  // Successor lanelets (what comes after)
  auto following = routing_graph_->following(ll);
  for (const auto & foll : following) {
    msg.successor_ids.push_back(foll.id());
  }

  // Left neighbor
  auto left = routing_graph_->left(ll);
  if (left) {
    msg.left_lane_id = left->id();
    msg.can_change_left = true;
  } else {
    msg.left_lane_id = -1;
    msg.can_change_left = false;
  }

  // Right neighbor
  auto right = routing_graph_->right(ll);
  if (right) {
    msg.right_lane_id = right->id();
    msg.can_change_right = true;
  } else {
    msg.right_lane_id = -1;
    msg.can_change_right = false;
  }

  // Conflicting lanelets (paths that cross this lanelet, e.g. at intersections)
  auto conflicting = routing_graph_->conflicting(ll);
  for (const auto & conf : conflicting) {
    msg.conflicting_lanelet_ids.push_back(conf.id());
  }
}

void LaneletHandler::populateLaneletRegulatoryElements(
  lanelet_msgs::msg::Lanelet & msg, const lanelet::ConstLanelet & ll) const
{
  // Track processed regulatory element IDs to avoid duplicates
  std::set<int64_t> processed_ids;

  for (const auto & reg_elem : ll.regulatoryElements()) {
    // Skip if already processed
    if (processed_ids.count(reg_elem->id()) > 0) {
      continue;
    }
    processed_ids.insert(reg_elem->id());

    lanelet_msgs::msg::RegulatoryElement re_msg;
    re_msg.id = reg_elem->id();

    // Get subtype
    if (reg_elem->hasAttribute(lanelet::AttributeName::Subtype)) {
      re_msg.subtype = reg_elem->attribute(lanelet::AttributeName::Subtype).value();
    } else {
      re_msg.subtype = "unknown";
    }

    // Referred primitives (traffic lights, signs) as Ways
    auto refers = reg_elem->getParameters<lanelet::ConstLineString3d>("refers");
    for (const auto & refer_ls : refers) {
      if (!refer_ls.empty()) {
        lanelet_msgs::msg::Way way_msg;
        way_msg.id = refer_ls.id();
        for (const auto & pt : refer_ls) {
          geometry_msgs::msg::Point p;
          p.x = pt.x();
          p.y = pt.y();
          p.z = pt.z();
          way_msg.points.push_back(p);
        }
        re_msg.refers.push_back(way_msg);
      }
    }

    // Point-based refers
    auto refers_points = reg_elem->getParameters<lanelet::ConstPoint3d>("refers");
    for (const auto & pt : refers_points) {
      lanelet_msgs::msg::Way way_msg;
      way_msg.id = pt.id();
      geometry_msgs::msg::Point p;
      p.x = pt.x();
      p.y = pt.y();
      p.z = pt.z();
      way_msg.points.push_back(p);
      re_msg.refers.push_back(way_msg);
    }

    // Reference lines (stop lines) with lanelet association
    auto ref_lines = reg_elem->getParameters<lanelet::ConstLineString3d>("ref_line");
    for (const auto & ref_ls : ref_lines) {
      lanelet_msgs::msg::LaneletWay lanelet_way_msg;
      lanelet_way_msg.way.id = ref_ls.id();

      for (const auto & pt : ref_ls) {
        geometry_msgs::msg::Point p;
        p.x = pt.x();
        p.y = pt.y();
        p.z = pt.z();
        lanelet_way_msg.way.points.push_back(p);
      }

      if (!lanelet_way_msg.way.points.empty()) {
        if (!lanelet_msgs::geometry::referenceLineCrossings(msg.centerline, lanelet_way_msg.way).empty()) {
          lanelet_way_msg.lanelet_ids.push_back(ll.id());
        }
        re_msg.ref_lines.push_back(lanelet_way_msg);
      }
    }

    // Extract yield relationships for right_of_way elements
    if (re_msg.subtype == "right_of_way" || re_msg.subtype == "all_way_stop") {
      // Get yield lanelets
      auto yield_lanelets = reg_elem->getParameters<lanelet::ConstLanelet>("yield");
      for (const auto & yield_ll : yield_lanelets) {
        re_msg.yield_lanelet_ids.push_back(yield_ll.id());
      }

      // Get right-of-way lanelets
      auto row_lanelets = reg_elem->getParameters<lanelet::ConstLanelet>("right_of_way");
      for (const auto & row_ll : row_lanelets) {
        re_msg.right_of_way_lanelet_ids.push_back(row_ll.id());
      }
    }

    // Extract generic attributes
    for (const auto & attr : reg_elem->attributes()) {
      re_msg.attribute_keys.push_back(attr.first);
      re_msg.attribute_values.push_back(attr.second.value());
    }

    msg.regulatory_elements.push_back(re_msg);
  }
}

double LaneletHandler::getSpeedLimit(const lanelet::ConstLanelet & ll) const
{
  if (traffic_rules_) {
    auto speed = traffic_rules_->speedLimit(ll);
    return speed.speedLimit.value();
  }
  return 0.0;
}

uint8_t LaneletHandler::getBoundaryTypeForVisualization(const lanelet::ConstLineString3d & boundary) const
{
  // Check both "subtype" (OSM standard) and "type" attributes
  std::string subtype;
  if (boundary.hasAttribute("subtype")) {
    subtype = boundary.attribute("subtype").value();
  } else if (boundary.hasAttribute("type")) {
    subtype = boundary.attribute("type").value();
  }

  if (subtype == "solid_solid") {
    return lanelet_msgs::msg::Lanelet::BOUNDARY_SOLID_SOLID;
  }
  if (subtype == "solid") {
    return lanelet_msgs::msg::Lanelet::BOUNDARY_SOLID;
  }
  if (subtype == "dashed" || subtype == "dashed_dashed") {
    return lanelet_msgs::msg::Lanelet::BOUNDARY_DASHED;
  }
  if (subtype == "road_border" || subtype == "curbstone" || subtype == "guard_rail") {
    return lanelet_msgs::msg::Lanelet::BOUNDARY_ROAD_EDGE;
  }
  // Default to solid
  return lanelet_msgs::msg::Lanelet::BOUNDARY_SOLID;
}

uint8_t LaneletHandler::getBoundaryColor(const lanelet::ConstLineString3d & boundary) const
{
  if (boundary.hasAttribute("color")) {
    std::string color = boundary.attribute("color").value();
    if (color == "yellow") {
      return lanelet_msgs::msg::Lanelet::COLOR_YELLOW;
    }
  }
  return lanelet_msgs::msg::Lanelet::COLOR_WHITE;
}

}  // namespace world_model
