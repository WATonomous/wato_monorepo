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

#include <lanelet2_routing/Route.h>

#include <mutex>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "world_model/lanelet_handler.hpp"

namespace world_model
{
bool LaneletHandler::matchesRouteOwner(const std::string & session, uint64_t epoch, uint64_t request) const
{
  return !session.empty() && session == route_session_ && epoch == route_epoch_ && request == route_request_;
}

uint64_t LaneletHandler::routeRevision() const
{
  std::lock_guard<std::mutex> lock(route_mutex_);
  return route_revision_;
}

lanelet_msgs::srv::RouteControl::Response LaneletHandler::controlRoute(
  const lanelet_msgs::srv::RouteControl::Request & request)
{
  using Control = lanelet_msgs::srv::RouteControl::Request;
  std::lock_guard<std::mutex> lock(route_mutex_);
  lanelet_msgs::srv::RouteControl::Response response;
  response.reason = "stale_route_owner";
  response.route_revision = route_revision_;
  response.map_revision = map_revision_;
  response.committed_candidate_id = committed_candidate_id_;
  if (request.session.empty() || request.epoch == 0 || request.request_id == 0) {
    return response;
  }
  if (request.operation == Control::ACQUIRE && request.session != route_session_) {
    if (retired_route_sessions_.count(request.session)) {
      return response;
    }
    if (!route_session_.empty()) {
      retired_route_sessions_.insert(route_session_);
    }
    route_session_ = request.session;
    route_epoch_ = request.epoch;
    route_request_ = request.request_id;
    route_candidate_.reset();
    candidate_lanelets_.clear();
  } else if (
    (request.operation == Control::INVALIDATE || request.operation == Control::ACQUIRE) &&
    request.session == route_session_ &&
    std::tie(request.epoch, request.request_id) >= std::tie(route_epoch_, route_request_))
  {
    if (request.epoch != route_epoch_ || request.request_id != route_request_) {
      route_candidate_.reset();
      candidate_lanelets_.clear();
    }
    route_epoch_ = request.epoch;
    route_request_ = request.request_id;
  }
  if (!matchesRouteOwner(request.session, request.epoch, request.request_id)) {
    return response;
  }
  if (request.operation == Control::CLEAR) {
    if (request.expected_revision != route_revision_) {
      response.reason = "route_revision_changed";
      return response;
    }
    active_route_.clear();
    goal_lanelet_id_ = -1;
    route_candidate_.reset();
    candidate_lanelets_.clear();
    committed_candidate_id_.clear();
    ++route_revision_;
  } else if (request.operation > Control::QUERY) {
    response.reason = "invalid_operation";
    return response;
  }
  response.success = true;
  response.reason = "ok";
  response.route_revision = route_revision_;
  response.committed_candidate_id = committed_candidate_id_;
  return response;
}

lanelet_msgs::srv::PrepareRoute::Response LaneletHandler::prepareRoute(
  const lanelet_msgs::srv::PrepareRoute::Request & request, int64_t start_lanelet_id, int64_t goal_lanelet_id)
{
  lanelet_msgs::srv::PrepareRoute::Response response;
  response.reason = "stale_route_owner";
  uint64_t map_revision;
  {
    std::lock_guard<std::mutex> lock(route_mutex_);
    if (
      !matchesRouteOwner(request.session, request.epoch, request.request_id) ||
      request.base_revision != route_revision_)
    {
      return response;
    }
    if (route_candidate_) {
      if (
        route_candidate_->goal.x != request.goal.x || route_candidate_->goal.y != request.goal.y ||
        route_candidate_->goal.z != request.goal.z)
      {
        response.reason = "request_identity_reused";
        return response;
      }
      response.success = true;
      response.reason = "ok";
      response.candidate = *route_candidate_;
      return response;
    }
    map_revision = map_revision_;
  }
  if (!map_ || !routing_graph_) {
    response.reason = "map_not_loaded";
    return response;
  }
  const auto from = getLaneletById(start_lanelet_id);
  const auto to = getLaneletById(goal_lanelet_id);
  if (!from || !to) {
    response.reason = "lanelet_not_found";
    return response;
  }
  const auto route = routing_graph_->getRoute(*from, *to, 0);
  if (!route) {
    response.reason = "no_route_exists";
    return response;
  }
  lanelet_msgs::msg::RouteCandidate candidate;
  candidate.session = request.session;
  candidate.epoch = request.epoch;
  candidate.request_id = request.request_id;
  candidate.id = request.session + ":" + std::to_string(request.epoch) + ":" + std::to_string(request.request_id);
  candidate.base_revision = request.base_revision;
  candidate.map_revision = map_revision;
  candidate.start_lanelet_id = start_lanelet_id;
  candidate.goal_lanelet_id = goal_lanelet_id;
  candidate.goal = request.goal;
  std::vector<lanelet::ConstLanelet> lanelets;
  for (const auto & ll : route->shortestPath()) {
    lanelets.push_back(ll);
    candidate.lanelets.push_back(toLaneletMsg(ll));
    if (lanelets.size() > 1) {
      const auto & previous = lanelets[lanelets.size() - 2];
      const auto left = routing_graph_->left(previous);
      const auto right = routing_graph_->right(previous);
      candidate.transitions.push_back(left && left->id() == ll.id() ? 1 : right && right->id() == ll.id() ? 2 : 0);
    }
  }
  std::lock_guard<std::mutex> lock(route_mutex_);
  if (
    !matchesRouteOwner(request.session, request.epoch, request.request_id) ||
    request.base_revision != route_revision_ || map_revision != map_revision_)
  {
    return response;
  }
  // Two requests may have passed the first fence concurrently. The first result
  // wins: an existing identity must never acquire different preview geometry.
  if (route_candidate_) {
    if (route_candidate_->goal != request.goal) {
      response.reason = "request_identity_reused";
      return response;
    }
    response.candidate = *route_candidate_;
    response.success = true;
    response.reason = "ok";
    return response;
  }
  route_candidate_ = candidate;
  candidate_lanelets_ = std::move(lanelets);
  response.candidate = std::move(candidate);
  response.success = true;
  response.reason = "ok";
  return response;
}

lanelet_msgs::srv::CommitRoute::Response LaneletHandler::commitRoute(
  const lanelet_msgs::srv::CommitRoute::Request & request, int64_t current_lanelet_id)
{
  std::lock_guard<std::mutex> lock(route_mutex_);
  lanelet_msgs::srv::CommitRoute::Response response;
  response.route_revision = route_revision_;
  response.reason = "stale_route_owner";
  if (!matchesRouteOwner(request.session, request.epoch, request.request_id)) {
    return response;
  }
  if (!request.candidate_id.empty() && request.candidate_id == committed_candidate_id_) {
    response.success = true;  // Idempotent retry after lost acknowledgment.
    response.reason = "already_committed";
    return response;
  }
  response.reason = "candidate_invalid";
  if (
    !route_candidate_ || route_candidate_->id != request.candidate_id || request.base_revision != route_revision_ ||
    route_candidate_->base_revision != route_revision_ || route_candidate_->map_revision != map_revision_ ||
    route_candidate_->start_lanelet_id != current_lanelet_id || candidate_lanelets_.empty())
  {
    return response;
  }
  // Commit the exact cached path; never solve again under an old confirmation.
  active_route_ = candidate_lanelets_;
  goal_lanelet_id_ = route_candidate_->goal_lanelet_id;
  committed_candidate_id_ = route_candidate_->id;
  route_candidate_.reset();
  candidate_lanelets_.clear();
  response.route_revision = ++route_revision_;
  response.success = true;
  response.reason = "ok";
  return response;
}
}  // namespace world_model
