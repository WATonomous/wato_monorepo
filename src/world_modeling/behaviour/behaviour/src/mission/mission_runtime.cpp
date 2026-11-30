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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "behaviour/behaviour_node.hpp"
#include "behaviour/mission/verified_detour.hpp"
#include "lanelet_msgs/srv/get_shortest_route.hpp"

namespace behaviour
{
namespace
{
using Command = behaviour_msgs::srv::MissionCommand;
using Control = lanelet_msgs::srv::RouteControl;

geometry_msgs::msg::Point point(const mission::Goal & goal)
{
  geometry_msgs::msg::Point value;
  value.x = goal.x;
  value.y = goal.y;
  value.z = goal.z;
  return value;
}

std::vector<geometry_msgs::msg::Point> path(const lanelet_msgs::msg::RouteCandidate & candidate)
{
  std::vector<geometry_msgs::msg::Point> points;
  for (const auto & lanelet : candidate.lanelets) {
    points.insert(points.end(), lanelet.centerline.begin(), lanelet.centerline.end());
  }
  return points;
}

bool near_path(const geometry_msgs::msg::Point & ego, const std::vector<lanelet_msgs::msg::Lanelet> & lanelets)
{
  for (const auto & lanelet : lanelets) {
    for (size_t i = 1; i < lanelet.centerline.size(); ++i) {
      const auto & a = lanelet.centerline[i - 1];
      const auto & b = lanelet.centerline[i];
      const double dx = b.x - a.x, dy = b.y - a.y;
      const double length_sq = dx * dx + dy * dy;
      if (length_sq < 1e-6) continue;
      const double t = std::clamp(((ego.x - a.x) * dx + (ego.y - a.y) * dy) / length_sq, 0.0, 1.0);
      if (std::hypot(ego.x - a.x - t * dx, ego.y - a.y - t * dy) < 3.0) return true;
    }
  }
  return false;
}
}  // namespace

void BehaviourNode::init_mission()
{
  std::random_device random;
  const auto seed = std::chrono::system_clock::now().time_since_epoch().count();
  core_ = std::make_unique<mission::BehaviourCore>(
    std::to_string(seed) + "-" + std::to_string(random()), now().nanoseconds());
  last_epoch_change_ = std::chrono::steady_clock::now();
  prepare_client_ = create_client<lanelet_msgs::srv::PrepareRoute>("prepare_route");
  commit_client_ = create_client<lanelet_msgs::srv::CommitRoute>("commit_route");
  route_control_client_ = create_client<Control>("route_control");
  clear_walls_client_ = create_client<std_srvs::srv::Trigger>("clear_walls");
  const auto state_qos = rclcpp::QoS(1).transient_local().reliable();
  mission_state_pub_ = create_publisher<behaviour_msgs::msg::MissionState>("/behaviour/state", state_qos);
  mission_event_pub_ = create_publisher<behaviour_msgs::msg::MissionEvent>(
    "/behaviour/events", rclcpp::QoS(200).transient_local().reliable());
  authority_pub_ = create_publisher<behaviour_msgs::msg::ExecutionAuthority>("/behaviour/authority", state_qos);
  stop_pub_ = create_publisher<behaviour_msgs::msg::ExecuteBehaviour>("execute_behaviour", 10);
  intersection::Config intersection_config;
  intersection_config.map_frame = map_frame_;
  intersection_config.front_offset_m = get_parameter("bt.front_offset_m").as_double();
  intersection_config.vehicle_length_m = get_parameter("bt.vehicle_length_m").as_double();
  intersection_config.lookahead_m = intersection_lookahead_m_;
  intersection_config.stop_speed_mps = ego_stopped_velocity_threshold_;
  intersection_config.stop_near_line_m = stop_sign_ego_stop_line_threshold_m_;
  intersection_config.colour_index = traffic_light_state_hypothesis_index_;
  intersection_config.actor_index = world_objects_hypothesis_index_;
  intersection_core_ = std::make_unique<intersection::IntersectionCore>(intersection_config);
  world_objects_sub_ = create_subscription<world_model_msgs::msg::WorldObjectArray>(
    "/world_modeling/world_objects_enriched",
    10,
    [this](world_model_msgs::msg::WorldObjectArray::ConstSharedPtr objects) {
      if (
        !world_objects_ ||
        behaviour_msgs::ExecutionGate::stamp(objects->header.stamp) >=
          behaviour_msgs::ExecutionGate::stamp(world_objects_->header.stamp) ||
        !fresh(world_objects_->header.stamp))
        world_objects_ = objects;
    });
  planning_feedback_sub_ = create_subscription<behaviour_msgs::msg::PlanningFeedback>(
    "/behaviour/planning_feedback", 10, [this](behaviour_msgs::msg::PlanningFeedback::ConstSharedPtr feedback) {
      if (
        feedback->session == core_->state().token.session && feedback->epoch == core_->state().token.epoch &&
        fresh(feedback->header.stamp))
        planning_feedback_ = feedback;
    });
  feedback_sub_ = create_subscription<behaviour_msgs::msg::ExecutionFeedback>(
    "/behaviour/execution_feedback", 10, [this](behaviour_msgs::msg::ExecutionFeedback::ConstSharedPtr feedback) {
      if (
        feedback->session == core_->state().token.session && feedback->epoch == core_->state().token.epoch &&
        fresh(feedback->header.stamp))
      {
        execution_feedback_ = feedback;
        last_feedback_receipt_ = std::chrono::steady_clock::now();
        if (
          !feedback->ready &&
          (core_->state().phase == mission::Phase::Navigating || core_->state().phase == mission::Phase::Rerouting))
        {
          dispatch_mission(mission::ExecutionFailed{});
          publish_authority();
        }
      }
    });
  mission_command_srv_ = create_service<Command>(
    "/behaviour/command",
    std::bind(&BehaviourNode::mission_command, this, std::placeholders::_1, std::placeholders::_2));
  for (auto & effect : core_->takeEffects()) mission_effects_.push_back(std::move(effect));
}

bool BehaviourNode::fresh(const builtin_interfaces::msg::Time & stamp, double max_age) const
{
  return behaviour_msgs::ExecutionGate::fresh(
    behaviour_msgs::ExecutionGate::stamp(stamp), now().nanoseconds(), static_cast<int64_t>(max_age * 1e9));
}

mission::Result BehaviourNode::dispatch_mission(const mission::Event & event)
{
  const auto before = core_->state().token;
  const auto previous_phase = core_->state().phase;
  const auto result = core_->dispatch(event);
  const auto & state = core_->state();
  if (state.token != before) {
    prepare_client_->prune_pending_requests();
    commit_client_->prune_pending_requests();
    clear_walls_client_->prune_pending_requests();
  }
  if (state.token.epoch != before.epoch) {
    last_epoch_change_ = std::chrono::steady_clock::now();
  }
  if (!state.candidate) preview_.reset();
  if (result.accepted && command_accepted_ && !command_completed_) {
    const auto * computed = std::get_if<mission::RouteComputed>(&event);
    const auto * committed = std::get_if<mission::CommitResult>(&event);
    const bool failed_solve =
      (computed && !computed->candidate) ||
      ((previous_phase == mission::Phase::PreparingRoute || previous_phase == mission::Phase::Rerouting) &&
       (state.phase == mission::Phase::Standby || state.phase == mission::Phase::Stopping));
    if (failed_solve || (committed && committed->outcome != mission::CommitOutcome::Committed)) {
      command_completed_ = true;
      command_reason_ = mission::toString(state.reason);
    }
  }
  if (state.phase != mission::Phase::Rerouting) handoff_hold_ = false;
  if (
    result.accepted && std::holds_alternative<mission::CleanupResult>(event) && state.phase == mission::Phase::Standby)
  {
    committed_.reset();
    rebuild_pending_ = true;
  }
  for (auto & effect : core_->takeEffects()) mission_effects_.push_back(std::move(effect));
  return result;
}

void BehaviourNode::mission_command(const Command::Request::SharedPtr request, Command::Response::SharedPtr response)
{
  dispatch_mission(mission::Tick{now().nanoseconds()});
  if (!request->command_id.empty() && request->command != Command::Request::STOP) {
    const auto previous = command_results_.find(request->command_id);
    if (previous != command_results_.end()) {
      *response = previous->second;
      return;
    }
  }
  mission::Result result{false, false, mission::Reason::InvalidCommand};
  std::string rejection;
  const auto & token = core_->state().token;
  if (
    request->command != Command::Request::STOP &&
    (request->session != token.session || request->epoch != token.epoch || !fresh(request->observed_state_stamp, 2.0)))
  {
    rejection = "STALE_OPERATOR_STATE";
  } else {
    switch (request->command) {
      case Command::Request::SUBMIT_GOAL: {
        try {
          if (request->goal.header.frame_id.empty()) throw std::runtime_error("missing_goal_frame");
          auto goal = request->goal;
          if (goal.header.frame_id != map_frame_) goal = tf_buffer_->transform(goal, map_frame_);
          result = dispatch_mission(mission::SubmitGoal{mission::Goal{goal.point.x, goal.point.y, goal.point.z}});
        } catch (const std::exception & error) {
          rejection = std::string("GOAL_TRANSFORM_FAILED: ") + error.what();
        }
        break;
      }
      case Command::Request::CONFIRM:
        result = dispatch_mission(mission::Confirm{request->candidate_id});
        break;
      case Command::Request::CANCEL_PREVIEW:
        result = dispatch_mission(mission::CancelPreview{});
        break;
      case Command::Request::STOP:
        result = dispatch_mission(mission::Stop{});
        break;
      case Command::Request::RESET:
        result = dispatch_mission(mission::Reset{});
        break;
      case Command::Request::CANCEL_ACTIVE_ROUTE:
        result = dispatch_mission(mission::CancelActiveRoute{});
        break;
      default:
        break;
    }
  }
  last_command_id_ = request->command_id;
  last_command_ = request->command;
  last_command_token_ = core_->state().token;
  command_accepted_ = response->accepted = result.accepted;
  command_completed_ = response->completed = result.completed;
  command_reason_ = response->reason = rejection.empty() ? mission::toString(result.reason) : rejection;
  response->state_version = core_->state().version;
  if (command_results_.size() >= 256) command_results_.clear();
  if (!request->command_id.empty()) command_results_[request->command_id] = *response;
  publish_authority();  // Stop is applied before any asynchronous reply can be handled.
  publish_mission();
}

void BehaviourNode::step_mission()
{
  if (fence_busy_ && std::chrono::steady_clock::now() - fence_sent_ > std::chrono::seconds(2)) {
    route_control_client_->remove_pending_request(fence_request_id_);
    fence_busy_ = false;
  }
  while (!mission_effects_.empty()) {
    const auto effect = mission_effects_.front();
    const auto token = std::visit([](const auto & value) { return value.token; }, effect);
    if (token != core_->state().token) {
      mission_effects_.pop_front();
      continue;
    }
    if (std::holds_alternative<mission::RequestHold>(effect)) {
      publish_authority();
    } else if (std::holds_alternative<mission::InvalidateWork>(effect)) {
      if (!fenced_token_ || *fenced_token_ != token) {
        if (!fence_busy_ && route_control_client_->service_is_ready()) {
          auto request = std::make_shared<Control::Request>();
          request->operation = route_owner_acquired_ ? request->INVALIDATE : request->ACQUIRE;
          request->session = token.session;
          request->epoch = token.epoch;
          request->request_id = token.request;
          fence_busy_ = true;
          fence_sent_ = std::chrono::steady_clock::now();
          const auto future = route_control_client_->async_send_request(
            request, [this, token](rclcpp::Client<Control>::SharedFuture reply) {
              fence_busy_ = false;
              if (reply.get()->success && reply.get()->map_revision > 0) {
                route_owner_acquired_ = true;
                fenced_token_ = token;
              } else if (reply.get()->reason == "stale_route_owner") {
                route_owner_acquired_ = false;  // A restarted world model has lost the ownership lease.
              }
            });
          fence_request_id_ = future.request_id;
        }
        return;
      }
    } else if (const auto * compute = std::get_if<mission::ComputeRoute>(&effect)) {
      if (!prepare_client_->service_is_ready()) return;
      auto request = std::make_shared<lanelet_msgs::srv::PrepareRoute::Request>();
      request->session = token.session;
      request->epoch = token.epoch;
      request->request_id = token.request;
      request->base_revision = compute->base_revision;
      request->goal = point(compute->goal);
      prepare_client_->async_send_request(
        request, [this, token](rclcpp::Client<lanelet_msgs::srv::PrepareRoute>::SharedFuture reply) {
          const auto response = reply.get();
          std::optional<mission::Candidate> candidate;
          if (response->success) {
            const auto & route = response->candidate;
            candidate = mission::Candidate{
              route.id, route.base_revision, route.map_revision, route.start_lanelet_id, route.goal_lanelet_id};
          }
          const auto result = dispatch_mission(mission::RouteComputed{token, candidate});
          if (result.accepted && candidate && core_->state().candidate) preview_ = response->candidate;
          if (result.accepted && !response->success) command_reason_ = response->reason;
          publish_mission();
        });
    } else if (const auto * commit = std::get_if<mission::CommitRoute>(&effect)) {
      if (!commit_client_->service_is_ready()) return;
      if (!preview_ || preview_->id != commit->candidate.id) {
        dispatch_mission(mission::ExecutionFailed{});
        return;
      }
      const auto candidate = *preview_;
      auto request = std::make_shared<lanelet_msgs::srv::CommitRoute::Request>();
      request->session = token.session;
      request->epoch = token.epoch;
      request->request_id = token.request;
      request->candidate_id = candidate.id;
      request->base_revision = candidate.base_revision;
      commit_client_->async_send_request(
        request, [this, token, candidate](rclcpp::Client<lanelet_msgs::srv::CommitRoute>::SharedFuture reply) {
          const auto response = reply.get();
          const auto outcome = response->success ? mission::CommitOutcome::Committed : mission::CommitOutcome::Rejected;
          const auto result =
            dispatch_mission(mission::CommitResult{token, candidate.id, outcome, response->route_revision});
          if (result.accepted && response->success && core_->state().phase == mission::Phase::Navigating) {
            committed_ = candidate;
            install_route(candidate);
            last_epoch_change_ = std::chrono::steady_clock::now();
          }
          publish_authority();
          publish_mission();
        });
    } else if (const auto * cleanup = std::get_if<mission::Cleanup>(&effect)) {
      // Cleanup can expire while queued without changing the work token. An
      // available service must not revive an operation the core has cancelled.
      if (core_->state().cleanup_pending) {
        if (!clear_walls_client_->service_is_ready() || !route_control_client_->service_is_ready()) return;
        begin_cleanup(*cleanup);
      }
    }
    mission_effects_.pop_front();
  }
}

void BehaviourNode::begin_cleanup(const mission::Cleanup & effect)
{
  const auto token = effect.token;
  clear_walls_client_->async_send_request(
    std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this, token](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture walls) {
      if (token != core_->state().token || !core_->state().cleanup_pending) return;
      if (!walls.get()->success) {
        dispatch_mission(mission::CleanupResult{token, false, core_->state().route_revision});
        return;
      }
      auto query = std::make_shared<Control::Request>();
      query->operation = query->QUERY;
      query->session = token.session;
      query->epoch = token.epoch;
      query->request_id = token.request;
      route_control_client_->async_send_request(
        query, [this, token, query](rclcpp::Client<Control>::SharedFuture state) {
          if (token != core_->state().token || !core_->state().cleanup_pending) return;
          if (!state.get()->success) {
            dispatch_mission(mission::CleanupResult{token, false, core_->state().route_revision});
            return;
          }
          auto clear = std::make_shared<Control::Request>(*query);
          clear->operation = clear->CLEAR;
          clear->expected_revision = state.get()->route_revision;
          route_control_client_->async_send_request(clear, [this, token](rclcpp::Client<Control>::SharedFuture reply) {
            dispatch_mission(mission::CleanupResult{token, reply.get()->success, reply.get()->route_revision});
            publish_mission();
          });
        });
    });
}

void BehaviourNode::install_route(const lanelet_msgs::msg::RouteCandidate & candidate)
{
  auto route = std::make_shared<lanelet_msgs::srv::GetShortestRoute::Response>();
  route->success = !candidate.lanelets.empty();
  route->lanelets = candidate.lanelets;
  route->transitions = candidate.transitions;
  auto index = std::make_shared<std::unordered_map<int64_t, size_t>>();
  std::vector<int64_t> ids;
  for (size_t i = 0; i < route->lanelets.size(); ++i) {
    (*index)[route->lanelets[i].id] = i;
    ids.push_back(route->lanelets[i].id);
  }
  tree_->updateBlackboard("global_route", route);
  tree_->updateBlackboard("global_route_index_map", index);
  tree_->updateBlackboard("global_route_lanelet_ids", ids);
  if (!route->lanelets.empty()) {
    tree_->updateBlackboard("goal_lanelet", std::make_shared<lanelet_msgs::msg::Lanelet>(route->lanelets.back()));
  }
  auto goal = std::make_shared<geometry_msgs::msg::PointStamped>();
  goal->header.frame_id = map_frame_;
  goal->point = candidate.goal;
  tree_->updateBlackboard("goal_point", goal);
}

void BehaviourNode::update_mission_observations()
{
  const auto & state = core_->state();
  const bool feedback_fresh =
    execution_feedback_ && fresh(execution_feedback_->header.stamp) &&
    std::chrono::steady_clock::now() - last_feedback_receipt_ < std::chrono::milliseconds(750) &&
    execution_feedback_->session == state.token.session && execution_feedback_->epoch == state.token.epoch &&
    execution_feedback_->ready;
  if (incremental_odom_ && fresh(incremental_odom_->header.stamp) && feedback_fresh) {
    const auto & v = incremental_odom_->twist.twist.linear;
    const auto stamp = std::min(
      behaviour_msgs::ExecutionGate::stamp(incremental_odom_->header.stamp),
      behaviour_msgs::ExecutionGate::stamp(execution_feedback_->header.stamp));
    dispatch_mission(
      mission::MotionObserved{state.token.epoch, stamp, std::hypot(v.x, v.y), execution_feedback_->held});
  }
  if (state.phase != mission::Phase::Navigating && state.phase != mission::Phase::Rerouting) return;
  if (!feedback_fresh && std::chrono::steady_clock::now() - last_epoch_change_ > std::chrono::seconds(1)) {
    dispatch_mission(mission::ExecutionFailed{});
    return;
  }
  if (!route_ahead_ || !fresh(route_ahead_->header.stamp) || !odom_ || !fresh(odom_->header.stamp)) return;
  if (route_ahead_->route_revision != state.route_revision) {
    if (std::chrono::steady_clock::now() - last_epoch_change_ > std::chrono::seconds(1)) {
      dispatch_mission(mission::RouteObserved{
        state.route_revision, behaviour_msgs::ExecutionGate::stamp(route_ahead_->header.stamp), false, false});
    }
    return;
  }
  const bool detour = authority_ && tree_ && lanelets_ahead_ && fresh(lanelets_ahead_->header.stamp) &&
                      mission::verifiedDetour(
                        tree_->getBlackboard<behaviour_msgs::msg::ExecuteBehaviour>("execution_intent"),
                        *authority_,
                        odom_->pose.pose,
                        lanelets_ahead_->lanelets,
                        now().nanoseconds());
  const bool usable = committed_ && route_ahead_->has_active_route &&
                      route_ahead_->map_revision == committed_->map_revision &&
                      (near_path(odom_->pose.pose.position, route_ahead_->lanelets) || detour);
  bool shared_prefix = false;
  if (preview_ && route_ahead_->lanelets.size() >= 2 && preview_->lanelets.size() >= 2) {
    shared_prefix = preview_->lanelets[0].id == route_ahead_->lanelets[0].id &&
                    preview_->lanelets[1].id == route_ahead_->lanelets[1].id;
  }
  const bool held = feedback_fresh && execution_feedback_->held && incremental_odom_ &&
                    fresh(incremental_odom_->header.stamp) &&
                    std::hypot(incremental_odom_->twist.twist.linear.x, incremental_odom_->twist.twist.linear.y) < 0.1;
  handoff_hold_ = state.phase == mission::Phase::Rerouting && state.candidate && !shared_prefix;
  dispatch_mission(mission::RouteObserved{
    state.route_revision,
    behaviour_msgs::ExecutionGate::stamp(route_ahead_->header.stamp),
    usable,
    held || (usable && shared_prefix && !intersection_core_->crossing())});
}

bool BehaviourNode::mission_navigable() const
{
  const auto & state = core_->state();
  return (state.phase == mission::Phase::Navigating || state.phase == mission::Phase::Rerouting) && !state.hold &&
         !handoff_hold_;
}

void BehaviourNode::publish_authority()
{
  update_intersection();
  authority_ = std::make_shared<behaviour_msgs::msg::ExecutionAuthority>();
  const auto & state = core_->state();
  authority_->header.stamp = now();
  authority_->session = state.token.session;
  authority_->epoch = state.token.epoch;
  authority_->route_revision = state.route_revision;
  authority_->sequence = ++authority_sequence_;
  authority_->hold = state.hold || handoff_hold_ || intersection_result_.hard_hold;
  authority_->constraint_generation = constraint_generation_;
  authority_->constraint = intersection_result_.constraint;
  authority_->constraint.header.stamp = authority_->header.stamp;
  authority_->route_lanelet_ids = intersection_result_.route_lanelet_ids;
  authority_->detour_lanelet_ids = intersection_result_.detour_lanelet_ids;
  authority_pub_->publish(*authority_);
  if (tree_) tree_->updateBlackboard("execution_authority", authority_);
  if (authority_->hold) {
    behaviour_msgs::msg::ExecuteBehaviour stop;
    stop.header = authority_->header;
    stop.session = authority_->session;
    stop.epoch = authority_->epoch;
    stop.route_revision = authority_->route_revision;
    stop.sequence = authority_->sequence;
    stop.constraint_generation = authority_->constraint_generation;
    stop.behaviour = "standby";
    stop_pub_->publish(stop);
  }
}

void BehaviourNode::publish_mission()
{
  const auto & state = core_->state();
  if (command_accepted_ && !command_completed_ && last_command_token_ == state.token) {
    switch (last_command_) {
      case Command::Request::SUBMIT_GOAL:
        command_completed_ = state.phase == mission::Phase::RouteReady || state.phase == mission::Phase::Navigating ||
                             state.phase == mission::Phase::Standby;
        break;
      case Command::Request::CONFIRM:
        command_completed_ = state.phase == mission::Phase::Navigating;
        break;
      case Command::Request::STOP:
      case Command::Request::CANCEL_ACTIVE_ROUTE:
        command_completed_ = state.phase == mission::Phase::Stopped;
        break;
      case Command::Request::RESET:
        command_completed_ = state.phase == mission::Phase::Standby;
        break;
      default:
        break;
    }
    if (command_completed_) command_reason_ = mission::toString(state.reason);
  }
  behaviour_msgs::msg::MissionState snapshot;
  snapshot.header.stamp = now();
  snapshot.header.frame_id = map_frame_;
  snapshot.session = state.token.session;
  snapshot.epoch = state.token.epoch;
  snapshot.version = state.version;
  snapshot.phase = static_cast<uint8_t>(state.phase);
  snapshot.reason_code = static_cast<uint16_t>(state.reason);
  snapshot.reason = mission::toString(state.reason);
  snapshot.action = handoff_hold_ ? "Hold for route handoff" : state.hold ? "Hold" : "Follow committed route";
  snapshot.hold = state.hold || handoff_hold_ || intersection_result_.hard_hold || intersection_result_.decision.hold;
  snapshot.decision = intersection_result_.decision;
  snapshot.decision.header = snapshot.header;
  snapshot.decision.constraint_generation = constraint_generation_;
  if (!state.hold && !handoff_hold_ && snapshot.decision.reason != behaviour_msgs::msg::IntersectionDecision::NONE)
    snapshot.action = snapshot.decision.action;
  const auto matches = [&](const auto & feedback) {
    return feedback && fresh(feedback->header.stamp) && feedback->session == state.token.session &&
           feedback->epoch == state.token.epoch && feedback->route_revision == state.route_revision &&
           feedback->constraint_generation == constraint_generation_;
  };
  snapshot.decision.planning_reason =
    matches(planning_feedback_) ? planning_feedback_->reason : "NO_FRESH_PLANNER_FEEDBACK";
  snapshot.decision.execution_reason =
    matches(execution_feedback_) ? execution_feedback_->reason : "NO_FRESH_EXECUTION_FEEDBACK";
  snapshot.decision.constraint_applied = matches(execution_feedback_) && execution_feedback_->constraint_applied;
  if (state.hold || handoff_hold_) {
    snapshot.decision.reason = behaviour_msgs::msg::IntersectionDecision::MISSION_HOLD;
    snapshot.decision.action = snapshot.action;
    snapshot.decision.explanation = snapshot.reason;
    snapshot.decision.waiting_for = state.phase == mission::Phase::Stopped || state.phase == mission::Phase::GoalReached
                                      ? "Explicit Reset"
                                      : "Mission hold and cleanup completion";
  }
  snapshot.route_revision = state.route_revision;
  snapshot.has_destination = state.destination.has_value();
  if (state.destination) snapshot.destination = point(*state.destination);
  snapshot.has_pending_goal = state.pending_goal.has_value();
  if (state.pending_goal) snapshot.pending_goal = point(*state.pending_goal);
  if (state.candidate && preview_) {
    snapshot.candidate_id = state.candidate->id;
    snapshot.candidate_path = path(*preview_);
  }
  if (committed_) snapshot.committed_path = path(*committed_);
  if (odom_) {
    snapshot.ego.header = odom_->header;
    snapshot.ego.pose = odom_->pose.pose;
  }
  snapshot.commit_pending = state.commit_pending;
  snapshot.cleanup_pending = state.cleanup_pending;
  snapshot.command_id = last_command_id_;
  snapshot.command_accepted = command_accepted_;
  snapshot.command_completed = command_completed_;
  snapshot.command_reason = command_reason_;
  if (!last_command_id_.empty()) {
    const auto cached = command_results_.find(last_command_id_);
    if (cached != command_results_.end()) {
      cached->second.completed = command_completed_;
      cached->second.reason = command_reason_;
      cached->second.state_version = state.version;
    }
  }
  mission_state_pub_->publish(snapshot);
  std::ostringstream material;
  material << snapshot.epoch << ':' << static_cast<int>(snapshot.phase) << ':' << snapshot.reason << ':'
           << snapshot.hold << ':' << snapshot.route_revision << ':' << snapshot.candidate_id << ':'
           << snapshot.command_id << ':' << snapshot.command_accepted << ':' << snapshot.command_completed << ':'
           << snapshot.command_reason << ':' << snapshot.decision.reason << ':' << snapshot.decision.regulatory_id
           << ':' << snapshot.decision.approach_lanelet_id << ':' << snapshot.decision.stop_line_id << ':'
           << snapshot.decision.entered << ':' << snapshot.decision.constraint_applied << ':'
           << snapshot.decision.planning_reason << ':' << snapshot.decision.execution_reason;
  for (const auto & id : snapshot.decision.blocker_ids) material << ':' << id;
  for (const auto & evidence : snapshot.decision.signal_observations)
    material << ':' << evidence.detection_id << ':' << static_cast<int>(evidence.association_status) << ':'
             << evidence.way_id << ':' << evidence.regulatory_id << ':' << evidence.colour;
  if (material.str() != material_state_) {
    material_state_ = material.str();
    behaviour_msgs::msg::MissionEvent event;
    event.header = snapshot.header;
    event.sequence = ++event_sequence_;
    event.session = state.token.session;
    event.epoch = state.token.epoch;
    event.state_version = state.version;
    event.previous_phase = last_phase_;
    event.phase = snapshot.phase;
    event.reason =
      !snapshot.command_id.empty() && !snapshot.command_accepted ? snapshot.command_reason : snapshot.reason;
    event.candidate_id = snapshot.candidate_id;
    event.route_revision = snapshot.route_revision;
    event.command_id = snapshot.command_id;
    event.decision = snapshot.decision;
    if (snapshot.command_accepted || snapshot.command_id.empty())
      event.reason = intersection::reasonName(snapshot.decision.reason);
    mission_event_pub_->publish(event);
    last_phase_ = snapshot.phase;
  }
}
}  // namespace behaviour
