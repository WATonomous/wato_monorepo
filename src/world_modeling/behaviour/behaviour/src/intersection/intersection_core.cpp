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

#include "behaviour/intersection/intersection_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "behaviour/intersection/signal_evidence.hpp"
#include "lanelet_msgs/stop_line_geometry.hpp"

namespace behaviour::intersection
{
namespace
{
using Decision = behaviour_msgs::msg::IntersectionDecision;
using Point = geometry_msgs::msg::Point;

Time stamp(const builtin_interfaces::msg::Time & value)
{
  return static_cast<Time>(value.sec) * 1000000000 + value.nanosec;
}

bool fresh(Time source, Time now, Time age)
{
  return source > 0 && source <= now && now - source <= age;
}

bool has(const std::vector<int64_t> & ids, int64_t id)
{
  return std::find(ids.begin(), ids.end(), id) != ids.end();
}

double length(const std::vector<Point> & line)
{
  double result = 0;
  for (size_t i = 1; i < line.size(); ++i) result += std::hypot(line[i].x - line[i - 1].x, line[i].y - line[i - 1].y);
  return result;
}

double distance(const Point & point, const std::vector<Point> & line)
{
  double result = std::numeric_limits<double>::infinity();
  for (size_t i = 1; i < line.size(); ++i) {
    const auto & a = line[i - 1];
    const auto & b = line[i];
    const double dx = b.x - a.x, dy = b.y - a.y, squared = dx * dx + dy * dy;
    const double t = squared > 0 ? std::clamp(((point.x - a.x) * dx + (point.y - a.y) * dy) / squared, 0.0, 1.0) : 0;
    result = std::min(result, std::hypot(point.x - a.x - t * dx, point.y - a.y - t * dy));
  }
  return result;
}

uint8_t kind(const lanelet_msgs::msg::RegulatoryElement & regulatory)
{
  if (regulatory.subtype == "traffic_light") return Decision::CONTROL_SIGNAL;
  if (regulatory.subtype == "stop_sign" || regulatory.subtype == "all_way_stop") return Decision::CONTROL_STOP;
  if (regulatory.subtype == "yield" || regulatory.subtype == "right_of_way") return Decision::CONTROL_YIELD;
  if (regulatory.subtype == "traffic_sign")
    for (size_t i = 0; i < regulatory.attribute_keys.size() && i < regulatory.attribute_values.size(); ++i) {
      if (regulatory.attribute_keys[i] == "sign_type") {
        if (regulatory.attribute_values[i] == "stop") return Decision::CONTROL_STOP;
        if (regulatory.attribute_values[i] == "yield") return Decision::CONTROL_YIELD;
      }
    }
  return Decision::CONTROL_NONE;
}
}  // namespace

IntersectionCore::IntersectionCore(Config config)
: config_(std::move(config))
, standstill_(config_.stop_dwell_ns, config_.freshness_ns, config_.stop_speed_mps)
{}

void IntersectionCore::reset()
{
  parts_.clear();
  active_.reset();
  last_s_.reset();
  last_pose_.reset();
  last_front_.reset();
  line_crossed_ = false;
  last_pose_stamp_ = 0;
  completed_s_ = -1e30;
  entered_ = previously_permitted_ = stop_complete_ = priority_latched_ = false;
  priority_ids_.clear();
  standstill_.reset();
  dwell_start_.reset();
  dwell_position_.reset();
  revision_ = 0;
  handoff_fault_ = false;
  permission_stamp_ = 0;
}

bool IntersectionCore::build_route(const std::vector<lanelet_msgs::msg::Lanelet> & route)
{
  parts_.clear();
  double arc = 0;
  for (size_t i = 0; i < route.size(); ++i) {
    const auto & lane = route[i];
    if (
      lane.centerline.size() < 2 ||
      !std::all_of(lane.centerline.begin(), lane.centerline.end(), lanelet_msgs::geometry::finite))
      return false;
    bool lateral = false;
    if (i + 1 < route.size()) {
      const auto & next = route[i + 1];
      lateral = (lane.can_change_left && lane.left_lane_id == next.id) ||
                (lane.can_change_right && lane.right_lane_id == next.id);
      if (!lateral && !has(lane.successor_ids, next.id)) return false;
      // A lateral pair covers the same longitudinal interval. Project on the
      // intended target lane instead of adding a fictitious backwards connector.
      if (lateral) {
        const double size = length(lane.centerline);
        if (size < 0.1) return false;
        parts_.push_back({lane, arc, arc + size, i, false});
        continue;
      }
      const auto & end = lane.centerline.back();
      const auto & start = next.centerline.front();
      if (std::hypot(end.x - start.x, end.y - start.y) > 2.0) return false;
    }
    const double size = length(lane.centerline);
    if (size < 0.1) return false;
    parts_.push_back({lane, arc, arc + size, i});
    arc += size;
  }
  return !parts_.empty();
}

std::optional<IntersectionCore::Projection> IntersectionCore::project(
  const Point & point, double yaw, double max_step) const
{
  std::optional<Projection> best;
  for (size_t part = 0; part < parts_.size(); ++part) {
    const auto & points = parts_[part].lanelet.centerline;
    double arc = parts_[part].start;
    for (size_t i = 1; i < points.size(); ++i) {
      const auto & a = points[i - 1];
      const auto & b = points[i];
      const double dx = b.x - a.x, dy = b.y - a.y, size = std::hypot(dx, dy);
      if (size < 1e-6) continue;
      if ((dx * std::cos(yaw) + dy * std::sin(yaw)) / size < 0.5) {
        arc += size;
        continue;
      }
      const double raw = ((point.x - a.x) * dx + (point.y - a.y) * dy) / (size * size);
      const bool last = part + 1 == parts_.size() && i + 1 == points.size();
      const double t = std::clamp(raw, 0.0, last ? 1.0 + 5.0 / size : 1.0);
      const double s = arc + t * size;
      if (std::abs(point.z - (a.z + t * (b.z - a.z))) > 1.5) {
        arc += size;
        continue;
      }
      const double lateral = std::hypot(point.x - a.x - t * dx, point.y - a.y - t * dy);
      if (
        lateral <= config_.pose_lateral_tolerance_m &&
        (!last_s_ || (s >= *last_s_ - 2.0 && s <= *last_s_ + max_step)) &&
        (!best || lateral < best->lateral - 1e-4 || (std::abs(lateral - best->lateral) < 1e-4 && s < best->s)))
        best = Projection{s, lateral, part};
      arc += size;
    }
  }
  return best;
}

void IntersectionCore::fail(Result & result, uint16_t reason, const std::string & explanation) const
{
  result.hard_hold = true;
  result.decision.hold = true;
  result.decision.reason = reason;
  result.decision.action = "Hold for verified intersection guidance";
  result.decision.explanation = explanation;
  result.decision.waiting_for = "Fresh pose, route or validated map geometry";
}

std::optional<IntersectionCore::Control> IntersectionCore::next_control(double front_s, Result & result) const
{
  std::optional<Control> best;
  for (size_t i = 0; i < parts_.size(); ++i) {
    const auto & part = parts_[i];
    if (!part.governs) continue;
    if (part.end < front_s - config_.vehicle_length_m || part.start - front_s > config_.lookahead_m) continue;
    for (const auto & regulatory : part.lanelet.regulatory_elements) {
      const auto control_kind = kind(regulatory);
      if (control_kind == Decision::CONTROL_NONE) continue;
      if (
        regulatory.subtype == "right_of_way" &&
        (!has(regulatory.yield_lanelet_ids, part.lanelet.id) ||
         std::any_of(
           part.lanelet.regulatory_elements.begin(), part.lanelet.regulatory_elements.end(), [](const auto & reg) {
             return reg.subtype != "right_of_way" && kind(reg) != Decision::CONTROL_NONE;
           })))
        continue;
      const auto resolution = lanelet_msgs::geometry::resolveStopLine(part.lanelet.centerline, regulatory);
      if (resolution.status != lanelet_msgs::geometry::StopLineStatus::Valid) {
        // Do not let a farther valid control conceal an unresolved nearer one.
        if (!best || part.start <= best->stop_s) {
          result.decision.regulatory_id = regulatory.id;
          result.decision.approach_lanelet_id = part.lanelet.id;
          result.decision.control_kind = control_kind;
          fail(
            result,
            resolution.status == lanelet_msgs::geometry::StopLineStatus::Ambiguous ? Decision::STOP_LINE_AMBIGUOUS
                                                                                   : Decision::STOP_LINE_MISSING,
            "Selected approach has no unique validated stop line");
          return std::nullopt;
        }
        continue;
      }
      const double stop_s = part.start + resolution.crossing.arc_m;
      if (
        stop_s <= completed_s_ + 1e-4 || stop_s < front_s - config_.vehicle_length_m - 0.5 ||
        stop_s - front_s > config_.lookahead_m)
        continue;
      Control candidate;
      candidate.approach = part.lanelet.id;
      candidate.kind = control_kind;
      candidate.regulatory = regulatory;
      candidate.line = *resolution.line;
      candidate.stop_s = stop_s;
      candidate.part = i;
      candidate.exit_s = part.end;
      candidate.movement = part.lanelet.id;
      candidate.movement_path = part.lanelet.centerline;
      size_t last_movement = i;
      for (size_t j = i + 1; j < parts_.size() && parts_[j].lanelet.is_intersection; ++j) {
        last_movement = j;
        candidate.movement = parts_[i + 1].lanelet.id;
        candidate.exit_s = parts_[j].end;
        candidate.movement_path.insert(
          candidate.movement_path.end(), parts_[j].lanelet.centerline.begin(), parts_[j].lanelet.centerline.end());
        candidate.priority_lanes.insert(
          candidate.priority_lanes.end(),
          parts_[j].lanelet.conflicting_lanelet_ids.begin(),
          parts_[j].lanelet.conflicting_lanelet_ids.end());
      }
      candidate.priority_lanes.insert(
        candidate.priority_lanes.end(),
        part.lanelet.conflicting_lanelet_ids.begin(),
        part.lanelet.conflicting_lanelet_ids.end());
      for (const auto & reg : part.lanelet.regulatory_elements) {
        candidate.priority_lanes.insert(
          candidate.priority_lanes.end(), reg.right_of_way_lanelet_ids.begin(), reg.right_of_way_lanelet_ids.end());
        if (reg.subtype == "all_way_stop")
          candidate.priority_lanes.insert(
            candidate.priority_lanes.end(), reg.yield_lanelet_ids.begin(), reg.yield_lanelet_ids.end());
      }
      candidate.priority_lanes.erase(
        std::remove_if(
          candidate.priority_lanes.begin(),
          candidate.priority_lanes.end(),
          [&](int64_t id) {
            return std::any_of(
              parts_.begin() + static_cast<ptrdiff_t>(i),
              parts_.begin() + static_cast<ptrdiff_t>(last_movement + 1),
              [&](const auto & item) { return item.lanelet.id == id; });
          }),
        candidate.priority_lanes.end());
      candidate.row_mapped = !candidate.priority_lanes.empty();
      candidate.id = std::to_string(revision_) + ":" + std::to_string(part.occurrence) + ":" +
                     std::to_string(regulatory.id) + ":" + std::to_string(candidate.line.id);
      if (!best || candidate.stop_s < best->stop_s - 0.1)
        best = candidate;
      else if (std::abs(candidate.stop_s - best->stop_s) < 0.1 && candidate.regulatory.id != best->regulatory.id) {
        // A right-of-way relation complements a stop/signal; it does not replace
        // that governing control. Two primary controls remain ambiguous.
        if (candidate.kind == Decision::CONTROL_YIELD) continue;
        if (best->kind == Decision::CONTROL_YIELD)
          best = candidate;
        else {
          fail(result, Decision::CONTROL_AMBIGUOUS, "Several primary controls govern the same approach line");
          return std::nullopt;
        }
      }
    }
  }
  return best;
}

void IntersectionCore::attach(Result & result, double front_s) const
{
  if (!active_) return;
  auto & decision = result.decision;
  decision.control_kind = active_->kind;
  decision.regulatory_id = active_->regulatory.id;
  decision.approach_lanelet_id = parts_[active_->part].lanelet.id;
  decision.movement_lanelet_id = active_->movement;
  decision.stop_line_id = active_->line.id;
  decision.stop_line = active_->line.points;
  decision.signed_distance_m = active_->stop_s - front_s;
  decision.entered = entered_;
  result.constraint.header.frame_id = config_.map_frame;
  result.constraint.context_id = active_->id;
  result.constraint.approach_lanelet_id = active_->approach;
  result.constraint.front_offset_m = config_.front_offset_m;
  result.constraint.stop_line_id = active_->line.id;
  result.constraint.stop_line = active_->line.points;
  result.constraint.signed_distance_m = decision.signed_distance_m;
}

bool IntersectionCore::occupancy(const Observation & input, Result & result, bool latch_priority)
{
  auto & decision = result.decision;
  decision.evidence_valid = false;
  if (!input.objects || stamp(input.objects->header.stamp) == 0) {
    decision.reason = Decision::OCCUPANCY_MISSING;
    decision.explanation = "No observation feed for the intersection";
    return false;
  }
  decision.occupancy_stamp = input.objects->header.stamp;
  if (!fresh(stamp(input.objects->header.stamp), input.now, config_.freshness_ns)) {
    decision.reason = Decision::OCCUPANCY_STALE;
    decision.explanation = "Intersection occupancy feed is stale";
    return false;
  }
  std::set<std::string> cars, crossing_cars, pedestrians;
  bool unverified = false;
  for (const auto & object : input.objects->objects) {
    std::string type;
    if (config_.actor_index < object.detection.results.size())
      type = object.detection.results[config_.actor_index].hypothesis.class_id;
    if (type == "traffic_light") continue;
    const bool pedestrian = type == "pedestrian" || type == "person" || type == "human";
    const bool car = type == "car" || type == "vehicle" || type == "truck" || type == "bicycle" || type == "cyclist" ||
                     type == "motorcycle" || type == "motorbike";
    const bool mapped = object.map_pose_valid && object.map_pose.header.frame_id == config_.map_frame &&
                        stamp(object.map_pose.header.stamp) == stamp(object.detection.header.stamp) &&
                        lanelet_msgs::geometry::finite(object.map_pose.pose.position);
    if (!mapped) {
      unverified = true;
      continue;
    }
    const bool priority = has(active_->priority_lanes, object.lanelet_ahead.current_lanelet_id);
    const bool near = distance(object.map_pose.pose.position, active_->movement_path) < 2.5;
    if (!priority && !near) continue;
    if (!fresh(stamp(object.detection.header.stamp), input.now, config_.freshness_ns)) {
      unverified = true;
      continue;
    }
    if (pedestrian || !car)
      pedestrians.insert(object.detection.id);
    else {
      if (priority) cars.insert(object.detection.id);
      // Newly arriving actors may not erase an earned all-way-stop turn, but an
      // actor already in the crossing remains a physical blocker.
      if (near && !has(active_->priority_lanes, object.lanelet_ahead.current_lanelet_id))
        crossing_cars.insert(object.detection.id);
    }
  }
  if (unverified) {
    decision.reason = Decision::OCCUPANCY_STALE;
    decision.explanation = "A road-user observation has stale or unverified pose evidence";
    return false;
  }
  decision.evidence_valid = true;
  if (latch_priority && !priority_latched_) {
    priority_ids_ = cars;
    priority_latched_ = true;
  }
  if (active_->kind == Decision::CONTROL_STOP && priority_latched_) {
    for (auto it = cars.begin(); it != cars.end();) {
      if (!priority_ids_.count(*it))
        it = cars.erase(it);
      else
        ++it;
    }
  }
  decision.blocker_ids.assign(pedestrians.begin(), pedestrians.end());
  if (!pedestrians.empty()) {
    decision.reason = Decision::PEDESTRIAN;
    decision.explanation = "Pedestrian or unknown actor occupies the movement";
    return false;
  }
  cars.insert(crossing_cars.begin(), crossing_cars.end());
  decision.blocker_ids.assign(cars.begin(), cars.end());
  if (!cars.empty()) {
    decision.reason = Decision::RIGHT_OF_WAY;
    decision.explanation = "Priority traffic or an occupied crossing blocks this movement";
    return false;
  }
  return true;
}

Result IntersectionCore::update(const Observation & input)
{
  Result result;
  result.decision.header.frame_id = config_.map_frame;
  if (input.epoch != epoch_ || input.now < last_now_) {
    reset();
    epoch_ = input.epoch;
  }
  last_now_ = input.now;
  if (!input.enabled) {
    reset();
    result.decision.reason = Decision::MISSION_HOLD;
    return result;
  }
  if (!input.route || input.route->empty()) {
    fail(result, Decision::MAP_MISSING, "Committed route has no map geometry");
    return result;
  }
  const bool changed = input.route_revision != revision_;
  const auto old_control = active_;
  const bool old_crossed = line_crossed_;
  const bool old_entered = entered_, old_permitted = previously_permitted_, old_stopped = stop_complete_,
             old_latched = priority_latched_;
  const auto old_priority = priority_ids_;
  const auto old_dwell = standstill_;
  const auto old_dwell_start = dwell_start_;
  const auto old_dwell_position = dwell_position_;
  if (changed) {
    // A validated mission handoff may rebase the same physical control, but
    // cannot retain permission for a different movement.
    revision_ = input.route_revision;
    last_s_.reset();
    last_pose_.reset();
    last_front_.reset();
    line_crossed_ = false;
    last_pose_stamp_ = 0;
    completed_s_ = -1e30;
    active_.reset();
    line_crossed_ = false;
    entered_ = previously_permitted_ = stop_complete_ = priority_latched_ = false;
    standstill_.reset();
    priority_ids_.clear();
    dwell_start_.reset();
    dwell_position_.reset();
    if (!build_route(*input.route)) {
      fail(result, Decision::ROUTE_UNVERIFIED, "Route connectivity or geometry is invalid");
      return result;
    }
  }
  if (handoff_fault_) {
    fail(result, Decision::ROUTE_UNVERIFIED, "Unverified route handoff during crossing; Stop and Reset are required");
    return result;
  }
  if (parts_.empty()) {
    fail(result, Decision::ROUTE_UNVERIFIED, "Route geometry is unavailable");
    return result;
  }
  for (const auto & lane : *input.route) result.route_lanelet_ids.push_back(lane.id);
  if (
    !input.ego || input.ego->header.frame_id != config_.map_frame ||
    !fresh(stamp(input.ego->header.stamp), input.now, config_.freshness_ns))
  {
    fail(result, Decision::POSE_STALE, "Ego pose is missing, in another frame or stale");
    return result;
  }
  const auto & pose = input.ego->pose;
  const auto & q = pose.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (!lanelet_msgs::geometry::finite(pose.position) || !std::isfinite(norm) || std::abs(norm - 1) > 0.01) {
    fail(result, Decision::POSE_STALE, "Ego pose is invalid");
    return result;
  }
  const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  Point front = pose.position;
  front.x += config_.front_offset_m * std::cos(yaw);
  front.y += config_.front_offset_m * std::sin(yaw);
  const Time pose_stamp = stamp(input.ego->header.stamp);
  const double moved = last_pose_ ? std::hypot(pose.position.x - last_pose_->x, pose.position.y - last_pose_->y) : 0;
  const double dt = last_pose_stamp_ > 0 ? static_cast<double>(pose_stamp - last_pose_stamp_) / 1e9 : 0;
  double observed_speed = 0;
  if (input.motion && fresh(stamp(input.motion->header.stamp), input.now, config_.freshness_ns)) {
    observed_speed = std::hypot(input.motion->twist.twist.linear.x, input.motion->twist.twist.linear.y);
    if (!std::isfinite(observed_speed)) observed_speed = 0;
  }
  const double credible_step = std::max(0.75, dt * std::max(1.0, observed_speed) * 1.5 + 0.3);
  if (last_pose_ && (pose_stamp < last_pose_stamp_ || moved > credible_step)) {
    fail(result, Decision::PROJECTION_INVALID, "Pose jumped without credible source-time progress");
    return result;
  }
  const auto projection = project(front, yaw, moved + 4.0);
  if (!projection) {
    fail(result, Decision::PROJECTION_INVALID, "Front position has no verified ordered route projection");
    return result;
  }
  const double front_s = projection->s;
  // The control resolver projects the front; the path planner starts at the
  // vehicle base. Retain every route part still under the body so crossing a
  // boundary with the front cannot remove the planner's geometric seed.
  size_t local_part = projection->part;
  while (local_part > 0 && parts_[local_part - 1].end >= front_s - config_.vehicle_length_m - 1.0) --local_part;
  const size_t local_begin = parts_[local_part].occurrence;
  result.route_lanelet_ids.clear();
  for (size_t i = local_begin; i < input.route->size(); ++i) result.route_lanelet_ids.push_back((*input.route)[i].id);
  const bool progress = last_s_ && pose_stamp > last_pose_stamp_ && front_s > *last_s_ + 0.01;
  result.constraint.front_position = front;
  result.constraint.pose_stamp = input.ego->header.stamp;
  const auto previous_front = last_front_;
  last_front_ = front;
  last_pose_ = pose.position;
  last_pose_stamp_ = pose_stamp;
  last_s_ = front_s;
  attach(result, front_s);
  if (!input.route_verified) {
    previously_permitted_ = false;
    fail(result, Decision::ROUTE_UNVERIFIED, "Committed route continuation is not freshly verified");
    return result;
  }
  if (active_ && entered_ && progress && front_s - config_.vehicle_length_m > active_->exit_s + 0.5) {
    completed_s_ = active_->stop_s;
    active_.reset();
    line_crossed_ = false;
    entered_ = previously_permitted_ = stop_complete_ = priority_latched_ = false;
    priority_ids_.clear();
    standstill_.reset();
    dwell_start_.reset();
    dwell_position_.reset();
    result = Result();
    for (size_t i = local_begin; i < input.route->size(); ++i) result.route_lanelet_ids.push_back((*input.route)[i].id);
  }
  if (!active_) {
    line_crossed_ = false;
    active_ = next_control(front_s, result);
    if (result.hard_hold) return result;
    if (changed && old_control) {
      const bool same = active_ && active_->regulatory.id == old_control->regulatory.id &&
                        active_->line.id == old_control->line.id && active_->line.points == old_control->line.points &&
                        active_->approach == old_control->approach && active_->movement == old_control->movement;
      if (same) {
        entered_ = old_entered;
        line_crossed_ = old_crossed;
        previously_permitted_ = old_permitted;
        stop_complete_ = old_stopped;
        priority_latched_ = old_latched;
        priority_ids_ = old_priority;
        standstill_ = old_dwell;
        dwell_start_ = old_dwell_start;
        dwell_position_ = old_dwell_position;
      } else if (old_entered) {
        handoff_fault_ = true;
        fail(result, Decision::ROUTE_UNVERIFIED, "Route handoff changed a crossing already entered");
        return result;
      }
    }
  }
  if (!active_) {
    result.decision.reason = Decision::NO_CONTROL;
    result.decision.action = "Follow verified route";
    result.decision.explanation = "No mapped control ahead on the intended continuation";
    result.decision.evidence_valid = true;
    // Permit existing overtake manoeuvres only outside a governed approach.
    const auto & lane = parts_[projection->part].lanelet;
    if (lane.can_change_left && lane.left_lane_id > 0) result.detour_lanelet_ids.push_back(lane.left_lane_id);
    if (lane.can_change_right && lane.right_lane_id > 0) result.detour_lanelet_ids.push_back(lane.right_lane_id);
    return result;
  }
  attach(result, front_s);
  if (
    !entered_ && previously_permitted_ && fresh(permission_stamp_, input.now, config_.freshness_ns) && progress &&
    previous_front)
  {
    auto line = active_->line;
    auto before = *previous_front, after = front;
    before.z = after.z = 0;
    for (auto & point : line.points) point.z = 0;
    if (!lanelet_msgs::geometry::referenceLineCrossings({before, after}, line).empty()) line_crossed_ = true;
  }
  if (!entered_ && line_crossed_ && progress && front_s > active_->stop_s + 0.02) entered_ = true;
  if (entered_) {
    result.decision.entered = true;
    result.decision.reason = Decision::ENTERED;
    result.decision.evidence_valid = true;
    result.decision.action = "Continue verified crossing";
    result.decision.explanation = "Permitted entry and positive geometric progress verified";
    result.decision.waiting_for = "Rear of vehicle to clear the mapped exit; forward obstacles remain enforced";
    return result;
  }
  auto & decision = result.decision;
  decision.hold = true;
  decision.action = "Hold before stop line";
  decision.waiting_for = "Intersection permission and fresh occupancy evidence";
  bool permission = false;
  if (active_->kind == Decision::CONTROL_SIGNAL) {
    std::vector<int64_t> ways;
    for (const auto & way : active_->regulatory.refers) ways.push_back(way.id);
    decision = signalEvidence(
      active_->regulatory.id,
      ways,
      input.objects ? input.objects->objects : std::vector<world_model_msgs::msg::WorldObject>{},
      input.now,
      config_.map_frame,
      config_.colour_index,
      config_.freshness_ns);
    if (!decision.hold) permission = occupancy(input, result, false);
  } else {
    if (active_->kind == Decision::CONTROL_STOP && !stop_complete_) {
      const bool near = std::abs(active_->stop_s - front_s) <= config_.stop_near_line_m;
      const bool motion_fresh =
        input.motion && fresh(stamp(input.motion->header.stamp), input.now, config_.freshness_ns);
      const bool hold_fresh = input.held && fresh(input.hold_stamp, input.now, config_.freshness_ns);
      const double speed = motion_fresh
                             ? std::hypot(input.motion->twist.twist.linear.x, input.motion->twist.twist.linear.y)
                             : std::numeric_limits<double>::infinity();
      const Time source = motion_fresh ? std::min(stamp(input.motion->header.stamp), input.hold_stamp) : 0;
      const bool position_moved =
        dwell_position_ && std::hypot(pose.position.x - dwell_position_->x, pose.position.y - dwell_position_->y) >
                             config_.stop_position_tolerance_m;
      if (
        !near || !motion_fresh || !hold_fresh || !std::isfinite(speed) || speed > config_.stop_speed_mps ||
        position_moved)
      {
        standstill_.reset();
        dwell_start_.reset();
        dwell_position_.reset();
      } else {
        if (!dwell_start_) {
          dwell_start_ = source;
          dwell_position_ = pose.position;
        }
        stop_complete_ = standstill_.observe(source, input.now, speed, true);
        decision.stop_dwell_s = static_cast<double>(source - *dwell_start_) / 1e9;
      }
      decision.reason = Decision::STOP_DWELL;
      decision.explanation = "Mapped stop requires fresh standstill and applied hold evidence at the line";
      decision.waiting_for = "One second of advancing standstill samples";
    }
    if (stop_complete_) decision.stop_dwell_s = static_cast<double>(config_.stop_dwell_ns) / 1e9;
    if (active_->kind != Decision::CONTROL_STOP || stop_complete_) {
      if (!active_->row_mapped) {
        decision.reason = Decision::RIGHT_OF_WAY_MISSING;
        decision.explanation = "Map does not establish the required priority/conflict lanelets";
      } else {
        permission = occupancy(input, result, active_->kind == Decision::CONTROL_STOP);
        if (permission) {
          decision.reason = active_->kind == Decision::CONTROL_STOP ? Decision::STOP_COMPLETE : Decision::YIELD;
          decision.explanation = "Required stop and priority/pedestrian checks are complete";
          decision.evidence_valid = true;
        }
      }
    }
  }
  previously_permitted_ = permission;
  if (permission) permission_stamp_ = pose_stamp;
  attach(result, front_s);
  decision.hold = !permission;
  decision.header.frame_id = config_.map_frame;
  if (permission) {
    decision.action = "Proceed through intended movement";
    decision.waiting_for = "Verified geometric entry and exit";
  }
  if (!entered_ && front_s > active_->stop_s + 0.5) {
    fail(result, Decision::CONTROL_OVERRUN, "Stop target is behind the front without verified permissive entry");
  } else
    result.constraint.active = true;
  if (permission) result.constraint.active = false;
  return result;
}

const char * reasonName(uint16_t reason)
{
  switch (reason) {
#define EVE_REASON(name) \
  case Decision::name:   \
    return #name
    EVE_REASON(NONE);
    EVE_REASON(NO_CONTROL);
    EVE_REASON(MAP_MISSING);
    EVE_REASON(POSE_STALE);
    EVE_REASON(ROUTE_UNVERIFIED);
    EVE_REASON(STOP_LINE_MISSING);
    EVE_REASON(STOP_LINE_AMBIGUOUS);
    EVE_REASON(SIGNAL_MISSING);
    EVE_REASON(SIGNAL_COLOUR_MISSING);
    EVE_REASON(SIGNAL_STALE);
    EVE_REASON(SIGNAL_CONFLICT);
    EVE_REASON(SIGNAL_RED);
    EVE_REASON(SIGNAL_GREEN);
    EVE_REASON(SIGNAL_ASSOCIATION_INVALID);
    EVE_REASON(STOP_DWELL);
    EVE_REASON(OCCUPANCY_MISSING);
    EVE_REASON(OCCUPANCY_STALE);
    EVE_REASON(RIGHT_OF_WAY);
    EVE_REASON(PEDESTRIAN);
    EVE_REASON(CONSTRAINT_FAILED);
    EVE_REASON(ENTERED);
    EVE_REASON(PASSED);
    EVE_REASON(YIELD);
    EVE_REASON(SIGNAL_YELLOW);
    EVE_REASON(MISSION_HOLD);
    EVE_REASON(CONTROL_AMBIGUOUS);
    EVE_REASON(PROJECTION_INVALID);
    EVE_REASON(CONTROL_OVERRUN);
    EVE_REASON(RIGHT_OF_WAY_MISSING);
    EVE_REASON(STOP_COMPLETE);
#undef EVE_REASON
    default:
      return "UNKNOWN_DECISION";
  }
}
}  // namespace behaviour::intersection
