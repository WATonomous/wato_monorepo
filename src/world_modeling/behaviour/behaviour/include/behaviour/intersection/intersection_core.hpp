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

#ifndef BEHAVIOUR__INTERSECTION__INTERSECTION_CORE_HPP_
#define BEHAVIOUR__INTERSECTION__INTERSECTION_CORE_HPP_

#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "behaviour/mission/behaviour_core.hpp"
#include "behaviour_msgs/msg/intersection_decision.hpp"
#include "behaviour_msgs/msg/motion_constraint.hpp"
#include "lanelet_msgs/msg/lanelet.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "world_model_msgs/msg/world_object_array.hpp"

namespace behaviour::intersection
{
using Time = mission::Time;

struct Observation
{
  Time now{0};
  uint64_t epoch{0};
  uint64_t route_revision{0};
  bool enabled{false};
  bool route_verified{false};
  const std::vector<lanelet_msgs::msg::Lanelet> * route{nullptr};
  const geometry_msgs::msg::PoseStamped * ego{nullptr};
  const nav_msgs::msg::Odometry * motion{nullptr};
  Time hold_stamp{0};
  bool held{false};
  const world_model_msgs::msg::WorldObjectArray * objects{nullptr};
};

struct Result
{
  behaviour_msgs::msg::IntersectionDecision decision;
  behaviour_msgs::msg::MotionConstraint constraint;
  bool hard_hold{false};
  std::vector<int64_t> route_lanelet_ids;
  std::vector<int64_t> detour_lanelet_ids;
};

struct Config
{
  std::string map_frame{"map"};
  double front_offset_m{3.5};
  double vehicle_length_m{4.8};
  double lookahead_m{100};
  double pose_lateral_tolerance_m{4.5};
  double stop_near_line_m{2.0};
  double stop_speed_mps{0.1};
  double stop_position_tolerance_m{0.4};
  Time freshness_ns{500000000};
  Time stop_dwell_ns{1000000000};
  size_t colour_index{1};
  size_t actor_index{0};
};

// One synchronous owner of context, rule state and the mapped motion target.
// Association IDs are diagnostic inputs, never evidence that the car passed.
class IntersectionCore
{
public:
  explicit IntersectionCore(Config config = Config());
  Result update(const Observation & input);

  bool crossing() const
  {
    return active_ && entered_;
  }

  void reset();

private:
  struct RoutePart
  {
    lanelet_msgs::msg::Lanelet lanelet;
    double start{0};
    double end{0};
    size_t occurrence{0};
    bool governs{true};
  };

  struct Control
  {
    uint8_t kind{0};
    lanelet_msgs::msg::RegulatoryElement regulatory;
    lanelet_msgs::msg::Way line;
    double stop_s{0};
    double exit_s{0};
    size_t part{0};
    int64_t movement{0};
    int64_t approach{0};
    std::vector<int64_t> priority_lanes;
    std::vector<geometry_msgs::msg::Point> movement_path;
    bool row_mapped{false};
    std::string id;
  };

  struct Projection
  {
    double s;
    double lateral;
    size_t part;
  };

  bool build_route(const std::vector<lanelet_msgs::msg::Lanelet> & route);
  std::optional<Projection> project(const geometry_msgs::msg::Point & point, double yaw, double max_step) const;
  std::optional<Control> next_control(double front_s, Result & result) const;
  void attach(Result & result, double front_s) const;
  bool occupancy(const Observation & input, Result & result, bool latch_priority);
  void fail(Result & result, uint16_t reason, const std::string & explanation) const;

  Config config_;
  uint64_t epoch_{0};
  uint64_t revision_{0};
  Time last_now_{0};
  Time last_pose_stamp_{0};
  std::optional<geometry_msgs::msg::Point> last_pose_;
  std::optional<geometry_msgs::msg::Point> last_front_;
  bool line_crossed_{false};
  std::optional<double> last_s_;
  std::vector<RoutePart> parts_;
  std::optional<Control> active_;
  double completed_s_{-1e30};
  bool entered_{false};
  bool previously_permitted_{false};
  bool stop_complete_{false};
  bool priority_latched_{false};
  bool handoff_fault_{false};
  Time permission_stamp_{0};
  std::set<std::string> priority_ids_;
  mission::StandstillTracker standstill_;
  std::optional<Time> dwell_start_;
  std::optional<geometry_msgs::msg::Point> dwell_position_;
};

const char * reasonName(uint16_t reason);
}  // namespace behaviour::intersection

#endif  // BEHAVIOUR__INTERSECTION__INTERSECTION_CORE_HPP_
