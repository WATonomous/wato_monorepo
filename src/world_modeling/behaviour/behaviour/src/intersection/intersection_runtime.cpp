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
#include <cmath>

#include "behaviour/behaviour_node.hpp"
#include "behaviour/utils/lanelet.hpp"

namespace behaviour
{
void BehaviourNode::update_intersection()
{
  if (!intersection_core_) return;
  const auto & state = core_->state();
  intersection::Observation observation;
  observation.now = now().nanoseconds();
  observation.epoch = state.token.epoch;
  observation.route_revision = state.route_revision;
  observation.enabled = (state.phase == mission::Phase::Navigating || state.phase == mission::Phase::Rerouting);
  observation.route = committed_ ? &committed_->lanelets : nullptr;
  observation.route_verified = committed_ && route_ahead_ && fresh(route_ahead_->header.stamp) &&
                               route_ahead_->has_active_route && route_ahead_->route_revision == state.route_revision &&
                               route_ahead_->map_revision == committed_->map_revision;
  geometry_msgs::msg::PoseStamped ego;
  if (odom_) {
    ego.header = odom_->header;
    ego.pose = odom_->pose.pose;
    observation.ego = &ego;
  }
  observation.motion = incremental_odom_.get();
  const bool held = execution_feedback_ && fresh(execution_feedback_->header.stamp) &&
                    execution_feedback_->session == state.token.session &&
                    execution_feedback_->epoch == state.token.epoch &&
                    execution_feedback_->route_revision == state.route_revision &&
                    execution_feedback_->constraint_generation == constraint_generation_ &&
                    execution_feedback_->constraint_applied && execution_feedback_->held && execution_feedback_->ready;
  observation.held = held;
  if (held) observation.hold_stamp = behaviour_msgs::ExecutionGate::stamp(execution_feedback_->header.stamp);
  observation.objects = world_objects_.get();
  intersection_result_ = intersection_core_->update(observation);
  if (lanelets_ahead_ && fresh(lanelets_ahead_->header.stamp) && !intersection_result_.detour_lanelet_ids.empty()) {
    const auto roots = intersection_result_.detour_lanelet_ids;
    intersection_result_.detour_lanelet_ids.clear();
    for (auto id : roots) {
      double covered = 0;
      while (id > 0 && covered < intersection_lookahead_m_) {
        if (
          std::find(intersection_result_.route_lanelet_ids.begin(), intersection_result_.route_lanelet_ids.end(), id) !=
            intersection_result_.route_lanelet_ids.end() ||
          std::find(
            intersection_result_.detour_lanelet_ids.begin(), intersection_result_.detour_lanelet_ids.end(), id) !=
            intersection_result_.detour_lanelet_ids.end())
          break;
        const auto lane =
          std::find_if(lanelets_ahead_->lanelets.begin(), lanelets_ahead_->lanelets.end(), [&](const auto & item) {
            return item.id == id;
          });
        if (
          lane == lanelets_ahead_->lanelets.end() || lane->is_intersection || lane->centerline.size() < 2 ||
          std::any_of(lane->regulatory_elements.begin(), lane->regulatory_elements.end(), [](const auto & reg) {
            return utils::lanelet::getTrafficControlElementType(reg).has_value();
          }))
          break;
        intersection_result_.detour_lanelet_ids.push_back(id);
        for (size_t i = 1; i < lane->centerline.size(); ++i)
          covered += std::hypot(
            lane->centerline[i].x - lane->centerline[i - 1].x, lane->centerline[i].y - lane->centerline[i - 1].y);
        if (lane->successor_ids.size() != 1) break;
        id = lane->successor_ids[0];
      }
    }
  }
  const auto & target = intersection_result_.constraint;
  if (
    target.active != last_constraint_.active ||
    (target.active &&
     (target.context_id != last_constraint_.context_id || target.stop_line != last_constraint_.stop_line ||
      target.header.frame_id != last_constraint_.header.frame_id)))
    ++constraint_generation_;
  last_constraint_ = target;
}
}  // namespace behaviour
