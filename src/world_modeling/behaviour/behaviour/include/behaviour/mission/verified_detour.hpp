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
#include <vector>

#include "behaviour_msgs/execution_gate.hpp"
#include "behaviour_msgs/execution_intent.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "lanelet_msgs/msg/lanelet.hpp"

namespace behaviour::mission
{
// Preserve an explicit BT manoeuvre only inside its freshly authorized mapped
// corridor. An arbitrary off-route pose still triggers route loss.
inline bool verifiedDetour(
  const behaviour_msgs::msg::ExecuteBehaviour & command,
  const behaviour_msgs::msg::ExecutionAuthority & authority,
  const geometry_msgs::msg::Pose & pose,
  const std::vector<lanelet_msgs::msg::Lanelet> & lanes,
  int64_t now)
{
  if (
    authority.hold || authority.constraint.active || command.session != authority.session ||
    command.epoch != authority.epoch || command.route_revision != authority.route_revision ||
    command.constraint_generation != authority.constraint_generation ||
    !behaviour_msgs::ExecutionGate::fresh(behaviour_msgs::ExecutionGate::stamp(command.header.stamp), now) ||
    !behaviour_msgs::detourIntent(command.behaviour))
    return false;
  const auto & q = pose.orientation;
  const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  for (const auto & lane : lanes) {
    if (!behaviour_msgs::containsLane(authority.detour_lanelet_ids, lane.id)) continue;
    for (size_t i = 1; i < lane.centerline.size(); ++i) {
      const auto & a = lane.centerline[i - 1];
      const auto & b = lane.centerline[i];
      const double dx = b.x - a.x, dy = b.y - a.y, sq = dx * dx + dy * dy;
      if (sq < 1e-6 || (dx * std::cos(yaw) + dy * std::sin(yaw)) / std::sqrt(sq) < 0.5) continue;
      const double t = ((pose.position.x - a.x) * dx + (pose.position.y - a.y) * dy) / sq;
      if (
        t >= 0 && t <= 1 && std::abs(pose.position.z - a.z - t * (b.z - a.z)) < 1.5 &&
        std::hypot(pose.position.x - a.x - t * dx, pose.position.y - a.y - t * dy) < 1.8)
        return true;
    }
  }
  return false;
}
}  // namespace behaviour::mission
