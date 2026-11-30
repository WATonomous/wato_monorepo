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

#ifndef BEHAVIOUR_MSGS__EXECUTION_INTENT_HPP_
#define BEHAVIOUR_MSGS__EXECUTION_INTENT_HPP_

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include "behaviour_msgs/msg/execute_behaviour.hpp"
#include "behaviour_msgs/msg/execution_authority.hpp"

namespace behaviour_msgs
{
inline bool laneChangeIntent(const std::string & behaviour)
{
  return behaviour == "lane change left" || behaviour == "lane change right" ||
         behaviour == "overtake: pull out left" || behaviour == "overtake: pull out right" ||
         behaviour == "overtake: merge back left" || behaviour == "overtake: merge back right";
}

inline bool detourIntent(const std::string & behaviour)
{
  return laneChangeIntent(behaviour) || behaviour.find("overtake") != std::string::npos;
}

inline bool containsLane(const std::vector<int64_t> & ids, int64_t id)
{
  return std::find(ids.begin(), ids.end(), id) != ids.end();
}

inline void authorizeIntent(const msg::ExecutionAuthority & authority, msg::ExecuteBehaviour & command)
{
  if (authority.hold || authority.route_lanelet_ids.empty() || command.behaviour == "standby") {
    command.behaviour = "standby";
    command.preferred_lanelet_ids.clear();
    return;
  }
  const bool detour = detourIntent(command.behaviour);
  const auto allowed = [&](int64_t id) {
    return containsLane(authority.route_lanelet_ids, id) || (detour && containsLane(authority.detour_lanelet_ids, id));
  };
  if (command.preferred_lanelet_ids.empty() || !allowed(command.preferred_lanelet_ids.front())) {
    // Association jitter cannot substitute an unrelated forward movement.
    command.behaviour = "follow route";
    command.preferred_lanelet_ids = authority.route_lanelet_ids;
  } else {
    auto & ids = command.preferred_lanelet_ids;
    ids.erase(std::remove_if(ids.begin(), ids.end(), [&](int64_t id) { return !allowed(id); }), ids.end());
  }
}

inline bool pathMatchesIntent(
  const msg::ExecutionAuthority & authority, const msg::ExecuteBehaviour & command, const std::vector<int64_t> & path)
{
  if (path.empty() || authority.route_lanelet_ids.empty()) return false;
  if (
    std::search(authority.route_lanelet_ids.begin(), authority.route_lanelet_ids.end(), path.begin(), path.end()) !=
    authority.route_lanelet_ids.end())
    return true;
  return detourIntent(command.behaviour) &&
         std::any_of(
           path.begin(), path.end(), [&](int64_t id) { return containsLane(authority.detour_lanelet_ids, id); }) &&
         std::all_of(path.begin(), path.end(), [&](int64_t id) {
           return containsLane(authority.detour_lanelet_ids, id) || containsLane(authority.route_lanelet_ids, id);
         });
}
}  // namespace behaviour_msgs

#endif  // BEHAVIOUR_MSGS__EXECUTION_INTENT_HPP_
