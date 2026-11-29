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

#ifndef WORLD_MODEL__WORLD_OBJECT_SNAPSHOT_HPP_
#define WORLD_MODEL__WORLD_OBJECT_SNAPSHOT_HPP_

#include <cmath>
#include <type_traits>
#include <utility>
#include <vector>

#include "world_model/lanelet_handler.hpp"
#include "world_model/world_state.hpp"
#include "world_model_msgs/msg/world_object.hpp"

namespace world_model
{
// Publisher and service share this conversion so neither can refresh evidence
// timestamps or accidentally use sensor coordinates for a map query.
template <typename EntityT>
void appendWorldObjects(
  const WorldStateReader & state,
  const LaneletHandler & map,
  double radius_m,
  std::vector<world_model_msgs::msg::WorldObject> & objects)
{
  for (const auto & entity : state.buffer<EntityT>().getAll()) {
    if (entity.empty()) continue;
    world_model_msgs::msg::WorldObject object;
    object.header = entity.detection().header;
    object.detection = entity.detection();
    object.predictions = entity.predictions;
    if (entity.map_pose) {
      object.map_pose_valid = true;
      object.map_pose = *entity.map_pose;
      if (entity.lanelet_id) {
        const auto & q = entity.map_pose->pose.orientation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        object.lanelet_ahead =
          map.getLaneletAhead(entity.map_pose->pose.position, yaw, radius_m, entity.lanelet_id, 0.1, 15.0, false);
        object.lanelet_ahead.header = entity.map_pose->header;
      }
    }
    for (const auto & detection : entity.history) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = detection.header;
      pose.pose = detection.bbox.center;
      object.history.push_back(pose);
    }
    if constexpr (std::is_same_v<EntityT, TrafficLight>) {
      object.signal_association = entity.association;
      if (entity.association.status == entity.association.MATCHED) {
        object.matched_way_id = entity.way_id;
        if (auto regulatory = map.getRegulatoryElementMsg(entity.reg_elem_id)) object.regulatory_element = *regulatory;
      }
    }
    objects.push_back(std::move(object));
  }
}

inline std::vector<world_model_msgs::msg::WorldObject> collectWorldObjects(
  const WorldStateReader & state, const LaneletHandler & map, double radius_m)
{
  std::vector<world_model_msgs::msg::WorldObject> objects;
  appendWorldObjects<Unknown>(state, map, radius_m, objects);
  appendWorldObjects<Car>(state, map, radius_m, objects);
  appendWorldObjects<Human>(state, map, radius_m, objects);
  appendWorldObjects<Bicycle>(state, map, radius_m, objects);
  appendWorldObjects<Motorcycle>(state, map, radius_m, objects);
  appendWorldObjects<TrafficLight>(state, map, radius_m, objects);
  return objects;
}
}  // namespace world_model

#endif  // WORLD_MODEL__WORLD_OBJECT_SNAPSHOT_HPP_
