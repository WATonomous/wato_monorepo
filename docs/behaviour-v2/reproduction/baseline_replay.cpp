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

#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "behaviour/nodes/intersection/actions/get_stop_line_pose_action.hpp"
#include "behaviour/utils/intersection.hpp"
#include "behaviour/utils/world_objects.hpp"

void require(bool value, const std::string & message)
{
  if (!value) {
    throw std::runtime_error(message);
  }
}

int main()
{
  using behaviour::GetStopLinePoseAction;
  lanelet_msgs::msg::RegulatoryElement stop;
  stop.id = 214;
  stop.subtype = "traffic_sign";
  for (const auto id : {601, 602}) {
    lanelet_msgs::msg::LaneletWay line;
    line.way.id = id;
    line.lanelet_ids = {id == 601 ? 201 : 102};
    geometry_msgs::msg::Point point;
    point.x = id == 601 ? -30 : 20;
    point.y = -2;
    line.way.points.push_back(point);
    point.y = 2;
    line.way.points.push_back(point);
    stop.ref_lines.push_back(line);
  }
  const auto * upstream = GetStopLinePoseAction::findStopLineWayForLanelet(stop, 101);
  const auto * approach = GetStopLinePoseAction::findStopLineWayForLanelet(stop, 102);
  require(upstream == nullptr && approach && approach->id == 602, "Future approach reproduction changed");
  std::cout << "FUTURE_STOP: ego_lanelet=101 selected_approach=102 group=214 expected_line=602 "
            << "lookup_using_current_lanelet=missing lookup_using_selected_approach=" << approach->id << '\n';

  // This is exactly the old serializer's association for two ref_lines on one regulatory relation.
  for (auto & line : stop.ref_lines) {
    line.lanelet_ids = {102};
  }
  const auto * shared = GetStopLinePoseAction::findStopLineWayForLanelet(stop, 102);
  require(shared && shared->id == 601, "Shared relation reproduction changed");
  std::cout << "SHARED_STOP: selected_approach=102 expected_line=602 serialized_both_for_102=true selected_line="
            << shared->id << " selected_x=" << shared->points.front().x << '\n';

  std::vector<world_model_msgs::msg::WorldObject> objects;
  for (const auto & colour : {"green", "red"}) {
    world_model_msgs::msg::WorldObject object;
    object.regulatory_element.id = 214;
    object.detection.id = colour == std::string("green") ? "cross-traffic" : "ego-signal";
    object.matched_way_id = colour == std::string("green") ? 401 : 402;
    object.detection.header.stamp.sec = 1;
    object.detection.results.resize(2);
    object.detection.results[0].hypothesis.class_id = "traffic_light";
    object.detection.results[1].hypothesis.class_id = colour;
    objects.push_back(object);
  }
  auto state = behaviour::utils::world_objects::getTrafficLightState(214, 1, objects);
  require(state && *state == "green", "Signal conflict reproduction changed");
  std::cout << "SIGNAL_CONFLICT: group=214 cross_way=401 cross_colour=green ego_way=402 ego_colour=red "
            << "returned=" << *state << " detection_stamp=1 freshness_checked=false\n";
  objects.resize(1);
  state = behaviour::utils::world_objects::getTrafficLightState(214, 1, objects);
  require(state && *state == "green", "Stale signal reproduction changed");
  std::cout << "STALE_SIGNAL: group=214 source_stamp=1 array_republish_stamp=100 returned=" << *state << '\n';

  lanelet_msgs::msg::CurrentLaneContext lane;
  lane.current_lanelet.id = 103;  // Adjacent-lane association jump before crossing.
  lane.current_lanelet.is_intersection = false;
  require(behaviour::utils::intersection::hasPassedActiveTrafficControlElement(102, lane), "Jitter changed");
  std::cout << "ASSOCIATION_JITTER: active_approach=102 current_lanelet=103 geometric_progress=0 "
            << "reported_passed=true\n";
  std::cout << "Baseline defects reproduced from production headers; this is a fixture, not a field replay.\n";
}
