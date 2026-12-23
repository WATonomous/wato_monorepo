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

#ifndef BEHAVIOUR__NODES__INTERSECTION__CONDITIONS__REG_ELEM_EGO_PRIORITY_CONDITION_HPP_
#define BEHAVIOUR__NODES__INTERSECTION__CONDITIONS__REG_ELEM_EGO_PRIORITY_CONDITION_HPP_

#include <behaviortree_cpp/condition_node.h>

#include <cstdint>
#include <string>

#include "behaviour/nodes/bt_logger_base.hpp"

namespace behaviour
{

/**
   * @class RegElemEgoPriorityCondition
   * @brief Returns SUCCESS once ego has earned priority for the active regulatory element.
   *
   * If both `reg_elem_id` and `ego_priority_id` are provided, priority only counts when it was earned
   * for this same element, so a latch left over from a previous intersection can never skip a new stop.
   */
class RegElemEgoPriorityCondition : public BT::ConditionNode, protected BTLoggerBase
{
public:
  RegElemEgoPriorityCondition(const std::string & name, const BT::NodeConfig & config, const rclcpp::Logger & logger)
  : BT::ConditionNode(name, config)
  , BTLoggerBase(logger)
  {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<bool>("ego_priority"),
      BT::InputPort<int64_t>("ego_priority_id", "Element id the priority was earned for"),
      BT::InputPort<int64_t>("reg_elem_id", "Element id currently being handled"),
    };
  }

  BT::NodeStatus tick() override
  {
    const bool ego_priority = ports::tryGet<bool>(*this, "ego_priority").value_or(false);
    if (!ego_priority) {
      return BT::NodeStatus::FAILURE;
    }

    const auto earned_for = ports::tryGet<int64_t>(*this, "ego_priority_id");
    const auto current = ports::tryGet<int64_t>(*this, "reg_elem_id");
    if (earned_for && current && *earned_for != *current) {
      RCLCPP_DEBUG_STREAM(
        logger(), "stale_ego_priority earned_for=" << *earned_for << " current=" << *current << " -> FAILURE");
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  }
};

}  // namespace behaviour

#endif  // BEHAVIOUR__NODES__INTERSECTION__CONDITIONS__REG_ELEM_EGO_PRIORITY_CONDITION_HPP_
