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

#ifndef BEHAVIOUR__NODES__COMMON__ACTIONS__GET_AREA_OCCUPANCY_SUBSCRIBER_HPP_
#define BEHAVIOUR__NODES__COMMON__ACTIONS__GET_AREA_OCCUPANCY_SUBSCRIBER_HPP_

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include <behaviortree_ros2/bt_topic_sub_node.hpp>

#include "behaviour_msgs/execution_gate.hpp"
#include "world_model_msgs/msg/area_occupancy.hpp"
#include "world_model_msgs/msg/area_occupancy_info.hpp"

namespace behaviour
{
/**
 * @class GetAreaOccupancySubscriber
 * @brief RosTopicSubNode that provides the latest area occupancy snapshot on each tick.
 */
class GetAreaOccupancySubscriber : public BT::RosTopicSubNode<world_model_msgs::msg::AreaOccupancy>
{
public:
  GetAreaOccupancySubscriber(const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
  : BT::RosTopicSubNode<world_model_msgs::msg::AreaOccupancy>(name, conf, params)
  {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
      BT::OutputPort<std::vector<world_model_msgs::msg::AreaOccupancyInfo>>("areas"),
      BT::OutputPort<std::string>("error_message"),
    });
  }

  BT::NodeStatus onTick(const std::shared_ptr<world_model_msgs::msg::AreaOccupancy> & last_msg) override
  {
    if (!last_msg) {
      setOutput("error_message", "no_message_received");
      return BT::NodeStatus::FAILURE;
    }

    const auto node = node_.lock();
    if (
      !node || !behaviour_msgs::ExecutionGate::fresh(
                 behaviour_msgs::ExecutionGate::stamp(last_msg->header.stamp), node->now().nanoseconds()))
    {
      setOutput("areas", std::vector<world_model_msgs::msg::AreaOccupancyInfo>{});
      setOutput("error_message", "occupancy_source_stale_or_missing");
      return BT::NodeStatus::FAILURE;
    }
    if (std::any_of(last_msg->areas.begin(), last_msg->areas.end(), [&](const auto & area) {
          return !behaviour_msgs::ExecutionGate::fresh(
            behaviour_msgs::ExecutionGate::stamp(area.header.stamp), node->now().nanoseconds());
        }))
    {
      setOutput("areas", std::vector<world_model_msgs::msg::AreaOccupancyInfo>{});
      setOutput("error_message", "occupancy_area_unverified");
      return BT::NodeStatus::FAILURE;
    }
    setOutput("areas", last_msg->areas);
    return BT::NodeStatus::SUCCESS;
  }

  bool latchLastMessage() const override
  {
    return true;
  }
};
}  // namespace behaviour

#endif  // BEHAVIOUR__NODES__COMMON__ACTIONS__GET_AREA_OCCUPANCY_SUBSCRIBER_HPP_
