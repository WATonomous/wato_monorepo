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

#ifndef BEHAVIOUR__NODES__INTERSECTION__ACTIONS__GET_STOP_LINE_POSE_ACTION_HPP_
#define BEHAVIOUR__NODES__INTERSECTION__ACTIONS__GET_STOP_LINE_POSE_ACTION_HPP_

#include <behaviortree_cpp/action_node.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "behaviour/nodes/bt_logger_base.hpp"
#include "behaviour/utils/utils.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "lanelet_msgs/msg/lanelet.hpp"
#include "lanelet_msgs/msg/regulatory_element.hpp"
#include "lanelet_msgs/msg/way.hpp"
#include "lanelet_msgs/stop_line_geometry.hpp"
#include "rclcpp/time.hpp"

namespace behaviour
{
/**
   * @class GetStopLinePoseAction
   * @brief SyncActionNode to build a stop-line pose from a regulatory element.
   */
class GetStopLinePoseAction : public BT::SyncActionNode, protected BTLoggerBase
{
public:
  GetStopLinePoseAction(const std::string & name, const BT::NodeConfig & conf, const rclcpp::Logger & logger)
  : BT::SyncActionNode(name, conf)
  , BTLoggerBase(logger)
  {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<lanelet_msgs::msg::RegulatoryElement::SharedPtr>("reg_elem"),
      BT::InputPort<int64_t>("approach_lanelet_id"),
      BT::InputPort<std::vector<lanelet_msgs::msg::Lanelet>>("search_lanelets"),
      BT::InputPort<std::string>("map_frame"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped::SharedPtr>("pose"),
      BT::OutputPort<std::string>("error_message"),
    };
  }

  BT::NodeStatus tick() override
  {
    setOutput("pose", geometry_msgs::msg::PoseStamped::SharedPtr());
    const auto missing_input_callback = [&](const char * port_name) {
      RCLCPP_DEBUG_STREAM(logger(), "missing_input port=" << port_name);
    };

    auto reg_elem = ports::tryGetPtr<lanelet_msgs::msg::RegulatoryElement>(*this, "reg_elem");
    if (!ports::require(reg_elem, "reg_elem", missing_input_callback)) {
      return BT::NodeStatus::FAILURE;
    }

    auto approach_id = ports::tryGet<int64_t>(*this, "approach_lanelet_id");
    auto lanelets = ports::tryGet<std::vector<lanelet_msgs::msg::Lanelet>>(*this, "search_lanelets");
    if (!approach_id || !lanelets) return BT::NodeStatus::FAILURE;
    const auto approach = std::find_if(
      lanelets->begin(), lanelets->end(), [&](const auto & lanelet) { return lanelet.id == *approach_id; });
    if (approach == lanelets->end()) {
      setOutput("error_message", "selected_approach_missing");
      return BT::NodeStatus::FAILURE;
    }
    auto map_frame = ports::tryGet<std::string>(*this, "map_frame");
    if (!ports::require(map_frame, "map_frame", missing_input_callback)) {
      return BT::NodeStatus::FAILURE;
    }

    const auto resolution = lanelet_msgs::geometry::resolveStopLine(approach->centerline, *reg_elem);
    if (resolution.status != lanelet_msgs::geometry::StopLineStatus::Valid) {
      setOutput(
        "error_message",
        resolution.status == lanelet_msgs::geometry::StopLineStatus::Ambiguous
          ? "stop_line_ambiguous"
          : "stop_line_missing_for_selected_approach");
      return BT::NodeStatus::FAILURE;
    }
    const auto & stop_line_way = *resolution.line;
    // get orientation of the pose
    const auto & pts = stop_line_way.points;

    if (pts.size() < 2) {
      RCLCPP_DEBUG_STREAM(logger(), "invalid_stop_line reason=insufficient_points point_count=" << pts.size());
      setOutput("error_message", "invalid_stop_line");
      return BT::NodeStatus::FAILURE;
    }

    const std::size_t mid = pts.size() / 2;

    const std::size_t i0 = (mid == 0) ? 0 : (mid - 1);
    const std::size_t i1 = (mid + 1 >= pts.size()) ? (pts.size() - 1) : (mid + 1);

    const double dx = static_cast<double>(pts[i1].x) - static_cast<double>(pts[i0].x);
    const double dy = static_cast<double>(pts[i1].y) - static_cast<double>(pts[i0].y);
    const double yaw = std::atan2(dy, dx);

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);

    auto pose = std::make_shared<geometry_msgs::msg::PoseStamped>();
    pose->header.stamp = rclcpp::Time(0);

    pose->header.frame_id = *map_frame;

    pose->pose.position.x = resolution.crossing.point.x;
    pose->pose.position.y = resolution.crossing.point.y;
    pose->pose.position.z = resolution.crossing.point.z;
    pose->pose.orientation = tf2::toMsg(q);

    setOutput("pose", pose);
    return BT::NodeStatus::SUCCESS;
  }
};

}  // namespace behaviour

#endif  // BEHAVIOUR__NODES__INTERSECTION__ACTIONS__GET_STOP_LINE_POSE_ACTION_HPP_
