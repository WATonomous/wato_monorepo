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
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "behaviour/nodes/bt_logger_base.hpp"
#include "behaviour/utils/utils.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "lanelet_msgs/msg/current_lane_context.hpp"
#include "lanelet_msgs/msg/regulatory_element.hpp"
#include "lanelet_msgs/msg/way.hpp"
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
      BT::InputPort<lanelet_msgs::msg::CurrentLaneContext::SharedPtr>("lane_ctx"),
      BT::InputPort<std::string>("map_frame"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped::SharedPtr>("pose"),
      BT::OutputPort<std::string>("error_message"),
    };
  }

  /** @brief Shortest distance from point (px, py) to the polyline of a way. */
  static double distanceToWay(double px, double py, const lanelet_msgs::msg::Way & way)
  {
    double best = std::numeric_limits<double>::infinity();
    const auto & pts = way.points;
    if (pts.size() == 1) {
      return std::hypot(px - pts[0].x, py - pts[0].y);
    }
    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
      const double ax = pts[i].x;
      const double ay = pts[i].y;
      const double vx = pts[i + 1].x - ax;
      const double vy = pts[i + 1].y - ay;
      const double len2 = vx * vx + vy * vy;
      const double t = len2 > 0.0 ? std::clamp(((px - ax) * vx + (py - ay) * vy) / len2, 0.0, 1.0) : 0.0;
      best = std::min(best, std::hypot(px - (ax + t * vx), py - (ay + t * vy)));
    }
    return best;
  }

  /**
   * @brief Among candidate stop lines, return the one closest to the end of the given lanelet.
   *
   * Intersection-wide elements (e.g. all_way_stop) carry one ref_line per approach, and the world
   * model associates every ref_line with the lanelet being serialised. The stop line that belongs
   * to a lanelet crosses its end, so the line nearest the lanelet end is the correct one.
   * Falls back to the first candidate when the lanelet has no usable geometry.
   */
  static const lanelet_msgs::msg::Way * closestWayToLaneletEnd(
    const std::vector<const lanelet_msgs::msg::Way *> & candidates, const lanelet_msgs::msg::Lanelet & lanelet)
  {
    if (candidates.empty()) {
      return nullptr;
    }

    double end_x = 0.0;
    double end_y = 0.0;
    if (!lanelet.centerline.empty()) {
      end_x = lanelet.centerline.back().x;
      end_y = lanelet.centerline.back().y;
    } else if (!lanelet.left_boundary.empty() && !lanelet.right_boundary.empty()) {
      end_x = 0.5 * (lanelet.left_boundary.back().x + lanelet.right_boundary.back().x);
      end_y = 0.5 * (lanelet.left_boundary.back().y + lanelet.right_boundary.back().y);
    } else {
      return candidates.front();
    }

    const lanelet_msgs::msg::Way * best_way = candidates.front();
    double best_dist = std::numeric_limits<double>::infinity();
    for (const auto * way : candidates) {
      const double d = distanceToWay(end_x, end_y, *way);
      if (d < best_dist) {
        best_dist = d;
        best_way = way;
      }
    }
    return best_way;
  }

  static const lanelet_msgs::msg::Way * findStopLineWayForLanelet(
    const lanelet_msgs::msg::RegulatoryElement & reg_elem, const lanelet_msgs::msg::Lanelet & lanelet)
  {
    std::vector<const lanelet_msgs::msg::Way *> matching_ways;
    std::vector<const lanelet_msgs::msg::Way *> ways_without_lanelet_ids;
    const lanelet_msgs::msg::Way * first_non_empty_way = nullptr;
    std::size_t non_empty_ref_line_count = 0;

    for (const auto & lanelet_way : reg_elem.ref_lines) {
      if (lanelet_way.way.points.empty()) {
        continue;
      }

      ++non_empty_ref_line_count;
      if (!first_non_empty_way) {
        first_non_empty_way = &lanelet_way.way;
      }
      if (lanelet_way.lanelet_ids.empty()) {
        ways_without_lanelet_ids.push_back(&lanelet_way.way);
      }
      if (
        std::find(lanelet_way.lanelet_ids.begin(), lanelet_way.lanelet_ids.end(), lanelet.id) !=
        lanelet_way.lanelet_ids.end())
      {
        matching_ways.push_back(&lanelet_way.way);
      }
    }

    // Several ref_lines claim this lanelet (intersection-wide elements such as all_way_stop):
    // pick the one that geometrically belongs to it instead of the first in the list.
    if (!matching_ways.empty()) {
      return matching_ways.size() == 1 ? matching_ways.front() : closestWayToLaneletEnd(matching_ways, lanelet);
    }

    // Some regulatory elements, especially traffic-sign style stop signs, may expose
    // a single ref_line without lanelet associations. In that case use the unique line.
    if (non_empty_ref_line_count == 1) {
      return first_non_empty_way;
    }

    if (!ways_without_lanelet_ids.empty()) {
      return ways_without_lanelet_ids.size() == 1 ? ways_without_lanelet_ids.front()
                                                  : closestWayToLaneletEnd(ways_without_lanelet_ids, lanelet);
    }

    return nullptr;
  }

  BT::NodeStatus tick() override
  {
    const auto missing_input_callback = [&](const char * port_name) {
      RCLCPP_DEBUG_STREAM(logger(), "missing_input port=" << port_name);
    };

    auto reg_elem = ports::tryGetPtr<lanelet_msgs::msg::RegulatoryElement>(*this, "reg_elem");
    if (!ports::require(reg_elem, "reg_elem", missing_input_callback)) {
      return BT::NodeStatus::FAILURE;
    }

    auto lane_ctx = ports::tryGetPtr<lanelet_msgs::msg::CurrentLaneContext>(*this, "lane_ctx");
    if (!ports::require(lane_ctx, "lane_ctx", missing_input_callback)) {
      return BT::NodeStatus::FAILURE;
    }

    if (reg_elem->ref_lines.empty()) {
      RCLCPP_DEBUG_STREAM(logger(), "invalid_regulatory_element reason=no_ref_lines");
      setOutput("error_message", "invalid_port");
      return BT::NodeStatus::FAILURE;
    }

    auto map_frame = ports::tryGet<std::string>(*this, "map_frame");
    if (!ports::require(map_frame, "map_frame", missing_input_callback)) {
      return BT::NodeStatus::FAILURE;
    }

    const int64_t current_lanelet_id = lane_ctx->current_lanelet.id;
    const lanelet_msgs::msg::Way * stop_line_way = findStopLineWayForLanelet(*reg_elem, lane_ctx->current_lanelet);
    if (!stop_line_way) {
      RCLCPP_DEBUG_STREAM(logger(), "missing_stop_line lanelet_id=" << current_lanelet_id);
      setOutput("error_message", "missing_stop_line_for_lanelet");
      return BT::NodeStatus::FAILURE;
    }
    RCLCPP_DEBUG_STREAM(
      logger(),
      "stop_line_selected way_id=" << stop_line_way->id << " lanelet_id=" << current_lanelet_id
                                   << " ref_line_count=" << reg_elem->ref_lines.size());

    const auto center_point = utils::geometry::wayCenterPoint(*stop_line_way);
    if (!center_point) {
      RCLCPP_DEBUG_STREAM(logger(), "invalid_stop_line reason=no_valid_points");
      setOutput("error_message", "invalid_stop_line");
      return BT::NodeStatus::FAILURE;
    }

    // get orientation of the pose
    const auto & pts = stop_line_way->points;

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

    pose->pose.position.x = center_point->x;
    pose->pose.position.y = center_point->y;
    pose->pose.position.z = center_point->z;
    pose->pose.orientation = tf2::toMsg(q);

    setOutput("pose", pose);
    return BT::NodeStatus::SUCCESS;
  }
};

}  // namespace behaviour

#endif  // BEHAVIOUR__NODES__INTERSECTION__ACTIONS__GET_STOP_LINE_POSE_ACTION_HPP_
