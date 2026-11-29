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

#ifndef WORLD_MODEL__INTERFACES__SERVICES__SET_ROUTE_SERVICE_HPP_
#define WORLD_MODEL__INTERFACES__SERVICES__SET_ROUTE_SERVICE_HPP_

#include <string>
#include <utility>

#include "lanelet_msgs/srv/set_route.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
#include "world_model/interfaces/interface_base.hpp"

namespace world_model
{

/**
 * @brief Deprecated route entry point, retained to report a useful rejection.
 * Mission commands own preparation and approval through the route transaction services.
 */
class SetRouteService : public InterfaceBase
{
public:
  SetRouteService(rclcpp_lifecycle::LifecycleNode * node, LaneletHandler * lanelet_handler, tf2_ros::Buffer * tf_buffer)
  : node_(node)
  , lanelet_(lanelet_handler)
  , ego_pose_(tf_buffer, node->get_parameter("map_frame").as_string(), node->get_parameter("base_frame").as_string())
  {
    srv_ = node_->create_service<lanelet_msgs::srv::SetRoute>(
      "set_route", std::bind(&SetRouteService::handleRequest, this, std::placeholders::_1, std::placeholders::_2));
  }

private:
  /**
   * @brief Rejects direct active-route mutation outside the mission owner.
   *
   * @param request Contains the goal_point position.
   * @param response Populated with current/goal lanelet IDs and success flag.
   */
  void handleRequest(
    lanelet_msgs::srv::SetRoute::Request::ConstSharedPtr request,
    lanelet_msgs::srv::SetRoute::Response::SharedPtr response)
  {
    (void)request;
    response->success = false;
    response->current_lanelet_id = -1;
    response->goal_lanelet_id = -1;
    response->error_message = "use_behaviour_mission_command";
  }

  rclcpp_lifecycle::LifecycleNode * node_;
  LaneletHandler * lanelet_;
  EgoPoseHelper ego_pose_;

  rclcpp::Service<lanelet_msgs::srv::SetRoute>::SharedPtr srv_;
};

}  // namespace world_model

#endif  // WORLD_MODEL__INTERFACES__SERVICES__SET_ROUTE_SERVICE_HPP_
