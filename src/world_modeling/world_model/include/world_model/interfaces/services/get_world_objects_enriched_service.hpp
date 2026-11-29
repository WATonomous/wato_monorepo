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

#ifndef WORLD_MODEL__INTERFACES__SERVICES__GET_WORLD_OBJECTS_ENRICHED_SERVICE_HPP_
#define WORLD_MODEL__INTERFACES__SERVICES__GET_WORLD_OBJECTS_ENRICHED_SERVICE_HPP_

#include <cmath>
#include <string>
#include <type_traits>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "world_model/interfaces/interface_base.hpp"
#include "world_model/lanelet_handler.hpp"
#include "world_model/world_object_snapshot.hpp"
#include "world_model_msgs/msg/world_object.hpp"
#include "world_model_msgs/srv/get_world_objects_enriched.hpp"

namespace world_model
{

/**
 * @brief Service that returns all tracked dynamic objects on demand.
 *
 * Mirrors the data published by WorldObjectsEnrichedPublisher but as a
 * request/response service for on-demand snapshots.
 */
class GetWorldObjectsEnrichedService : public InterfaceBase
{
public:
  GetWorldObjectsEnrichedService(
    rclcpp_lifecycle::LifecycleNode * node, const WorldState * world_state, const LaneletHandler * lanelet_handler)
  : node_(node)
  , world_state_(world_state)
  , lanelet_handler_(lanelet_handler)
  , frame_id_(node->get_parameter("map_frame").as_string())
  , radius_m_(node->get_parameter("world_objects_enriched_lanelet_ahead_radius_m").as_double())
  {
    srv_ = node_->create_service<world_model_msgs::srv::GetWorldObjectsEnriched>(
      "get_world_objects_enriched",
      std::bind(&GetWorldObjectsEnrichedService::handleRequest, this, std::placeholders::_1, std::placeholders::_2));
  }

private:
  /**
   * @brief Extract the yaw angle from a quaternion orientation.
   * @param q Quaternion to extract yaw from.
   * @return Yaw angle in radians.
   */
  /**
   * @brief Handle an incoming GetWorldObjectsEnriched service request.
   *
   * Collects all tracked entities of every type (Unknown, Car, Human, Bicycle,
   * Motorcycle, TrafficLight) into the response's objects list.
   *
   * @param request  The service request (unused).
   * @param response The service response populated with all dynamic objects.
   */
  void handleRequest(
    world_model_msgs::srv::GetWorldObjectsEnriched::Request::ConstSharedPtr /*request*/,
    world_model_msgs::srv::GetWorldObjectsEnriched::Response::SharedPtr response)
  {
    response->header.stamp = world_state_.objectSourceStamp();
    response->header.frame_id = frame_id_;

    response->objects = collectWorldObjects(world_state_, *lanelet_handler_, radius_m_);
  }

  rclcpp_lifecycle::LifecycleNode * node_;
  WorldStateReader world_state_;
  const LaneletHandler * lanelet_handler_;
  std::string frame_id_;
  double radius_m_;

  rclcpp::Service<world_model_msgs::srv::GetWorldObjectsEnriched>::SharedPtr srv_;
};

}  // namespace world_model

#endif  // WORLD_MODEL__INTERFACES__SERVICES__GET_WORLD_OBJECTS_ENRICHED_SERVICE_HPP_
