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

#ifndef WORLD_MODEL__INTERFACES__PUBLISHERS__WORLD_OBJECTS_ENRICHED_PUBLISHER_HPP_
#define WORLD_MODEL__INTERFACES__PUBLISHERS__WORLD_OBJECTS_ENRICHED_PUBLISHER_HPP_

#include <chrono>
#include <cmath>
#include <string>
#include <type_traits>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "world_model/interfaces/interface_base.hpp"
#include "world_model/lanelet_handler.hpp"
#include "world_model/world_object_snapshot.hpp"
#include "world_model_msgs/msg/world_object.hpp"
#include "world_model_msgs/msg/world_object_array.hpp"

namespace world_model
{

/**
 * @brief Publishes all tracked dynamic objects at a fixed rate.
 *
 * Collects entities from all entity types (Car, Human, Bicycle, Motorcycle, etc.)
 * and publishes them as a WorldObjectArray message with lanelet context and history.
 */
class WorldObjectsEnrichedPublisher : public InterfaceBase
{
public:
  WorldObjectsEnrichedPublisher(
    rclcpp_lifecycle::LifecycleNode * node, const WorldState * world_state, const LaneletHandler * lanelet_handler)
  : node_(node)
  , world_state_(world_state)
  , lanelet_handler_(lanelet_handler)
  {
    frame_id_ = node_->get_parameter("map_frame").as_string();
    rate_hz_ = node_->declare_parameter<double>("world_objects_enriched_publish_rate_hz", 10.0);
    radius_m_ = node_->declare_parameter<double>("world_objects_enriched_lanelet_ahead_radius_m", 30.0);

    pub_ = node_->create_publisher<world_model_msgs::msg::WorldObjectArray>("world_objects", 10);
  }

  void activate() override
  {
    pub_->on_activate();

    if (rate_hz_ > 0.0) {
      auto period = std::chrono::duration<double>(1.0 / rate_hz_);
      timer_ = node_->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&WorldObjectsEnrichedPublisher::publish, this));
    }
  }

  void deactivate() override
  {
    if (timer_) {
      timer_->cancel();
      timer_.reset();
    }
    pub_->on_deactivate();
  }

private:
  /**
   * @brief Timer callback that collects all tracked entities and publishes them.
   *
   * Iterates over all entity type buffers (Unknown, Car, Human, Bicycle, Motorcycle,
   * TrafficLight), converts each to a WorldObject message, and publishes the array.
   */
  void publish()
  {
    world_model_msgs::msg::WorldObjectArray msg;
    msg.header.stamp = world_state_.objectSourceStamp();
    msg.header.frame_id = frame_id_;

    msg.objects = collectWorldObjects(world_state_, *lanelet_handler_, radius_m_);

    pub_->publish(msg);
  }

  rclcpp_lifecycle::LifecycleNode * node_;
  WorldStateReader world_state_;
  const LaneletHandler * lanelet_handler_;
  std::string frame_id_;
  double rate_hz_;
  double radius_m_;

  rclcpp_lifecycle::LifecyclePublisher<world_model_msgs::msg::WorldObjectArray>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace world_model

#endif  // WORLD_MODEL__INTERFACES__PUBLISHERS__WORLD_OBJECTS_ENRICHED_PUBLISHER_HPP_
