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

#ifndef WORLD_MODEL__INTERFACES__PUBLISHERS__AREA_OCCUPANCY_PUBLISHER_HPP_
#define WORLD_MODEL__INTERFACES__PUBLISHERS__AREA_OCCUPANCY_PUBLISHER_HPP_

#include <chrono>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "world_model/interfaces/interface_base.hpp"
#include "world_model/lanelet_handler.hpp"
#include "world_model/types/detection_area.hpp"
#include "world_model_msgs/msg/area_occupancy.hpp"
#include "world_model_msgs/msg/world_object.hpp"

namespace world_model
{

/**
 * @brief Publishes area-based dynamic object detection results.
 *
 * Checks configured geometric areas around ego (in base_link frame) and
 * publishes occupancy status with the objects in each area.
 */
class AreaOccupancyPublisher : public InterfaceBase
{
public:
  AreaOccupancyPublisher(
    rclcpp_lifecycle::LifecycleNode * node,
    const WorldState * world_state,
    tf2_ros::Buffer * tf_buffer,
    const LaneletHandler * lanelet_handler)
  : node_(node)
  , world_state_(world_state)
  , tf_buffer_(tf_buffer)
  , lanelet_handler_(lanelet_handler)
  , timer_cb_group_(node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive))
  {
    map_frame_ = node_->get_parameter("map_frame").as_string();
    area_frame_ = node_->declare_parameter<std::string>("area_occupancy_frame", "base_footprint");
    rate_hz_ = node_->declare_parameter<double>("area_occupancy_publish_rate_hz", 20.0);
    radius_m_ = node_->declare_parameter<double>("area_occupancy_lanelet_ahead_radius_m", 30.0);
    areas_ = parseOccupancyAreas();

    pub_ = node_->create_publisher<world_model_msgs::msg::AreaOccupancy>("area_occupancy", 10);
  }

  void activate() override
  {
    pub_->on_activate();

    if (rate_hz_ > 0.0) {
      auto period = std::chrono::duration<double>(1.0 / rate_hz_);
      timer_ = node_->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&AreaOccupancyPublisher::publish, this),
        timer_cb_group_);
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
  static double extractYaw(const geometry_msgs::msg::Quaternion & q)
  {
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  /**
   * @brief Timer callback that evaluates all detection areas and publishes occupancy.
   *
   * Caches the map-to-area-frame transform once, then iterates over all configured
   * detection areas, checking which entities fall within each area's geometry.
   */
  void publish()
  {
    // Cache the map → area_frame transform once per publish cycle
    if (map_frame_ != area_frame_) {
      try {
        cached_tf_ = tf_buffer_->lookupTransform(area_frame_, map_frame_, tf2::TimePointZero);
        tf_valid_ = true;
      } catch (const tf2::TransformException &) {
        tf_valid_ = false;
        return;
      }
    } else {
      tf_valid_ = true;
    }

    world_model_msgs::msg::AreaOccupancy msg;
    msg.header.stamp = world_state_.objectSourceStamp();
    msg.header.frame_id = area_frame_;

    // For each area, check which objects are inside
    for (const auto & area : areas_) {
      world_model_msgs::msg::AreaOccupancyInfo area_info;
      area_info.header.stamp = msg.header.stamp;
      area_info.header.frame_id = area_frame_;
      area_info.name = area.name();
      area_info.area = area.toMsg();
      area_info.is_occupied = false;

      // Check all entity types
      checkEntitiesInArea<Unknown>(area, area_info);
      checkEntitiesInArea<Car>(area, area_info);
      checkEntitiesInArea<Human>(area, area_info);
      checkEntitiesInArea<Bicycle>(area, area_info);
      checkEntitiesInArea<Motorcycle>(area, area_info);
      checkEntitiesInArea<TrafficLight>(area, area_info);

      msg.areas.push_back(area_info);
    }

    pub_->publish(msg);
  }

  /**
   * @brief Checks all entities of a given type for containment within a detection area.
   *
   * Transforms each entity's position from map frame to the area frame using the
   * cached transform, then tests containment against the area geometry. Matching
   * entities are added to the area_info output.
   *
   * @tparam EntityType Entity class (e.g. Car, Human, Bicycle).
   * @param area Detection area to test against.
   * @param area_info Output area info to populate with matching objects.
   */
  template <typename EntityType>
  void checkEntitiesInArea(const DetectionArea & area, world_model_msgs::msg::AreaOccupancyInfo & area_info)
  {
    world_state_.buffer<EntityType>().forEachConst([&](const EntityType & entity) {
      if (entity.empty()) return;
      const auto source = rclcpp::Time(entity.detection().header.stamp, node_->get_clock()->get_clock_type());
      const auto age = (node_->get_clock()->now() - source).seconds();
      if (!entity.map_pose || source.nanoseconds() <= 0 || age < 0 || age > 0.5) {
        area_info.header.stamp = builtin_interfaces::msg::Time();
        return;
      }

      // Transform entity pose from map frame to area frame for containment check
      geometry_msgs::msg::Point area_pos;
      if (map_frame_ == area_frame_) {
        area_pos = entity.map_pose->pose.position;
      } else {
        geometry_msgs::msg::PoseStamped pose_in;
        pose_in = *entity.map_pose;
        geometry_msgs::msg::PoseStamped pose_out;
        tf2::doTransform(pose_in, pose_out, cached_tf_);
        area_pos = pose_out.pose.position;
      }

      if (area.contains(area_pos.x, area_pos.y)) {
        area_info.is_occupied = true;

        world_model_msgs::msg::WorldObject obj;
        obj.header = entity.detection().header;
        obj.map_pose = *entity.map_pose;
        obj.map_pose_valid = true;
        obj.detection = entity.detection();
        obj.predictions = entity.predictions;

        // Populate lanelet_ahead from entity's cached lanelet_id
        if (entity.lanelet_id.has_value()) {
          double heading = extractYaw(entity.map_pose->pose.orientation);
          obj.lanelet_ahead = lanelet_handler_->getLaneletAhead(
            entity.map_pose->pose.position, heading, radius_m_, entity.lanelet_id, 0.1, 15.0, false);
        }

        for (const auto & det : entity.history) {
          geometry_msgs::msg::PoseStamped pose_stamped;
          pose_stamped.header = det.header;
          pose_stamped.pose = det.bbox.center;
          obj.history.push_back(pose_stamped);
        }

        area_info.objects.push_back(obj);
      }
    });
  }

  std::vector<DetectionArea> parseOccupancyAreas()
  {
    std::vector<DetectionArea> areas;

    auto area_names = node_->declare_parameter<std::vector<std::string>>("occupancy_areas", std::vector<std::string>{});

    for (const auto & area_name : area_names) {
      std::string prefix = "occupancy_area." + area_name + ".";

      if (!node_->has_parameter(prefix + "type")) {
        node_->declare_parameter<std::string>(prefix + "type", "circle");
        node_->declare_parameter<double>(prefix + "center_x", 0.0);
        node_->declare_parameter<double>(prefix + "center_y", 0.0);
        node_->declare_parameter<double>(prefix + "radius", 0.0);
        node_->declare_parameter<double>(prefix + "start_angle_deg", 0.0);
        node_->declare_parameter<double>(prefix + "end_angle_deg", 360.0);
        node_->declare_parameter<double>(prefix + "length", 0.0);
        node_->declare_parameter<double>(prefix + "width", 0.0);
      }

      std::string type_str = node_->get_parameter(prefix + "type").as_string();
      double center_x = node_->get_parameter(prefix + "center_x").as_double();
      double center_y = node_->get_parameter(prefix + "center_y").as_double();
      double radius = node_->get_parameter(prefix + "radius").as_double();
      double start_angle_deg = node_->get_parameter(prefix + "start_angle_deg").as_double();
      double end_angle_deg = node_->get_parameter(prefix + "end_angle_deg").as_double();
      double length = node_->get_parameter(prefix + "length").as_double();
      double width = node_->get_parameter(prefix + "width").as_double();

      double start_angle = start_angle_deg * M_PI / 180.0;
      double end_angle = end_angle_deg * M_PI / 180.0;

      DetectionArea::Type type;
      if (type_str == "rectangle") {
        type = DetectionArea::Type::Rectangle;
      } else if (type_str == "partial_circle") {
        type = DetectionArea::Type::PartialCircle;
      } else {
        type = DetectionArea::Type::Circle;
      }

      areas.emplace_back(area_name, type, center_x, center_y, radius, start_angle, end_angle, length, width);
      RCLCPP_INFO(
        node_->get_logger(),
        "Loaded occupancy area '%s' (type: %s, center: [%.1f, %.1f])",
        area_name.c_str(),
        type_str.c_str(),
        center_x,
        center_y);
    }

    return areas;
  }

  rclcpp_lifecycle::LifecycleNode * node_;
  WorldStateReader world_state_;
  tf2_ros::Buffer * tf_buffer_;
  const LaneletHandler * lanelet_handler_;
  std::string map_frame_;
  std::string area_frame_;
  double rate_hz_;
  double radius_m_;
  std::vector<DetectionArea> areas_;

  geometry_msgs::msg::TransformStamped cached_tf_;
  bool tf_valid_{false};

  rclcpp_lifecycle::LifecyclePublisher<world_model_msgs::msg::AreaOccupancy>::SharedPtr pub_;
  rclcpp::CallbackGroup::SharedPtr timer_cb_group_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace world_model

#endif  // WORLD_MODEL__INTERFACES__PUBLISHERS__AREA_OCCUPANCY_PUBLISHER_HPP_
