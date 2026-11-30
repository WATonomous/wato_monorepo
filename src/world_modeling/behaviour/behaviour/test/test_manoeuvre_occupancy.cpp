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

#include <behaviortree_cpp/bt_factory.h>
#include <gtest/gtest.h>
#include <rcl/time.h>

#include <memory>
#include <string>
#include <vector>

#include "behaviour/mission/verified_detour.hpp"
#include "behaviour/nodes/common/actions/get_area_occupancy_subscriber.hpp"
#include "behaviour/nodes/lane_navigation/conditions/ego_stopped_for_duration_condition.hpp"
#include "behaviour/nodes/lane_navigation/conditions/safe_lane_change_condition.hpp"

TEST(ManoeuvreOccupancy, MissingOrUnassociatedOccupantsCannotAuthorizeLaneChange)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<behaviour::SafeLaneChangeCondition>("SafeLaneChange", rclcpp::get_logger("fixture"));
  auto board = BT::Blackboard::create();
  board->set("transition", behaviour::types::LaneTransition::LEFT);
  board->set("areas", std::vector<world_model_msgs::msg::AreaOccupancyInfo>{});
  board->set("left", std::vector<std::string>{"left_front", "left_rear"});
  board->set("right", std::vector<std::string>{"right_front"});
  auto tree = factory.createTreeFromText(
    R"(
    <root BTCPP_format="4"><BehaviorTree ID="test">
    <SafeLaneChange lane_transition="{transition}" areas="{areas}"
      left_lane_change_areas="{left}" right_lane_change_areas="{right}" />
    </BehaviorTree></root>)",
    board);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  world_model_msgs::msg::AreaOccupancyInfo front, rear;
  front.name = "left_front";
  rear.name = "left_rear";
  board->set("areas", std::vector<world_model_msgs::msg::AreaOccupancyInfo>{front, rear});
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
  front.is_occupied = true;  // Includes a detected actor with no verified lane association.
  board->set("areas", std::vector<world_model_msgs::msg::AreaOccupancyInfo>{front, rear});
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
}

TEST(ManoeuvreOccupancy, ARepublishedSnapshotCannotFreshenMissingFeedOrStaleAreas)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<rclcpp::Node>("occupancy_fixture");
    BT::RosNodeParams params;
    params.nh = node;
    BT::NodeConfig config;
    config.blackboard = BT::Blackboard::create();
    config.input_ports["topic_name"] = "/fixture/occupancy";
    config.output_ports["areas"] = "{areas}";
    config.output_ports["error_message"] = "{error}";
    behaviour::GetAreaOccupancySubscriber leaf("occupancy", config, params);
    auto message = std::make_shared<world_model_msgs::msg::AreaOccupancy>();
    EXPECT_EQ(leaf.onTick(message), BT::NodeStatus::FAILURE);
    message->header.stamp = node->now();
    world_model_msgs::msg::AreaOccupancyInfo area;
    area.header = message->header;
    area.name = "left_front";
    message->areas = {area};
    EXPECT_EQ(leaf.onTick(message), BT::NodeStatus::SUCCESS);
    message->areas[0].header.stamp.sec -= 2;
    EXPECT_EQ(leaf.onTick(message), BT::NodeStatus::FAILURE);
    EXPECT_EQ(config.blackboard->get<std::string>("error"), "occupancy_area_unverified");
    EXPECT_TRUE(config.blackboard->get<std::vector<world_model_msgs::msg::AreaOccupancyInfo>>("areas").empty());
  }
  rclcpp::shutdown();
}

TEST(ManoeuvreOccupancy, OvertakeStandstillRequiresAdvancingSourceSamples)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  ASSERT_EQ(rcl_enable_ros_time_override(clock->get_clock_handle()), RCL_RET_OK);
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<behaviour::EgoStoppedForDurationCondition>("Stopped", rclcpp::get_logger("fixture"), clock);
  auto board = BT::Blackboard::create();
  auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  board->set("odom", odom);
  auto tree = factory.createTreeFromText(
    R"(
    <root BTCPP_format="4"><BehaviorTree ID="test">
    <Stopped ego_odom="{odom}" threshold_velocity="0.1" duration_msec="1000"/>
    </BehaviorTree></root>)",
    board);
  for (int i = 0; i < 12; ++i) {
    const int64_t now = 10000000000LL + i * 100000000LL;
    ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(), now), RCL_RET_OK);
    if (i == 0) odom->header.stamp = rclcpp::Time(now);
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  }
  for (int i = 0; i < 12; ++i) {
    const int64_t now = 12000000000LL + i * 100000000LL;
    ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(), now), RCL_RET_OK);
    odom->header.stamp = rclcpp::Time(now);
    EXPECT_EQ(tree.tickOnce(), i >= 10 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE);
  }
  odom->twist.twist.linear.x = 0.2;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
}

TEST(ManoeuvreContinuation, OnlyFreshAuthorizedMappedDetoursPreserveTheMission)
{
  behaviour_msgs::msg::ExecutionAuthority authority;
  authority.session = "current";
  authority.epoch = 1;
  authority.route_revision = 2;
  authority.detour_lanelet_ids = {201};
  authority.hold = false;
  behaviour_msgs::msg::ExecuteBehaviour command;
  command.session = authority.session;
  command.epoch = 1;
  command.route_revision = 2;
  command.header.stamp.sec = 10;
  command.behaviour = "overtake: follow lane";
  geometry_msgs::msg::Pose pose;
  pose.position.x = 5;
  pose.position.y = -3.5;
  pose.orientation.w = 1;
  lanelet_msgs::msg::Lanelet lane;
  lane.id = 201;
  geometry_msgs::msg::Point a, b;
  a.y = b.y = -3.5;
  b.x = 20;
  lane.centerline = {a, b};
  auto valid = [&] { return behaviour::mission::verifiedDetour(command, authority, pose, {lane}, 10000000000LL); };
  EXPECT_TRUE(valid());
  command.epoch = 0;
  EXPECT_FALSE(valid());
  command.epoch = 1;
  command.header.stamp.sec = 9;
  EXPECT_FALSE(valid());
  command.header.stamp.sec = 10;
  command.behaviour = "follow route";
  EXPECT_FALSE(valid());
  command.behaviour = "overtake: follow lane";
  pose.position.y = -7;
  EXPECT_FALSE(valid());
  pose.position.y = -3.5;
  pose.orientation.w = 0;
  pose.orientation.z = 1;
  EXPECT_FALSE(valid());
  pose.orientation.w = 1;
  pose.orientation.z = 0;
  authority.constraint.active = true;
  EXPECT_FALSE(valid());
  authority.constraint.active = false;
  authority.detour_lanelet_ids = {999};
  EXPECT_FALSE(valid());
}
