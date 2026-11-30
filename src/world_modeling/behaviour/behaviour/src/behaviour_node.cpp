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

#include "behaviour/behaviour_node.hpp"

#include <chrono>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "behaviour/utils/types.hpp"

namespace behaviour
{

/**
 * @brief Constructor for BehaviourNode.
 */

BehaviourNode::BehaviourNode(const rclcpp::NodeOptions & options)
: Node("behaviour_node", options)
{
  // Declare parameters
  this->declare_parameter("bt_tree_file", "main_tree.xml");
  this->declare_parameter("rate_hz", 10.0);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("base_frame", "base_link");
  this->declare_parameter("enable_console_logging", false);
  this->declare_parameter("traffic_light_state_hypothesis_index", 1);
  this->declare_parameter("world_objects_hypothesis_index", 0);
  this->declare_parameter("bt.left_lane_change_areas", std::vector<std::string>{"left_lane_change_corridor"});
  this->declare_parameter("bt.right_lane_change_areas", std::vector<std::string>{"right_lane_change_corridor"});
  this->declare_parameter("bt.intersection_wall_of_doom_width", 5.0);
  this->declare_parameter("bt.intersection_wall_of_doom_length", 1.0);
  this->declare_parameter("bt.stop_sign_ego_stop_line_threshold_m", 3.0);
  this->declare_parameter("bt.ego_stopped_velocity_threshold", 0.1);
  this->declare_parameter("bt.intersection_lookahead_m", 100.0);
  this->declare_parameter("bt.front_offset_m", 3.5);
  this->declare_parameter("bt.vehicle_length_m", 4.8);
  this->declare_parameter("bt.goal_reached_mode", "lanelet");
  this->declare_parameter("bt.goal_reached_threshold_m", 1.0);
  this->declare_parameter("service_timeout_ms", 6000);
  this->declare_parameter("wait_for_service_timeout_ms", 60000);

  // Init TF
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

/**
 * @brief Separate init function to pass node to behaviour tree after construction.
 */

void BehaviourNode::init()
{
  load_params();
  init_mission();
  rebuild_tree();

  auto tick_period = std::chrono::milliseconds(static_cast<int64_t>(1000.0 / rate_hz_));
  // timer to tick the behaviour tree
  tick_tree_timer_ = this->create_wall_timer(tick_period, std::bind(&BehaviourNode::tick_tree_callback, this));

  reset_bt_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "reset_bt", std::bind(&BehaviourNode::reset_callback, this, std::placeholders::_1, std::placeholders::_2));

  // subscribers
  goal_point_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "goal_point", 10, std::bind(&BehaviourNode::goal_point_callback, this, std::placeholders::_1));

  current_lane_context_sub_ = this->create_subscription<lanelet_msgs::msg::CurrentLaneContext>(
    "lane_context", 10, std::bind(&BehaviourNode::lane_context_callback, this, std::placeholders::_1));

  route_ahead_sub_ = this->create_subscription<lanelet_msgs::msg::RouteAhead>(
    "route_ahead", 10, std::bind(&BehaviourNode::route_ahead_callback, this, std::placeholders::_1));

  lanelets_ahead_sub_ = this->create_subscription<lanelet_msgs::msg::LaneletAhead>(
    "lanelet_ahead", 10, std::bind(&BehaviourNode::lanelet_ahead_callback, this, std::placeholders::_1));

  ego_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "ego/odom", rclcpp::QoS(10), std::bind(&BehaviourNode::odom_callback, this, std::placeholders::_1));

  ego_odom_incremental_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "ego/odom_incremental",
    rclcpp::QoS(10),
    std::bind(&BehaviourNode::odom_incremental_callback, this, std::placeholders::_1));

  RCLCPP_INFO(this->get_logger(), "BehaviourNode has been fully initialized.");
}

void BehaviourNode::load_params()
{
  rate_hz_ = this->get_parameter("rate_hz").as_double();
  map_frame_ = this->get_parameter("map_frame").as_string();
  base_frame_ = this->get_parameter("base_frame").as_string();

  // params
  enable_console_logging_ = this->get_parameter("enable_console_logging").as_bool();
  traffic_light_state_hypothesis_index_ =
    static_cast<std::size_t>(this->get_parameter("traffic_light_state_hypothesis_index").as_int());
  world_objects_hypothesis_index_ =
    static_cast<std::size_t>(this->get_parameter("world_objects_hypothesis_index").as_int());
  left_lane_change_areas_ = this->get_parameter("bt.left_lane_change_areas").as_string_array();
  right_lane_change_areas_ = this->get_parameter("bt.right_lane_change_areas").as_string_array();
  stop_line_wall_width_ = this->get_parameter("bt.intersection_wall_of_doom_width").as_double();
  stop_line_wall_length_ = this->get_parameter("bt.intersection_wall_of_doom_length").as_double();
  stop_sign_ego_stop_line_threshold_m_ = this->get_parameter("bt.stop_sign_ego_stop_line_threshold_m").as_double();
  ego_stopped_velocity_threshold_ = this->get_parameter("bt.ego_stopped_velocity_threshold").as_double();
  intersection_lookahead_m_ = this->get_parameter("bt.intersection_lookahead_m").as_double();
  goal_reached_mode_ = this->get_parameter("bt.goal_reached_mode").as_string();
  goal_reached_threshold_m_ = this->get_parameter("bt.goal_reached_threshold_m").as_double();
  service_timeout_ms_ = static_cast<int>(this->get_parameter("service_timeout_ms").as_int());
  wait_for_service_timeout_ms_ = static_cast<int>(this->get_parameter("wait_for_service_timeout_ms").as_int());

  // tree file path
  const std::string package_share_directory = ament_index_cpp::get_package_share_directory("behaviour");
  const std::string bt_xml_name = this->get_parameter("bt_tree_file").as_string();
  tree_file_path_ = (std::filesystem::path(package_share_directory) / "trees" / bt_xml_name).string();
}

void BehaviourNode::rebuild_tree()
{
  tree_ = std::make_shared<BehaviourTree>(this->shared_from_this(), tree_file_path_, enable_console_logging_);

  // Static BT configuration that would normally be rebuilt on node startup.
  tree_->updateBlackboard("tf_buffer", tf_buffer_);
  tree_->updateBlackboard("map_frame", map_frame_);
  tree_->updateBlackboard("base_frame", base_frame_);
  tree_->updateBlackboard("world_objects_hypothesis_index", world_objects_hypothesis_index_);
  tree_->updateBlackboard("traffic_light_state_hypothesis_index", traffic_light_state_hypothesis_index_);
  tree_->updateBlackboard("overtake.stage", types::OvertakeStage::IDLE);
  tree_->updateBlackboard("execution_intent", behaviour_msgs::msg::ExecuteBehaviour{});
  tree_->updateBlackboard("bt.left_lane_change_areas", left_lane_change_areas_);
  tree_->updateBlackboard("bt.right_lane_change_areas", right_lane_change_areas_);
  tree_->updateBlackboard("bt.intersection_wall_of_doom_width", stop_line_wall_width_);
  tree_->updateBlackboard("bt.intersection_wall_of_doom_length", stop_line_wall_length_);
  tree_->updateBlackboard("bt.stop_sign_ego_stop_line_threshold_m", stop_sign_ego_stop_line_threshold_m_);
  tree_->updateBlackboard("bt.ego_stopped_velocity_threshold", ego_stopped_velocity_threshold_);
  tree_->updateBlackboard("bt.intersection_lookahead_m", intersection_lookahead_m_);
  tree_->updateBlackboard("bt.goal_reached_mode", goal_reached_mode_);
  tree_->updateBlackboard("bt.goal_reached_threshold_m", goal_reached_threshold_m_);
  tree_->updateBlackboard("mission.work", std::function<void()>([this]() { step_mission(); }));
  tree_->updateBlackboard("mission.navigable", std::function<bool()>([this]() { return mission_navigable(); }));
  tree_->updateBlackboard("mission.arrived", std::function<void()>([this]() {
                            if (odom_ && fresh(odom_->header.stamp))
                              dispatch_mission(mission::Arrived{core_->state().route_revision});
                            publish_authority();
                          }));
  if (lane_context_) tree_->updateBlackboard("current_lane_ctx", lane_context_);
  if (route_ahead_) route_ahead_callback(route_ahead_);
  if (lanelets_ahead_) lanelet_ahead_callback(lanelets_ahead_);
  if (odom_) tree_->updateBlackboard("ego_odom", odom_);
  if (incremental_odom_) tree_->updateBlackboard("ego_odom_incremental", incremental_odom_);
  if (committed_) install_route(*committed_);
}

void BehaviourNode::reset_callback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;
  dispatch_mission(mission::Tick{now().nanoseconds()});
  const auto result = dispatch_mission(mission::Reset{});
  response->success = result.accepted;
  response->message =
    result.accepted ? "Reset accepted; waiting for hold and cleanup" : mission::toString(result.reason);
  publish_authority();
  publish_mission();
}

void BehaviourNode::goal_point_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  auto request = std::make_shared<behaviour_msgs::srv::MissionCommand::Request>();
  request->command_id = core_->state().token.session + ":goal-topic:" + std::to_string(++goal_input_sequence_);
  request->command = request->SUBMIT_GOAL;
  request->session = core_->state().token.session;
  request->epoch = core_->state().token.epoch;
  request->observed_state_stamp = now();
  request->goal = *msg;
  auto response = std::make_shared<behaviour_msgs::srv::MissionCommand::Response>();
  mission_command(request, response);
}

void BehaviourNode::lane_context_callback(const lanelet_msgs::msg::CurrentLaneContext::SharedPtr msg)
{
  lane_context_ = msg;
  tree_->updateBlackboard("current_lane_ctx", msg);
}

void BehaviourNode::route_ahead_callback(const lanelet_msgs::msg::RouteAhead::SharedPtr msg)
{
  if (!fresh(msg->header.stamp)) return;
  if (
    route_ahead_ && fresh(route_ahead_->header.stamp) &&
    behaviour_msgs::ExecutionGate::stamp(msg->header.stamp) <
      behaviour_msgs::ExecutionGate::stamp(route_ahead_->header.stamp))
    return;
  route_ahead_ = msg;
  auto route_ahead_index_map = std::make_shared<std::unordered_map<int64_t, std::size_t>>();
  route_ahead_index_map->reserve(msg->lanelets.size());
  for (std::size_t i = 0; i < msg->lanelets.size(); ++i) {
    (*route_ahead_index_map)[msg->lanelets[i].id] = i;
  }

  tree_->updateBlackboard("route_ahead", msg);
  tree_->updateBlackboard("route_ahead_index_map", route_ahead_index_map);
}

void BehaviourNode::lanelet_ahead_callback(const lanelet_msgs::msg::LaneletAhead::SharedPtr msg)
{
  lanelets_ahead_ = msg;
  auto lanelets_ahead_index_map = std::make_shared<std::unordered_map<int64_t, std::size_t>>();
  lanelets_ahead_index_map->reserve(msg->lanelets.size());
  for (std::size_t i = 0; i < msg->lanelets.size(); ++i) {
    (*lanelets_ahead_index_map)[msg->lanelets[i].id] = i;
  }

  tree_->updateBlackboard("lanelets_ahead", msg);
  tree_->updateBlackboard("lanelets_ahead_index_map", lanelets_ahead_index_map);
}

void BehaviourNode::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  odom_ = msg;
  if (msg->header.frame_id != map_frame_) {
    try {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = msg->header;
      pose.pose = msg->pose.pose;
      const auto normalized = tf_buffer_->transform(pose, map_frame_);
      odom_ = std::make_shared<nav_msgs::msg::Odometry>(*msg);
      odom_->header = normalized.header;
      odom_->pose.pose = normalized.pose;
    } catch (const tf2::TransformException &) {
      odom_.reset();
    }
  }
  tree_->updateBlackboard("ego_odom", odom_);
}

void BehaviourNode::odom_incremental_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  incremental_odom_ = msg;
  tree_->updateBlackboard("ego_odom_incremental", msg);
}

/**
 * @brief Ticks the behavior tree.
 */
void BehaviourNode::tick_tree_callback()
{
  try {
    dispatch_mission(mission::Tick{now().nanoseconds()});
    if (rebuild_pending_) {
      rebuild_pending_ = false;
      rebuild_tree();
    }
    update_intersection();
    update_mission_observations();
    publish_authority();
    tree_->tick();
    publish_mission();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Behavior Tree tick failed: %s", e.what());
    dispatch_mission(mission::ExecutionFailed{});
    publish_authority();
    publish_mission();
  }
}

}  // namespace behaviour

/**
 * @brief Main entry point for the behaviour node.
 */
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<behaviour::BehaviourNode>();
  node->init();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
