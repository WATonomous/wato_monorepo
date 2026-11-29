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

#ifndef BEHAVIOUR__BEHAVIOUR_NODE_HPP_
#define BEHAVIOUR__BEHAVIOUR_NODE_HPP_

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "behaviour/behaviour_tree.hpp"
#include "behaviour/intersection/intersection_core.hpp"
#include "behaviour/mission/behaviour_core.hpp"
#include "behaviour_msgs/execution_gate.hpp"
#include "behaviour_msgs/msg/execute_behaviour.hpp"
#include "behaviour_msgs/msg/execution_feedback.hpp"
#include "behaviour_msgs/msg/mission_event.hpp"
#include "behaviour_msgs/msg/mission_state.hpp"
#include "behaviour_msgs/msg/planning_feedback.hpp"
#include "behaviour_msgs/srv/mission_command.hpp"
#include "lanelet_msgs/msg/current_lane_context.hpp"
#include "lanelet_msgs/msg/lanelet_ahead.hpp"
#include "lanelet_msgs/msg/route_ahead.hpp"
#include "lanelet_msgs/srv/commit_route.hpp"
#include "lanelet_msgs/srv/prepare_route.hpp"
#include "lanelet_msgs/srv/route_control.hpp"
#include "nav_msgs/msg/odometry.hpp"

namespace behaviour
{
/**
 * @class BehaviourNode
 * @brief A standard node that manages Eve's behavior tree and handles world state updates.
 */
class BehaviourNode : public rclcpp::Node
{
public:
  /**
   * @brief Initializes parameters, TF listeners, subscribers, and the behavior tree.
   * @param options Node options for configuration.
   */
  explicit BehaviourNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /**
   * @brief Virtual destructor.
   */
  virtual ~BehaviourNode() = default;

  /**
   * @brief Creates and initializes the behavior tree after node construction.
   */
  void init();

private:
  /**
   * @brief Loads the current node parameters used to build and seed the BT.
   */
  void load_params();

  /**
   * @brief Rebuilds the BT and repopulates static blackboard values.
   */
  void rebuild_tree();

  void init_mission();
  mission::Result dispatch_mission(const mission::Event & event);
  void step_mission();
  void update_mission_observations();
  void publish_authority();
  void publish_mission();
  void update_intersection();
  bool mission_navigable() const;
  bool fresh(const builtin_interfaces::msg::Time & stamp, double max_age = 0.5) const;
  void install_route(const lanelet_msgs::msg::RouteCandidate & route);
  void begin_cleanup(const mission::Cleanup & effect);
  void mission_command(
    const behaviour_msgs::srv::MissionCommand::Request::SharedPtr request,
    behaviour_msgs::srv::MissionCommand::Response::SharedPtr response);

  // service callbacks
  void reset_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  // sub callbacks
  void goal_point_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void lane_context_callback(const lanelet_msgs::msg::CurrentLaneContext::SharedPtr msg);
  void route_ahead_callback(const lanelet_msgs::msg::RouteAhead::SharedPtr msg);
  void lanelet_ahead_callback(const lanelet_msgs::msg::LaneletAhead::SharedPtr msg);
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void odom_incremental_callback(const nav_msgs::msg::Odometry::SharedPtr msg);

  /**
   * @brief Time callback that ticks the behavior tree.
   */
  void tick_tree_callback();

  // Core component
  std::shared_ptr<BehaviourTree> tree_;

  // TF for ego pose
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // ROS Communications
  rclcpp::TimerBase::SharedPtr tick_tree_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_bt_srv_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr clear_walls_client_;

  // Subs
  rclcpp::Subscription<lanelet_msgs::msg::CurrentLaneContext>::SharedPtr current_lane_context_sub_;
  rclcpp::Subscription<lanelet_msgs::msg::RouteAhead>::SharedPtr route_ahead_sub_;
  rclcpp::Subscription<lanelet_msgs::msg::LaneletAhead>::SharedPtr lanelets_ahead_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_point_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ego_odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ego_odom_incremental_sub_;

  std::unique_ptr<mission::BehaviourCore> core_;
  std::unique_ptr<intersection::IntersectionCore> intersection_core_;
  intersection::Result intersection_result_;
  uint64_t constraint_generation_{0};
  behaviour_msgs::msg::MotionConstraint last_constraint_;
  world_model_msgs::msg::WorldObjectArray::ConstSharedPtr world_objects_;
  behaviour_msgs::msg::PlanningFeedback::ConstSharedPtr planning_feedback_;
  rclcpp::Subscription<world_model_msgs::msg::WorldObjectArray>::SharedPtr world_objects_sub_;
  rclcpp::Subscription<behaviour_msgs::msg::PlanningFeedback>::SharedPtr planning_feedback_sub_;
  std::deque<mission::Effect> mission_effects_;
  std::optional<mission::Token> fenced_token_;
  bool route_owner_acquired_{false};
  bool fence_busy_{false};
  bool handoff_hold_{false};
  bool rebuild_pending_{false};
  uint64_t authority_sequence_{0};
  uint64_t goal_input_sequence_{0};
  uint64_t event_sequence_{0};
  uint8_t last_phase_{0};
  std::string material_state_;
  std::optional<lanelet_msgs::msg::RouteCandidate> preview_;
  std::optional<lanelet_msgs::msg::RouteCandidate> committed_;
  lanelet_msgs::msg::CurrentLaneContext::SharedPtr lane_context_;
  lanelet_msgs::msg::RouteAhead::SharedPtr route_ahead_;
  lanelet_msgs::msg::LaneletAhead::SharedPtr lanelets_ahead_;
  nav_msgs::msg::Odometry::SharedPtr odom_;
  nav_msgs::msg::Odometry::SharedPtr incremental_odom_;
  behaviour_msgs::msg::ExecutionFeedback::ConstSharedPtr execution_feedback_;
  behaviour_msgs::msg::ExecutionAuthority::SharedPtr authority_;
  std::chrono::steady_clock::time_point last_feedback_receipt_{};
  std::chrono::steady_clock::time_point last_epoch_change_{};
  std::chrono::steady_clock::time_point fence_sent_{};
  int64_t fence_request_id_{0};
  std::string last_command_id_;
  uint8_t last_command_{0};
  mission::Token last_command_token_;
  bool command_accepted_{false};
  bool command_completed_{false};
  std::string command_reason_;
  std::unordered_map<std::string, behaviour_msgs::srv::MissionCommand::Response> command_results_;
  rclcpp::Client<lanelet_msgs::srv::PrepareRoute>::SharedPtr prepare_client_;
  rclcpp::Client<lanelet_msgs::srv::CommitRoute>::SharedPtr commit_client_;
  rclcpp::Client<lanelet_msgs::srv::RouteControl>::SharedPtr route_control_client_;
  rclcpp::Service<behaviour_msgs::srv::MissionCommand>::SharedPtr mission_command_srv_;
  rclcpp::Publisher<behaviour_msgs::msg::MissionState>::SharedPtr mission_state_pub_;
  rclcpp::Publisher<behaviour_msgs::msg::MissionEvent>::SharedPtr mission_event_pub_;
  rclcpp::Publisher<behaviour_msgs::msg::ExecutionAuthority>::SharedPtr authority_pub_;
  rclcpp::Publisher<behaviour_msgs::msg::ExecuteBehaviour>::SharedPtr stop_pub_;
  rclcpp::Subscription<behaviour_msgs::msg::ExecutionFeedback>::SharedPtr feedback_sub_;

  // Configuration
  std::string tree_file_path_;
  std::string map_frame_;
  std::string base_frame_;
  std::string goal_reached_mode_;
  bool enable_console_logging_;
  int service_timeout_ms_;
  int wait_for_service_timeout_ms_;
  double rate_hz_;
  std::size_t traffic_light_state_hypothesis_index_;
  std::size_t world_objects_hypothesis_index_;
  std::vector<std::string> left_lane_change_areas_;
  std::vector<std::string> right_lane_change_areas_;
  double stop_line_wall_width_;
  double stop_line_wall_length_;
  double stop_sign_ego_stop_line_threshold_m_;
  double ego_stopped_velocity_threshold_;
  double intersection_lookahead_m_;
  double goal_reached_threshold_m_;
};
}  // namespace behaviour

#endif  // BEHAVIOUR__BEHAVIOUR_NODE_HPP_
