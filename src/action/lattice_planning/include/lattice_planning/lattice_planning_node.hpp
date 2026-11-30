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

#pragma once

#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "behaviour_msgs/execution_gate.hpp"
#include "behaviour_msgs/msg/authorized_path.hpp"
#include "behaviour_msgs/msg/execute_behaviour.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "lanelet_msgs/msg/lanelet_ahead.hpp"
#include "lanelet_msgs/msg/route_ahead.hpp"
#include "lattice_planning/lattice_planning_core.hpp"
#include "lattice_planning_msgs/msg/path_array.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "trajectory_planner/trajectory_core.hpp"

class LatticePlanningNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit LatticePlanningNode(const rclcpp::NodeOptions & options);

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

private:
  // path generation functions
  bool point_ahead_of_car(const geometry_msgs::msg::Point & pt);

  void plan_and_publish_path();

  PathPoint create_terminal_point(
    const geometry_msgs::msg::Point & pt,
    size_t pt_idx,
    const std::vector<geometry_msgs::msg::Point> & centerline,
    const geometry_msgs::msg::Point * prev_pt);

  std::vector<std::vector<int64_t>> get_id_order(
    int64_t curr_id, const std::unordered_map<int64_t, lanelet_msgs::msg::Lanelet> & ll_map);

  // Converts a raw centreline point sequence into PathPoints with heading and curvature.
  // Used for ego-lane paths that bypass spiral generation.
  std::vector<PathPoint> centreline_to_path_points(const std::vector<geometry_msgs::msg::Point> & centreline);

  // subscriber callbacks
  void lanelet_update_callback(const lanelet_msgs::msg::LaneletAhead::ConstSharedPtr & msg);
  void update_vehicle_odom(const nav_msgs::msg::Odometry::ConstSharedPtr & msg);
  void set_preferred_lanes(const behaviour_msgs::msg::ExecuteBehaviour::ConstSharedPtr & msg);

  // publisher wrappers
  void publish_final_path(const Path & path);
  void publish_available_paths(const std::vector<Path> & paths);

  std::unique_ptr<LatticePlanningCore> core_;
  std::unique_ptr<trajectory_planner::TrajectoryCore> collision_core_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr costmap_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  std::string costmap_topic_;
  double blocked_path_cost_{1000000};

  // subscription topic names
  std::string lanelet_ahead_topic, odom_topic, bt_topic;

  // publisher topic names
  std::string final_path_topic, available_paths_topic;

  // parameter structs
  CostFunctionParams cf_params;

  // parameter variables
  double control_rate_hz_;

  // corridor construction (lane-change paths only)
  int num_lane_switch_horizons;
  std::vector<double> lane_switch_lookahead_distances;  // in metres
  std::vector<std::pair<PathPoint, int64_t>> corridor_terminals;

  double centreline_horizon;
  double centreline_velocity_scale;

  // One entry per ego-lane sequence (including fork variants).
  // Each entry is (centreline_points, terminal_lanelet_id).
  // Terminal lanelet id is the last lanelet that contributed points, used
  // as the lane identifier when scoring paths in the costmap.
  std::vector<std::pair<std::vector<geometry_msgs::msg::Point>, std::vector<int64_t>>> ego_centrelines_;

  std::optional<double> car_tang_velocity;
  std::optional<geometry_msgs::msg::PoseStamped> car_pose;
  std::optional<PathPoint> car_frenet_point;
  std::unordered_map<int64_t, int> preferred_lanelets;

  behaviour_msgs::ExecutionGate execution_gate_;
  behaviour_msgs::msg::ExecuteBehaviour::ConstSharedPtr execution_command_;
  rclcpp::Time lanelets_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<behaviour_msgs::msg::ExecutionAuthority>::SharedPtr authority_sub_;
  rclcpp_lifecycle::LifecyclePublisher<behaviour_msgs::msg::AuthorizedPath>::SharedPtr authorized_path_pub_;

  // subscribers
  rclcpp::Subscription<lanelet_msgs::msg::RouteAhead>::SharedPtr route_ahead_sub_;
  rclcpp::Subscription<lanelet_msgs::msg::LaneletAhead>::SharedPtr lanelet_ahead_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<behaviour_msgs::msg::ExecuteBehaviour>::SharedPtr bt_sub_;

  // publishers
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp_lifecycle::LifecyclePublisher<lattice_planning_msgs::msg::PathArray>::SharedPtr available_paths_pub_;

  // timers
  rclcpp::TimerBase::SharedPtr publish_timer_;
};
