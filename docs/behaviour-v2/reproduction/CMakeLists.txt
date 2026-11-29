# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.14)
project(eve_baseline_replay)
set(CMAKE_CXX_STANDARD 17)
find_package(rclcpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(world_model_msgs REQUIRED)
find_package(lanelet_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
add_executable(baseline_replay baseline_replay.cpp)
target_include_directories(baseline_replay PRIVATE "${BASELINE_INCLUDE}")
target_link_libraries(baseline_replay PRIVATE
  rclcpp::rclcpp behaviortree_ros2::behaviortree_ros2 tf2_geometry_msgs::tf2_geometry_msgs
  ${world_model_msgs_TARGETS} ${lanelet_msgs_TARGETS} ${nav_msgs_TARGETS})
