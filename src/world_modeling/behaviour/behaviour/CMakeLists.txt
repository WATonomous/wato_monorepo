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
project(behaviour)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ══════════════════════════════════════════════════════════════════════
# Dependencies
# ══════════════════════════════════════════════════════════════════════

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(world_model_msgs REQUIRED)
find_package(costmap_msgs REQUIRED)
find_package(behaviour_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(lanelet_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# ══════════════════════════════════════════════════════════════════════
# Library
# ══════════════════════════════════════════════════════════════════════

add_library(${PROJECT_NAME}_lib SHARED
  src/behaviour_node.cpp
  src/behaviour_tree.cpp
  src/mission/behaviour_core.cpp
  src/mission/mission_runtime.cpp
  src/intersection/intersection_core.cpp
  src/intersection/intersection_runtime.cpp
)

target_include_directories(${PROJECT_NAME}_lib
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME}_lib
  PUBLIC
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    rclcpp_action::rclcpp_action
    behaviortree_ros2::behaviortree_ros2
    ${behaviour_msgs_TARGETS}
    ${world_model_msgs_TARGETS}
    ${costmap_msgs_TARGETS}
  PRIVATE
    ament_index_cpp::ament_index_cpp
    tf2_ros::tf2_ros
    tf2_geometry_msgs::tf2_geometry_msgs
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${lanelet_msgs_TARGETS}
)

# ══════════════════════════════════════════════════════════════════════
# Executables
# ══════════════════════════════════════════════════════════════════════

add_executable(behaviour_node
  src/behaviour_node.cpp
)

target_include_directories(behaviour_node PRIVATE include)

target_link_libraries(behaviour_node
  PRIVATE
    ${PROJECT_NAME}_lib
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    rclcpp_action::rclcpp_action
    tf2_ros::tf2_ros
    tf2_geometry_msgs::tf2_geometry_msgs
    behaviortree_ros2::behaviortree_ros2
    ament_index_cpp::ament_index_cpp
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${world_model_msgs_TARGETS}
    ${costmap_msgs_TARGETS}
    ${behaviour_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${lanelet_msgs_TARGETS}
)

# ══════════════════════════════════════════════════════════════════════
# Install
# ══════════════════════════════════════════════════════════════════════

install(TARGETS ${PROJECT_NAME}_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  behaviour_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config trees
  DESTINATION share/${PROJECT_NAME}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
  )
endif()

# ══════════════════════════════════════════════════════════════════════
# Testing
# ══════════════════════════════════════════════════════════════════════

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_behaviour_core
    test/test_behaviour_core.cpp
    src/mission/behaviour_core.cpp
  )
  target_include_directories(test_behaviour_core PRIVATE include)
  ament_add_gtest(test_execution_gate test/test_execution_gate.cpp)
  target_link_libraries(test_execution_gate ${behaviour_msgs_TARGETS})
  ament_add_gtest(test_signal_evidence test/test_signal_evidence.cpp)
  target_include_directories(test_signal_evidence PRIVATE include)
  target_link_libraries(test_signal_evidence ${behaviour_msgs_TARGETS} ${world_model_msgs_TARGETS})
  ament_add_gtest(test_stop_line_geometry test/test_stop_line_geometry.cpp)
  target_link_libraries(test_stop_line_geometry ${PROJECT_NAME}_lib tf2_geometry_msgs::tf2_geometry_msgs ${lanelet_msgs_TARGETS})
  ament_add_gtest(test_manoeuvre_occupancy test/test_manoeuvre_occupancy.cpp)
  target_link_libraries(test_manoeuvre_occupancy ${PROJECT_NAME}_lib)
  ament_add_gtest(test_intersection_core
    test/test_intersection_core.cpp
    src/intersection/intersection_core.cpp
    src/mission/behaviour_core.cpp
  )
  target_include_directories(test_intersection_core PRIVATE include)
  target_link_libraries(test_intersection_core
    ${behaviour_msgs_TARGETS} ${world_model_msgs_TARGETS} ${lanelet_msgs_TARGETS} ${nav_msgs_TARGETS}
  )
endif()

ament_package()
