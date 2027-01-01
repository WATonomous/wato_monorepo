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
cmake_minimum_required(VERSION 3.8)
project(eidos)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# small_gicp is header-only, so GICP is compiled with this package's flags. Unoptimized, it cannot
# keep up with the VLS-128 and LISO loses a moving vehicle, so a plain `colcon build` means Release.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ---- Dependencies ----
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(eidos_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pluginlib REQUIRED)

find_package(PCL REQUIRED)
find_package(GTSAM REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(SQLite3 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(small_gicp_vendor REQUIRED)
find_package(small_gicp REQUIRED)

# ---- Core library ----
add_library(eidos_core SHARED
  src/eidos_node.cpp
  src/graph_optimizer.cpp
  src/map_manager.cpp
  src/plugin_registry.cpp
  src/init_sequencer.cpp
  src/format_registry.cpp
)
target_include_directories(eidos_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIR}
  ${pcl_conversions_INCLUDE_DIRS}
)
target_link_libraries(eidos_core PUBLIC
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
  ${tf2_geometry_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${eidos_msgs_TARGETS}
  pluginlib::pluginlib
  ${PCL_LIBRARIES}
  gtsam
  OpenMP::OpenMP_CXX
  SQLite::SQLite3
  small_gicp::small_gicp
)

# ---- Plugin library ----
add_library(eidos_plugins SHARED
  src/plugins/factors/liso_factor.cpp
  src/plugins/factors/gps_factor.cpp
  src/plugins/factors/euclidean_distance_loop_closure_factor.cpp
  src/plugins/factors/imu_factor.cpp
  src/plugins/factors/motion_model_factor.cpp
  src/plugins/factors/odometry_factor.cpp
  src/plugins/factors/visual_loop_closure_factor.cpp
  src/plugins/factors/multiview_odometry_factor.cpp
  src/plugins/relocalization/gps_icp_relocalization.cpp
  src/plugins/relocalization/visual_relocalization.cpp
  src/plugins/visual/visual_keyframes.cpp
  src/plugins/visual/lidar_depth.cpp
  src/plugins/visualization/keyframe_map_visualization.cpp
  src/plugins/visualization/factor_graph_visualization.cpp
)
target_include_directories(eidos_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(eidos_plugins PUBLIC
  eidos_core
  small_gicp::small_gicp
  ${visualization_msgs_TARGETS}
  ${tf2_geometry_msgs_TARGETS}
)

# ---- Node executable ----
add_executable(eidos_node src/main.cpp)
target_link_libraries(eidos_node PRIVATE eidos_core)

# ---- Plugin descriptions ----
pluginlib_export_plugin_description_file(eidos factor_plugins.xml)
pluginlib_export_plugin_description_file(eidos relocalization_plugins.xml)
pluginlib_export_plugin_description_file(eidos visualization_plugins.xml)

# ---- Install ----
install(TARGETS eidos_core eidos_plugins
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS eidos_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_odometry_buffer test/test_odometry_buffer.cpp)
  target_include_directories(test_odometry_buffer PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_odometry_buffer gtsam)

  ament_add_gtest(test_timed_history test/test_timed_history.cpp)
  target_include_directories(test_timed_history PRIVATE include ${EIGEN3_INCLUDE_DIR})

  ament_add_gtest(test_biased_relative_pose_factor test/test_biased_relative_pose_factor.cpp)
  target_include_directories(test_biased_relative_pose_factor PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_biased_relative_pose_factor gtsam)

  ament_add_gtest(test_lidar_deskew test/test_lidar_deskew.cpp)
  target_include_directories(test_lidar_deskew PRIVATE include ${EIGEN3_INCLUDE_DIR})

  ament_add_gtest(test_gps_factor test/test_gps_factor.cpp)
  target_include_directories(test_gps_factor PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_gps_factor eidos_plugins)

  ament_add_gtest(test_liso_submap test/test_liso_submap.cpp)
  target_include_directories(test_liso_submap PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_liso_submap eidos_plugins)

  ament_add_gtest(test_visual_plugins test/test_visual_plugins.cpp TIMEOUT 600)
  target_include_directories(test_visual_plugins PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_visual_plugins eidos_plugins)

  ament_add_gtest(test_visual_frames test/test_visual_frames.cpp)
  target_include_directories(test_visual_frames PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_visual_frames gtsam)

  ament_add_gtest(test_visual_keyframes test/test_visual_keyframes.cpp)
  target_include_directories(test_visual_keyframes PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_visual_keyframes eidos_plugins)

  ament_add_gtest(test_imu_factor test/test_imu_factor.cpp)
  target_include_directories(test_imu_factor PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_imu_factor eidos_plugins)

  ament_add_gtest(test_state_creators test/test_state_creators.cpp)
  target_include_directories(test_state_creators PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_state_creators eidos_core)

  ament_add_gtest(test_liso_reacquire test/test_liso_reacquire.cpp TIMEOUT 180)
  target_include_directories(test_liso_reacquire PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_liso_reacquire eidos_plugins)
endif()

install(FILES
  factor_plugins.xml
  relocalization_plugins.xml visualization_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

# ---- Export ----
ament_export_include_directories(include)
ament_export_libraries(eidos_core eidos_plugins)
ament_export_dependencies(
  rclcpp rclcpp_lifecycle sensor_msgs nav_msgs geometry_msgs visualization_msgs
  tf2 tf2_ros tf2_geometry_msgs pcl_conversions eidos_msgs pluginlib
)

ament_package()
