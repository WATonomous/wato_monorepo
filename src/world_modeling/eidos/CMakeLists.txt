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

# Colcon/ament does not pin a build type by default, which left this package built without
# optimization. The BnB relocalization search (voxel pyramid build, branch-and-bound scoring,
# GICP polish) is squarely CPU-bound and re-runs its hot loops dozens of times per relocalization
# attempt, so an unoptimized build directly costs wall-clock time to lock. Default to Release
# only when the invoker hasn't chosen a build type, so an explicit -DCMAKE_BUILD_TYPE=Debug still
# wins.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  # Do not add -mavx2/-mfma/-march=native here: they raise Eigen's alignment to 32 bytes, which is
  # ABI-incompatible with the prebuilt ROS GTSAM (16 bytes) and corrupts the heap in
  # NoiseModelFactor::linearize. Only enable them if GTSAM is rebuilt with the same flags.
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
  src/eidos_node_autosave.cpp
  src/eidos_node_steps.cpp
  src/graph_optimizer.cpp
  src/map_manager.cpp
  src/map_manager_memory.cpp
  src/plugin_registry.cpp
  src/init_sequencer.cpp
  src/tick_commit.cpp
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
  src/plugins/factors/liso_factor_guess.cpp
  src/plugins/factors/liso_factor_scan.cpp
  src/plugins/factors/gps_factor.cpp
  src/plugins/factors/gps_factor_anchor.cpp
  src/plugins/factors/gps_factor_consistency.cpp
  src/plugins/factors/gps_factor_gate.cpp
  src/plugins/factors/euclidean_distance_loop_closure_factor.cpp
  src/plugins/factors/imu_factor.cpp
  src/plugins/factors/motion_model_factor.cpp
  src/plugins/factors/odometry_factor.cpp
  src/plugins/relocalization/gps_icp_relocalization.cpp
  src/plugins/relocalization/bnb_voxel_relocalization.cpp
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
  ament_add_gtest(test_motion_factor_utils test/test_motion_factor_utils.cpp)
  target_include_directories(test_motion_factor_utils PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_motion_factor_utils gtsam)
  ament_add_gtest(test_init_sequencer test/test_init_sequencer.cpp)
  target_link_libraries(test_init_sequencer eidos_core)
  ament_add_gtest(test_eidos_node test/test_eidos_node.cpp)
  target_link_libraries(test_eidos_node eidos_core)
  ament_add_gtest(test_lock_free_pose test/test_lock_free_pose.cpp)
  target_include_directories(test_lock_free_pose PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_lock_free_pose gtsam)
  ament_add_gtest(test_plugin_registry test/test_plugin_registry.cpp)
  target_link_libraries(test_plugin_registry eidos_core)
  ament_add_gtest(test_graph_optimizer test/test_graph_optimizer.cpp)
  target_link_libraries(test_graph_optimizer eidos_core)
  ament_add_gtest(test_tick_commit test/test_tick_commit.cpp)
  target_link_libraries(test_tick_commit eidos_core)
  ament_add_gtest(test_imu_chain test/test_imu_chain.cpp)
  target_link_libraries(test_imu_chain eidos_core)
  ament_add_gtest(test_step_scheduler test/test_step_scheduler.cpp)
  target_link_libraries(test_step_scheduler eidos_core)
  ament_add_gtest(test_process_memory test/test_process_memory.cpp)
  target_include_directories(test_process_memory PRIVATE include)
  ament_add_gtest(test_autosave_files test/test_autosave_files.cpp)
  target_include_directories(test_autosave_files PRIVATE include)
  ament_add_gtest(test_map_manager test/test_map_manager.cpp)
  target_link_libraries(test_map_manager eidos_core)
  ament_add_gtest(test_visualization test/test_visualization.cpp)
  target_link_libraries(test_visualization eidos_plugins)
  ament_add_gtest(test_liso_utils test/test_liso_utils.cpp)
  target_include_directories(test_liso_utils PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_liso_utils gtsam small_gicp::small_gicp OpenMP::OpenMP_CXX ${sensor_msgs_TARGETS})
  ament_add_gtest(test_small_gicp_ros test/test_small_gicp_ros.cpp)
  target_include_directories(test_small_gicp_ros PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_small_gicp_ros gtsam small_gicp::small_gicp OpenMP::OpenMP_CXX ${sensor_msgs_TARGETS})
  ament_add_gtest(test_liso_plugin test/test_liso_plugin.cpp)
  target_link_libraries(test_liso_plugin eidos_plugins)
  ament_add_gtest(test_loop_closure test/test_loop_closure.cpp)
  target_include_directories(test_loop_closure PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_loop_closure gtsam small_gicp::small_gicp OpenMP::OpenMP_CXX ${sensor_msgs_TARGETS})
  ament_add_gtest(test_loop_closure_plugin test/test_loop_closure_plugin.cpp)
  target_link_libraries(test_loop_closure_plugin eidos_plugins)
  ament_add_gtest(test_gps test/test_gps.cpp)
  target_include_directories(test_gps PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_gps gtsam)
  ament_add_gtest(test_gps_factor test/test_gps_factor.cpp)
  target_link_libraries(test_gps_factor eidos_plugins)
  ament_add_gtest(test_gps_factor_gate test/test_gps_factor_gate.cpp)
  target_link_libraries(test_gps_factor_gate eidos_plugins)
  ament_add_gtest(test_gps_icp_relocalization test/test_gps_icp_relocalization.cpp)
  target_link_libraries(test_gps_icp_relocalization eidos_plugins)
  ament_add_gtest(test_bnb_search test/test_bnb_search.cpp)
  target_include_directories(test_bnb_search PRIVATE include ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_bnb_search OpenMP::OpenMP_CXX)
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
