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
  src/plugins/factors/scan2d_factor.cpp
  src/utils/scan2d/scan_matcher_2d.cpp
  src/utils/scan2d/scan_graph_2d.cpp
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
  ament_add_gtest(test_scan2d test/test_scan2d.cpp src/utils/scan2d/scan_matcher_2d.cpp src/utils/scan2d/scan_graph_2d.cpp)
  target_include_directories(test_scan2d PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_scan2d gtsam OpenMP::OpenMP_CXX)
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
