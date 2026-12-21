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
project(eidos_scan2d)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# The scan matcher is CPU-bound: build it optimized unless the caller chose a build type.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  # No -mavx2/-march=native: see the note in eidos/CMakeLists.txt (alignment of the prebuilt GTSAM).
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(eidos REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)
find_package(OpenMP REQUIRED)
find_package(PCL REQUIRED)

add_library(eidos_scan2d SHARED
  src/scan2d_factor.cpp
  src/scan_graph_2d.cpp
  src/scan_matcher_2d.cpp
)
target_include_directories(eidos_scan2d PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${eidos_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(eidos_scan2d PUBLIC
  ${eidos_LIBRARIES}
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
  pluginlib::pluginlib
  ${PCL_LIBRARIES}
  gtsam
  OpenMP::OpenMP_CXX
)

# The plugin base class lives in eidos, so the description is registered there.
pluginlib_export_plugin_description_file(eidos factor_plugins.xml)

install(TARGETS eidos_scan2d
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include
)
install(FILES factor_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scan2d test/test_scan2d.cpp src/scan_matcher_2d.cpp src/scan_graph_2d.cpp)
  target_include_directories(test_scan2d PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_scan2d gtsam OpenMP::OpenMP_CXX)
  ament_add_gtest(test_scan2d_spec test/test_scan2d_spec.cpp src/scan_matcher_2d.cpp src/scan_graph_2d.cpp)
  target_include_directories(test_scan2d_spec PRIVATE include ${GTSAM_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(test_scan2d_spec gtsam OpenMP::OpenMP_CXX)
  ament_add_gtest(test_scan2d_plugin test/test_scan2d_plugin.cpp)
  target_link_libraries(test_scan2d_plugin eidos_scan2d)
endif()

ament_package()
