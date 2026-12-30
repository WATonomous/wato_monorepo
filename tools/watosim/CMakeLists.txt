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
cmake_minimum_required(VERSION 3.16)
project(watosim LANGUAGES CXX)
add_library(wato_rays SHARED watosim/native/raycast.cpp)
target_compile_features(wato_rays PRIVATE cxx_std_17)
set_target_properties(wato_rays PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS YES)

option(WATOSIM_BUILD_TRAJECTORY "Build the drive bridge against a sourced EVE workspace" OFF)
if(WATOSIM_BUILD_TRAJECTORY)
  find_package(nav_msgs REQUIRED)
  find_package(wato_trajectory_msgs REQUIRED)
  find_package(trajectory_planner REQUIRED)
  # The ROS package installs the component and headers without exporting a CMake target.
  get_filename_component(planner_prefix "${trajectory_planner_DIR}/../../.." ABSOLUTE)
  add_library(watosim_trajectory SHARED watosim/native/trajectory.cpp)
  target_compile_features(watosim_trajectory PRIVATE cxx_std_17)
  target_include_directories(watosim_trajectory PRIVATE "${planner_prefix}/include")
  target_link_libraries(watosim_trajectory PRIVATE
    "${planner_prefix}/lib/libtrajectory_planner_component${CMAKE_SHARED_LIBRARY_SUFFIX}"
    ${nav_msgs_TARGETS}
    ${wato_trajectory_msgs_TARGETS}
  )
  install(TARGETS watosim_trajectory LIBRARY DESTINATION lib)
endif()
