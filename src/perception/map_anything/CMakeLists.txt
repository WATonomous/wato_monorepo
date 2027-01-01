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

cmake_minimum_required(VERSION 3.18)
project(map_anything LANGUAGES CXX CUDA)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CUDA_STANDARD 17)
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
  # 4090 (sm_89); the PTX of the highest entry runs on newer GPUs
  set(CMAKE_CUDA_ARCHITECTURES 86 89)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-Wall> $<$<COMPILE_LANGUAGE:CXX>:-Wextra>
                      $<$<COMPILE_LANGUAGE:CXX>:-Wpedantic>)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(eidos_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(CUDAToolkit REQUIRED)
# Isaac ROS NITROS image type (GPU images by intra-process comms), built in the perception image
find_package(isaac_ros_nitros_image_type REQUIRED)

# ---- Core library (ROS-free): TensorRT engines, GPU decode / preprocessing, rig fit ----
add_library(${PROJECT_NAME}_core SHARED
  src/image_decoder.cpp
  src/pipeline.cpp
  src/preprocess.cpp
  src/preprocess_kernels.cu
  src/rig_fit.cpp
  src/trt_engine.cpp
)
target_include_directories(${PROJECT_NAME}_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_core
  PUBLIC
    Eigen3::Eigen
  PRIVATE
    CUDA::cudart
    CUDA::nvjpeg
    nvinfer
    nvonnxparser
    opencv_core
    opencv_imgcodecs
    opencv_imgproc
    yaml-cpp::yaml-cpp
)

# ---- Node library (lifecycle composable node) ----
add_library(${PROJECT_NAME}_node SHARED
  src/map_anything_node.cpp
)
target_include_directories(${PROJECT_NAME}_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_node
  PUBLIC
    ${PROJECT_NAME}_core
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    ${sensor_msgs_TARGETS}
    ${eidos_msgs_TARGETS}
    tf2_ros::tf2_ros
  PRIVATE
    ament_index_cpp::ament_index_cpp
    rclcpp_components::component
    tf2_eigen::tf2_eigen
    yaml-cpp::yaml-cpp
    CUDA::cudart
)
# isaac_ros_nitros_image_type exports no CMake targets: this pulls in its dependencies' paths too
ament_target_dependencies(${PROJECT_NAME}_node PUBLIC isaac_ros_nitros_image_type)

rclcpp_components_register_node(${PROJECT_NAME}_node
  PLUGIN "wato::perception::map_anything::MapAnythingNode"
  EXECUTABLE ${PROJECT_NAME}_component
)

# ---- Standalone executable (configures and activates itself) ----
add_executable(${PROJECT_NAME}_exe src/main.cpp)
set_target_properties(${PROJECT_NAME}_exe PROPERTIES OUTPUT_NAME map_anything_node)
target_link_libraries(${PROJECT_NAME}_exe
  PRIVATE
    ${PROJECT_NAME}_node
    ${lifecycle_msgs_TARGETS}
)

# ---- Python library for the offline scripts (export, evaluation), and the old server ----
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS map_anything/server_node.py DESTINATION lib/${PROJECT_NAME} RENAME server_node)

# ---- Install ----
install(
  TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_node
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(EXPORT ${PROJECT_NAME}Targets NAMESPACE ${PROJECT_NAME}:: DESTINATION share/${PROJECT_NAME}/cmake)
install(TARGETS ${PROJECT_NAME}_exe RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_lifecycle sensor_msgs eidos_msgs tf2_ros Eigen3 isaac_ros_nitros_image_type)

if(BUILD_TESTING)
  find_package(wato_test REQUIRED)
  add_wato_test(test_rig_fit test/test_rig_fit.cpp LIBRARIES ${PROJECT_NAME}_core)
  add_wato_test(test_preprocess test/test_preprocess.cpp LIBRARIES ${PROJECT_NAME}_core)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_python test WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
