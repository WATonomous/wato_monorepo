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
project(traffic_light_detection)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs dnn)
find_package(CUDAToolkit REQUIRED)
find_library(NVINFER_LIB nvinfer REQUIRED)

add_library(${PROJECT_NAME}_detector SHARED src/trt_yolo_detector.cpp)
target_include_directories(${PROJECT_NAME}_detector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_detector PUBLIC ${OpenCV_LIBS} CUDA::cudart ${NVINFER_LIB})

add_executable(test_detector test/test_traffic_light_detector.cpp)
target_link_libraries(test_detector ${PROJECT_NAME}_detector)

add_library(${PROJECT_NAME}_node SHARED src/traffic_light_node.cpp)
target_link_libraries(${PROJECT_NAME}_node
  rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle rclcpp_components::component
  ${sensor_msgs_TARGETS} ${PROJECT_NAME}_detector)
rclcpp_components_register_nodes(${PROJECT_NAME}_node "wato::perception::TraficLightNode")

install(TARGETS ${PROJECT_NAME}_detector ${PROJECT_NAME}_node
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS test_detector RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

ament_package()
