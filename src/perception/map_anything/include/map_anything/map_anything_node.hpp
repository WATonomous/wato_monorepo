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

#include <Eigen/Geometry>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <eidos_msgs/srv/estimate_relative_pose.hpp>
// The Isaac ROS headers do not build warning-free with -Wextra -Wpedantic
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wvla"
#pragma GCC diagnostic ignored "-Wpedantic"
#include <isaac_ros_nitros_image_type/nitros_image.hpp>
#pragma GCC diagnostic pop
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "map_anything/pipeline.hpp"

namespace wato::perception::map_anything
{

/// Reads a visual_odometry calibrate_pairs extrinsics file: camera -> rig_from_camera. Throws
/// std::runtime_error if the file is for another rig frame. An empty path gives no overrides.
std::map<std::string, Eigen::Isometry3d> loadExtrinsics(const std::string & path, const std::string & rig_frame);

/// MapAnything relative-pose service for the eidos visual plugins (C++ / TensorRT).
///
/// Serves ~/estimate_relative_pose (eidos_msgs/EstimateRelativePose): the motion of the camera
/// rig between two sets of images. Camera intrinsics come from CameraInfo.P (the images are
/// rectified), looked up by each image's frame_id; extrinsics from TF, or from extrinsics_file
/// for the cameras it lists.
///
/// With frame_topic set, it also subscribes to every camera's GPU images (NITROS, zero-copy when
/// loaded into the cameras' component container) and keeps the latest of them preprocessed, so a
/// request can send images without data (camera and stamp only).
///
/// configure loads the TensorRT engines (building them the first time on a GPU, several minutes);
/// the service exists only while active, so clients can use its availability as "ready".
class MapAnythingNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using EstimateRelativePose = eidos_msgs::srv::EstimateRelativePose;

  explicit MapAnythingNode(const rclcpp::NodeOptions & options);

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  using NitrosImage = nvidia::isaac_ros::nitros::NitrosImage;

  std::shared_ptr<Pipeline> pipeline();
  void watch(const std::string & camera);
  std::optional<Eigen::Matrix3d> knownIntrinsics(const std::string & camera);
  Eigen::Matrix3d intrinsics(const std::string & camera);
  void onFrame(const std::string & camera, const NitrosImage & frame);
  Eigen::Isometry3d lookup(const std::string & target, const std::string & source);
  Eigen::Isometry3d rigFromCamera(const std::string & rig_frame, const std::string & camera);
  void onRelativePose(
    const std::shared_ptr<EstimateRelativePose::Request> request,
    std::shared_ptr<EstimateRelativePose::Response> response);

  // parameters
  std::string camera_info_topic_;
  std::string fit_;
  std::string extrinsics_rig_frame_;
  std::string frame_topic_;
  std::vector<std::string> cameras_;
  PipelineConfig pipeline_config_;
  std::map<std::string, Eigen::Isometry3d> overrides_;

  std::shared_ptr<Pipeline> pipeline_;  // copied under pipeline_ptr_mutex_: frames arrive while a request runs
  std::mutex pipeline_ptr_mutex_;
  std::mutex inference_mutex_;  // one inference at a time

  std::mutex calibration_mutex_;
  std::map<std::string, sensor_msgs::msg::CameraInfo::ConstSharedPtr> infos_;
  std::map<std::string, rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr> info_subs_;
  std::map<std::pair<std::string, std::string>, Eigen::Isometry3d> extrinsics_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::CallbackGroup::SharedPtr service_group_;
  rclcpp::Service<EstimateRelativePose>::SharedPtr service_;
  rclcpp::CallbackGroup::SharedPtr frame_group_;
  std::vector<rclcpp::Subscription<NitrosImage>::SharedPtr> frame_subs_;
  std::map<std::string, std::string> frame_warnings_;  // camera -> last warning, to log each once
  bool warned_cloud_ = false;
};

}  // namespace wato::perception::map_anything
