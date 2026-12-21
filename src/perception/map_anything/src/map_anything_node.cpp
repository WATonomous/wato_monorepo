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

#include "map_anything/map_anything_node.hpp"

#include <chrono>
#include <cstring>
#include <filesystem>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <yaml-cpp/yaml.h>

namespace wato::perception::map_anything
{

namespace
{

/// A request that cannot be answered; the text goes back to the client.
using RequestError = std::invalid_argument;

std::string topicFor(std::string pattern, const std::string & camera)
{
  const std::string token = "{camera}";
  for (auto at = pattern.find(token); at != std::string::npos; at = pattern.find(token, at + camera.size())) {
    pattern.replace(at, token.size(), camera);
  }
  return pattern;
}

/// x, y, z of a PointCloud2 as consecutive float32 triples: the message data itself when its x, y,
/// z fields are consecutive float32 values, else a packed copy kept in storage.
struct Points
{
  const std::uint8_t * data = nullptr;
  std::size_t count = 0;
  std::size_t stride = 0;
};

Points xyzOf(const sensor_msgs::msg::PointCloud2 & cloud, std::vector<float> & storage)
{
  const std::size_t count = static_cast<std::size_t>(cloud.width) * cloud.height;
  if (count == 0) {
    return {};
  }
  std::uint32_t offsets[3] = {0, 0, 0};
  int found = 0;
  for (const auto & field : cloud.fields) {
    const int axis = field.name == "x" ? 0 : field.name == "y" ? 1 : field.name == "z" ? 2 : -1;
    if (axis < 0) {
      continue;
    }
    if (field.datatype != sensor_msgs::msg::PointField::FLOAT32) {
      throw RequestError("depth cloud field " + field.name + " is not float32");
    }
    offsets[axis] = field.offset;
    found |= 1 << axis;
  }
  if (found != 7) {
    throw RequestError("depth clouds need x, y, z fields");
  }
  if (
    cloud.is_bigendian || offsets[0] + 4 > cloud.point_step || offsets[1] + 4 > cloud.point_step ||
    offsets[2] + 4 > cloud.point_step ||
    cloud.data.size() < static_cast<std::size_t>(cloud.row_step) * (cloud.height - 1) +
                          static_cast<std::size_t>(cloud.width) * cloud.point_step)
  {
    throw RequestError("malformed depth cloud");
  }
  const bool dense = cloud.height == 1 || cloud.row_step == cloud.width * cloud.point_step;
  if (dense && offsets[1] == offsets[0] + 4 && offsets[2] == offsets[0] + 8) {
    return {cloud.data.data() + offsets[0], count, cloud.point_step};
  }
  storage.resize(3 * count);
  std::size_t n = 0;
  for (std::uint32_t r = 0; r < cloud.height; ++r) {
    const std::uint8_t * row = cloud.data.data() + static_cast<std::size_t>(r) * cloud.row_step;
    for (std::uint32_t c = 0; c < cloud.width; ++c, ++n) {
      const std::uint8_t * point = row + static_cast<std::size_t>(c) * cloud.point_step;
      for (int k = 0; k < 3; ++k) {
        std::memcpy(&storage[3 * n + k], point + offsets[k], sizeof(float));
      }
    }
  }
  return {reinterpret_cast<const std::uint8_t *>(storage.data()), count, 3 * sizeof(float)};
}

}  // namespace

std::map<std::string, Eigen::Isometry3d> loadExtrinsics(const std::string & path, const std::string & rig_frame)
{
  std::map<std::string, Eigen::Isometry3d> out;
  if (path.empty()) {
    return out;
  }
  const YAML::Node doc = YAML::LoadFile(path);
  const auto frame = doc["rig_frame"].as<std::string>(rig_frame);
  if (frame != rig_frame) {
    throw std::runtime_error(path + " is for rig frame '" + frame + "', not '" + rig_frame + "'");
  }
  for (const auto & entry : doc["cameras"]) {
    const auto pose = entry.second["rig_from_camera"];
    const auto t = pose["translation"].as<std::vector<double>>();
    const auto q = pose["rotation_xyzw"].as<std::vector<double>>();
    if (t.size() != 3 || q.size() != 4) {
      throw std::runtime_error(path + ": bad rig_from_camera of " + entry.first.as<std::string>());
    }
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.linear() = Eigen::Quaterniond(q[3], q[0], q[1], q[2]).normalized().toRotationMatrix();
    transform.translation() = Eigen::Vector3d(t[0], t[1], t[2]);
    out.emplace(entry.first.as<std::string>(), transform);
  }
  return out;
}

MapAnythingNode::MapAnythingNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("map_anything", options)
{
  // Exported graphs (scripts/export_onnx.py) and the TensorRT engines built from them; both are
  // several GB, so they live on the mounted models volume.
  declare_parameter<std::string>("model_dir", "/opt/watonomous/models/map_anything/onnx");
  declare_parameter<std::string>("engine_cache_dir", "/opt/watonomous/models/map_anything/engines");
  declare_parameter<std::string>("camera_info_topic", "/{camera}/camera_info");
  declare_parameter<std::vector<std::string>>("cameras", std::vector<std::string>{});
  declare_parameter<int>("crop_bottom", 0);
  declare_parameter<std::string>("fit", "per_camera");
  declare_parameter<std::string>("extrinsics_file", "");
  declare_parameter<std::string>("extrinsics_rig_frame", "base_link");
  declare_parameter<int>("encoder_cache_views", 32);
  // GPU images of every camera (NITROS), e.g. "/{camera}/image_rect"; "" = none (images come in
  // the requests only).
  declare_parameter<std::string>("frame_topic", "");
  declare_parameter<int>("frame_buffer_size", 30);
  declare_parameter<double>("stamp_tolerance", 1e-3);
}

MapAnythingNode::CallbackReturn MapAnythingNode::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    camera_info_topic_ = get_parameter("camera_info_topic").as_string();
    fit_ = get_parameter("fit").as_string();
    if (fit_ != "per_camera" && fit_ != "joint") {
      throw std::runtime_error("fit must be per_camera or joint, not '" + fit_ + "'");
    }
    extrinsics_rig_frame_ = get_parameter("extrinsics_rig_frame").as_string();
    std::string extrinsics_file = get_parameter("extrinsics_file").as_string();
    if (!extrinsics_file.empty() && std::filesystem::path(extrinsics_file).is_relative()) {
      // relative to visual_odometry's config directory, where calibrate_pairs writes it
      extrinsics_file = (std::filesystem::path(ament_index_cpp::get_package_share_directory("visual_odometry")) /
                         "config" / extrinsics_file)
                          .string();
    }
    overrides_ = loadExtrinsics(extrinsics_file, extrinsics_rig_frame_);

    pipeline_config_.model_dir = get_parameter("model_dir").as_string();
    pipeline_config_.engine_cache_dir = get_parameter("engine_cache_dir").as_string();
    pipeline_config_.crop_bottom = static_cast<int>(get_parameter("crop_bottom").as_int());
    pipeline_config_.encoder_cache_views = static_cast<int>(get_parameter("encoder_cache_views").as_int());
    pipeline_config_.frame_buffer_size = static_cast<int>(get_parameter("frame_buffer_size").as_int());
    pipeline_config_.stamp_tolerance = get_parameter("stamp_tolerance").as_double();
    frame_topic_ = get_parameter("frame_topic").as_string();

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    cameras_ = get_parameter("cameras").as_string_array();
    for (const auto & camera : cameras_) {
      watch(camera);
    }

    const auto logger = get_logger();  // by value: TensorRT may log for the life of the process
    const LogFn log = [logger](int severity, const std::string & message) {
      if (severity == 0) {
        RCLCPP_ERROR(logger, "%s", message.c_str());
      } else if (severity == 1) {
        RCLCPP_WARN(logger, "%s", message.c_str());
      } else {
        RCLCPP_INFO(logger, "%s", message.c_str());
      }
    };
    const auto start = std::chrono::steady_clock::now();
    auto pipeline = std::make_shared<Pipeline>(pipeline_config_, log);
    {
      std::lock_guard<std::mutex> lock(pipeline_ptr_mutex_);
      pipeline_ = std::move(pipeline);
    }
    std::string overridden;
    for (const auto & [camera, _] : overrides_) {
      overridden += (overridden.empty() ? " + " : ", ") + camera;
    }
    RCLCPP_INFO(
      get_logger(),
      "engines ready after %.0f s: fit=%s, crop_bottom=%d, extrinsics=TF%s",
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(),
      fit_.c_str(),
      pipeline_config_.crop_bottom,
      overridden.c_str());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "configure failed: %s", e.what());
    std::lock_guard<std::mutex> lock(pipeline_ptr_mutex_);
    pipeline_.reset();
    return CallbackReturn::FAILURE;
  }
  return CallbackReturn::SUCCESS;
}

MapAnythingNode::CallbackReturn MapAnythingNode::on_activate(const rclcpp_lifecycle::State &)
{
  service_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  service_ = create_service<EstimateRelativePose>(
    "~/estimate_relative_pose",
    [this](
      const std::shared_ptr<EstimateRelativePose::Request> request,
      std::shared_ptr<EstimateRelativePose::Response> response) { onRelativePose(request, response); },
    rclcpp::ServicesQoS(),
    service_group_);
  RCLCPP_INFO(get_logger(), "serving %s", service_->get_service_name());

  if (!frame_topic_.empty()) {
    // NITROS images are passed by intra-process comms: zero-copy within the cameras' container.
    frame_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group = frame_group_;
    options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
    for (const auto & camera : cameras_) {
      frame_subs_.push_back(create_subscription<NitrosImage>(
        topicFor(frame_topic_, camera),
        rclcpp::SensorDataQoS(),
        [this, camera](const std::shared_ptr<const NitrosImage> frame) { onFrame(camera, *frame); },
        options));
    }
    RCLCPP_INFO(
      get_logger(),
      "keeping the last %d GPU frames of %zu cameras from %s",
      pipeline_config_.frame_buffer_size,
      cameras_.size(),
      frame_topic_.c_str());
  }
  return CallbackReturn::SUCCESS;
}

MapAnythingNode::CallbackReturn MapAnythingNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  frame_subs_.clear();
  service_.reset();
  return CallbackReturn::SUCCESS;
}

MapAnythingNode::CallbackReturn MapAnythingNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  frame_subs_.clear();
  service_.reset();
  {
    std::lock_guard<std::mutex> lock(pipeline_ptr_mutex_);
    pipeline_.reset();  // a frame callback or request still running keeps its own reference
  }
  std::lock_guard<std::mutex> lock(calibration_mutex_);
  info_subs_.clear();
  infos_.clear();
  extrinsics_.clear();
  tf_listener_.reset();
  tf_buffer_.reset();
  return CallbackReturn::SUCCESS;
}

MapAnythingNode::CallbackReturn MapAnythingNode::on_shutdown(const rclcpp_lifecycle::State & state)
{
  return on_cleanup(state);
}

void MapAnythingNode::watch(const std::string & camera)
{
  std::lock_guard<std::mutex> lock(calibration_mutex_);
  if (info_subs_.count(camera)) {
    return;
  }
  info_subs_[camera] = create_subscription<sensor_msgs::msg::CameraInfo>(
    topicFor(camera_info_topic_, camera),
    rclcpp::SensorDataQoS(),
    [this, camera](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(calibration_mutex_);
      infos_.emplace(camera, std::move(msg));  // the first one: calibration does not change
    });
}

std::shared_ptr<Pipeline> MapAnythingNode::pipeline()
{
  std::lock_guard<std::mutex> lock(pipeline_ptr_mutex_);
  return pipeline_;
}

std::optional<Eigen::Matrix3d> MapAnythingNode::knownIntrinsics(const std::string & camera)
{
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
  {
    std::lock_guard<std::mutex> lock(calibration_mutex_);
    const auto found = infos_.find(camera);
    if (found != infos_.end()) {
      info = found->second;
    }
  }
  if (!info) {
    watch(camera);
    return std::nullopt;
  }
  // P: the images are rectified
  Eigen::Matrix3d k;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      k(r, c) = info->p[4 * r + c];
    }
  }
  return k;
}

Eigen::Matrix3d MapAnythingNode::intrinsics(const std::string & camera)
{
  const auto k = knownIntrinsics(camera);
  if (!k) {
    throw RequestError("no CameraInfo yet on " + topicFor(camera_info_topic_, camera));
  }
  return *k;
}

void MapAnythingNode::onFrame(const std::string & camera, const NitrosImage & frame)
{
  const std::string name = frame.get_frame_id().empty() ? camera : frame.get_frame_id();
  auto warn = [&](const std::string & message) {
    if (frame_warnings_[name] != message) {
      RCLCPP_WARN(get_logger(), "%s: %s; its frames are not kept", name.c_str(), message.c_str());
      frame_warnings_[name] = message;
    }
  };
  const bool bgr = frame.encoding == "bgr8";
  if (!bgr && frame.encoding != "rgb8") {
    warn("encoding " + frame.encoding + " (need rgb8 or bgr8)");
    return;
  }
  const auto k = knownIntrinsics(name);
  if (!k) {
    warn("no CameraInfo yet");
    return;
  }
  const auto p = pipeline();
  if (!p) {
    return;
  }
  try {
    // Makes the frame stream wait for the producer; on destruction it records our read, after
    // which the producer may reuse the buffer.
    const auto read = frame.get_read_handle(static_cast<cudaStream_t>(p->frameStream()));
    const std::int64_t stamp =
      static_cast<std::int64_t>(frame.get_timestamp_sec()) * 1000000000LL + frame.get_timestamp_nsec();
    p->addFrame(
      name,
      stamp,
      *k,
      GpuFrame{read.get_ptr(), frame.step, static_cast<int>(frame.width), static_cast<int>(frame.height), bgr});
    frame_warnings_.erase(name);
    RCLCPP_DEBUG(get_logger(), "frame %s at %.6f (%ux%u)", name.c_str(), stamp * 1e-9, frame.width, frame.height);
  } catch (const std::exception & e) {
    warn(e.what());
  }
}

Eigen::Isometry3d MapAnythingNode::lookup(const std::string & target, const std::string & source)
{
  try {
    return tf2::transformToEigen(tf_buffer_->lookupTransform(target, source, tf2::TimePointZero));
  } catch (const tf2::TransformException & e) {
    throw RequestError("no transform " + target + " <- " + source + ": " + e.what());
  }
}

Eigen::Isometry3d MapAnythingNode::rigFromCamera(const std::string & rig_frame, const std::string & camera)
{
  const auto key = std::make_pair(rig_frame, camera);
  {
    std::lock_guard<std::mutex> lock(calibration_mutex_);
    const auto found = extrinsics_.find(key);
    if (found != extrinsics_.end()) {
      return found->second;
    }
  }
  Eigen::Isometry3d extrinsic;
  const auto override_it = overrides_.find(camera);
  if (override_it != overrides_.end()) {
    extrinsic = override_it->second;
    if (rig_frame != extrinsics_rig_frame_) {
      extrinsic = lookup(rig_frame, extrinsics_rig_frame_) * extrinsic;
    }
  } else {
    extrinsic = lookup(rig_frame, camera);
  }
  std::lock_guard<std::mutex> lock(calibration_mutex_);
  extrinsics_[key] = extrinsic;
  return extrinsic;
}

void MapAnythingNode::onRelativePose(
  const std::shared_ptr<EstimateRelativePose::Request> request,
  std::shared_ptr<EstimateRelativePose::Response> response)
{
  try {
    const auto & images_a = request->images_a;
    const auto & images_b = request->images_b;
    if (images_a.empty() || images_b.empty()) {
      throw RequestError("both instants need at least one image");
    }
    if (
      (!request->depth_a.empty() && request->depth_a.size() != images_a.size()) ||
      (!request->depth_b.empty() && request->depth_b.size() != images_b.size()))
    {
      throw RequestError("need one depth cloud per image, or none");
    }
    const std::string rig_frame = request->rig_frame.empty() ? extrinsics_rig_frame_ : request->rig_frame;

    std::vector<std::string> cameras_a;
    std::vector<std::string> cameras_b;
    Poses extrinsics_a;
    Poses extrinsics_b;
    std::vector<ViewInput> views;
    std::vector<std::vector<float>> packed(images_a.size() + images_b.size());
    auto add = [&](
                 const sensor_msgs::msg::CompressedImage & image,
                 const sensor_msgs::msg::PointCloud2 * depth,
                 std::vector<std::string> & cameras,
                 Poses & extrinsics) {
      const std::string & camera = image.header.frame_id;
      cameras.push_back(camera);
      extrinsics.push_back(rigFromCamera(rig_frame, camera));
      ViewInput view;
      view.camera = camera;
      view.stamp_ns = rclcpp::Time(image.header.stamp).nanoseconds();
      view.image = EncodedImage{image.data.data(), image.data.size(), image.format};
      view.intrinsics = intrinsics(camera);
      if (depth) {
        const Points points = xyzOf(*depth, packed[views.size()]);
        view.points = points.data;
        view.point_count = points.count;
        view.point_stride = points.stride;
      }
      views.push_back(std::move(view));
    };
    for (std::size_t i = 0; i < images_a.size(); ++i) {
      add(images_a[i], request->depth_a.empty() ? nullptr : &request->depth_a[i], cameras_a, extrinsics_a);
    }
    for (std::size_t i = 0; i < images_b.size(); ++i) {
      add(images_b[i], request->depth_b.empty() ? nullptr : &request->depth_b[i], cameras_b, extrinsics_b);
    }

    Prediction prediction;
    {
      const auto p = pipeline();
      if (!p) {
        throw RequestError("not configured");
      }
      std::lock_guard<std::mutex> lock(inference_mutex_);
      prediction = p->predict(views);
    }
    const auto & poses = prediction.world_from_cameras;
    const Poses poses_a(poses.begin(), poses.begin() + static_cast<std::ptrdiff_t>(images_a.size()));
    const Poses poses_b(poses.begin() + static_cast<std::ptrdiff_t>(images_a.size()), poses.end());
    const RelativeRigPose estimate = fit_ == "per_camera" && cameras_a == cameras_b
                                       ? relativeRigPosePerCamera(poses_a, poses_b, extrinsics_a)
                                       : relativeRigPose(poses_a, extrinsics_a, poses_b, extrinsics_b);

    if (request->return_cloud) {
      // The dense head is not exported yet: the pose comes back with an empty cloud.
      if (!warned_cloud_) {
        RCLCPP_WARN(get_logger(), "return_cloud is not supported yet; replying with an empty cloud");
        warned_cloud_ = true;
      }
      response->cloud.header.stamp = images_b.front().header.stamp;
      response->cloud.header.frame_id = rig_frame;
    }
    const Eigen::Quaterniond q(estimate.rig_a_from_rig_b.rotation());
    const Eigen::Vector3d t = estimate.rig_a_from_rig_b.translation();
    response->relative_pose.position.x = t.x();
    response->relative_pose.position.y = t.y();
    response->relative_pose.position.z = t.z();
    response->relative_pose.orientation.x = q.x();
    response->relative_pose.orientation.y = q.y();
    response->relative_pose.orientation.z = q.z();
    response->relative_pose.orientation.w = q.w();
    response->success = true;
    response->trans_spread = estimate.trans_spread;
    response->rot_spread = estimate.rot_spread;
    // The pose-only engines have no dense head, so there is no per-pixel confidence.
    response->confidence = 0.0f;
    response->cameras = static_cast<std::uint32_t>(estimate.cameras);
    response->inference_ms = static_cast<float>(prediction.timing.total_ms);
    RCLCPP_DEBUG(
      get_logger(),
      "%zu views (%zu encoded, %zu of them live): preprocess %.1f, encoder %.1f, core %.1f, total %.1f ms",
      views.size(),
      prediction.timing.encoded,
      prediction.timing.live,
      prediction.timing.preprocess_ms,
      prediction.timing.encoder_ms,
      prediction.timing.core_ms,
      prediction.timing.total_ms);
  } catch (const MissingImages & e) {
    response->success = false;
    response->need_images = true;
    std::string which;
    const std::size_t count_a = request->images_a.size();
    for (const auto i : e.views()) {
      const auto & image = i < count_a ? request->images_a[i] : request->images_b[i - count_a];
      which += (which.empty() ? "" : ", ") + image.header.frame_id + " at " +
               std::to_string(rclcpp::Time(image.header.stamp).seconds());
    }
    response->message = std::string("no copy of images sent without data: ") + which;
  } catch (const RequestError & e) {
    response->success = false;
    response->message = e.what();
  } catch (const std::exception & e) {
    // a failed request must not take the server down
    RCLCPP_ERROR(get_logger(), "relative pose request failed: %s", e.what());
    response->success = false;
    response->message = e.what();
  }
}

}  // namespace wato::perception::map_anything

RCLCPP_COMPONENTS_REGISTER_NODE(wato::perception::map_anything::MapAnythingNode)
