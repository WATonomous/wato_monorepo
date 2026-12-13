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

#include "eidos/plugins/visualization/keyframe_map_visualization.hpp"

#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cmath>
#include <cstdint>
#include <iterator>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/utils/conversions.hpp"

namespace eidos
{

namespace
{

// Pose change (m / rad) below which a cached map-frame cloud is reused: invisible in a map view.
constexpr float kPoseTolerancePos = 1e-3f;
constexpr float kPoseToleranceRot = 1e-4f;

bool posesDiffer(const PoseType & a, const PoseType & b)
{
  return std::abs(a.x - b.x) > kPoseTolerancePos || std::abs(a.y - b.y) > kPoseTolerancePos ||
         std::abs(a.z - b.z) > kPoseTolerancePos || std::abs(a.roll - b.roll) > kPoseToleranceRot ||
         std::abs(a.pitch - b.pitch) > kPoseToleranceRot || std::abs(a.yaw - b.yaw) > kPoseToleranceRot;
}

}  // namespace

void KeyframeMapVisualization::onInitialize()
{
  std::string prefix = name_;

  const std::string topic = declareParameterOnce(node_, prefix + ".topic", "slam/visualization/map");
  pointcloud_from_ = declareParameterOnce(node_, prefix + ".pointcloud_from", "liso_factor/cloud");
  voxel_leaf_size_ = static_cast<float>(declareParameterOnce(node_, prefix + ".voxel_leaf_size", 0.4));
  publish_rate_ = declareParameterOnce(node_, prefix + ".publish_rate", 1.0);
  mode_ = declareParameterOnce(node_, prefix + ".mode", "accumulate");
  skip_factor_ = declareParameterOnce(node_, prefix + ".accumulate.skip_factor", 5);
  window_radius_ = declareParameterOnce(node_, prefix + ".windowed.radius", 50.0);
  node_->get_parameter("frames.map", map_frame_);

  if (voxel_leaf_size_ < 0.0f) {
    RCLCPP_WARN(
      node_->get_logger(), "[%s] voxel_leaf_size %.3f < 0, not downsampling", name_.c_str(), voxel_leaf_size_);
    voxel_leaf_size_ = 0.0f;
  }

  // Transient local: late subscribers that ask for it get the last map.
  pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(topic, rclcpp::QoS(1).transient_local());

  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] initialized (mode=%s, voxel_leaf_size=%.3f)",
    name_.c_str(),
    mode_.c_str(),
    voxel_leaf_size_);
}

void KeyframeMapVisualization::onActivate()
{
  pub_->on_activate();
  reset_requested_ = true;  // the render timer already runs; render() clears its own state
}

void KeyframeMapVisualization::onDeactivate()
{
  pub_->on_deactivate();
}

pcl::PointCloud<PointType> KeyframeMapVisualization::voxelDownsample(
  const pcl::PointCloud<PointType> & cloud, float leaf)
{
  if (!(leaf > 0.0f)) return cloud;

  // 21 bits per axis: +-2^20 voxels.
  constexpr int64_t kHalfRange = int64_t{1} << 20;
  const double inv = 1.0 / static_cast<double>(leaf);
  std::unordered_set<uint64_t> occupied;
  occupied.reserve(cloud.size());
  pcl::PointCloud<PointType> out;
  out.reserve(cloud.size());

  for (const auto & p : cloud.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    const double cx = std::floor(p.x * inv);
    const double cy = std::floor(p.y * inv);
    const double cz = std::floor(p.z * inv);
    const double lim = static_cast<double>(kHalfRange);
    if (std::abs(cx) >= lim || std::abs(cy) >= lim || std::abs(cz) >= lim) continue;
    auto field = [&](double c) { return static_cast<uint64_t>(static_cast<int64_t>(c) + kHalfRange); };
    const uint64_t key = field(cx) | (field(cy) << 21) | (field(cz) << 42);
    if (occupied.insert(key).second) out.push_back(p);
  }
  return out;
}

bool KeyframeMapVisualization::updateCachedCloud(gtsam::Key key, const PoseType & pose)
{
  // The revision tells whether the stored cloud changed without reading an evicted one back from disk.
  const std::uint64_t revision = map_manager_->dataRevision(key, pointcloud_from_);
  if (revision == 0) return cache_.erase(key) > 0;

  auto & entry = cache_[key];
  if (entry.revision != revision) {
    // An empty or unreadable cloud is cached as empty, so it is not fetched again until it changes.
    auto cloud = map_manager_->retrieve<pcl::PointCloud<PointType>::Ptr>(key, pointcloud_from_);
    entry.revision = revision;
    entry.body.clear();
    if (cloud && *cloud && !(*cloud)->empty()) entry.body = voxelDownsample(**cloud, voxel_leaf_size_);
    entry.world.clear();
    entry.has_world = false;
    if (entry.body.empty()) return true;
  }
  if (entry.body.empty()) return false;
  if (entry.has_world && !posesDiffer(entry.pose, pose)) return false;

  pcl::transformPointCloud(entry.body, entry.world, poseTypeToAffine3f(pose));
  entry.pose = pose;
  entry.has_world = true;
  return true;
}

void KeyframeMapVisualization::render(const gtsam::Values & optimized_values)
{
  if (!pub_->is_activated()) return;

  if (reset_requested_.exchange(false)) {
    clearCache();
    last_subscription_count_ = 0;
  }

  // The store was replaced or cleared. Checked also without subscribers, to free the old clouds.
  const std::uint64_t generation = map_manager_->generation();
  if (generation != last_generation_) {
    clearCache();
    last_generation_ = generation;
  }

  // Nothing to do without subscribers. A subscriber that joins gets the current map: the re-send stays
  // pending until a publish, so a throttled render does not lose it.
  const size_t subscriptions = pub_->get_subscription_count();
  if (subscriptions > last_subscription_count_) resend_pending_ = true;
  last_subscription_count_ = subscriptions;
  if (subscriptions == 0) {
    resend_pending_ = false;
    return;
  }

  // 10 % slack, because the jitter of the render timer would otherwise drop every other render. A clock
  // that jumped back (bag restart) does not block publishing.
  auto now = node_->now();
  const double since_last = (now - last_publish_time_).seconds();
  if (publish_rate_ > 0.0 && since_last >= 0.0 && since_last < 0.9 / publish_rate_) return;
  last_publish_time_ = now;

  auto snap = map_manager_->getKeyframeSnapshot();
  if (snap.generation != last_generation_) {  // replaced since the check above
    clearCache();
    last_generation_ = snap.generation;
  }
  std::unordered_map<gtsam::Key, size_t> index;
  index.reserve(snap.keys.size());
  for (size_t i = 0; i < snap.keys.size(); i++) index[snap.keys[i]] = i;

  // Keys rendered now, in a stable order.
  std::vector<gtsam::Key> render_keys;

  if (mode_ == "accumulate") {
    for (gtsam::Key k : snap.keys) {
      if (seen_keys_.count(k)) continue;
      seen_keys_.insert(k);

      if (!accepted_keys_.empty()) {
        skip_counter_++;
        if (skip_counter_ < skip_factor_) continue;  // skip this key
        skip_counter_ = 0;
      }

      // Check cloud exists before accepting
      if (!map_manager_->hasKeyframeData(k, pointcloud_from_)) continue;
      accepted_keys_.insert(k);
    }
    for (gtsam::Key k : accepted_keys_) {
      if (index.count(k)) render_keys.push_back(k);
    }
  } else {
    // Window around the newest keyframe.
    if (snap.keys.empty()) return;
    gtsam::Key latest_key = snap.keys.back();
    if (!optimized_values.exists(latest_key)) return;
    auto latest_pose = optimized_values.at<gtsam::Pose3>(latest_key);
    Eigen::Vector3f current_pos(
      static_cast<float>(latest_pose.translation().x()),
      static_cast<float>(latest_pose.translation().y()),
      static_cast<float>(latest_pose.translation().z()));

    for (size_t i = 0; i < snap.keys.size(); i++) {
      const auto & p = snap.poses_6d->points[i];
      if ((Eigen::Vector3f(p.x, p.y, p.z) - current_pos).norm() > window_radius_) continue;
      render_keys.push_back(snap.keys[i]);
    }
  }

  // Update the cache and drop entries that are no longer rendered.
  const bool keys_changed = (render_keys != last_render_keys_);
  bool changed = keys_changed || force_rebuild_;
  for (gtsam::Key k : render_keys) {
    changed |= updateCachedCloud(k, snap.poses_6d->points[index.at(k)]);
  }
  if (keys_changed) {
    std::unordered_set<gtsam::Key> keep(render_keys.begin(), render_keys.end());
    for (auto it = cache_.begin(); it != cache_.end();) {
      it = keep.count(it->first) ? std::next(it) : cache_.erase(it);
    }
  }

  if (changed || !has_msg_) {
    pcl::PointCloud<PointType> output;
    size_t total = 0;
    for (const auto & [k, entry] : cache_) total += entry.world.size();
    output.reserve(total);
    for (gtsam::Key k : render_keys) {
      auto it = cache_.find(k);
      if (it != cache_.end()) output += it->second.world;
    }
    last_render_keys_ = render_keys;
    force_rebuild_ = false;
    if (output.empty() && !has_msg_) return;  // nothing shown and nothing to show

    // An empty cloud replaces a map whose keyframes are gone (store cleared or replaced).
    pcl::toROSMsg(output, last_msg_);
    last_msg_.header.frame_id = map_frame_;
    has_msg_ = !output.empty();
  } else if (!resend_pending_) {
    return;  // unchanged map and nobody new to send it to
  }

  last_msg_.header.stamp = now;
  pub_->publish(last_msg_);
  resend_pending_ = false;
}

void KeyframeMapVisualization::clearCache()
{
  seen_keys_.clear();
  accepted_keys_.clear();
  skip_counter_ = 0;
  cache_.clear();
  force_rebuild_ = true;
}

}  // namespace eidos

PLUGINLIB_EXPORT_CLASS(eidos::KeyframeMapVisualization, eidos::VisualizationPlugin)
