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

#include <gtsam/inference/Key.h>
#include <pcl/point_cloud.h>

#include <atomic>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "eidos/plugins/base_visualization_plugin.hpp"
#include "eidos/utils/types.hpp"

namespace eidos
{

/**
 * @brief Publishes accumulated or windowed keyframe point cloud map.
 *
 * Each keyframe's cloud is downsampled once and cached with its map-frame copy, which is recomputed only when
 * the pose moves. The map is re-published only when it changed or a subscriber joined.
 */
class KeyframeMapVisualization : public VisualizationPlugin
{
public:
  KeyframeMapVisualization() = default;
  ~KeyframeMapVisualization() override = default;

  /// @brief Declare ROS parameters (mode, voxel size, etc.) and create the point cloud publisher.
  void onInitialize() override;

  /**
   * @brief Keep the first point that falls in each voxel of a hashed grid.
   *
   * Unlike pcl::VoxelGrid this has no index overflow for small leaves on large extents. Non-finite points and
   * points more than 2^20 voxels from the origin are dropped.
   * @param cloud Input cloud.
   * @param leaf  Voxel edge length (m); <= 0 returns the input unchanged.
   */
  static pcl::PointCloud<PointType> voxelDownsample(const pcl::PointCloud<PointType> & cloud, float leaf);

protected:
  void onActivate() override;
  void onDeactivate() override;

  /**
   * @brief Render accumulated or windowed keyframe point cloud map.
   *
   * In "accumulate" mode, renders every Nth keyframe. In "windowed" mode,
   * assembles clouds from keyframes within a spatial radius of the latest pose.
   * Publishes only if the map changed and anyone subscribes.
   *
   * @param optimized_values Latest optimized GTSAM Values (used for pose lookups in SLAM mode).
   */
  void render(const gtsam::Values & optimized_values) override;

private:
  /// One rendered keyframe: its downsampled body cloud and the map-frame copy at `pose`.
  struct CachedCloud
  {
    std::uint64_t revision = 0;  ///< MapManager::dataRevision() of the cloud that body was built from.
    pcl::PointCloud<PointType> body;  ///< Stored cloud, downsampled.
    pcl::PointCloud<PointType> world;  ///< body transformed by pose.
    PoseType pose;
    bool has_world = false;
  };

  /// Bring the cache entry of key up to date. Returns true if its map-frame cloud changed.
  bool updateCachedCloud(gtsam::Key key, const PoseType & pose);

  /// Drop the key sets and the cache, and rebuild the map at the next unthrottled render.
  void clearCache();

  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;

  std::string pointcloud_from_;
  std::string map_frame_;
  std::string mode_;
  float voxel_leaf_size_;
  double publish_rate_;
  int skip_factor_;
  double window_radius_;
  rclcpp::Time last_publish_time_{0, 0, RCL_ROS_TIME};

  std::set<gtsam::Key> seen_keys_;  ///< All keys we've evaluated (skip logic)
  std::set<gtsam::Key> accepted_keys_;  ///< Keys whose clouds we actually render
  int skip_counter_ = 0;

  std::map<gtsam::Key, CachedCloud> cache_;
  std::vector<gtsam::Key> last_render_keys_;  ///< Keys in the last published cloud.
  sensor_msgs::msg::PointCloud2 last_msg_;  ///< Last published cloud, re-sent to new subscribers.
  bool has_msg_ = false;  ///< last_msg_ holds a published, non-empty map.
  bool force_rebuild_ = false;  ///< Rebuild (and publish) even if the render keys are unchanged.
  bool resend_pending_ = false;  ///< A subscriber joined since the last publish.
  size_t last_subscription_count_ = 0;
  std::uint64_t last_generation_ = 0;  ///< MapManager generation the key sets belong to.
  std::atomic<bool> reset_requested_{false};  ///< Set on activation, consumed by render().
};

}  // namespace eidos
