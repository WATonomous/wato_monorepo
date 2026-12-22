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

#include <gtsam/geometry/Pose3.h>
#include <tf2_ros/buffer.h>

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "eidos/core/parameters.hpp"

namespace eidos
{

class MapManager;

/// @brief Result of a successful relocalization attempt.
struct RelocalizationResult
{
  gtsam::Pose3 pose;  ///< Pose in the map frame.
  double fitness_score;  ///< Registration fitness; lower is better.
  int matched_keyframe_index;  ///< Cloud index of the best-matching prior map keyframe.
  /// Sensor time (s) at which the vehicle was at `pose`: the scan's, or a later one if it has not moved since.
  /// Factor plugins receive it in TrackingStart::pose_stamp and can bridge a few tenths of a second of
  /// driving, not more. After a longer search, repeat the match on a newer scan before returning, unless the
  /// vehicle has not moved. The node only logs the age.
  std::optional<double> stamp;
};

/// @brief Base class for plugins that place the vehicle in a prior map. Of several loaded plugins, the
///        first to succeed wins.
class RelocalizationPlugin
{
public:
  virtual ~RelocalizationPlugin() = default;

  /// @brief Plugin instance name from the YAML configuration.
  const std::string & getName() const
  {
    return name_;
  }

  /**
   * @brief Store the shared resources, then call onInitialize(). PluginRegistry calls it once per plugin.
   * @param tf Not owned; outlives the plugin.
   * @param map_manager Not owned; outlives the plugin.
   */
  void initialize(
    const std::string & name,
    rclcpp_lifecycle::LifecycleNode::SharedPtr node,
    tf2_ros::Buffer * tf,
    rclcpp::CallbackGroup::SharedPtr callback_group,
    MapManager * map_manager)
  {
    name_ = name;
    node_ = node;
    tf_ = tf;
    callback_group_ = callback_group;
    map_manager_ = map_manager;
    onInitialize();
  }

  /// @brief Declare parameters with declareParameterOnce() and create subscriptions. Called once, from
  ///        initialize(). Same rules as FactorPlugin::onInitialize().
  virtual void onInitialize() = 0;

  virtual void activate() = 0;

  /// @brief Stop publishing and processing. Never overlaps tryRelocalize(). Same rules as
  ///        FactorPlugin::deactivate().
  virtual void deactivate() = 0;

  /// @brief Release everything that can still call into this plugin. Same rules as FactorPlugin::onCleanup().
  virtual void onCleanup()
  {}

  /**
   * @brief Try to place the vehicle in the prior map. Called every periodic tick while RELOCALIZING.
   * @param timestamp Current ROS time of the tick, in s.
   * @return std::nullopt if no pose was found.
   */
  virtual std::optional<RelocalizationResult> tryRelocalize(double timestamp) = 0;

  /**
   * @brief Whether tryRelocalize() could place the vehicle with the data arriving now.
   *
   * Asked while TRACKING, once tracking has been lost for tracking_lost_relocalize_after seconds: the node
   * returns to RELOCALIZING only if some plugin says yes. Return false while a required input is missing,
   * such as a recent usable GPS fix, and therefore watch that input whenever active. Must not block.
   */
  virtual bool canRelocalize() const
  {
    return true;
  }

  /// @brief Report settings that contradict how the node is being started. See
  ///        FactorPlugin::checkConfiguration().
  virtual std::vector<std::string> checkConfiguration(bool /*prior_map_loaded*/) const
  {
    return {};
  }

  /**
   * @brief Tracking begins, with or without a relocalization: tryRelocalize() is not called until the next
   *        onRelocalizationBegin().
   *
   * Stop background searches and release memory held only for relocalization. Runs inside the SLAM tick: do
   * not wait for a long-running worker, signal it to stop.
   */
  virtual void onRelocalizationEnd()
  {}

  /**
   * @brief Relocalization starts: tryRelocalize() is called from the next tick on.
   *
   * Called after activate() when a prior map is loaded, and again when tracking was lost. Restart what
   * onRelocalizationEnd() stopped. Runs inside the SLAM tick: do not block.
   *
   * @param last_pose Last trusted map-frame pose when tracking was lost, off by the distance driven since;
   *        std::nullopt on activation.
   */
  virtual void onRelocalizationBegin(const std::optional<gtsam::Pose3> & /*last_pose*/)
  {}

  /**
   * @brief Ask a running tryRelocalize() to give up, because the node is stopping. Thread-safe.
   *
   * A tryRelocalize() that takes long should poll cancelRequested() between its stages and return
   * std::nullopt once it is set, so that deactivation does not wait for the whole attempt.
   */
  void requestCancel()
  {
    cancel_requested_.store(true, std::memory_order_release);
  }

  /// @brief Undo requestCancel(); the node calls it on activation.
  void clearCancel()
  {
    cancel_requested_.store(false, std::memory_order_release);
  }

  /// @brief True from requestCancel() until clearCancel().
  bool cancelRequested() const
  {
    return cancel_requested_.load(std::memory_order_acquire);
  }

protected:
  std::string name_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  tf2_ros::Buffer * tf_ = nullptr;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  MapManager * map_manager_ = nullptr;

private:
  std::atomic<bool> cancel_requested_{false};
};

}  // namespace eidos
