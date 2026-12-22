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

#include <gtsam/nonlinear/Values.h>
#include <tf2_ros/buffer.h>

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "eidos/core/parameters.hpp"
#include "eidos/utils/atomic_slot.hpp"
#include "eidos/utils/lock_free_pose.hpp"

namespace eidos
{

class MapManager;

/**
 * @brief Base class for read-only visualization plugins.
 *
 * Each plugin calls render() from its own wall timer in its own callback group, so plugins do not block
 * each other. The base class owns the timer.
 */
class VisualizationPlugin
{
public:
  virtual ~VisualizationPlugin() = default;

  /// @brief Plugin instance name from the YAML configuration.
  const std::string & getName() const
  {
    return name_;
  }

  /**
   * @brief Store the shared resources, create the render timer cancelled, then call onInitialize().
   *        PluginRegistry calls it once per plugin.
   * @param tf Not owned; outlives the plugin.
   * @param map_manager Not owned; outlives the plugin.
   * @param values_slot GraphOptimizer's latest optimized values.
   */
  void initialize(
    const std::string & name,
    rclcpp_lifecycle::LifecycleNode::SharedPtr node,
    tf2_ros::Buffer * tf,
    MapManager * map_manager,
    const AtomicSlot<gtsam::Values> * values_slot,
    double rate_hz)
  {
    name_ = name;
    node_ = node;
    tf_ = tf;
    map_manager_ = map_manager;
    values_slot_ = values_slot;

    callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto period = std::chrono::duration<double>(1.0 / rate_hz);
    timer_ = node_->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&VisualizationPlugin::tick, this),
      callback_group_);
    timer_->cancel();

    onInitialize();
  }

  /// @brief Declare parameters with declareParameterOnce() and create publishers. Called once, from
  ///        initialize(). Same rules as FactorPlugin::onInitialize().
  virtual void onInitialize() = 0;

  void activate()
  {
    timer_->reset();
    onActivate();
  }

  void deactivate()
  {
    timer_->cancel();
    onDeactivate();
  }

  /// @brief Release the render timer, then call onCleanup(), before the plugin is destroyed. No new render
  ///        starts afterwards.
  void cleanup()
  {
    if (timer_) timer_->cancel();
    timer_.reset();
    onCleanup();
  }

protected:
  /// @brief Called after the render timer is enabled.
  virtual void onActivate()
  {}

  /// @brief Called after the render timer is cancelled.
  virtual void onDeactivate()
  {}

  /// @brief Release what can still call into the subclass. Same rules as FactorPlugin::onCleanup().
  virtual void onCleanup()
  {}

  /**
   * @brief Publish the visualization. Called by the render timer.
   * @param optimized_values Latest optimized values; empty before the first optimization, and in
   *        localization, where the graph holds no state. Read poses from MapManager then.
   */
  virtual void render(const gtsam::Values & optimized_values) = 0;

  std::string name_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  tf2_ros::Buffer * tf_ = nullptr;
  rclcpp::CallbackGroup::SharedPtr callback_group_;  ///< Group of the render timer.
  MapManager * map_manager_ = nullptr;

private:
  void tick()
  {
    auto values = values_slot_->load();
    static const gtsam::Values empty_values;
    render(values ? *values : empty_values);
  }

  const AtomicSlot<gtsam::Values> * values_slot_ = nullptr;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace eidos
