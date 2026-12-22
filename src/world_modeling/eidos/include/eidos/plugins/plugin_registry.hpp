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

#include <tf2_ros/buffer.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "eidos/plugins/base_factor_plugin.hpp"
#include "eidos/plugins/base_relocalization_plugin.hpp"
#include "eidos/plugins/base_visualization_plugin.hpp"
#include "eidos/utils/atomic_slot.hpp"
#include "eidos/utils/lock_free_pose.hpp"
#include "eidos/utils/types.hpp"

namespace eidos
{

class MapManager;

/// @brief Loads and owns the plugins and their pluginlib ClassLoaders. EidosNode loads them in on_configure().
class PluginRegistry
{
public:
  PluginRegistry() = default;
  PluginRegistry(const PluginRegistry &) = delete;
  PluginRegistry & operator=(const PluginRegistry &) = delete;

  /// @brief Destroys the plugin instances before their ClassLoaders. See clear().
  ~PluginRegistry()
  {
    clear();
  }

  /**
   * @brief Load and initialize the configured factor, relocalization and visualization plugins.
   *
   * Validates the three plugin lists before creating anything: every name must be unique across them and
   * have a '<name>.plugin' that names an available class.
   * @return False if the configuration is invalid or a plugin failed to load or initialize; the reasons are
   *         logged and the registry is then empty.
   */
  bool loadAll(
    rclcpp_lifecycle::LifecycleNode::SharedPtr node,
    tf2_ros::Buffer * tf,
    MapManager * map_manager,
    const LockFreePose * estimator_pose,
    const std::atomic<SlamState> * state,
    const AtomicSlot<gtsam::Values> * estimator_values);

  void activateAll();

  /**
   * @brief Deactivate all plugins, then wait up to callback_wait until no plugin callback is running.
   *
   * rclcpp can neither stop a running callback nor pause a callback group, so a callback that passed its
   * plugin's active check before deactivate() keeps running. If one is still running after the wait, this
   * warns and goes on; clear() waits for it again.
   */
  void deactivateAll();

  /**
   * @brief Release and destroy all plugins, then their ClassLoaders. Deactivate the plugins first.
   *
   * 1. Wait up to callback_wait until no callback runs in the node's MutuallyExclusive groups, except the
   *    default group, which runs the lifecycle transition calling this. Then no cleanup hook releases what
   *    a callback still uses.
   * 2. Call every plugin's cleanup hook, so that no new callback of a plugin starts.
   * 3. Wait again for callbacks that started meanwhile: they are bound to the raw plugin pointer.
   * 4. Destroy the instances, then the loaders, which must outlive them.
   *
   * If a callback is still running after the wait in step 3, instances and loaders are leaked instead of
   * being freed under it.
   */
  void clear();

  /// @brief How long deactivateAll() and each wait of clear() wait for running plugin callbacks.
  void setCallbackWait(std::chrono::milliseconds wait)
  {
    callback_wait_ = wait;
  }

  /// @brief Step scheduler for the factor plugins of later loadAll() calls. Must outlive the plugins.
  void setStepScheduler(StepScheduler * scheduler)
  {
    step_scheduler_ = scheduler;
  }

  /// @brief Names of the factor plugins that declare createsStates().
  std::vector<std::string> stateCreators() const
  {
    std::vector<std::string> names;
    for (const auto & p : factor_plugins) {
      if (p->createsStates()) names.push_back(p->getName());
    }
    return names;
  }

  std::vector<std::shared_ptr<FactorPlugin>> factor_plugins;
  std::vector<std::shared_ptr<RelocalizationPlugin>> reloc_plugins;
  std::vector<std::shared_ptr<VisualizationPlugin>> vis_plugins;

private:
  /// @brief Wait until no callback runs in the node's MutuallyExclusive groups, except the default group.
  /// @return False on timeout.
  bool waitForIdleCallbacks(std::chrono::milliseconds timeout) const;

  /// @brief waitForIdleCallbacks(callback_wait_), logging how long it took.
  /// @param when Completes the log line "Waited N ms for running plugin callbacks ...".
  bool awaitIdleCallbacks(const char * when) const;

  rclcpp::node_interfaces::NodeBaseInterface::WeakPtr node_base_;  ///< Set by loadAll().
  rclcpp::Logger logger_{rclcpp::get_logger("plugin_registry")};
  std::chrono::milliseconds callback_wait_{3000};
  StepScheduler * step_scheduler_ = nullptr;

  // The loaders must outlive the plugin instances.
  std::unique_ptr<pluginlib::ClassLoader<FactorPlugin>> factor_loader_;
  std::unique_ptr<pluginlib::ClassLoader<RelocalizationPlugin>> reloc_loader_;
  std::unique_ptr<pluginlib::ClassLoader<VisualizationPlugin>> vis_loader_;
};

}  // namespace eidos
