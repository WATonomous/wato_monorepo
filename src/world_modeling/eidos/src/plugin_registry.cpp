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

#include "eidos/plugins/plugin_registry.hpp"

#include <chrono>
#include <exception>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "eidos/map/map_manager.hpp"

namespace eidos
{

namespace
{

using Entries = std::vector<std::pair<std::string, std::string>>;  // (name, class type)

std::string join(const std::vector<std::string> & items)
{
  std::string out;
  for (const auto & item : items) out += (out.empty() ? "" : ", ") + item;
  return out;
}

/// Read and validate one plugin list. Clears `ok` and goes on after a problem, so that one configure
/// attempt reports all of them.
template <typename LoaderT>
Entries readEntries(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & list_param,
  LoaderT & loader,
  std::set<std::string> & seen,
  bool & ok)
{
  auto logger = node->get_logger();
  Entries entries;
  std::vector<std::string> names;
  node->get_parameter(list_param, names);

  for (const auto & name : names) {
    if (name.empty()) {
      RCLCPP_ERROR(logger, "%s contains an empty plugin name", list_param.c_str());
      ok = false;
      continue;
    }
    if (!seen.insert(name).second) {
      RCLCPP_ERROR(
        logger,
        "Plugin name '%s' (in %s) is listed more than once; names must be unique across factor_plugins, "
        "relocalization_plugins and visualization_plugins",
        name.c_str(),
        list_param.c_str());
      ok = false;
      continue;
    }

    const std::string type_param = name + ".plugin";
    std::string type;
    try {
      if (!node->has_parameter(type_param)) node->declare_parameter(type_param, std::string{});
      node->get_parameter(type_param, type);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        logger,
        "Plugin '%s' (in %s): cannot read '%s': %s",
        name.c_str(),
        list_param.c_str(),
        type_param.c_str(),
        e.what());
      ok = false;
      continue;
    }
    if (type.empty()) {
      RCLCPP_ERROR(
        logger,
        "Plugin '%s' is listed in %s but '%s' is not set (missing or misspelled config block)",
        name.c_str(),
        list_param.c_str(),
        type_param.c_str());
      ok = false;
      continue;
    }
    if (!loader.isClassAvailable(type)) {
      RCLCPP_ERROR(
        logger,
        "Plugin '%s' (in %s): unknown class '%s'. Available: %s",
        name.c_str(),
        list_param.c_str(),
        type.c_str(),
        join(loader.getDeclaredClasses()).c_str());
      ok = false;
      continue;
    }
    entries.emplace_back(name, type);
  }
  return entries;
}

}  // namespace

bool PluginRegistry::loadAll(
  rclcpp_lifecycle::LifecycleNode::SharedPtr node,
  tf2_ros::Buffer * tf,
  MapManager * map_manager,
  const LockFreePose * estimator_pose,
  const std::atomic<SlamState> * state,
  const AtomicSlot<gtsam::Values> * estimator_values)
{
  auto logger = node->get_logger();
  clear();
  node_base_ = node->get_node_base_interface();
  logger_ = logger;
  try {
    factor_loader_ = std::make_unique<pluginlib::ClassLoader<FactorPlugin>>("eidos", "eidos::FactorPlugin");
    reloc_loader_ =
      std::make_unique<pluginlib::ClassLoader<RelocalizationPlugin>>("eidos", "eidos::RelocalizationPlugin");
    vis_loader_ = std::make_unique<pluginlib::ClassLoader<VisualizationPlugin>>("eidos", "eidos::VisualizationPlugin");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "Cannot create the eidos plugin loaders: %s", e.what());
    clear();
    return false;
  }

  // Validate all three lists before creating any plugin, so that a bad entry leaves no half-initialised
  // plugins with live subscriptions behind.
  bool ok = true;
  std::set<std::string> seen;
  const Entries factor_entries = readEntries(node, "factor_plugins", *factor_loader_, seen, ok);
  const Entries reloc_entries = readEntries(node, "relocalization_plugins", *reloc_loader_, seen, ok);
  const Entries vis_entries = readEntries(node, "visualization_plugins", *vis_loader_, seen, ok);
  if (!ok) {
    clear();
    return false;
  }
  if (factor_entries.empty()) {
    RCLCPP_WARN(logger, "factor_plugins is empty: no plugin will create states, so the node will produce no pose");
  }

  std::string current;
  try {
    for (const auto & [name, type] : factor_entries) {
      current = name;
      auto cb_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      auto plugin = factor_loader_->createSharedInstance(type);
      factor_plugins.push_back(plugin);  // owned before initialize(), so clear() also releases a failed one
      plugin->setStepScheduler(step_scheduler_);
      plugin->initialize(name, node, tf, cb_group, map_manager, estimator_pose, state);
      RCLCPP_INFO(logger, "Loaded factor plugin: %s (%s)", name.c_str(), type.c_str());
    }
    for (const auto & [name, type] : reloc_entries) {
      current = name;
      auto cb_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      auto plugin = reloc_loader_->createSharedInstance(type);
      reloc_plugins.push_back(plugin);
      plugin->initialize(name, node, tf, cb_group, map_manager);
      RCLCPP_INFO(logger, "Loaded relocalization plugin: %s (%s)", name.c_str(), type.c_str());
    }
    for (const auto & [name, type] : vis_entries) {
      current = name;
      auto plugin = vis_loader_->createSharedInstance(type);
      vis_plugins.push_back(plugin);
      plugin->initialize(name, node, tf, map_manager, estimator_values, 1.0);
      RCLCPP_INFO(logger, "Loaded visualization plugin: %s (%s)", name.c_str(), type.c_str());
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "Failed to load plugin '%s': %s", current.c_str(), e.what());
    clear();
    return false;
  }
  return true;
}

void PluginRegistry::clear()
{
  if (!factor_plugins.empty() || !reloc_plugins.empty() || !vis_plugins.empty()) {
    // 1. A callback that passed its plugin's active check before deactivate() may still be running.
    if (!awaitIdleCallbacks("before the plugins' cleanup hooks")) {
      RCLCPP_ERROR(
        logger_,
        "A plugin callback was still running %lld ms before the cleanup hooks; running them anyway (the "
        "plugins must release their subscriptions)",
        static_cast<long long>(callback_wait_.count()));  // NOLINT(runtime/int)
    }

    // 2. Let each plugin release what can still call into it.
    auto run_hook = [this](const std::string & name, auto && hook) {
      try {
        hook();
      } catch (const std::exception & e) {
        RCLCPP_ERROR(logger_, "Plugin '%s' threw in its cleanup hook: %s", name.c_str(), e.what());
      }
    };
    for (auto & p : factor_plugins) run_hook(p->getName(), [&] { p->onCleanup(); });
    for (auto & p : reloc_plugins) run_hook(p->getName(), [&] { p->onCleanup(); });
    for (auto & p : vis_plugins) run_hook(p->getName(), [&] { p->cleanup(); });

    // 3. Callbacks bind the raw plugin pointer: wait for those that started since step 1.
    if (!awaitIdleCallbacks("after the plugins' cleanup hooks")) {
      RCLCPP_ERROR(
        logger_,
        "A callback was still running %lld ms after the plugins were released; leaking the plugin instances "
        "instead of destroying them under it",
        static_cast<long long>(callback_wait_.count()));  // NOLINT(runtime/int)
      // Never freed: the running callback may still use them, and the loaders must outlive them.
      (void)new std::vector<std::shared_ptr<FactorPlugin>>(std::move(factor_plugins));
      (void)new std::vector<std::shared_ptr<RelocalizationPlugin>>(std::move(reloc_plugins));
      (void)new std::vector<std::shared_ptr<VisualizationPlugin>>(std::move(vis_plugins));
      factor_plugins.clear();
      reloc_plugins.clear();
      vis_plugins.clear();
      (void)factor_loader_.release();
      (void)reloc_loader_.release();
      (void)vis_loader_.release();
      return;
    }
  }

  // 4. A loader must not unload a plugin library while instances created from it are alive.
  factor_plugins.clear();
  reloc_plugins.clear();
  vis_plugins.clear();
  factor_loader_.reset();
  reloc_loader_.reset();
  vis_loader_.reset();
}

bool PluginRegistry::awaitIdleCallbacks(const char * when) const
{
  const auto start = std::chrono::steady_clock::now();
  const bool idle = waitForIdleCallbacks(callback_wait_);
  const auto waited =
    std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
  if (idle && waited > 0) {
    RCLCPP_INFO(
      logger_,
      "Waited %lld ms for running plugin callbacks %s",
      static_cast<long long>(waited),  // NOLINT(runtime/int)
      when);
  }
  return idle;
}

bool PluginRegistry::waitForIdleCallbacks(std::chrono::milliseconds timeout) const
{
  auto node_base = node_base_.lock();
  if (!node_base) return true;
  // The default group runs the lifecycle transition calling us.
  const auto default_group = node_base->get_default_callback_group();
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (true) {
    bool busy = false;
    node_base->for_each_callback_group([&](rclcpp::CallbackGroup::SharedPtr group) {
      if (!group || group == default_group) return;
      // The executor clears can_be_taken_from while it runs a callback of a MutuallyExclusive group.
      if (group->type() == rclcpp::CallbackGroupType::MutuallyExclusive && !group->can_be_taken_from().load()) {
        busy = true;
      }
    });
    if (!busy) return true;
    if (std::chrono::steady_clock::now() >= deadline) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

void PluginRegistry::activateAll()
{
  for (auto & p : factor_plugins) p->activate();
  for (auto & p : reloc_plugins) p->activate();
  for (auto & p : vis_plugins) p->activate();
}

void PluginRegistry::deactivateAll()
{
  for (auto & p : factor_plugins) p->deactivate();
  for (auto & p : reloc_plugins) p->deactivate();
  for (auto & p : vis_plugins) p->deactivate();
  if (factor_plugins.empty() && reloc_plugins.empty() && vis_plugins.empty()) return;
  if (!awaitIdleCallbacks("after deactivating the plugins")) {
    RCLCPP_WARN(
      logger_,
      "A plugin callback was still running %lld ms after the plugins were deactivated; cleanup waits for it again",
      static_cast<long long>(callback_wait_.count()));  // NOLINT(runtime/int)
  }
}

}  // namespace eidos
