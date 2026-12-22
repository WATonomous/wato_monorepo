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

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "eidos/core/parameters.hpp"
#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/plugin_registry.hpp"

namespace
{

using Names = std::vector<std::string>;

class PluginRegistryTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr makeNode(
    const Names & factor, const Names & reloc, const Names & vis, const std::vector<rclcpp::Parameter> & overrides = {})
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("plugin_registry_test", options);
    node->declare_parameter("factor_plugins", factor);
    node->declare_parameter("relocalization_plugins", reloc);
    node->declare_parameter("visualization_plugins", vis);
    return node;
  }

  bool load(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
  {
    return registry.loadAll(node, nullptr, &map_manager, &pose, &state, &values);
  }

  eidos::PluginRegistry registry;
  eidos::MapManager map_manager;
  eidos::LockFreePose pose;
  std::atomic<eidos::SlamState> state{eidos::SlamState::INITIALIZING};
  eidos::AtomicSlot<gtsam::Values> values;
};

TEST_F(PluginRegistryTest, MissingPluginTypeFailsForEveryKind)
{
  EXPECT_FALSE(load(makeNode({"liso_factor"}, {}, {})));
  EXPECT_FALSE(load(makeNode({}, {"gps_icp_relocalisation"}, {})));
  EXPECT_FALSE(load(makeNode({}, {}, {"map_vis"})));
  EXPECT_FALSE(load(makeNode({"f"}, {}, {}, {rclcpp::Parameter("f.plugin", "eidos::NoSuchFactor")})));  // unknown class
  EXPECT_TRUE(registry.factor_plugins.empty());
  EXPECT_TRUE(registry.reloc_plugins.empty());
  EXPECT_TRUE(registry.vis_plugins.empty());
}

TEST_F(PluginRegistryTest, RetryOnTheSameNodeDoesNotThrow)
{
  auto node = makeNode({"liso_factor"}, {}, {});
  EXPECT_FALSE(load(node));
  EXPECT_NO_THROW(EXPECT_FALSE(load(node)));  // '<name>.plugin' already declared by the first attempt
}

TEST_F(PluginRegistryTest, DeclareParameterOnceIsIdempotent)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("p.rate", 5.0)});
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("declare_once_test", options);

  EXPECT_DOUBLE_EQ(eidos::declareParameterOnce(node, "p.rate", 1.0), 5.0);  // override wins
  EXPECT_DOUBLE_EQ(eidos::declareParameterOnce(node, "p.rate", 1.0), 5.0);  // second call: no throw
  EXPECT_EQ(eidos::declareParameterOnce(node, "p.topic", "/imu"), "/imu");
  EXPECT_EQ(eidos::declareParameterOnce(node, "p.topic", "/other"), "/imu");
  EXPECT_EQ(eidos::declareParameterOnce(node, "p.count", 3), 3);
  EXPECT_EQ(eidos::declareParameterOnce(node, "p.count", 4), 3);
  EXPECT_EQ(eidos::declareParameterOnce(node, "p.list", std::vector<std::string>{"a", "b"}).size(), 2u);
  EXPECT_TRUE(eidos::declareParameterOnce(node, "p.flag", true));
  EXPECT_TRUE(eidos::declareParameterOnce(node, "p.flag", false));
}

TEST(ClassifyUnusedParameters, UnloadedPluginBlocksApartFromTypos)
{
  const Names unused = {
    "gps_icp_relocalization.plugin",
    "gps_icp_relocalization.gps_topic",
    "gps_icp_relocalization.gicp.max_iterations",
    "liso_factor.max_iteratons",  // typo in a loaded plugin's block
    "slam_rte",  // typo of a node parameter
    "old_plugin.radius",  // block without a .plugin key: obsolete or misspelled
  };
  const auto result = eidos::classifyUnusedParameters(unused, {"liso_factor", "gps_factor"});
  ASSERT_EQ(result.unloaded_blocks.size(), 1u);
  EXPECT_EQ(result.unloaded_blocks.at("gps_icp_relocalization"), 3u);
  EXPECT_EQ(result.unknown, (Names{"liso_factor.max_iteratons", "slam_rte", "old_plugin.radius"}));

  // A loaded plugin's block is never "unloaded", even with an unused .plugin key
  const auto loaded = eidos::classifyUnusedParameters({"liso_factor.plugin", "liso_factor.x"}, {"liso_factor"});
  EXPECT_TRUE(loaded.unloaded_blocks.empty());
  EXPECT_EQ(loaded.unknown.size(), 2u);
}

TEST_F(PluginRegistryTest, DeclareNoiseParameterValidates)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("n.short", std::vector<double>{1.0, 1.0}),
    rclcpp::Parameter("n.zero", std::vector<double>{1.0, 0.0, 1.0}),
  });
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("noise_param_test", options);
  const std::vector<double> def{0.1, 0.2, 0.3};
  EXPECT_EQ(eidos::declareNoiseParameter(node, "n.default", def, "[x, y, z] m^2"), def);
  EXPECT_THROW(eidos::declareNoiseParameter(node, "n.short", def, "[x, y, z] m^2"), std::invalid_argument);
  EXPECT_THROW(eidos::declareNoiseParameter(node, "n.zero", def, "[x, y, z] m^2"), std::invalid_argument);
}

/// Factor plugin that records its cleanup hook and whether it was destroyed while a callback ran.
class CleanupProbe : public eidos::FactorPlugin
{
public:
  CleanupProbe(std::function<bool()> callback_running, std::atomic<int> & cleanups, std::atomic<bool> & freed_early)
  : callback_running_(std::move(callback_running))
  , cleanups_(cleanups)
  , freed_early_(freed_early)
  {
    name_ = "probe";
  }

  ~CleanupProbe() override
  {
    if (callback_running_()) freed_early_ = true;
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}

  void onCleanup() override
  {
    ++cleanups_;
  }

private:
  std::function<bool()> callback_running_;
  std::atomic<int> & cleanups_;
  std::atomic<bool> & freed_early_;
};

/// Factor plugin with a callback that runs once, passes the active check and then blocks until the cleanup
/// hook starts or `hold` has passed. Cleanup hooks that the registry runs without waiting for it therefore
/// always overlap it.
class InFlightProbe : public eidos::FactorPlugin
{
public:
  explicit InFlightProbe(rclcpp_lifecycle::LifecycleNode::SharedPtr node)
  {
    name_ = "in_flight_probe";
    node_ = std::move(node);
  }

  void onInitialize() override
  {}

  void activate() override
  {
    active_ = true;
  }

  void deactivate() override
  {
    active_ = false;
  }

  void onCleanup() override
  {
    if (in_flight_) ++cleanup_overlaps;
    timer_.reset();
    group_.reset();
    released_ = true;  // stands for releasing what the callback uses, e.g. a publisher
    {
      std::lock_guard<std::mutex> lock(mtx_);
      cleanup_started_ = true;
    }
    cv_.notify_all();
  }

  void startBlockingCallback(std::chrono::milliseconds hold)
  {
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_ = node_->create_wall_timer(
      std::chrono::milliseconds(1),
      [this, hold]() {
        if (!active_ || fired_.exchange(true)) return;
        in_flight_ = true;
        entered = true;
        {
          std::unique_lock<std::mutex> lock(mtx_);
          cv_.wait_for(lock, hold, [this]() { return cleanup_started_; });
        }
        if (released_) ++used_after_release;
        in_flight_ = false;
      },
      group_);
  }

  bool inFlight() const
  {
    return in_flight_;
  }

  std::atomic<bool> entered{false};
  std::atomic<int> cleanup_overlaps{0};
  std::atomic<int> used_after_release{0};

private:
  std::atomic<bool> active_{false};
  std::atomic<bool> fired_{false};
  std::atomic<bool> in_flight_{false};
  std::atomic<bool> released_{false};
  std::mutex mtx_;
  std::condition_variable cv_;
  bool cleanup_started_ = false;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::TimerBase::SharedPtr timer_;
};

class PluginLifecycleRaceTest : public PluginRegistryTest
{
protected:
  /// Load an empty registry on a spinning node and add an active InFlightProbe whose callback is running.
  void startProbe(std::chrono::milliseconds hold)
  {
    node_ = makeNode({}, {}, {});
    ASSERT_TRUE(load(node_));
    probe_ = std::make_shared<InFlightProbe>(node_);
    registry.factor_plugins.push_back(probe_);
    probe_->startBlockingCallback(hold);
    probe_->activate();
    executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 3);
    executor_->add_node(node_->get_node_base_interface());
    spinner_ = std::thread([this]() { executor_->spin(); });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!probe_->entered && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(probe_->entered.load());
  }

  void TearDown() override
  {
    registry.setCallbackWait(std::chrono::milliseconds(3000));
    registry.clear();
    if (executor_) executor_->cancel();
    if (spinner_.joinable()) spinner_.join();
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<InFlightProbe> probe_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spinner_;
};

// No cleanup hook may release what a callback that passed its active check before deactivate() still uses.
TEST_F(PluginLifecycleRaceTest, CleanupHooksNeverRunUnderACallbackThatPassedItsActiveCheck)
{
  ASSERT_NO_FATAL_FAILURE(startProbe(std::chrono::milliseconds(1000)));
  probe_->deactivate();  // inactive, but the callback that passed the check still runs
  ASSERT_TRUE(probe_->inFlight());
  // A second plugin, owned only by the registry: its hook must run and it must not be freed under the callback.
  std::atomic<int> cleanups{0};
  std::atomic<bool> freed_early{false};
  registry.factor_plugins.push_back(
    std::make_shared<CleanupProbe>([this]() { return probe_->inFlight(); }, cleanups, freed_early));

  registry.clear();
  EXPECT_EQ(probe_->cleanup_overlaps.load(), 0);
  EXPECT_EQ(probe_->used_after_release.load(), 0);
  EXPECT_FALSE(probe_->inFlight());
  EXPECT_EQ(cleanups.load(), 1);
  EXPECT_FALSE(freed_early.load());
  EXPECT_TRUE(registry.factor_plugins.empty());
}

// Once deactivateAll() returns, no plugin callback is running.
TEST_F(PluginLifecycleRaceTest, NoCallbackIsStillRunningOnceDeactivateAllReturns)
{
  ASSERT_NO_FATAL_FAILURE(startProbe(std::chrono::milliseconds(1000)));

  registry.deactivateAll();
  EXPECT_FALSE(probe_->inFlight());
  registry.clear();
  EXPECT_EQ(probe_->cleanup_overlaps.load(), 0);
  EXPECT_EQ(probe_->used_after_release.load(), 0);
}

TEST_F(PluginLifecycleRaceTest, DeactivateAllGivesUpOnACallbackThatOutlastsTheWait)
{
  registry.setCallbackWait(std::chrono::milliseconds(100));
  ASSERT_NO_FATAL_FAILURE(startProbe(std::chrono::milliseconds(1500)));

  const auto start = std::chrono::steady_clock::now();
  registry.deactivateAll();  // bounded: a stuck callback must not hang the transition
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(1000));
  EXPECT_TRUE(probe_->inFlight());
}

}  // namespace
