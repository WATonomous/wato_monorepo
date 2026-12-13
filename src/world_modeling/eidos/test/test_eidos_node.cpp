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

// EidosNode with fake plugins. The SLAM timer is never spun: the tests run the ticks themselves.

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "eidos/core/eidos_node.hpp"
#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/base_factor_plugin.hpp"
#include "eidos/plugins/base_relocalization_plugin.hpp"

namespace eidos
{

namespace
{

gtsam::Pose3 atX(double x)
{
  return gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0.0, 0.0));
}

/// A localization front end: creates no states, reports matches when the test says so.
class FakeFrontEnd : public FactorPlugin
{
public:
  FakeFrontEnd()
  {
    name_ = "fake";
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {
    deactivated = true;
  }

  void flush() override
  {
    ++flushes;
  }

  StampedFactorResult produceFactor(gtsam::Key key, double /*timestamp*/) override
  {
    StampedFactorResult out;
    if (!keyframe) return out;
    out.timestamp = *keyframe;
    out.values.insert(key, atX(0.0));
    keyframe.reset();
    return out;
  }

  void onOptimizationComplete(const gtsam::Values & /*values*/, bool /*graph_corrected*/) override
  {
    if (after_commit) keyframe = std::exchange(after_commit, std::nullopt);
  }

  bool createsStates() const override
  {
    return true;
  }

  void onTrackingBegin(const TrackingStart & /*start*/) override
  {
    clearMapPose();
  }

  std::optional<std::string> trackingLost() const override
  {
    return lost;
  }

  void match(double x, double stamp)
  {
    setMapPose(atX(x), stamp);
  }

  std::optional<std::string> lost;
  std::optional<double> keyframe;  ///< stamp of a cached keyframe the next produceFactor() delivers
  std::optional<double> after_commit;  ///< the next commit produces this keyframe
  int flushes = 0;
  bool deactivated = false;
};

/// Relocalizes at once; canRelocalize() as the test says.
class FakeRelocalization : public RelocalizationPlugin
{
public:
  FakeRelocalization()
  {
    name_ = "fake_reloc";
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}

  std::optional<RelocalizationResult> tryRelocalize(double /*timestamp*/) override
  {
    ++calls;
    if (!can_relocalize) return std::nullopt;
    return RelocalizationResult{atX(0.0), 0.1, 0, std::nullopt};
  }

  bool canRelocalize() const override
  {
    return can_relocalize;
  }

  bool can_relocalize = true;
  int calls = 0;
};

}  // namespace

class EidosNodeTest : public ::testing::Test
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

  void SetUp() override
  {
    static int count = 0;
    ns_ = "/eidos_node_test_" + std::to_string(getpid()) + "_" + std::to_string(count++);
  }

  /// Configure the node, add the fake plugins and activate it.
  bool start(std::vector<rclcpp::Parameter> overrides = {})
  {
    overrides.emplace_back("topics.pose", ns_ + "/pose");
    overrides.emplace_back("topics.odom", ns_ + "/odometry");
    overrides.emplace_back("topics.status", ns_ + "/status");
    overrides.emplace_back("topics.save_map_service", ns_ + "/save_map");
    overrides.emplace_back("topics.load_map_service", ns_ + "/load_map");
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context_);
    options.parameter_overrides(overrides);
    node_ = std::make_shared<EidosNode>(options);
    if (!configure()) return false;
    listener_ = std::make_shared<rclcpp::Node>("listener", ns_);
    sub_ = listener_->create_subscription<geometry_msgs::msg::PoseStamped>(
      ns_ + "/pose", 50, [](const geometry_msgs::msg::PoseStamped::SharedPtr) {});
    // Wait for both sides: the publisher drops what it sends before it knows the subscription.
    const auto matched = [&] {
      return sub_->get_publisher_count() > 0 && node_->pose_pub_->get_subscription_count() > 0;
    };
    for (int i = 0; i < 500 && !matched(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return node_->activate().label() == "active";
  }

  /// Configure the node and add new fake plugins.
  bool configure()
  {
    if (node_->configure().label() != "inactive") return false;
    // A tf2_ros::TransformListener that is destroyed before its thread spins never returns.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    front_end_ = std::make_shared<FakeFrontEnd>();
    node_->registry_.factor_plugins.push_back(front_end_);
    relocalization_ = std::make_shared<FakeRelocalization>();
    node_->registry_.reloc_plugins.push_back(relocalization_);
    return true;
  }

  /// Call slam/load_map.
  bool loadMap(const std::string & path)
  {
    auto request = std::make_shared<eidos_msgs::srv::LoadMap::Request>();
    auto response = std::make_shared<eidos_msgs::srv::LoadMap::Response>();
    request->filepath = path;
    node_->loadMapCallback(request, response);
    return response->success;
  }

  /// Call slam/save_map.
  bool saveMap(const std::string & path)
  {
    auto request = std::make_shared<eidos_msgs::srv::SaveMap::Request>();
    auto response = std::make_shared<eidos_msgs::srv::SaveMap::Response>();
    request->filepath = path;
    node_->saveMapCallback(request, response);
    return response->success;
  }

  /// x of the first keyframe in the store.
  double firstKeyframeX() const
  {
    const auto poses = node_->map_manager_.getKeyPoses3D();
    return poses->empty() ? std::nan("") : poses->points[0].x;
  }

  void TearDown() override
  {
    if (!node_) return;
    if (context_->is_valid()) {
      if (node_->get_current_state().label() == "active") node_->deactivate();
      if (node_->get_current_state().label() == "inactive") node_->cleanup();
    }
    node_.reset();
    if (context_->is_valid()) context_->shutdown("test over");
  }

  /// Write a map of one keyframe at x to <temp dir>/<pid>_<name>.map.
  static std::string writeMap(const std::string & name, double x)
  {
    const auto path = std::filesystem::temp_directory_path() / (std::to_string(getpid()) + "_" + name + ".map");
    MapManager writer;
    PoseType pose{};
    pose.x = static_cast<float>(x);
    pose.time = 1.0;
    writer.addKeyframe(gtsam::Symbol('x', 0), pose, "test");
    EXPECT_TRUE(writer.saveMap(path.string()));
    return path.string();
  }

  void tick()
  {
    node_->tick();
  }

  /// A periodic step, in which the step thread cannot run; with a plugin's request pending or not.
  void periodicStep(bool requested)
  {
    std::lock_guard<std::mutex> lock(node_->tick_mtx_);
    if (requested) node_->step_scheduler_.request();
    node_->step(true);
  }

  /// Run the node's timers until done() or for @p seconds.
  template <typename Done>
  bool spinUntil(Done done, double seconds)
  {
    rclcpp::ExecutorOptions options;
    options.context = context_;
    rclcpp::executors::SingleThreadedExecutor executor(options);
    executor.add_node(node_->get_node_base_interface());
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (!done() && std::chrono::steady_clock::now() < end) executor.spin_once(std::chrono::milliseconds(10));
    executor.remove_node(node_->get_node_base_interface());
    return done();
  }

  void lastAutosaveTook(double seconds)
  {
    node_->last_autosave_seconds_ = seconds;
  }

  int keyframes() const
  {
    return node_->map_manager_.numKeyframes();
  }

  SlamState state() const
  {
    return node_->state_.load();
  }

  /// slam/pose messages received since the last call.
  std::vector<geometry_msgs::msg::PoseStamped> published()
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::vector<geometry_msgs::msg::PoseStamped> out;
    geometry_msgs::msg::PoseStamped msg;
    rclcpp::MessageInfo info;
    while (sub_->take(msg, info)) out.push_back(msg);
    return out;
  }

  std::string ns_;
  rclcpp::Context::SharedPtr context_;  ///< The node's own, so that a test can shut it down as a signal does.
  std::shared_ptr<EidosNode> node_;
  std::shared_ptr<FakeFrontEnd> front_end_;
  std::shared_ptr<FakeRelocalization> relocalization_;
  rclcpp::Node::SharedPtr listener_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_;
};

// Without states in the graph (localization) slam/pose is the front end's newest match, published once and with
// the scan's stamp. Nothing is published before the first match or while tracking is lost.
TEST_F(EidosNodeTest, LocalizationPosesArePublishedOnceWithTheirScanStamp)
{
  ASSERT_TRUE(start());
  front_end_->match(99.0, 10.0);  // of an earlier session
  for (int i = 0; i < 5; ++i) tick();
  ASSERT_EQ(state(), SlamState::TRACKING);
  EXPECT_TRUE(published().empty()) << "published before the first match";

  front_end_->match(1.0, 1000.25);
  for (int i = 0; i < 3; ++i) tick();
  auto got = published();
  ASSERT_EQ(got.size(), 1u);
  EXPECT_DOUBLE_EQ(rclcpp::Time(got[0].header.stamp).seconds(), 1000.25);
  EXPECT_DOUBLE_EQ(got[0].pose.position.x, 1.0);

  front_end_->match(1.0, 1000.5);  // standing still: a new measurement all the same
  tick();
  front_end_->match(2.0, 1000.75);
  tick();
  tick();
  got = published();
  ASSERT_EQ(got.size(), 2u);
  EXPECT_DOUBLE_EQ(rclcpp::Time(got[0].header.stamp).seconds(), 1000.5);
  EXPECT_DOUBLE_EQ(rclcpp::Time(got[1].header.stamp).seconds(), 1000.75);

  front_end_->lost = "no match";
  front_end_->match(3.0, 1001.0);
  tick();
  EXPECT_TRUE(published().empty()) << "published while tracking is lost";
}

// Tracking lost while no relocalization can run (e.g. no GPS): the node stays in TRACKING, so that the front end can
// match again, and relocalizes once a plugin can.
TEST_F(EidosNodeTest, StaysTrackingWhileNoRelocalizationCanRun)
{
  const std::string map = (std::filesystem::temp_directory_path() / (std::to_string(getpid()) + "_node.map")).string();
  {
    MapManager writer;
    PoseType pose{};
    pose.time = 1.0;
    writer.addKeyframe(gtsam::Symbol('x', 0), pose, "test");
    ASSERT_TRUE(writer.saveMap(map));
  }
  ASSERT_TRUE(start({{"map.load_path", map}, {"tracking_lost_relocalize_after", 0.2}}));
  std::filesystem::remove(map);
  for (int i = 0; i < 3; ++i) tick();
  ASSERT_EQ(state(), SlamState::TRACKING);

  relocalization_->can_relocalize = false;
  front_end_->lost = "no match";
  tick();
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  for (int i = 0; i < 3; ++i) tick();
  EXPECT_EQ(state(), SlamState::TRACKING);

  relocalization_->can_relocalize = true;
  tick();
  EXPECT_EQ(state(), SlamState::RELOCALIZING);
  front_end_->lost.reset();
  tick();
  EXPECT_EQ(state(), SlamState::TRACKING);
  EXPECT_EQ(relocalization_->calls, 2);
}

// A keyframe cached since the last tick reaches the map when the node is shut down from ACTIVE or the process ends
// (Ctrl-C: main() calls haltTicking()), without flush(), which may wait for seconds.
TEST_F(EidosNodeTest, ShutdownFromActiveCommitsWhatThePluginsHold)
{
  for (const bool lifecycle : {true, false}) {
    ASSERT_TRUE(start({{"tick_mode", std::string("wall")}}));
    for (int i = 0; i < 3; ++i) tick();
    ASSERT_EQ(state(), SlamState::TRACKING);
    front_end_->keyframe = 1000.0;
    if (lifecycle) {
      node_->shutdown();
    } else {
      context_->shutdown("SIGINT");  // the last step then publishes into a context that is gone
      node_->haltTicking();
    }
    EXPECT_EQ(keyframes(), 1);
    EXPECT_EQ(front_end_->flushes, 0);
    EXPECT_EQ(front_end_->deactivated, lifecycle);
    TearDown();
    SetUp();
  }
}

// A map loaded with slam/load_map does not outlive a cleanup: the next activation uses the configured map.load_path,
// also an empty one.
TEST_F(EidosNodeTest, ReconfiguringGoesBackToTheConfiguredMap)
{
  const std::string configured = writeMap("configured", 1.0);
  const std::string loaded = writeMap("loaded", 2.0);
  ASSERT_TRUE(start({{"map.load_path", configured}}));
  EXPECT_EQ(firstKeyframeX(), 1.0);
  node_->deactivate();
  ASSERT_TRUE(loadMap(loaded));
  node_->cleanup();
  ASSERT_TRUE(configure());
  ASSERT_EQ(node_->activate().label(), "active");
  EXPECT_EQ(firstKeyframeX(), 1.0) << "still the map of slam/load_map";

  node_->deactivate();
  ASSERT_TRUE(loadMap(loaded));
  ASSERT_EQ(node_->activate().label(), "active");
  EXPECT_EQ(firstKeyframeX(), 2.0) << "without a cleanup the loaded map is used";

  node_->deactivate();
  node_->cleanup();
  node_->set_parameter(rclcpp::Parameter("map.load_path", std::string()));
  ASSERT_TRUE(configure());
  ASSERT_EQ(node_->activate().label(), "active");
  EXPECT_EQ(keyframes(), 0) << "no map is configured";
  std::filesystem::remove(configured);
  std::filesystem::remove(loaded);
}

// After a failed autosave the store holds the only copy of the session: slam/load_map must not replace it.
TEST_F(EidosNodeTest, LoadMapRefusesToReplaceAnUnsavedSession)
{
  const std::string other = writeMap("other", 5.0);
  const std::string saved = writeMap("saved", 0.0);
  ASSERT_TRUE(start({{"map.autosave_path", std::string("/proc/eidos_cannot_write/session.map")}}));
  for (int i = 0; i < 3; ++i) tick();
  ASSERT_EQ(state(), SlamState::TRACKING);
  front_end_->keyframe = 1000.0;
  tick();
  ASSERT_EQ(keyframes(), 1);
  node_->deactivate();

  EXPECT_FALSE(loadMap(other));
  EXPECT_EQ(firstKeyframeX(), 0.0) << "the unsaved session was replaced";

  ASSERT_TRUE(saveMap(saved));
  EXPECT_TRUE(loadMap(other));
  EXPECT_EQ(firstKeyframeX(), 5.0);
  std::filesystem::remove(other);
  std::filesystem::remove(saved);
  std::filesystem::remove(saved + ".bak");
}

// In tick_mode on_data a periodic tick that takes a request before the step thread does also delivers what its commit
// produced.
TEST_F(EidosNodeTest, PeriodicTickServesARequestLikeTheStepThread)
{
  ASSERT_TRUE(start({{"tick_mode", std::string("on_data")}}));
  for (int i = 0; i < 3; ++i) tick();
  ASSERT_EQ(state(), SlamState::TRACKING);
  front_end_->keyframe = 1000.0;
  front_end_->after_commit = 1001.0;
  periodicStep(false);
  EXPECT_EQ(keyframes(), 1) << "an ordinary periodic tick polls once";
  periodicStep(false);
  EXPECT_EQ(keyframes(), 2);

  front_end_->keyframe = 1002.0;
  front_end_->after_commit = 1003.0;
  periodicStep(true);
  EXPECT_EQ(keyframes(), 4);
}

// An active session is saved every map.autosave_period s, but not within 20 times the duration of the last save.
// Deactivation saves whatever is new all the same.
TEST_F(EidosNodeTest, AutosavesPeriodicallyWhileActive)
{
  const auto dir = std::filesystem::temp_directory_path() / (std::to_string(getpid()) + "_periodic");
  std::filesystem::create_directories(dir);
  const std::string file = (dir / "session.map").string();
  const auto savedKeyframes = [&] {
    MapManager reader;
    return reader.loadMap(file) ? reader.numKeyframes() : 0;
  };
  ASSERT_TRUE(start({{"map.autosave_path", file}, {"map.autosave_period", 0.2}}));
  for (int i = 0; i < 3; ++i) tick();
  ASSERT_EQ(state(), SlamState::TRACKING);
  front_end_->keyframe = 1000.0;
  tick();
  EXPECT_TRUE(spinUntil([&] { return std::filesystem::exists(file); }, 5.0)) << "no periodic autosave";
  EXPECT_EQ(savedKeyframes(), 1);

  lastAutosaveTook(10.0);
  front_end_->keyframe = 1001.0;
  tick();
  spinUntil([] { return false; }, 0.7);
  EXPECT_EQ(savedKeyframes(), 1) << "saved again within 20 times the last save's duration";
  node_->deactivate();
  EXPECT_EQ(savedKeyframes(), 2);
  std::filesystem::remove_all(dir);
}

// A timer callback that comes after the deactivation must do nothing, even if the session is still unsaved: a
// configure may be writing the paths it would read.
TEST_F(EidosNodeTest, ALatePeriodicAutosaveDoesNothing)
{
  const auto dir = std::filesystem::temp_directory_path() / (std::to_string(getpid()) + "_late");
  const std::string file = (dir / "session.map").string();
  std::filesystem::create_directories(file + ".tmp/in_the_way");  // the save cannot create its file
  ASSERT_TRUE(start({{"map.autosave_path", file}, {"map.autosave_period", 1000.0}}));
  for (int i = 0; i < 3; ++i) tick();
  front_end_->keyframe = 1000.0;
  tick();
  ASSERT_EQ(keyframes(), 1);
  node_->deactivate();
  std::filesystem::remove_all(file + ".tmp");
  lastAutosaveTook(0.0);

  EXPECT_FALSE(node_->autosave("periodic", 1));
  EXPECT_FALSE(std::filesystem::exists(file));
  EXPECT_TRUE(node_->autosave("exit")) << "the session was unsaved";
  std::filesystem::remove_all(dir);
}

}  // namespace eidos
