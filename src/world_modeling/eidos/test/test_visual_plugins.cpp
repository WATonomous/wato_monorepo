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

// The camera plugins against a fake model service: missing, slow, failing and vanishing services,
// unusable answers, missing cameras, and the normal path of each plugin.

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/slam/BetweenFactor.h>
#include <rcutils/logging.h>
#include <tf2_ros/buffer.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <eidos_msgs/srv/compute_place_descriptors.hpp>
#include <eidos_msgs/srv/estimate_relative_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include "eidos/core/init_sequencer.hpp"
#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/multiview_odometry_factor.hpp"
#include "eidos/plugins/factors/odometry_factor.hpp"
#include "eidos/plugins/factors/visual_loop_closure_factor.hpp"
#include "eidos/plugins/relocalization/visual_relocalization.hpp"

namespace
{

using eidos_msgs::srv::ComputePlaceDescriptors;
using eidos_msgs::srv::EstimateRelativePose;
using namespace std::chrono_literals;  // NOLINT(build/namespaces)

const std::vector<std::string> kCameras{"cam_a", "cam_b"};
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

const gtsam::BetweenFactor<gtsam::Pose3> * asBetween(const gtsam::NonlinearFactor::shared_ptr & factor)
{
  return dynamic_cast<const gtsam::BetweenFactor<gtsam::Pose3> *>(factor.get());
}

bool waitUntil(const std::function<bool()> & done, std::chrono::milliseconds timeout = 3000ms)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (done()) return true;
    std::this_thread::sleep_for(5ms);
  }
  return done();
}

// ---- Captured log output ----
std::mutex log_mtx;
std::vector<std::string> log_lines;

void captureLog(
  const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t, const char * format, va_list * args)
{
  char text[2048];
  va_list copy;
  va_copy(copy, *args);
  std::vsnprintf(text, sizeof(text), format, copy);
  va_end(copy);
  std::lock_guard<std::mutex> lock(log_mtx);
  log_lines.emplace_back(text);
}

bool logged(const std::string & text)
{
  std::lock_guard<std::mutex> lock(log_mtx);
  return std::any_of(
    log_lines.begin(), log_lines.end(), [&](const auto & line) { return line.find(text) != std::string::npos; });
}

/// The model service. Its answer can be changed while it runs.
class FakeModel
{
public:
  explicit FakeModel(bool with_descriptors)
  : node_(std::make_shared<rclcpp::Node>("fake_model"))
  {
    answer.success = true;
    answer.relative_pose.position.x = 5.0;
    answer.relative_pose.orientation.w = 1.0;
    answer.cameras = 2;
    pose_ = node_->create_service<EstimateRelativePose>(
      "/model/pose",
      [this](const std::shared_ptr<rmw_request_id_t> id, const std::shared_ptr<EstimateRelativePose::Request> request) {
        ++requests;
        if (silent) return;  // never answers
        const double a = rclcpp::Time(request->images_a.at(0).header.stamp).seconds();
        const double b = rclcpp::Time(request->images_b.at(0).header.stamp).seconds();
        EstimateRelativePose::Response response;
        {
          std::lock_guard<std::mutex> lock(mutex);
          response = answer;
          asked.emplace_back(a, b);
        }
        if (speed > 0.0) {
          // The vehicle drives at `speed`; the model cannot match images more than `range` apart.
          response.relative_pose.position.x = speed * (b - a);
          if (speed * (b - a) > range) response.cameras = 1;
        }
        if (b - a > longest) response.cameras = 1;
        if (alternate && requests % 2 == 0) response.relative_pose.position.x *= -1.0;
        if (latency > 0.0) std::this_thread::sleep_for(std::chrono::duration<double>(latency));
        pose_->send_response(*id, response);
      });
    if (with_descriptors) {
      descriptors_ = node_->create_service<ComputePlaceDescriptors>(
        "/model/descriptors",
        [](
          const std::shared_ptr<ComputePlaceDescriptors::Request> request,
          std::shared_ptr<ComputePlaceDescriptors::Response> response) {
          response->success = true;
          response->dim = 2;
          for (std::size_t i = 0; i < request->images.size(); ++i) {
            response->descriptors.push_back(1.0f);
            response->descriptors.push_back(0.0f);
          }
        });
    }
  }

  void set(const std::function<void(EstimateRelativePose::Response &)> & change)
  {
    std::lock_guard<std::mutex> lock(mutex);
    change(answer);
  }

  rclcpp::Node::SharedPtr node_;
  std::atomic<bool> silent{false};
  std::atomic<int> requests{0};
  std::atomic<double> longest{1e9};  ///< s, longer looks do not match
  std::atomic<bool> alternate{false};  ///< every second motion points backwards
  std::atomic<double> speed{0.0};  ///< m/s; 0: always the same `answer`
  std::atomic<double> range{1e9};  ///< m
  std::atomic<double> latency{0.0};  ///< s
  std::vector<std::pair<double, double>> asked;  ///< image times of every answered request (guarded by mutex)
  std::mutex mutex;
  EstimateRelativePose::Response answer;

private:
  rclcpp::Service<EstimateRelativePose>::SharedPtr pose_;
  rclcpp::Service<ComputePlaceDescriptors>::SharedPtr descriptors_;
};

class VisualPlugins : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::lock_guard<std::mutex> lock(log_mtx);
    log_lines.clear();
  }

  void TearDown() override
  {
    stopImages();
    if (spinner_.joinable()) {
      // A cancel before the thread spins is lost, and the join would wait for ever
      while (!executor_.is_spinning()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
      executor_.cancel();
      spinner_.join();
    }
  }

  /// Node with the shared camera parameters of plugin `name` and extra ones on top.
  void makeNode(const std::string & name, std::vector<rclcpp::Parameter> extra)
  {
    std::vector<rclcpp::Parameter> params{
      {name + ".cameras", kCameras},
      {name + ".image_topic", std::string("/{camera}/image")},
      {name + ".pose_service", std::string("/model/pose")},
      {name + ".descriptor_service", std::string("/model/descriptors")},
      {name + ".service_timeout", 5.0}};
    params.insert(params.end(), extra.begin(), extra.end());
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "visual_plugins_test", rclcpp::NodeOptions().parameter_overrides(params));
    node_->declare_parameter("frames.base_link", "base_link");
    node_->declare_parameter("frames.map", "map");
    tf_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    camera_node_ = std::make_shared<rclcpp::Node>("fake_cameras");
    for (const auto & camera : kCameras) {
      image_pubs_.push_back(camera_node_->create_publisher<sensor_msgs::msg::CompressedImage>(
        "/" + camera + "/image", rclcpp::SensorDataQoS()));
    }
    executor_.add_node(node_->get_node_base_interface());
    spinner_ = std::thread([this] { executor_.spin(); });
  }

  template <typename Plugin>
  std::unique_ptr<Plugin> makeFactor(const std::string & name, std::vector<rclcpp::Parameter> extra)
  {
    makeNode(name, std::move(extra));
    auto plugin = std::make_unique<Plugin>();
    plugin->initialize(name, node_, tf_.get(), group_, &map_, &pose_, &state_);
    return plugin;
  }

  void startModel(bool with_descriptors = false)
  {
    model_ = std::make_unique<FakeModel>(with_descriptors);
    executor_.add_node(model_->node_);
  }

  void stopModel()
  {
    executor_.remove_node(model_->node_);
    model_.reset();
  }

  void publishImage(std::size_t camera, double stamp)
  {
    sensor_msgs::msg::CompressedImage msg;
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(stamp * 1e9));
    msg.header.frame_id = kCameras[camera];
    msg.format = "jpeg";
    msg.data = {0xff, 0xd8, 0xff, 0xd9};
    image_pubs_[camera]->publish(msg);
  }

  /// 20 Hz images of the first `cameras` cameras from data time 100 s on.
  void startImages(std::size_t cameras = 2)
  {
    imaging_ = true;
    image_thread_ = std::thread([this, cameras] {
      while (imaging_) {
        for (std::size_t i = 0; i < cameras; ++i) publishImage(i, now_);
        now_ = now_ + 0.05;
        std::this_thread::sleep_for(50ms);
      }
    });
  }

  void stopImages()
  {
    imaging_ = false;
    if (image_thread_.joinable()) image_thread_.join();
  }

  /// Call produceFactor as the SLAM loop does until it creates a state.
  std::optional<eidos::StampedFactorResult> nextState(
    eidos::FactorPlugin & plugin, gtsam::Key key, std::chrono::milliseconds timeout = 3000ms)
  {
    std::optional<eidos::StampedFactorResult> out;
    waitUntil(
      [&] {
        auto result = plugin.produceFactor(key, now_);
        if (result.timestamp) out = std::move(result);
        return out.has_value();
      },
      timeout);
    return out;
  }

  void addKeyframe(uint64_t index, double x, double stamp)
  {
    eidos::PoseType p{};
    p.x = static_cast<float>(x);
    p.time = stamp;
    map_.addKeyframe(gtsam::Symbol('x', index), p, "test");
  }

  static bool finite(const eidos::StampedFactorResult & result)
  {
    for (const auto & factor : result.factors) {
      const auto * between = asBetween(factor);
      if (between && !between->measured().matrix().allFinite()) return false;
    }
    return true;
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  rclcpp::Node::SharedPtr camera_node_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  rclcpp::CallbackGroup::SharedPtr group_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr> image_pubs_;
  eidos::MapManager map_;
  eidos::LockFreePose pose_;
  std::atomic<eidos::SlamState> state_{eidos::SlamState::TRACKING};
  std::unique_ptr<FakeModel> model_;
  std::atomic<double> now_{100.0};
  std::atomic<bool> imaging_{false};
  std::thread image_thread_;
  rclcpp::executors::MultiThreadedExecutor executor_{rclcpp::ExecutorOptions(), 4};
  std::thread spinner_;
};

gtsam::Key x(uint64_t i)
{
  return gtsam::Symbol('x', i);
}

std::vector<rclcpp::Parameter> multiviewParams(std::vector<rclcpp::Parameter> extra = {})
{
  std::vector<rclcpp::Parameter> params{
    {"mv.gps_topic", std::string("")},
    {"mv.keyframe_max_interval", 0.3},
    {"mv.min_cameras", 2},
    {"mv.cloud.enabled", false}};
  params.insert(params.end(), extra.begin(), extra.end());
  return params;
}

// ==========================================================================
// MultiViewOdometryFactor
// ==========================================================================

TEST_F(VisualPlugins, MultiviewCreateIsReadyOnlyWithServiceAndEveryCamera)
{
  auto plugin = makeFactor<eidos::MultiViewOdometryFactor>("mv", multiviewParams());
  plugin->activate();
  EXPECT_FALSE(plugin->isReady());
  startModel();
  startImages(1);
  std::this_thread::sleep_for(500ms);
  EXPECT_FALSE(plugin->isReady());  // cam_b is missing
  stopImages();
  startImages(2);
  EXPECT_TRUE(waitUntil([&] { return plugin->isReady(); }));
  plugin->deactivate();
}

TEST_F(VisualPlugins, MultiviewLatchNeverHoldsTrackingBack)
{
  auto plugin = makeFactor<eidos::MultiViewOdometryFactor>("mv", multiviewParams({{"mv.mode", std::string("latch")}}));
  plugin->activate();
  EXPECT_TRUE(plugin->isReady());
  plugin->deactivate();
}

struct LatchSetup
{
  std::string name;
  std::string mode;
  bool bias, gnss, add_factors;
  std::string warning;  // empty: none
};

class LatchWarning : public VisualPlugins, public ::testing::WithParamInterface<LatchSetup>
{};

TEST_P(LatchWarning, WhenNothingCorrectsTheCamerasHeading)
{
  const auto & setup = GetParam();
  std::vector<std::string> plugins{"liso", "mv"};
  if (setup.gnss) plugins.emplace_back("position");  // recognised by its type, not by its name
  auto plugin = makeFactor<eidos::MultiViewOdometryFactor>(
    "mv",
    multiviewParams({{"mv.mode", setup.mode}, {"mv.bias.enabled", setup.bias}, {"mv.add_factors", setup.add_factors}}));
  // As PluginRegistry does
  node_->declare_parameter("factor_plugins", plugins);
  node_->declare_parameter("liso.plugin", "eidos::LisoFactor");
  node_->declare_parameter("mv.plugin", "eidos::MultiViewOdometryFactor");
  if (setup.gnss) node_->declare_parameter("position.plugin", "eidos::GpsFactor");
  EXPECT_FALSE(logged("heading error is in one direction"));
  plugin->activate();
  EXPECT_EQ(logged("heading error is in one direction"), !setup.warning.empty());
  EXPECT_TRUE(logged(setup.warning));
  plugin->deactivate();
}

INSTANTIATE_TEST_SUITE_P(
  Multiview,
  LatchWarning,
  ::testing::Values(
    LatchSetup{"NoBiasNoGnss", "latch", false, false, true, "with bias.enabled false and no GpsFactor loaded:"},
    LatchSetup{"NoBias", "latch", false, true, true, "with bias.enabled false:"},
    LatchSetup{"NoGnss", "latch", true, false, true, "with no GpsFactor loaded:"},
    LatchSetup{"BiasAndGnss", "latch", true, true, true, ""},
    LatchSetup{"Shadow", "latch", false, false, false, ""},
    LatchSetup{"CreateMode", "create", false, false, true, ""}),
  [](const auto & info) { return info.param.name; });

TEST_F(VisualPlugins, MultiviewCreatesMeasuredStates)
{
  auto plugin = makeFactor<eidos::MultiViewOdometryFactor>("mv", multiviewParams());
  startModel();
  plugin->activate();
  startImages();
  plugin->onTrackingBegin(gtsam::Pose3());
  const auto first = nextState(*plugin, x(0));
  ASSERT_TRUE(first);
  EXPECT_TRUE(first->factors.empty());
  const auto second = nextState(*plugin, x(1));
  ASSERT_TRUE(second);
  ASSERT_EQ(second->factors.size(), 1u);
  const auto * between = asBetween(second->factors[0]);
  ASSERT_NE(between, nullptr);
  EXPECT_EQ(between->key1(), x(0));
  EXPECT_EQ(between->key2(), x(1));
  EXPECT_DOUBLE_EQ(between->measured().x(), 5.0);
  EXPECT_NEAR(*second->timestamp - *first->timestamp, 0.3, 0.06);
  plugin->deactivate();
}

TEST_F(VisualPlugins, MultiviewRejectsAnswersThatAreNotFinite)
{
  auto plugin =
    makeFactor<eidos::MultiViewOdometryFactor>("mv", multiviewParams({{"mv.create_without_measurement", true}}));
  startModel();
  model_->set([](auto & r) { r.relative_pose.position.x = kNaN; });
  plugin->activate();
  startImages();
  plugin->onTrackingBegin(gtsam::Pose3());
  ASSERT_TRUE(nextState(*plugin, x(0)));
  const auto position = nextState(*plugin, x(1));
  ASSERT_TRUE(position);
  EXPECT_TRUE(position->factors.empty());

  model_->set([](auto & r) {
    r.relative_pose.position.x = 5.0;
    r.relative_pose.orientation.w = 0.0;  // no rotation at all
  });
  const auto rotation = nextState(*plugin, x(2));
  ASSERT_TRUE(rotation);
  EXPECT_TRUE(finite(*rotation));

  model_->set([](auto & r) {
    r.relative_pose.orientation.w = 1.0;
    r.trans_spread = kNaN;  // passes any "spread > limit" check
  });
  ASSERT_TRUE(nextState(*plugin, x(3)));  // may have been measured before the change
  const auto spread = nextState(*plugin, x(4));
  ASSERT_TRUE(spread);
  EXPECT_TRUE(spread->factors.empty());
  plugin->deactivate();
}

TEST_F(VisualPlugins, MultiviewKeepsCreatingStatesWithoutTheServiceWhenAllowed)
{
  auto plugin =
    makeFactor<eidos::MultiViewOdometryFactor>("mv", multiviewParams({{"mv.create_without_measurement", true}}));
  startModel();
  plugin->activate();
  startImages();
  plugin->onTrackingBegin(gtsam::Pose3());
  ASSERT_TRUE(nextState(*plugin, x(0)));
  ASSERT_TRUE(nextState(*plugin, x(1)));
  stopModel();
  uint64_t key = 2;
  for (; key < 9; ++key) ASSERT_TRUE(nextState(*plugin, x(key), 4000ms)) << "no state " << key;

  // Measured again once the service is back, from the keyframe right before
  startModel();
  bool measured = false;
  for (; key < 30 && !measured; ++key) {
    const auto state = nextState(*plugin, x(key));
    ASSERT_TRUE(state);
    measured = !state->factors.empty();
  }
  EXPECT_TRUE(measured);
  plugin->deactivate();
}

TEST_F(VisualPlugins, MultiviewMakesNoUnconstrainedStatesWithoutTheService)
{
  auto plugin = makeFactor<eidos::MultiViewOdometryFactor>("mv", multiviewParams());
  startModel();
  plugin->activate();
  startImages();
  plugin->onTrackingBegin(gtsam::Pose3());
  ASSERT_TRUE(nextState(*plugin, x(0)));
  stopModel();
  while (nextState(*plugin, x(1), 1500ms)) {
  }
  EXPECT_FALSE(nextState(*plugin, x(2), 1000ms));
  plugin->deactivate();
}

TEST_F(VisualPlugins, MultiviewDeactivatesWhileTheServiceIsSilent)
{
  auto plugin = makeFactor<eidos::MultiViewOdometryFactor>("mv", multiviewParams());
  startModel();
  model_->silent = true;
  plugin->activate();
  startImages();
  plugin->onTrackingBegin(gtsam::Pose3());
  ASSERT_TRUE(waitUntil([&] { return model_->requests > 0; }));
  const auto start = std::chrono::steady_clock::now();
  plugin->deactivate();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s);  // service_timeout is 5 s

  // and works again after the next activation
  model_->silent = false;
  plugin->activate();
  plugin->onTrackingBegin(gtsam::Pose3());
  ASSERT_TRUE(nextState(*plugin, x(0)));
  const auto second = nextState(*plugin, x(1));
  ASSERT_TRUE(second);
  EXPECT_EQ(second->factors.size(), 1u);
  plugin->deactivate();
}

TEST_F(VisualPlugins, MultiviewGivesUpEarlyWhenTheServiceDies)
{
  auto plugin = makeFactor<eidos::MultiViewOdometryFactor>(
    "mv", multiviewParams({{"mv.create_without_measurement", true}, {"mv.service_timeout", 30.0}}));
  startModel();
  model_->silent = true;
  plugin->activate();
  startImages();
  plugin->onTrackingBegin(gtsam::Pose3());
  ASSERT_TRUE(nextState(*plugin, x(0)));
  ASSERT_TRUE(waitUntil([&] { return model_->requests > 0; }));
  stopModel();
  EXPECT_TRUE(nextState(*plugin, x(1), 5000ms));  // not after 30 s
  plugin->deactivate();
}

// ---- Start-up without the camera's service ----

/// Stands for LISO: ready at once, creates its own states.
class OtherCreator : public eidos::FactorPlugin
{
public:
  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}
};

/// The node's start-up with a prepared plugin list, stepped as the SLAM loop does.
class StartUp : public VisualPlugins
{
protected:
  void start(std::vector<rclcpp::Parameter> extra, bool with_other_creator, double ready_timeout = 1.0)
  {
    extra.emplace_back("mv.ready_timeout", ready_timeout);
    plugin_ = makeFactor<eidos::MultiViewOdometryFactor>("mv", multiviewParams(std::move(extra)));
    if (with_other_creator) registry_.factor_plugins.push_back(std::make_shared<OtherCreator>());
    registry_.factor_plugins.push_back(std::shared_ptr<eidos::FactorPlugin>(plugin_.get(), [](auto *) {}));
    sequencer_.configure(node_->get_logger(), &state_, &registry_, &map_, 30.0, [this](const gtsam::Pose3 & pose) {
      state_ = eidos::SlamState::TRACKING;
      plugin_->onTrackingBegin(pose);
    });
    sequencer_.reset();
    plugin_->activate();
    activated_ = std::chrono::steady_clock::now();
  }

  bool tracks(std::chrono::milliseconds timeout)
  {
    return waitUntil([this] { return sequencer_.step(now_); }, timeout);
  }

  double sinceActivation() const
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - activated_).count();
  }

  void TearDown() override
  {
    if (plugin_) plugin_->deactivate();
    VisualPlugins::TearDown();
  }

  std::unique_ptr<eidos::MultiViewOdometryFactor> plugin_;
  eidos::PluginRegistry registry_;
  eidos::InitSequencer sequencer_;
  std::chrono::steady_clock::time_point activated_;
};

TEST_F(StartUp, AnotherCreatorStartsAfterTheLimitWithoutTheService)
{
  start({}, true);
  startImages();
  ASSERT_TRUE(tracks(3000ms));
  EXPECT_GT(sinceActivation(), 0.9);
  EXPECT_LT(sinceActivation(), 2.0);
  EXPECT_TRUE(logged("not waiting any longer"));
  EXPECT_TRUE(logged("/model/pose"));
  EXPECT_FALSE(nextState(*plugin_, x(0), 500ms));

  // The service comes up after the limit: the camera joins
  startModel();
  const auto first = nextState(*plugin_, x(1));
  ASSERT_TRUE(first);
  EXPECT_TRUE(first->factors.empty());
  const auto second = nextState(*plugin_, x(2));
  ASSERT_TRUE(second);
  EXPECT_EQ(second->factors.size(), 1u);
}

TEST_F(StartUp, AServiceThatComesUpBeforeTheLimitIsWaitedFor)
{
  start({}, true, 20.0);
  startImages();
  EXPECT_FALSE(tracks(700ms));
  startModel();
  ASSERT_TRUE(tracks(3000ms));
  EXPECT_FALSE(logged("not waiting any longer"));
  ASSERT_TRUE(nextState(*plugin_, x(0)));
  const auto second = nextState(*plugin_, x(1));
  ASSERT_TRUE(second);
  EXPECT_EQ(second->factors.size(), 1u);
}

TEST_F(StartUp, ADeadCameraDoesNotBlockTheStartEither)
{
  start({}, true);
  startModel();
  startImages(1);
  ASSERT_TRUE(tracks(3000ms));
  EXPECT_TRUE(logged("not waiting any longer"));
}

TEST_F(StartUp, AServiceThatDiesAfterTheLimitDoesNotBlockTheStart)
{
  start({}, true);
  startModel();
  startImages();
  ASSERT_TRUE(waitUntil([this] { return plugin_->isReady(); }));
  std::this_thread::sleep_for(1300ms);  // e.g. LISO still warms up
  stopModel();
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(tracks(2000ms));
}

TEST_F(StartUp, TheLimitDoesNotRunBeforeTheClockDoes)
{
  start({{"use_sim_time", true}}, true, 0.3);  // a replay whose bag is not playing yet
  EXPECT_FALSE(tracks(1000ms));
}

/// Whether or not states may go without a measurement, e.g. next to ImuFactor
class StartUpAlone : public StartUp, public ::testing::WithParamInterface<bool>
{};

TEST_P(StartUpAlone, NoStatesUntilTheServiceIsUp)
{
  start({{"mv.create_without_measurement", GetParam()}}, false);
  startImages();
  ASSERT_TRUE(tracks(3000ms));
  EXPECT_FALSE(nextState(*plugin_, x(0), 1000ms));
  startModel();
  ASSERT_TRUE(nextState(*plugin_, x(0)));
  const auto second = nextState(*plugin_, x(1));
  ASSERT_TRUE(second);
  EXPECT_EQ(second->factors.size(), 1u);
}

INSTANTIATE_TEST_SUITE_P(Camera, StartUpAlone, ::testing::Bool(), [](const auto & info) {
  return info.param ? "WithoutMeasurement" : "MeasuredOnly";
});

TEST_F(StartUp, NoFirstStateAtAnOldPoseInASavedMap)
{
  // A camera-only graph, relocalized while the service is down. When it comes up the vehicle is
  // no longer where the pose says.
  const auto path = std::filesystem::temp_directory_path() / ("start_up_" + std::to_string(::getpid()) + ".map");
  std::filesystem::remove(path);
  {
    eidos::MapManager map;
    eidos::PoseType p{};
    p.time = 10.0;
    map.addKeyframe(x(0), p, "test");
    ASSERT_TRUE(map.saveMap(path.string()));
  }
  ASSERT_TRUE(map_.loadMap(path.string()));
  std::filesystem::remove(path);
  start({}, false, 0.0);
  state_ = eidos::SlamState::TRACKING;
  startImages();
  plugin_->onTrackingBegin(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(50.0, 0.0, 0.0)));
  std::this_thread::sleep_for(1500ms);
  startModel();
  EXPECT_FALSE(nextState(*plugin_, x(0), 1500ms));
  EXPECT_TRUE(logged("start pose is"));

  // With another plugin's states in the graph the vehicle's pose is known: the camera joins
  plugin_->latchFactor(x(0), now_);
  EXPECT_TRUE(nextState(*plugin_, x(1)));
}

TEST_F(VisualPlugins, NamesTheCameraThatSendsNothing)
{
  auto plugin = makeFactor<eidos::MultiViewOdometryFactor>("mv", multiviewParams());
  startModel();
  plugin->activate();
  startImages(1);
  EXPECT_TRUE(waitUntil([] { return logged("no images from cam_b"); }, 12000ms));
  EXPECT_FALSE(logged("no images from cam_a"));
  plugin->deactivate();
}

TEST_F(VisualPlugins, SaysThatTheServiceReturnsNoDensePoints)
{
  auto plugin = makeFactor<eidos::MultiViewOdometryFactor>("mv", multiviewParams({{"mv.cloud.enabled", true}}));
  startModel();
  plugin->activate();
  startImages();
  plugin->onTrackingBegin(gtsam::Pose3());
  ASSERT_TRUE(nextState(*plugin, x(0)));
  ASSERT_TRUE(nextState(*plugin, x(1)));
  EXPECT_TRUE(logged("cloud.enabled"));
  plugin->deactivate();
}

TEST_F(VisualPlugins, MultiviewLatchMeasuresOtherPluginsStates)
{
  auto plugin = makeFactor<eidos::MultiViewOdometryFactor>("mv", multiviewParams({{"mv.mode", std::string("latch")}}));
  startModel();
  plugin->activate();
  startImages();
  plugin->onTrackingBegin(gtsam::Pose3());
  ASSERT_TRUE(waitUntil([&] { return now_ > 101.0; }));
  std::vector<gtsam::NonlinearFactor::shared_ptr> factors;
  for (uint64_t i = 0; i < 4; ++i) {
    const double stamp = now_;
    addKeyframe(i, 5.0 * static_cast<double>(i), stamp);
    const auto result = plugin->latchFactor(x(i), stamp);
    factors.insert(factors.end(), result.factors.begin(), result.factors.end());
    std::this_thread::sleep_for(400ms);
  }
  ASSERT_GE(factors.size(), 2u);
  const auto * between = asBetween(factors[0]);
  ASSERT_NE(between, nullptr);
  EXPECT_EQ(between->key1(), x(0));
  EXPECT_EQ(between->key2(), x(1));
  plugin->deactivate();
}

TEST_F(VisualPlugins, CameraTriggerTimesKeyframesByTheMeasuredSpeed)
{
  for (const std::string trigger : {"gps", "camera"}) {
    SCOPED_TRACE(trigger);
    auto plugin = makeFactor<eidos::MultiViewOdometryFactor>(
      "mv",
      multiviewParams(
        {{"mv.keyframe_trigger", trigger}, {"mv.keyframe_max_interval", 1.0}, {"mv.keyframe_distance", 5.0}}));
    startModel();
    model_->set([](auto & r) { r.relative_pose.position.x = 20.0; });  // in the first 1 s: 5 m take 0.25 s
    plugin->activate();
    startImages();
    plugin->onTrackingBegin(gtsam::Pose3());
    std::vector<double> stamps;
    for (uint64_t i = 0; i < 3; ++i) {
      const auto state = nextState(*plugin, x(i), 5000ms);
      ASSERT_TRUE(state);
      stamps.push_back(*state->timestamp);
    }
    EXPECT_NEAR(stamps[1] - stamps[0], 1.0, 0.06);
    EXPECT_NEAR(stamps[2] - stamps[1], trigger == "camera" ? 0.25 : 1.0, 0.06);
    plugin->deactivate();
    plugin.reset();
    TearDown();
    executor_.remove_node(model_->node_);
    executor_.remove_node(node_->get_node_base_interface());
    model_.reset();
    image_pubs_.clear();
  }
}

TEST_F(VisualPlugins, CameraTriggerTakesOverWithoutGpsWhenNobodyMakesStates)
{
  auto plugin = makeFactor<eidos::MultiViewOdometryFactor>(
    "mv",
    multiviewParams(
      {{"mv.mode", std::string("latch")},
       {"mv.keyframe_trigger", std::string("camera")},
       {"mv.fallback_distance", 10.0}}));
  startModel();
  model_->set([](auto & r) { r.relative_pose.position.x = 6.0; });  // not far enough yet
  plugin->activate();
  startImages();
  plugin->onTrackingBegin(gtsam::Pose3());
  ASSERT_TRUE(waitUntil([&] { return now_ > 101.0; }));
  const double stamp = now_;
  addKeyframe(0, 0.0, stamp);
  plugin->latchFactor(x(0), stamp);
  EXPECT_FALSE(nextState(*plugin, x(1), 1500ms));
  EXPECT_GT(model_->requests, 1);
  model_->set([](auto & r) { r.relative_pose.position.x = 12.0; });
  const auto own = nextState(*plugin, x(1));
  ASSERT_TRUE(own);
  ASSERT_EQ(own->factors.size(), 1u);
  EXPECT_EQ(asBetween(own->factors[0])->key1(), x(0));
  plugin->deactivate();
}

TEST_F(VisualPlugins, OwnKeyframesInLatchModeNeedStatesWithoutADelay)
{
  makeNode(
    "mv",
    multiviewParams({{"mv.mode", std::string("latch")}, {"mv.fallback_distance", 10.0}, {"state_reorder_delay", 0.5}}));
  node_->declare_parameter("state_reorder_delay", 0.0);
  eidos::MultiViewOdometryFactor plugin;
  EXPECT_THROW(plugin.initialize("mv", node_, tf_.get(), group_, &map_, &pose_, &state_), std::invalid_argument);
}

TEST_F(VisualPlugins, LatchModeWithoutOwnKeyframesMayHaveADelay)
{
  makeNode(
    "mv",
    multiviewParams({{"mv.mode", std::string("latch")}, {"mv.fallback_distance", 0.0}, {"state_reorder_delay", 0.5}}));
  node_->declare_parameter("state_reorder_delay", 0.0);
  eidos::MultiViewOdometryFactor plugin;
  EXPECT_NO_THROW(plugin.initialize("mv", node_, tf_.get(), group_, &map_, &pose_, &state_));
}

// ---- Behind the images, and a new start of the chain ----

/// The SLAM loop in small, for a vehicle at constant speed with GPS and, while `lidar`, another plugin's states.
class Drive : public VisualPlugins
{
protected:
  struct State
  {
    gtsam::Key key;
    double stamp;
    double made;  ///< data time it was made at
    bool own;
    std::vector<gtsam::NonlinearFactor::shared_ptr> factors;  ///< it came with
  };

  void start(const std::string & mode, double speed, std::vector<rclcpp::Parameter> extra = {})
  {
    extra.insert(
      extra.begin(),
      {{"mv.mode", mode},
       {"mv.gps_topic", std::string("/fix")},
       {"mv.keyframe_max_interval", 0.3},
       {"mv.buffer_duration", 4.0}});
    plugin_ = makeFactor<eidos::MultiViewOdometryFactor>("mv", multiviewParams(extra));
    fix_pub_ = camera_node_->create_publisher<sensor_msgs::msg::NavSatFix>("/fix", rclcpp::SensorDataQoS());
    speed_ = speed;
    startServer();
    plugin_->activate();
    startImages();
    ASSERT_TRUE(waitUntil([&] { return now_ > 100.5 && plugin_->isReady(); }));
    plugin_->onTrackingBegin(gtsam::Pose3());
    next_other_ = now_;
  }

  void startServer()
  {
    model_ = std::make_unique<FakeModel>(false);
    model_->speed = speed_;
    model_->range = range_;
    executor_.add_node(model_->node_);
  }

  /// `seconds` of driving; another plugin makes a state every 0.25 s while `lidar`.
  void drive(double seconds, bool lidar)
  {
    const double end = now_ + seconds;
    if (lidar) next_other_ = std::max(next_other_, now_.load());
    while (now_ < end) {
      const double t = now_;
      sensor_msgs::msg::NavSatFix fix;
      fix.header.stamp = rclcpp::Time(static_cast<int64_t>(t * 1e9));
      fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
      fix.latitude = 43.0 + speed_ * (t - 100.0) / 111000.0;
      fix.longitude = -80.5;
      fix_pub_->publish(fix);
      const auto key = x(states_.size());
      auto result = plugin_->produceFactor(key, t);
      if (result.timestamp) {
        add({key, *result.timestamp, t, true, result.factors});
      } else if (lidar && t >= next_other_) {
        add({key, t, t, false, {}});
        next_other_ += other_period_;
      }
      std::this_thread::sleep_for(20ms);
    }
  }

  void add(State state)
  {
    addKeyframe(states_.size(), speed_ * (state.stamp - 100.0), state.stamp);
    states_.push_back(std::move(state));
    const auto latched = plugin_->latchFactor(states_.back().key, states_.back().stamp);
    late_factors_.insert(late_factors_.end(), latched.factors.begin(), latched.factors.end());
  }

  std::vector<State> own(double from) const
  {
    std::vector<State> out;
    std::copy_if(states_.begin(), states_.end(), std::back_inserter(out), [&](const State & s) {
      return s.own && s.made >= from;
    });
    return out;
  }

  /// Every state of the plugin but the first of all must be linked to an earlier state: nothing else holds it.
  void expectAllHeld() const
  {
    for (const auto & s : states_) {
      if (!s.own || s.key == x(0)) continue;
      const bool held = std::any_of(s.factors.begin(), s.factors.end(), [&](const auto & f) {
        const auto * between = asBetween(f);
        return between && between->key2() == s.key && between->key1() < s.key;
      });
      EXPECT_TRUE(held) << gtsam::DefaultKeyFormatter(s.key);
    }
  }

  /// Translation sigma of the link a state came with.
  static double linkSigma(const State & s)
  {
    for (const auto & f : s.factors) {
      const auto * between = asBetween(f);
      if (between && between->key2() == s.key) {
        gtsam::SharedNoiseModel noise = between->noiseModel();
        if (auto robust = boost::dynamic_pointer_cast<gtsam::noiseModel::Robust>(noise)) noise = robust->noise();
        return boost::dynamic_pointer_cast<gtsam::noiseModel::Diagonal>(noise)->sigmas()(3);
      }
    }
    return 0.0;
  }

  std::vector<std::pair<double, double>> asked()
  {
    std::lock_guard<std::mutex> lock(model_->mutex);
    return model_->asked;
  }

  void TearDown() override
  {
    if (plugin_) plugin_->deactivate();
    VisualPlugins::TearDown();
  }

  std::unique_ptr<eidos::MultiViewOdometryFactor> plugin_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fix_pub_;
  double speed_ = 0.0;
  double range_ = 1e9;
  double next_other_ = 0.0;
  double other_period_ = 0.25;  ///< s between the other plugin's states
  std::vector<State> states_;
  std::vector<gtsam::NonlinearFactor::shared_ptr> late_factors_;
};

/// The parameter is max_lag; 0 never skips, as before it existed.
class KeepingUp : public Drive, public ::testing::WithParamInterface<double>
{};

TEST_P(KeepingUp, MeasuresEveryKeyframeAlsoAfterOneSlowAnswer)
{
  start("create", 4.0, {{"mv.max_lag", GetParam()}});
  model_->latency = 0.15;
  drive(3.0, false);
  model_->latency = 0.8;
  drive(0.8, false);
  model_->latency = 0.15;
  drive(4.0, false);
  const auto pairs = asked();
  ASSERT_GT(pairs.size(), 18u);
  for (std::size_t i = 0; i < pairs.size(); ++i) {
    // 4 m/s: by keyframe_max_interval, at the images nearest to it
    EXPECT_NEAR(pairs[i].second - pairs[i].first, 0.3, 0.026) << i;
    if (i > 0) EXPECT_EQ(pairs[i].first, pairs[i - 1].second) << i;
  }
  expectAllHeld();
  EXPECT_FALSE(logged("behind the images"));
}

INSTANTIATE_TEST_SUITE_P(MaxLag, KeepingUp, ::testing::Values(0.0, 1.0));

TEST_F(Drive, ASlowModelDoesNotFallFurtherAndFurtherBehind)
{
  start("create", 15.0);
  model_->latency = 0.8;  // a keyframe is due every 0.3 s
  drive(10.0, false);
  const auto made = own(0.0);
  ASSERT_GT(made.size(), 6u);
  double worst = 0.0;
  for (const auto & s : made) worst = std::max(worst, s.made - s.stamp);
  std::cout << "oldest state when made: " << worst << " s\n";
  EXPECT_LT(worst, 1.0 + 2 * 0.8 + 0.3);  // max_lag, the measurement, and the one that found out
  expectAllHeld();
  EXPECT_TRUE(logged("behind the images"));
}

TEST_F(Drive, LatchModeSkipsStatesWhenTheModelIsSlow)
{
  start("latch", 15.0);
  model_->latency = 0.8;  // the other plugin makes a state every 0.25 s
  drive(10.0, true);
  const auto pairs = asked();
  ASSERT_GT(pairs.size(), 6u);
  std::cout << "last measured image " << now_ - pairs.back().second << " s old\n";
  EXPECT_GT(pairs.back().second, now_ - 3.0);
  EXPECT_TRUE(own(0.0).empty());
  EXPECT_TRUE(logged("behind the images"));
}

/// The parameter: create or latch mode, and latch mode with keyframe_trigger camera, there also with
/// create_without_measurement. Otherwise that is off: nothing else holds the plugin's states.
class NewAnchor : public Drive, public ::testing::WithParamInterface<std::string>
{
protected:
  bool latch() const
  {
    return GetParam() != "create";
  }

  void begin(double speed)
  {
    const bool camera = GetParam().find("camera") != std::string::npos;
    start(
      latch() ? "latch" : "create",
      speed,
      {{"mv.keyframe_trigger", std::string(camera ? "camera" : "gps")},
       {"mv.create_without_measurement", GetParam() == "latch_camera_unmeasured"}});
  }
};

TEST_P(NewAnchor, AfterABadStart)
{
  range_ = 40.0;
  begin(25.0);
  drive(2.0, latch());
  const double t = now_;
  model_->range = 0.0;
  drive(2.0, false);  // every answer is rejected
  model_->range = range_;
  drive(5.0, false);
  const auto made = own(t + 2.0);
  ASSERT_GT(made.size(), 5u);
  std::cout << "first state " << made.front().made - (t + 2.0) << " s after the model answers well again\n";
  EXPECT_LT(made.front().made, t + 2.0 + 3.0);
  expectAllHeld();
  // Over the bad stretch only a loose link: it must not compete with a measurement
  EXPECT_GT(linkSigma(made.front()), 20.0);
  EXPECT_LT(linkSigma(made[1]), 5.0);
}

TEST_P(NewAnchor, AfterTheServerWasGone)
{
  range_ = 40.0;
  begin(15.0);
  drive(2.0, latch());
  stopModel();
  drive(8.0, false);  // longer than images are kept
  startServer();
  const double t = now_;
  drive(5.0, false);
  const auto made = own(t);
  ASSERT_GT(made.size(), 5u);
  std::cout << "first state " << made.front().made - t << " s after the server is back\n";
  EXPECT_LT(made.front().made, t + 3.0);
  expectAllHeld();
}

TEST_P(NewAnchor, NotWhileNothingCanBeMeasured)
{
  begin(15.0);
  drive(1.0, latch());
  model_->range = 0.0;
  drive(0.5, false);
  const double t = now_;
  drive(5.0, false);
  EXPECT_TRUE(own(t).empty());
}

INSTANTIATE_TEST_SUITE_P(
  Mode, NewAnchor, ::testing::Values("create", "latch", "latch_camera", "latch_camera_unmeasured"));

TEST_F(Drive, AParkedVehicleGetsNoStatesAfterFailedLooks)
{
  start("latch", 0.0, {{"mv.keyframe_trigger", std::string("camera")}});
  model_->set([](auto & r) { r.relative_pose.position.x = 0.0; });
  drive(1.0, true);
  model_->set([](auto & r) { r.cameras = 1; });
  drive(3.5, false);
  model_->set([](auto & r) { r.cameras = 2; });
  drive(3.0, false);
  EXPECT_TRUE(logged("looking for a new anchor"));
  EXPECT_TRUE(own(0.0).empty());
}

/// A camera that times its own looks, once a second at most, and takes over 10 m after the last LISO state.
/// The model cannot match images more than range_ apart: at 16 m/s one look a second is already too long.
class TakeOver : public Drive
{
protected:
  void begin(double speed, double range, double distance = 10.0)
  {
    range_ = range;
    start(
      "latch",
      speed,
      {{"mv.keyframe_trigger", std::string("camera")},
       {"mv.keyframe_max_interval", 1.0},
       {"mv.fallback_distance", distance}});
    model_->latency = 0.15;
    drive(2.0, true);
    ASSERT_TRUE(own(0.0).empty());
    last_other_ = states_.back().stamp;
  }

  /// The model's answer for a parked vehicle: `noise` m of motion, `spread` m between the cameras.
  void park(double noise, double spread)
  {
    model_->set([=](auto & r) {
      r.cameras = 2;
      r.relative_pose.position.x = noise;
      r.trans_spread = spread;
    });
  }

  double last_other_ = 0.0;  ///< time of the last LISO state
};

TEST_F(TakeOver, AtSpeedTheFirstLookIsShortEnoughToMatch)
{
  begin(16.0, 14.0);
  drive(3.0, false);
  const auto made = own(0.0);
  ASSERT_GT(made.size(), 3u);
  std::cout << "first state made " << made.front().made - last_other_ << " s after the last LISO state\n";
  EXPECT_LT(made.front().made - last_other_, 1.5);
  EXPECT_GE((made.front().stamp - last_other_) * speed_, 9.0);
  EXPECT_LT(linkSigma(made.front()), 5.0);  // measured, not a loose link
  // The first look aims a little past the distance: just short of it, it would have to be repeated
  double first_look = 0.0;
  for (const auto & [from, to] : asked()) {
    if (first_look == 0.0 && std::abs(from - last_other_) < 0.03 && to > last_other_ + 0.3) first_look = to - from;
  }
  EXPECT_GT(first_look * speed_, 10.45);
  expectAllHeld();
}

TEST_F(TakeOver, OneRejectedLookStartsANewAnchor)
{
  begin(16.0, 8.0);  // 10 m do not match, the 5 m of a keyframe do
  drive(3.5, false);
  const auto made = own(0.0);
  ASSERT_GT(made.size(), 3u);
  std::cout << "first state made " << made.front().made - last_other_ << " s after the last LISO state\n";
  EXPECT_LT(made.front().made - last_other_, 2.0);
  EXPECT_GT(linkSigma(made.front()), 20.0);
  EXPECT_LT(linkSigma(made[1]), 5.0);
  EXPECT_TRUE(logged("rejected: too few cameras"));
  expectAllHeld();
}

TEST_F(TakeOver, AtWalkingSpeedOnlyAfterTheDistance)
{
  begin(1.5, 14.0);
  drive(3.0, false);
  EXPECT_TRUE(own(0.0).empty());
  model_->range = 0.0;  // a rejected look on the way
  drive(1.2, false);
  model_->range = range_;
  drive(8.5, false);
  const auto made = own(0.0);
  ASSERT_FALSE(made.empty());
  EXPECT_GE((made.front().stamp - last_other_) * speed_, 8.0);
  expectAllHeld();
  const auto looks = asked();
  EXPECT_LT(looks.size(), 30u);  // still about one look a second
}

TEST_F(TakeOver, NotOnNoiseFromStandstill)
{
  begin(0.0, 1e9);
  park(0.9, 0.3);
  drive(12.0, false);
  model_->set([](auto & r) { r.cameras = 1; });  // the last look that worked is what counts, not the last state
  drive(1.2, false);
  park(0.9, 0.3);
  drive(3.0, false);
  EXPECT_TRUE(logged("rejected: too few cameras"));
  EXPECT_TRUE(own(0.0).empty());
}

TEST_F(TakeOver, NotOnNoiseAfterALongBadStretchAtStandstill)
{
  begin(0.0, 1e9);
  model_->set([](auto & r) { r.cameras = 1; });
  drive(13.0, false);
  park(0.9, 0.95);  // the cameras differ by more than the motion
  drive(3.0, false);
  EXPECT_TRUE(own(0.0).empty());
}

TEST_F(TakeOver, NotOnOneStretchedLookAtStandstill)
{
  // LISO makes no states while the car is parked. The motion of the first look that works is held over the whole time
  // since the last one that did, and 0.3 m of noise then became 6 m or more.
  begin(0.0, 1e9);
  model_->latency = 0.02;
  model_->set([](auto & r) { r.cameras = 1; });
  drive(20.0, false);
  park(0.3, 0.05);
  drive(3.0, false);
  EXPECT_TRUE(own(0.0).empty());
  // Real motion is still seen after such a stretch: 4 m a look, so it takes three
  model_->set([](auto & r) { r.cameras = 1; });
  drive(6.0, false);
  park(4.0, 0.1);
  drive(6.0, false);
  EXPECT_FALSE(own(0.0).empty());
}

TEST_F(TakeOver, SlowDrivingAddsUpAfterALongBadStretch)
{
  // At 1.5 m/s the anchor is out of reach after the bad stretch, and no single step is long enough: they add up.
  begin(1.5, 0.0);
  drive(8.0, false);
  EXPECT_TRUE(own(0.0).empty());
  model_->range = 8.0;
  const double works = now_;
  drive(10.0, false);
  const auto made = own(0.0);
  ASSERT_FALSE(made.empty());
  std::cout << "first state made " << made.front().made - works << " s after the looks work again\n";
  EXPECT_LT(made.front().made - works, 9.0);
  EXPECT_GE((made.front().stamp - works) * speed_, 7.0);  // what nobody saw does not count
  EXPECT_GT(linkSigma(made.front()), 200.0);  // the 8 s nobody saw stay in the link
  expectAllHeld();
}

/// Seconds without a usable look at a parked car, then the speed (m/s) at which it drives off.
class DriveOff : public TakeOver, public ::testing::WithParamInterface<std::pair<double, double>>
{};

TEST_P(DriveOff, IsLeftToAHealthyLiso)
{
  // The last LISO state is too long ago to be matched, and LISO makes its next one after 5 m.
  const auto [bad, speed] = GetParam();
  begin(0.0, 1e9);
  model_->latency = 0.02;
  model_->longest = 3.0;
  model_->set([](auto & r) { r.cameras = 1; });
  drive(bad, false);
  park(speed, 0.0);  // a look a second
  drive(5.0 / speed, false);
  EXPECT_TRUE(own(0.0).empty());
}

INSTANTIATE_TEST_SUITE_P(
  TakeOver,
  DriveOff,
  ::testing::Values(
    std::pair{20.0, 1.5}, std::pair{8.0, 2.0}, std::pair{8.0, 2.5}, std::pair{8.0, 3.0}, std::pair{4.0, 3.0}));

TEST_F(TakeOver, NotOnTheDriftOfManyLooksAtStandstill)
{
  // Looks at a standing car drift, always the same way: by up to 0.05 m in the recorded data. Here it is three times as
  // much, and a shorter distance, to keep the test short.
  begin(0.0, 1e9, 2.0);
  model_->latency = 0.02;
  park(0.0, 0.0);
  drive(1.0, true);  // the last measured speed is that of a standing car
  model_->set([](auto & r) { r.cameras = 1; });
  drive(8.0, false);
  park(0.15, 0.0);
  drive(16.0, false);
  EXPECT_TRUE(own(0.0).empty());
}

TEST_F(TakeOver, NotOnNoiseBackAndForthAtStandstill)
{
  begin(0.0, 1e9, 5.0);
  model_->latency = 0.02;
  park(0.0, 0.0);
  drive(1.0, true);  // the last measured speed is that of a standing car
  model_->set([](auto & r) { r.cameras = 1; });
  drive(8.0, false);
  park(0.4, 0.05);
  model_->alternate = true;
  drive(14.0, false);
  EXPECT_TRUE(own(0.0).empty());
}

TEST_F(TakeOver, AStopJustShortOfTheDistanceIsNotLookedAtAllTheTime)
{
  begin(0.0, 1e9);
  model_->latency = 0.02;
  model_->set([](auto & r) { r.relative_pose.position.x = 9.9; });
  const int before = model_->requests;
  drive(6.0, false);
  EXPECT_GE(model_->requests - before, 5);
  EXPECT_LE(model_->requests - before, 13);
  EXPECT_TRUE(own(0.0).empty());
}

TEST_F(TakeOver, OneFailedCallKeepsTheAnchor)
{
  begin(8.0, 1e9);
  model_->set([](auto & r) { r.success = false; });
  model_->latency = 0.02;
  const int before = model_->requests;
  drive(1.0, false);
  EXPECT_LE(model_->requests - before, 3);  // a server that fails is not asked at every image
  model_->set([](auto & r) { r.success = true; });
  drive(3.5, false);
  const auto made = own(0.0);
  ASSERT_GT(made.size(), 1u);
  EXPECT_TRUE(logged("rejected: pose service"));
  EXPECT_LT(linkSigma(made.front()), 5.0);  // measured from the last LISO state
}

TEST_F(TakeOver, NotFromAHealthyLisoOnAMotorway)
{
  other_period_ = 0.4;  // 13 m: a scan was late
  begin(33.0, 40.0);
  model_->latency = 0.02;
  drive(6.0, true);
  EXPECT_TRUE(own(0.0).empty());
}

TEST_F(TakeOver, NotFromAHealthyLiso)
{
  begin(16.0, 14.0);
  drive(5.0, true);
  EXPECT_TRUE(own(0.0).empty());
  model_->range = 3.0;  // nor when no look works
  drive(5.0, true);
  EXPECT_TRUE(own(0.0).empty());
}

TEST_F(Drive, AShortBadStretchKeepsTheAnchor)
{
  range_ = 60.0;
  start("create", 15.0);
  drive(1.5, false);
  model_->range = 0.0;
  drive(0.6, false);
  model_->range = range_;
  drive(2.0, false);
  expectAllHeld();
  for (const auto & s : own(0.0)) EXPECT_LT(linkSigma(s), 5.0) << s.stamp;
}

// ==========================================================================
// Image history
// ==========================================================================

TEST_F(VisualPlugins, ACameraFarBehindTheOthersDoesNotClearThem)
{
  makeNode("vis", {{"vis.buffer_duration", 10.0}});
  eidos::VisualKeyframes keyframes(node_, "vis", group_);
  keyframes.activate();
  ASSERT_TRUE(waitUntil(
    [&] { return image_pubs_[0]->get_subscription_count() > 0 && image_pubs_[1]->get_subscription_count() > 0; }));
  auto send = [&](std::size_t camera, double stamp) {
    publishImage(camera, stamp);
    std::this_thread::sleep_for(20ms);
  };
  // cam_b runs 1.5 s behind cam_a
  for (int i = 0; i < 8; ++i) {
    send(0, 100.0 + 0.5 * i);
    send(1, 98.5 + 0.5 * i);
  }
  EXPECT_TRUE(waitUntil([&] { return keyframes.framesNear(101.0).has_value(); }, 500ms));

  // The clock starts over: the old images are gone, the new ones are used
  for (int i = 0; i < 3; ++i) {
    send(0, 10.0 + 0.5 * i);
    send(1, 10.0 + 0.5 * i);
  }
  EXPECT_TRUE(waitUntil([&] { return keyframes.framesNear(10.5).has_value(); }, 500ms));
  EXPECT_FALSE(keyframes.framesNear(101.0).has_value());
}

// ==========================================================================
// VisualLoopClosureFactor
// ==========================================================================

/// A drive that returns to x0 after 100 s: the first and last keyframe are 1 m apart.
class LoopClosure : public VisualPlugins
{
protected:
  void drive(eidos::VisualLoopClosureFactor & plugin, std::vector<gtsam::NonlinearFactor::shared_ptr> & factors)
  {
    ASSERT_TRUE(waitUntil(
      [&] { return image_pubs_[0]->get_subscription_count() > 0 && image_pubs_[1]->get_subscription_count() > 0; }));
    const std::vector<std::pair<double, double>> keyframes{{0.0, 100.0}, {50.0, 110.0}, {1.0, 200.0}};
    for (uint64_t i = 0; i < keyframes.size(); ++i) {
      const auto [position, stamp] = keyframes[i];
      for (std::size_t camera = 0; camera < kCameras.size(); ++camera) {
        publishImage(camera, stamp);
        publishImage(camera, stamp + 0.05);
      }
      addKeyframe(i, position, stamp);
      plugin.latchFactor(x(i), stamp);
      std::this_thread::sleep_for(500ms);
    }
    const auto result = plugin.latchFactor(x(3), 201.0);
    factors = result.factors;
    EXPECT_EQ(result.loop_closure, !factors.empty());
  }
};

TEST_F(LoopClosure, DistanceCandidateIsMeasuredAndDelivered)
{
  auto plugin = makeFactor<eidos::VisualLoopClosureFactor>(
    "vlc", {{"vlc.candidate_mode", std::string("distance")}, {"vlc.min_cameras", 2}, {"vlc.gate_trans", 0.0}});
  startModel();
  plugin->activate();
  std::vector<gtsam::NonlinearFactor::shared_ptr> factors;
  drive(*plugin, factors);
  ASSERT_EQ(factors.size(), 1u);
  const auto * between = asBetween(factors[0]);
  ASSERT_NE(between, nullptr);
  EXPECT_EQ(between->key1(), x(0));
  EXPECT_EQ(between->key2(), x(2));
  plugin->deactivate();
}

TEST_F(LoopClosure, PlaceCandidateIsMeasuredAndDelivered)
{
  auto plugin = makeFactor<eidos::VisualLoopClosureFactor>(
    "vlc", {{"vlc.candidate_mode", std::string("place_recognition")}, {"vlc.min_cameras", 2}});
  startModel(true);
  plugin->activate();
  std::vector<gtsam::NonlinearFactor::shared_ptr> factors;
  drive(*plugin, factors);
  EXPECT_EQ(factors.size(), 1u);
  EXPECT_TRUE(map_.hasKeyframeData(x(0), "vlc/descriptors"));
  plugin->deactivate();
}

TEST_F(LoopClosure, SaysWhatToDoWhenTheServerHasNoDescriptors)
{
  auto plugin = makeFactor<eidos::VisualLoopClosureFactor>("vlc", {{"vlc.candidate_mode", std::string("both")}});
  startModel(false);  // as the C++ map_anything node
  plugin->activate();
  EXPECT_TRUE(waitUntil([] { return logged("server:=python"); }, 6000ms));
  plugin->deactivate();
}

TEST_F(LoopClosure, NaNMeasurementIsNotDelivered)
{
  auto plugin = makeFactor<eidos::VisualLoopClosureFactor>(
    "vlc", {{"vlc.candidate_mode", std::string("distance")}, {"vlc.min_cameras", 2}});
  startModel();
  model_->set([](auto & r) { r.relative_pose.position.y = kNaN; });
  plugin->activate();
  std::vector<gtsam::NonlinearFactor::shared_ptr> factors;
  drive(*plugin, factors);
  EXPECT_GT(model_->requests, 0);
  EXPECT_TRUE(factors.empty());
  plugin->deactivate();
}

// ==========================================================================
// VisualRelocalization
// ==========================================================================

class Relocalization : public VisualPlugins
{
protected:
  /// A saved map with two keyframes 1 m apart that carry images and descriptors.
  void makePriorMap()
  {
    path_ = std::filesystem::temp_directory_path() / ("visual_reloc_" + std::to_string(::getpid()) + ".map");
    std::filesystem::remove(path_);
    eidos::MapManager map;
    map.registerKeyframeFormat("vlc/frames", "visual_frame_set");
    map.registerKeyframeFormat("vlc/descriptors", "raw_float_vector");
    for (uint64_t i = 0; i < 2; ++i) {
      eidos::PoseType p{};
      p.x = 10.0f + static_cast<float>(i);
      p.time = 10.0 + static_cast<double>(i);
      map.addKeyframe(x(i), p, "test");
      eidos::VisualFrameSet set;
      set.stamp = p.time;
      for (const auto & camera : kCameras) {
        auto frame = std::make_shared<eidos::VisualFrame>();
        frame->frame_id = camera;
        frame->stamp = p.time;
        frame->format = "jpeg";
        frame->data = {1, 2, 3};
        set.frames.push_back(frame);
      }
      map.store(x(i), "vlc/frames", set);
      map.store(x(i), "vlc/descriptors", std::vector<float>{1.0f, 0.0f, 1.0f, 0.0f});
    }
    ASSERT_TRUE(map.saveMap(path_.string()));
  }

  std::unique_ptr<eidos::VisualRelocalization> makePlugin()
  {
    makeNode("reloc", {{"reloc.keyframes_from", std::string("vlc")}});
    map_.registerKeyframeFormat("vlc/frames", "visual_frame_set");
    map_.registerKeyframeFormat("vlc/descriptors", "raw_float_vector");
    EXPECT_TRUE(map_.loadMap(path_.string()));
    auto plugin = std::make_unique<eidos::VisualRelocalization>();
    plugin->initialize("reloc", node_, tf_.get(), group_, &map_);
    return plugin;
  }

  void TearDown() override
  {
    VisualPlugins::TearDown();
    std::filesystem::remove(path_);
  }

  std::filesystem::path path_;
};

TEST_F(Relocalization, FindsThePoseInASavedMap)
{
  makePriorMap();
  auto plugin = makePlugin();
  startModel(true);
  plugin->activate();
  startImages();
  std::optional<eidos::RelocalizationResult> result;
  EXPECT_TRUE(waitUntil([&] {
    result = plugin->tryRelocalize(now_);
    return result.has_value();
  }));
  ASSERT_TRUE(result);
  EXPECT_NEAR(result->pose.x(), 15.5, 1.0);  // keyframe at 10 or 11 m, vehicle 5 m further
  plugin->deactivate();
}

TEST_F(Relocalization, NaNAnswersGiveNoPose)
{
  makePriorMap();
  auto plugin = makePlugin();
  startModel(true);
  model_->set([](auto & r) { r.relative_pose.position.x = kNaN; });
  plugin->activate();
  startImages();
  EXPECT_FALSE(waitUntil([&] { return plugin->tryRelocalize(now_).has_value(); }, 1500ms));
  plugin->deactivate();
}

TEST_F(Relocalization, SaysWhatToDoWhenTheServerHasNoDescriptors)
{
  makePriorMap();
  auto plugin = makePlugin();
  startModel(false);
  plugin->activate();
  startImages();
  EXPECT_TRUE(waitUntil(
    [&] {
      plugin->tryRelocalize(now_);
      return logged("server:=python");
    },
    6000ms));
  plugin->deactivate();
}

TEST_F(Relocalization, DeactivatesWhileTheServiceIsSilent)
{
  makePriorMap();
  auto plugin = makePlugin();
  startModel(true);
  model_->silent = true;
  plugin->activate();
  startImages();
  ASSERT_TRUE(waitUntil([&] {
    plugin->tryRelocalize(now_);
    return model_->requests > 0;
  }));
  const auto start = std::chrono::steady_clock::now();
  plugin->deactivate();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s);
}

// ==========================================================================
// OdometryFactor
// ==========================================================================

class Odometry : public VisualPlugins, public ::testing::WithParamInterface<bool>
{};

TEST_P(Odometry, UsesOnlyFinitePoses)
{
  const bool zero_rotation = GetParam();
  auto plugin = makeFactor<eidos::OdometryFactor>(
    "vo", {{"vo.odom_topic", std::string("/vo")}, {"vo.max_gap", 0.5}, {"vo.gate_trans", 0.0}, {"vo.gate_rot", 0.0}});
  plugin->activate();
  auto pub = camera_node_->create_publisher<nav_msgs::msg::Odometry>("/vo", rclcpp::SensorDataQoS());
  ASSERT_TRUE(waitUntil([&] { return pub->get_subscription_count() > 0; }));
  for (int i = 0; i <= 30; ++i) {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>((100.0 + 0.1 * i) * 1e9));
    msg.header.frame_id = "vo_odom";
    msg.child_frame_id = "base_link";
    msg.pose.pose.position.x = 0.5 * i;
    msg.pose.pose.orientation.w = 1.0;
    if (i == 10 || i == 11) {  // around the second state
      if (zero_rotation) {
        msg.pose.pose.orientation.w = 0.0;
      } else {
        msg.pose.pose.position.x = kNaN;
      }
    }
    pub->publish(msg);
    std::this_thread::sleep_for(5ms);
  }
  std::vector<gtsam::NonlinearFactor::shared_ptr> factors;
  for (uint64_t i = 0; i < 3; ++i) {
    const auto result = plugin->latchFactor(x(i), 100.05 + static_cast<double>(i));
    EXPECT_TRUE(finite(result));
    factors.insert(factors.end(), result.factors.begin(), result.factors.end());
  }
  ASSERT_EQ(factors.size(), 2u);
  const auto * between = asBetween(factors[0]);
  ASSERT_NE(between, nullptr);
  EXPECT_NEAR(between->measured().x(), 5.0, 1e-3);
  plugin->deactivate();
}

INSTANTIATE_TEST_SUITE_P(Bad, Odometry, ::testing::Bool(), [](const auto & info) {
  return info.param ? "ZeroRotation" : "NaNPosition";
});

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  rcutils_logging_set_output_handler(captureLog);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
