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
#include <gtsam/inference/Symbol.h>
#include <unistd.h>

#include <atomic>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "eidos/core/init_sequencer.hpp"
#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/plugin_registry.hpp"

namespace
{

using eidos::InitSequencer;
using eidos::InitSource;
using eidos::SlamState;
using eidos::TrackingStart;

/// Relocalization plugin that succeeds on call number `succeed_on` (never if 0).
class StubReloc : public eidos::RelocalizationPlugin
{
public:
  explicit StubReloc(int succeed_on)
  : succeed_on_(succeed_on)
  {
    name_ = "stub_reloc";
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}

  void onRelocalizationBegin(const std::optional<gtsam::Pose3> & last_pose) override
  {
    ++begins;
    last_hint = last_pose;
  }

  std::optional<eidos::RelocalizationResult> tryRelocalize(double /*timestamp*/) override
  {
    ++calls;
    if (succeed_on_ == 0 || calls < succeed_on_) return std::nullopt;
    eidos::RelocalizationResult r;
    r.pose = gtsam::Pose3(gtsam::Rot3::Yaw(0.5), gtsam::Point3(10.0, -2.0, 0.5));
    r.fitness_score = 0.25;
    r.matched_keyframe_index = 7;
    r.stamp = 41.5;
    return r;
  }

  int calls = 0;
  int begins = 0;
  std::optional<gtsam::Pose3> last_hint;

private:
  int succeed_on_;
};

class InitSequencerTest : public ::testing::Test
{
protected:
  /// Give map_manager a prior map by saving one keyframe and loading it back.
  void loadPriorMap()
  {
    eidos::MapManager writer;
    eidos::PoseType p{};
    p.x = 1.0f;
    p.time = 1.0;
    writer.addKeyframe(gtsam::Symbol('x', 0), p, "test");
    const auto path =
      std::filesystem::temp_directory_path() / ("eidos_test_init_sequencer_" + std::to_string(::getpid()) + ".map");
    ASSERT_TRUE(writer.saveMap(path.string()));
    ASSERT_TRUE(map_manager.loadMap(path.string()));
    std::filesystem::remove(path);
    ASSERT_TRUE(map_manager.hasPriorMap());
  }

  void configure(double timeout, InitSequencer::TimeoutAction action)
  {
    seq.configure(
      rclcpp::get_logger("test_init_sequencer"),
      &state,
      &registry,
      &map_manager,
      timeout,
      action,
      [this](const TrackingStart & start) {
        starts.push_back(start);
        state.store(SlamState::TRACKING);
      });
    seq.reset();
  }

  std::atomic<SlamState> state{SlamState::INITIALIZING};
  eidos::PluginRegistry registry;
  eidos::MapManager map_manager;
  InitSequencer seq;
  std::vector<TrackingStart> starts;
};

TEST(InitSequencerParse, TimeoutAction)
{
  EXPECT_EQ(InitSequencer::parseTimeoutAction("wait"), InitSequencer::TimeoutAction::WAIT);
  EXPECT_EQ(InitSequencer::parseTimeoutAction("identity"), InitSequencer::TimeoutAction::IDENTITY);
  EXPECT_FALSE(InitSequencer::parseTimeoutAction("fail").has_value());
  EXPECT_FALSE(InitSequencer::parseTimeoutAction("").has_value());
}

TEST_F(InitSequencerTest, NoPriorMapStartsAtOriginAsNoPriorMap)
{
  configure(1.0, InitSequencer::TimeoutAction::WAIT);
  EXPECT_FALSE(seq.step(0.0));
  ASSERT_EQ(starts.size(), 1u);
  EXPECT_EQ(starts[0].source, InitSource::NO_PRIOR_MAP);
  EXPECT_TRUE(starts[0].pose.equals(gtsam::Pose3::Identity()));
  EXPECT_TRUE(seq.step(0.1));
}

TEST_F(InitSequencerTest, TimeoutWaitKeepsRelocalizing)
{
  loadPriorMap();
  auto reloc = std::make_shared<StubReloc>(0);
  registry.reloc_plugins.push_back(reloc);
  configure(1.0, InitSequencer::TimeoutAction::WAIT);

  EXPECT_FALSE(seq.step(100.0));
  EXPECT_EQ(state.load(), SlamState::RELOCALIZING);
  EXPECT_FALSE(seq.step(100.5));
  EXPECT_FALSE(seq.relocalizationTimedOut());
  EXPECT_FALSE(seq.step(101.5));
  EXPECT_TRUE(seq.relocalizationTimedOut());
  EXPECT_FALSE(seq.step(150.0));

  EXPECT_TRUE(starts.empty());
  EXPECT_EQ(state.load(), SlamState::RELOCALIZING);
  EXPECT_EQ(reloc->calls, 3);  // still polled after the timeout
}

TEST_F(InitSequencerTest, TimeoutWaitStillAcceptsALateLock)
{
  loadPriorMap();
  registry.reloc_plugins.push_back(std::make_shared<StubReloc>(3));
  configure(1.0, InitSequencer::TimeoutAction::WAIT);

  seq.step(1.0);  // WARMING_UP -> RELOCALIZING
  seq.step(5.0);  // call 1, timed out
  EXPECT_TRUE(seq.relocalizationTimedOut());
  seq.step(6.0);  // call 2
  EXPECT_TRUE(starts.empty());
  seq.step(7.0);  // call 3 locks
  ASSERT_EQ(starts.size(), 1u);
  EXPECT_EQ(starts[0].source, InitSource::RELOCALIZED);
  EXPECT_FALSE(seq.relocalizationTimedOut());  // no longer relocalizing
}

TEST_F(InitSequencerTest, LostTrackingRelocalizesAgain)
{
  loadPriorMap();
  auto reloc = std::make_shared<StubReloc>(2);
  registry.reloc_plugins.push_back(reloc);
  configure(5.0, InitSequencer::TimeoutAction::WAIT);

  seq.step(10.0);  // WARMING_UP -> RELOCALIZING
  EXPECT_EQ(reloc->begins, 1);
  EXPECT_FALSE(reloc->last_hint.has_value());
  seq.step(10.1);  // call 1
  seq.step(10.2);  // call 2 locks
  ASSERT_EQ(starts.size(), 1u);
  EXPECT_TRUE(seq.step(10.3));

  // Tracking lost long after: back to RELOCALIZING with a fresh timeout window and the hint.
  const gtsam::Pose3 hint(gtsam::Rot3(), gtsam::Point3(3.0, 4.0, 0.0));
  seq.relocalize(100.0, hint);
  EXPECT_EQ(state.load(), SlamState::RELOCALIZING);
  EXPECT_EQ(reloc->begins, 2);
  ASSERT_TRUE(reloc->last_hint.has_value());
  EXPECT_TRUE(reloc->last_hint->equals(hint));
  EXPECT_FALSE(seq.relocalizationTimedOut());
  EXPECT_FALSE(seq.step(100.1));  // call 3 locks again: a new tracking session starts
  ASSERT_EQ(starts.size(), 2u);
  EXPECT_EQ(starts[1].source, InitSource::RELOCALIZED);
  EXPECT_TRUE(seq.step(100.2));
}

TEST_F(InitSequencerTest, ZeroClockDoesNotCountTheTimeout)
{
  loadPriorMap();
  registry.reloc_plugins.push_back(std::make_shared<StubReloc>(0));
  configure(1.0, InitSequencer::TimeoutAction::IDENTITY);

  seq.step(0.0);  // RELOCALIZING while ROS time is still 0 (sim time, no /clock yet)
  seq.step(0.0);
  seq.step(0.0);
  EXPECT_TRUE(starts.empty());
  // The first /clock jumps to bag time: the window starts there instead of expiring at once.
  seq.step(1.7e9);
  seq.step(1.7e9 + 0.5);
  EXPECT_TRUE(starts.empty());
  seq.step(1.7e9 + 1.5);
  ASSERT_EQ(starts.size(), 1u);
  EXPECT_EQ(starts[0].source, InitSource::TIMEOUT_IDENTITY);
}

TEST_F(InitSequencerTest, TimeoutIdentityReportsTimeoutSource)
{
  loadPriorMap();
  registry.reloc_plugins.push_back(std::make_shared<StubReloc>(0));
  configure(1.0, InitSequencer::TimeoutAction::IDENTITY);

  seq.step(10.0);
  seq.step(10.5);
  EXPECT_TRUE(starts.empty());
  seq.step(11.5);
  ASSERT_EQ(starts.size(), 1u);
  EXPECT_EQ(starts[0].source, InitSource::TIMEOUT_IDENTITY);
  EXPECT_TRUE(starts[0].pose.equals(gtsam::Pose3::Identity()));
  EXPECT_TRUE(starts[0].relocalization_plugin.empty());
  EXPECT_FALSE(starts[0].pose_stamp.has_value());
}

TEST_F(InitSequencerTest, RelocalizedReportsPluginAndFitness)
{
  loadPriorMap();
  registry.reloc_plugins.push_back(std::make_shared<StubReloc>(2));
  configure(30.0, InitSequencer::TimeoutAction::IDENTITY);

  seq.step(0.0);
  seq.step(0.1);
  EXPECT_TRUE(starts.empty());
  seq.step(0.2);
  ASSERT_EQ(starts.size(), 1u);
  EXPECT_EQ(starts[0].source, InitSource::RELOCALIZED);
  EXPECT_EQ(starts[0].relocalization_plugin, "stub_reloc");
  EXPECT_DOUBLE_EQ(starts[0].relocalization_fitness, 0.25);
  EXPECT_EQ(starts[0].relocalization_keyframe, 7);
  EXPECT_NEAR(starts[0].pose.translation().x(), 10.0, 1e-12);
  ASSERT_TRUE(starts[0].pose_stamp.has_value());
  EXPECT_DOUBLE_EQ(*starts[0].pose_stamp, 41.5);
}

TEST_F(InitSequencerTest, BackwardClockJumpRestartsTheTimeout)
{
  loadPriorMap();
  registry.reloc_plugins.push_back(std::make_shared<StubReloc>(0));
  configure(1.0, InitSequencer::TimeoutAction::IDENTITY);

  seq.step(100.0);  // RELOCALIZING from t=100
  seq.step(50.0);  // clock jumped back: window restarts at 50
  seq.step(50.5);
  EXPECT_TRUE(starts.empty());
  seq.step(51.5);
  ASSERT_EQ(starts.size(), 1u);
  EXPECT_EQ(starts[0].source, InitSource::TIMEOUT_IDENTITY);
}

TEST(RelocalizationCancel, RequestAndClearAreVisibleToThePlugin)
{
  StubReloc plugin(0);
  EXPECT_FALSE(plugin.cancelRequested());
  plugin.requestCancel();
  EXPECT_TRUE(plugin.cancelRequested());
  plugin.clearCancel();
  EXPECT_FALSE(plugin.cancelRequested());
}

TEST_F(InitSequencerTest, CancelledAttemptSkipsOtherPluginsAndTheTimeoutFallback)
{
  loadPriorMap();
  auto first = std::make_shared<StubReloc>(0);
  auto second = std::make_shared<StubReloc>(1);  // would lock at once
  registry.reloc_plugins.push_back(first);
  registry.reloc_plugins.push_back(second);
  configure(1.0, InitSequencer::TimeoutAction::IDENTITY);

  seq.step(10.0);  // WARMING_UP -> RELOCALIZING
  seq.step(10.1);  // first plugin fails, second locks
  ASSERT_EQ(starts.size(), 1u);

  // Relocalize again, then deactivate during the first plugin's attempt: it gives up (nullopt),
  // the second plugin is not tried and the expired timeout does not start tracking at the origin.
  starts.clear();
  seq.relocalize(20.0, std::nullopt);
  first->requestCancel();
  second->requestCancel();
  const int second_calls = second->calls;
  seq.step(25.0);
  EXPECT_TRUE(starts.empty());
  EXPECT_EQ(second->calls, second_calls);
  EXPECT_EQ(state.load(), SlamState::RELOCALIZING);

  // Re-activation clears the flag: relocalization works again.
  first->clearCancel();
  second->clearCancel();
  seq.step(25.1);
  ASSERT_EQ(starts.size(), 1u);
  EXPECT_EQ(starts[0].source, InitSource::RELOCALIZED);
}

}  // namespace
