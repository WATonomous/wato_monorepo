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
#include <cstdint>
#include <future>
#include <thread>

#include "eidos/core/step_scheduler.hpp"
#include "eidos/plugins/base_factor_plugin.hpp"

namespace
{

using eidos::StepScheduler;
using eidos::TickMode;
using namespace std::chrono_literals;  // NOLINT(build/namespaces)

/// Factor plugin exposing the protected step API.
class StepPlugin : public eidos::FactorPlugin
{
public:
  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}

  using FactorPlugin::requestStep;
  using FactorPlugin::stepsOnData;
  using FactorPlugin::waitForStep;
};

TEST(TickModeParse, KnownAndUnknownValues)
{
  EXPECT_TRUE(eidos::parseTickMode("wall") == TickMode::WALL);
  EXPECT_TRUE(eidos::parseTickMode("ros_time") == TickMode::ROS_TIME);
  EXPECT_TRUE(eidos::parseTickMode("on_data") == TickMode::ON_DATA);
  EXPECT_FALSE(eidos::parseTickMode("sim").has_value());
  EXPECT_FALSE(eidos::parseTickMode("").has_value());
  EXPECT_STREQ(eidos::toString(TickMode::ON_DATA), "on_data");
}

TEST(StepScheduler, RequestsAreNotServedUnlessEnabledAndStarted)
{
  StepScheduler s;
  s.start();  // not enabled (a timer tick_mode)
  EXPECT_EQ(s.request(), 0u);
  EXPECT_FALSE(s.pending());
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_FALSE(s.waitDone(0, 1s));  // ticket 0 returns at once
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 500ms);

  s.setEnabled(true);
  EXPECT_EQ(s.request(), 0u);  // enabled but not started (node inactive)
  s.start();
  EXPECT_GT(s.request(), 0u);
  EXPECT_TRUE(s.pending());
}

TEST(StepScheduler, StepThatBeganBeforeTheRequestDoesNotServeIt)
{
  StepScheduler s;
  s.setEnabled(true);
  s.start();
  const uint64_t covered = s.beginStep();  // a step already polling the plugins
  const uint64_t ticket = s.request();  // the plugin cached its result after that poll
  s.endStep(covered);
  EXPECT_TRUE(s.pending());
  EXPECT_FALSE(s.waitDone(ticket, 20ms));

  {
    eidos::StepScope scope(s);  // the next step sees the result
    EXPECT_FALSE(s.pending());
  }
  EXPECT_TRUE(s.waitDone(ticket, 0ms));
}

TEST(StepScheduler, StepThreadServesARequestAndReleasesTheWaitingPlugin)
{
  StepScheduler s;
  s.setEnabled(true);
  s.start();
  std::atomic<int> steps{0};
  std::thread step_thread([&] {
    while (s.waitForRequest()) {
      eidos::StepScope scope(s);
      ++steps;
    }
  });

  const uint64_t ticket = s.request();
  EXPECT_TRUE(s.waitDone(ticket, 5s));
  EXPECT_GE(steps.load(), 1);

  // Requests made while a step runs are served by a later one.
  const uint64_t t2 = s.request();
  const uint64_t t3 = s.request();
  EXPECT_TRUE(s.waitDone(t3, 5s));
  EXPECT_TRUE(s.waitDone(t2, 0ms));

  s.stop();
  step_thread.join();  // waitForRequest() returned false
}

TEST(StepScheduler, StopReleasesWaitersAndRestartDropsOldRequests)
{
  StepScheduler s;
  s.setEnabled(true);
  s.start();
  const uint64_t ticket = s.request();
  auto waiter = std::async(std::launch::async, [&] { return s.waitDone(ticket, 10s); });
  std::this_thread::sleep_for(20ms);
  const auto t0 = std::chrono::steady_clock::now();
  s.stop();
  EXPECT_FALSE(waiter.get());  // released without its step
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 5s);
  EXPECT_FALSE(s.waitForRequest());
  EXPECT_EQ(s.request(), 0u);

  s.start();  // next activation
  EXPECT_FALSE(s.pending());
  EXPECT_GT(s.request(), ticket);
}

TEST(StepScheduler, PluginApiFollowsTheScheduler)
{
  StepPlugin unattached;
  EXPECT_FALSE(unattached.stepsOnData());
  EXPECT_EQ(unattached.requestStep(), 0u);
  EXPECT_FALSE(unattached.waitForStep(0, 1ms));

  StepScheduler s;
  StepPlugin plugin;
  plugin.setStepScheduler(&s);
  s.start();
  EXPECT_FALSE(plugin.stepsOnData());  // ros_time / wall: the next periodic tick picks results up
  EXPECT_EQ(plugin.requestStep(), 0u);

  s.setEnabled(true);
  s.start();
  EXPECT_TRUE(plugin.stepsOnData());
  const uint64_t ticket = plugin.requestStep();
  ASSERT_GT(ticket, 0u);
  EXPECT_FALSE(plugin.waitForStep(ticket, 1ms));
  s.endStep(s.beginStep());
  EXPECT_TRUE(plugin.waitForStep(ticket, 1ms));
}

TEST(PollWithFollowUps, PollsAgainOnlyWhileAPollCommits)
{
  // Nothing committed: one poll, no follow-up
  int calls = 0;
  EXPECT_EQ(eidos::pollWithFollowUps([&]() { return ++calls < 0; }, 2), 1);
  EXPECT_EQ(calls, 1);

  // The keyframe commit produced a deferred factor (committed by the second poll); the third
  // finds nothing left
  calls = 0;
  EXPECT_EQ(eidos::pollWithFollowUps([&]() { return ++calls <= 2; }, 2), 3);
  EXPECT_EQ(calls, 3);

  // A plugin that delivers on every poll cannot keep the step going: at most 1 + max_followups
  calls = 0;
  EXPECT_EQ(eidos::pollWithFollowUps([&]() { return ++calls > 0; }, 2), 3);
  EXPECT_EQ(calls, 3);

  // Periodic tick: max_followups 0 polls once even after a commit
  calls = 0;
  EXPECT_EQ(eidos::pollWithFollowUps([&]() { return ++calls > 0; }, 0), 1);
  EXPECT_EQ(calls, 1);
}

}  // namespace
