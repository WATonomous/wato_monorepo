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

#include <chrono>
#include <string>

#include "behaviour_msgs/execution_gate.hpp"

namespace
{
using Gate = behaviour_msgs::ExecutionGate;
using Authority = behaviour_msgs::msg::ExecutionAuthority;
constexpr int64_t kNow = 10000000000LL;

Authority authority(bool hold = true, uint64_t epoch = 1, uint64_t sequence = 1)
{
  Authority value;
  value.header.stamp.sec = 10;
  value.session = "backend";
  value.epoch = epoch;
  value.route_revision = 2;
  value.sequence = sequence;
  value.hold = hold;
  return value;
}

TEST(ExecutionGate, RestartMustReconcileHoldBeforeAnActuatorAcceptsMotion)
{
  Gate gate(true);
  EXPECT_FALSE(gate.update(authority(false), kNow));
  EXPECT_FALSE(gate.permits("backend", 1, 2, 1, kNow, kNow));
  EXPECT_TRUE(gate.update(authority(), kNow));
  EXPECT_FALSE(gate.permits("backend", 1, 2, 1, kNow, kNow));
  EXPECT_TRUE(gate.update(authority(false, 1, 2), kNow));
  EXPECT_TRUE(gate.permits("backend", 1, 2, 2, kNow, kNow));
}

TEST(ExecutionGate, StopEpochRejectsLateCommandsAndTrajectories)
{
  Gate gate;
  gate.update(authority(false), kNow);
  EXPECT_TRUE(gate.permits("backend", 1, 2, 1, kNow, kNow));
  gate.update(authority(true, 2, 2), kNow);
  EXPECT_FALSE(gate.permits("backend", 1, 2, 1, kNow, kNow));
  EXPECT_FALSE(gate.update(authority(false, 1, 3), kNow));
  EXPECT_FALSE(gate.permits("backend", 2, 2, 2, kNow, kNow));
}

TEST(ExecutionGate, ReleaseRequiresNewPathEvenIfOldTrajectoryIsStillFresh)
{
  Gate gate;
  gate.update(authority(false), kNow);
  gate.update(authority(true, 1, 2), kNow);
  gate.update(authority(false, 1, 3), kNow);
  EXPECT_FALSE(gate.permits("backend", 1, 2, 1, kNow, kNow));
  EXPECT_TRUE(gate.permits("backend", 1, 2, 3, kNow, kNow));
  auto revised = authority(false, 1, 4);
  revised.route_revision = 3;
  gate.update(revised, kNow);
  EXPECT_FALSE(gate.permits("backend", 1, 2, 3, kNow, kNow));
  EXPECT_FALSE(gate.permits("backend", 1, 3, 3, kNow, kNow));
}

TEST(ExecutionGate, ReplayedOldGreenAndReceiptWatchdogCannotRefreshAuthority)
{
  Gate gate;
  const auto received = Gate::Steady::now();
  gate.update(authority(false), kNow, received);
  EXPECT_FALSE(gate.live(kNow + 600000000LL, received));
  EXPECT_FALSE(gate.live(kNow, received + std::chrono::seconds(1)));
  EXPECT_FALSE(gate.update(authority(false), kNow, received + std::chrono::seconds(1)));
  EXPECT_FALSE(gate.permits("backend", 1, 2, 1, kNow - 2000000000LL, kNow, received));
}

TEST(ExecutionGate, RestartRetiresPriorSessionAndRejectsUnownedOrFutureSequences)
{
  Gate gate;
  gate.update(authority(false), kNow);
  auto restarted = authority();
  restarted.session = "new-backend";
  EXPECT_TRUE(gate.update(restarted, kNow));
  EXPECT_FALSE(gate.update(authority(false, 9, 100), kNow));
  restarted.hold = false;
  ++restarted.sequence;
  gate.update(restarted, kNow);
  EXPECT_FALSE(gate.permits("backend", 1, 2, 2, kNow, kNow));
  EXPECT_FALSE(gate.permits("new-backend", 1, 2, 3, kNow, kNow));
  EXPECT_TRUE(gate.permits("new-backend", 1, 2, 2, kNow, kNow));
}

TEST(ExecutionGate, PausedSourceClockCannotBeRefreshedByNewReceiptOrSequence)
{
  Gate gate;
  const auto received = Gate::Steady::now();
  gate.update(authority(false), kNow, received);
  EXPECT_TRUE(gate.update(authority(false, 1, 2), kNow, received + std::chrono::seconds(1)));
  EXPECT_FALSE(gate.live(kNow, received + std::chrono::seconds(1)));
}

TEST(ExecutionGate, RestartAfterClockRewindCanReconcileFreshHold)
{
  Gate gate(true);
  gate.update(authority(), kNow);
  gate.update(authority(false, 1, 2), kNow);
  auto restarted = authority();
  restarted.session = "restarted-after-clock-reset";
  restarted.header.stamp.sec = 1;
  EXPECT_TRUE(gate.update(restarted, 1000000000LL));
  EXPECT_FALSE(gate.permits(restarted.session, 1, 2, 1, 1000000000LL, 1000000000LL));
  restarted.hold = false;
  ++restarted.sequence;
  gate.update(restarted, 1000000000LL);
  EXPECT_TRUE(gate.permits(restarted.session, 1, 2, 2, 1000000000LL, 1000000000LL));
  EXPECT_FALSE(gate.update(authority(false, 1, 3), 1000000000LL));
}
}  // namespace
