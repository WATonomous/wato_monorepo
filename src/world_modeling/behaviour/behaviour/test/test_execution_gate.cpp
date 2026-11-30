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
#include "behaviour_msgs/execution_intent.hpp"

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
  EXPECT_FALSE(gate.permits("backend", 1, 2, 0, 1, kNow, kNow));
  EXPECT_TRUE(gate.update(authority(), kNow));
  EXPECT_FALSE(gate.permits("backend", 1, 2, 0, 1, kNow, kNow));
  EXPECT_TRUE(gate.update(authority(false, 1, 2), kNow));
  EXPECT_TRUE(gate.permits("backend", 1, 2, 0, 2, kNow, kNow));
}

TEST(ExecutionGate, StopEpochRejectsLateCommandsAndTrajectories)
{
  Gate gate;
  gate.update(authority(false), kNow);
  EXPECT_TRUE(gate.permits("backend", 1, 2, 0, 1, kNow, kNow));
  gate.update(authority(true, 2, 2), kNow);
  EXPECT_FALSE(gate.permits("backend", 1, 2, 0, 1, kNow, kNow));
  EXPECT_FALSE(gate.update(authority(false, 1, 3), kNow));
  EXPECT_FALSE(gate.permits("backend", 2, 2, 0, 2, kNow, kNow));
}

TEST(ExecutionGate, ReleaseRequiresNewPathEvenIfOldTrajectoryIsStillFresh)
{
  Gate gate;
  gate.update(authority(false), kNow);
  gate.update(authority(true, 1, 2), kNow);
  gate.update(authority(false, 1, 3), kNow);
  EXPECT_FALSE(gate.permits("backend", 1, 2, 0, 1, kNow, kNow));
  EXPECT_TRUE(gate.permits("backend", 1, 2, 0, 3, kNow, kNow));
  auto revised = authority(false, 1, 4);
  revised.route_revision = 3;
  gate.update(revised, kNow);
  EXPECT_FALSE(gate.permits("backend", 1, 2, 0, 3, kNow, kNow));
  EXPECT_FALSE(gate.permits("backend", 1, 3, 0, 3, kNow, kNow));
}

TEST(ExecutionGate, ReplayedOldGreenAndReceiptWatchdogCannotRefreshAuthority)
{
  Gate gate;
  const auto received = Gate::Steady::now();
  gate.update(authority(false), kNow, received);
  EXPECT_FALSE(gate.live(kNow + 600000000LL, received));
  EXPECT_FALSE(gate.live(kNow, received + std::chrono::seconds(1)));
  EXPECT_FALSE(gate.update(authority(false), kNow, received + std::chrono::seconds(1)));
  EXPECT_FALSE(gate.permits("backend", 1, 2, 0, 1, kNow - 2000000000LL, kNow, received));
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
  EXPECT_FALSE(gate.permits("backend", 1, 2, 0, 2, kNow, kNow));
  EXPECT_FALSE(gate.permits("new-backend", 1, 2, 0, 3, kNow, kNow));
  EXPECT_TRUE(gate.permits("new-backend", 1, 2, 0, 2, kNow, kNow));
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
  EXPECT_FALSE(gate.permits(restarted.session, 1, 2, 0, 1, 1000000000LL, 1000000000LL));
  restarted.hold = false;
  ++restarted.sequence;
  gate.update(restarted, 1000000000LL);
  EXPECT_TRUE(gate.permits(restarted.session, 1, 2, 0, 2, 1000000000LL, 1000000000LL));
  EXPECT_FALSE(gate.update(authority(false, 1, 3), 1000000000LL));
}

TEST(ExecutionGate, EveryConstraintChangeRequiresTheMatchingNewPathGeneration)
{
  Gate gate;
  gate.update(authority(false), kNow);
  EXPECT_TRUE(gate.permits("backend", 1, 2, 0, 1, kNow, kNow));
  auto stop = authority(false, 1, 2);
  stop.constraint_generation = 1;
  stop.constraint.active = true;
  EXPECT_TRUE(gate.update(stop, kNow));
  EXPECT_FALSE(gate.permits("backend", 1, 2, 0, 2, kNow, kNow));
  EXPECT_FALSE(gate.permits("backend", 1, 2, 1, 1, kNow, kNow));
  EXPECT_TRUE(gate.permits("backend", 1, 2, 1, 2, kNow, kNow));
  auto release = authority(false, 1, 3);
  release.constraint_generation = 2;
  EXPECT_TRUE(gate.update(release, kNow));
  EXPECT_FALSE(gate.permits("backend", 1, 2, 1, 3, kNow, kNow));
  EXPECT_TRUE(gate.permits("backend", 1, 2, 2, 3, kNow, kNow));
  EXPECT_FALSE(gate.update(stop, kNow));
  stop.sequence = 100;
  EXPECT_FALSE(gate.update(stop, kNow));  // A new heartbeat cannot roll back a constraint generation.
}

TEST(ExecutionIntent, AssociationJitterCannotChooseAnUnrelatedMovement)
{
  auto value = authority(false);
  value.route_lanelet_ids = {101, 102, 103};
  behaviour_msgs::msg::ExecuteBehaviour command;
  command.behaviour = "follow lane";
  command.preferred_lanelet_ids = {201, 202};
  behaviour_msgs::authorizeIntent(value, command);
  EXPECT_EQ(command.behaviour, "follow route");
  EXPECT_EQ(command.preferred_lanelet_ids, value.route_lanelet_ids);
  EXPECT_FALSE(behaviour_msgs::pathMatchesIntent(value, command, {101, 201}));
  EXPECT_TRUE(behaviour_msgs::pathMatchesIntent(value, command, {102, 103}));
}

TEST(ExecutionIntent, ExplicitSafeLaneChangeAndVerifiedDetourRemainAvailable)
{
  auto value = authority(false);
  value.route_lanelet_ids = {101, 102, 103};
  value.detour_lanelet_ids = {201, 202};
  behaviour_msgs::msg::ExecuteBehaviour command;
  command.behaviour = "lane change right";
  command.preferred_lanelet_ids = {102, 103, 999};
  behaviour_msgs::authorizeIntent(value, command);
  EXPECT_EQ(command.behaviour, "lane change right");
  EXPECT_EQ(command.preferred_lanelet_ids, (std::vector<int64_t>{102, 103}));
  EXPECT_TRUE(behaviour_msgs::pathMatchesIntent(value, command, {102, 103}));
  command.behaviour = "overtake: follow lane";
  command.preferred_lanelet_ids = {201, 202};
  behaviour_msgs::authorizeIntent(value, command);
  EXPECT_TRUE(behaviour_msgs::pathMatchesIntent(value, command, {201, 202}));
  value.detour_lanelet_ids.clear();
  EXPECT_FALSE(behaviour_msgs::pathMatchesIntent(value, command, {201, 202}));
  behaviour_msgs::authorizeIntent(value, command);
  EXPECT_EQ(command.behaviour, "follow route");
}

TEST(ExecutionIntent, OldGraphCannotUseRouteIdsInTheWrongTraversalOrder)
{
  auto value = authority(false);
  value.route_lanelet_ids = {101, 102, 103, 201};
  behaviour_msgs::msg::ExecuteBehaviour command;
  command.behaviour = "follow route";
  EXPECT_FALSE(behaviour_msgs::pathMatchesIntent(value, command, {101, 201}));
  value.hold = true;
  command.preferred_lanelet_ids = {101};
  behaviour_msgs::authorizeIntent(value, command);
  EXPECT_EQ(command.behaviour, "standby");
}
}  // namespace

TEST(ExecutionIntent, ExistingOvertakeDivergeAndMergeNamesGenerateLateralPaths)
{
  for (const auto & name :
       {"overtake: pull out left",
        "overtake: pull out right",
        "overtake: merge back left",
        "overtake: merge back right"})
  {
    EXPECT_TRUE(behaviour_msgs::laneChangeIntent(name));
    EXPECT_TRUE(behaviour_msgs::detourIntent(name));
  }
  EXPECT_FALSE(behaviour_msgs::laneChangeIntent("overtake: follow lane"));
  EXPECT_FALSE(behaviour_msgs::laneChangeIntent("follow route"));
}
