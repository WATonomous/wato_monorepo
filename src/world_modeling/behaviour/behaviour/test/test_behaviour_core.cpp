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

#include <limits>
#include <string>
#include <variant>
#include <vector>

#include "behaviour/mission/behaviour_core.hpp"

namespace behaviour::mission
{
namespace
{
constexpr Time kStep = 100000000;

class Mission : public testing::Test
{
protected:
  BehaviourCore core{"test-session", kStep};
  Time now{kStep};

  void advance(int count = 1)
  {
    now += count * kStep;
    core.dispatch(Tick{now});
  }

  void held(int count = 12)
  {
    for (int i = 0; i < count; ++i) {
      advance();
      core.dispatch(MotionObserved{core.state().token.epoch, now, 0.0, true});
    }
  }

  void standby()
  {
    held();
    ASSERT_TRUE(core.state().cleanup_pending);
    core.dispatch(CleanupResult{core.state().token, true, 1});
    ASSERT_EQ(core.state().phase, Phase::Standby);
    core.takeEffects();
  }

  Candidate candidate(const std::string & id = "candidate-A")
  {
    return Candidate{id, core.state().route_revision, 1, 101, 102};
  }

  void ready()
  {
    standby();
    ASSERT_TRUE(core.dispatch(SubmitGoal{Goal{10, 20, 0}}).accepted);
    core.dispatch(RouteComputed{core.state().token, candidate()});
    ASSERT_EQ(core.state().phase, Phase::RouteReady);
  }

  void navigating()
  {
    ready();
    ASSERT_TRUE(core.dispatch(Confirm{"candidate-A"}).accepted);
    const auto token = core.state().token;
    core.dispatch(CommitResult{token, "candidate-A", CommitOutcome::Committed, 2});
    core.dispatch(RouteObserved{2, now, true, true});
    ASSERT_EQ(core.state().phase, Phase::Navigating);
    ASSERT_FALSE(core.state().hold);
    core.takeEffects();
  }
};

TEST_F(Mission, RestartRequiresPhysicalStandstillHoldAndCleanup)
{
  EXPECT_EQ(core.state().phase, Phase::Stopping);
  EXPECT_TRUE(core.state().hold);
  EXPECT_FALSE(core.dispatch(SubmitGoal{Goal{1, 2, 0}}).accepted);
  held();
  ASSERT_TRUE(core.state().cleanup_pending);
  EXPECT_EQ(core.state().phase, Phase::Stopping);
  core.dispatch(CleanupResult{core.state().token, true, 7});
  EXPECT_EQ(core.state().phase, Phase::Standby);
  EXPECT_EQ(core.state().route_revision, 7u);
}

TEST_F(Mission, HoldCommandWithoutMotionFeedbackCannotFinishStartup)
{
  advance(100);
  EXPECT_EQ(core.state().phase, Phase::Stopping);
  EXPECT_FALSE(core.state().cleanup_pending);
}

TEST_F(Mission, ReplacedGoalRejectsLateReplyAndOldConfirmation)
{
  standby();
  core.dispatch(SubmitGoal{Goal{10, 20, 0}});
  const auto a = core.state().token;
  core.dispatch(SubmitGoal{Goal{30, 40, 0}});
  const auto b = core.state().token;
  EXPECT_NE(a, b);
  EXPECT_FALSE(core.dispatch(RouteComputed{a, candidate("A")}).accepted);
  EXPECT_FALSE(core.state().candidate.has_value());
  core.dispatch(RouteComputed{b, candidate("B")});
  ASSERT_TRUE(core.state().candidate.has_value());
  EXPECT_EQ(core.state().candidate->id, "B");
  EXPECT_FALSE(core.dispatch(Confirm{"A"}).accepted);
  EXPECT_TRUE(core.dispatch(Confirm{"B"}).accepted);
}

TEST_F(Mission, ReplacingDisplayedCandidateClearsGeometryIdentityImmediately)
{
  ready();
  core.dispatch(SubmitGoal{Goal{30, 40, 0}});
  EXPECT_EQ(core.state().phase, Phase::PreparingRoute);
  EXPECT_FALSE(core.state().candidate.has_value());
  EXPECT_FALSE(core.dispatch(Confirm{"candidate-A"}).accepted);
}

TEST_F(Mission, CancelInvalidatesPendingReplyAndClearsPreview)
{
  ready();
  const auto old = core.state().token;
  EXPECT_TRUE(core.dispatch(CancelPreview{}).completed);
  EXPECT_EQ(core.state().phase, Phase::Standby);
  EXPECT_FALSE(core.state().candidate.has_value());
  EXPECT_FALSE(core.state().pending_goal.has_value());
  EXPECT_FALSE(core.dispatch(RouteComputed{old, candidate()}).accepted);
  EXPECT_FALSE(core.dispatch(Confirm{"candidate-A"}).accepted);
}

TEST_F(Mission, SolveFailureClearsPendingGoal)
{
  standby();
  core.dispatch(SubmitGoal{Goal{10, 20, 0}});
  core.dispatch(RouteComputed{core.state().token, std::nullopt});
  EXPECT_EQ(core.state().phase, Phase::Standby);
  EXPECT_EQ(core.state().reason, Reason::RouteSolveFailed);
  EXPECT_FALSE(core.state().pending_goal.has_value());
}

TEST_F(Mission, ConfirmWaitsForExactAcknowledgmentAndNewRevisionGuidance)
{
  ready();
  core.dispatch(Confirm{"candidate-A"});
  EXPECT_TRUE(core.state().commit_pending);
  EXPECT_EQ(core.state().phase, Phase::RouteReady);
  EXPECT_TRUE(core.state().hold);
  EXPECT_FALSE(
    core.dispatch(CommitResult{core.state().token, "other-candidate", CommitOutcome::Committed, 2}).accepted);
  core.dispatch(CommitResult{core.state().token, "candidate-A", CommitOutcome::Committed, 2});
  EXPECT_EQ(core.state().phase, Phase::Navigating);
  EXPECT_TRUE(core.state().hold);
  EXPECT_FALSE(core.dispatch(RouteObserved{1, now, true, true}).accepted);
  core.dispatch(RouteObserved{2, now, true, true});
  EXPECT_FALSE(core.state().hold);
}

TEST_F(Mission, StopRacingConfirmCannotRestartMotion)
{
  ready();
  core.dispatch(Confirm{"candidate-A"});
  const auto old = core.state().token;
  const auto revision = core.state().route_revision;
  core.dispatch(Stop{});
  EXPECT_EQ(core.state().phase, Phase::Stopping);
  EXPECT_TRUE(core.state().hold);
  EXPECT_GT(core.state().token.epoch, old.epoch);
  EXPECT_FALSE(core.dispatch(CommitResult{old, "candidate-A", CommitOutcome::Committed, 2}).accepted);
  EXPECT_FALSE(core.dispatch(Confirm{"candidate-A"}).accepted);
  EXPECT_EQ(core.state().route_revision, revision);
  EXPECT_TRUE(core.state().hold);
}

TEST_F(Mission, StopBeforeConfirmRejectsConfirm)
{
  ready();
  core.dispatch(Stop{});
  EXPECT_FALSE(core.dispatch(Confirm{"candidate-A"}).accepted);
  EXPECT_EQ(core.state().phase, Phase::Stopping);
}

TEST_F(Mission, StopDuringStartupPreventsAutomaticStandby)
{
  core.dispatch(Stop{});
  held();
  EXPECT_EQ(core.state().phase, Phase::Stopped);
  EXPECT_FALSE(core.state().cleanup_pending);
}

TEST_F(Mission, StopDuringResetInvalidatesCleanupCompletion)
{
  standby();
  core.dispatch(Stop{});
  held();
  core.dispatch(Reset{});
  held();
  ASSERT_TRUE(core.state().cleanup_pending);
  const auto old = core.state().token;
  core.dispatch(Stop{});
  EXPECT_FALSE(core.dispatch(CleanupResult{old, true, 3}).accepted);
  held();
  EXPECT_EQ(core.state().phase, Phase::Stopped);
}

TEST_F(Mission, LostCommitAcknowledgmentHoldsAndRequiresExplicitReset)
{
  ready();
  core.dispatch(Confirm{"candidate-A"});
  advance(101);
  EXPECT_EQ(core.state().phase, Phase::Stopping);
  EXPECT_EQ(core.state().reason, Reason::CommitUncertain);
  EXPECT_TRUE(core.state().hold);
  held();
  EXPECT_EQ(core.state().phase, Phase::Stopped);
  EXPECT_EQ(core.state().reason, Reason::CommitUncertain);
}

TEST_F(Mission, RejectedCandidateGetsReplacementAndFreshApproval)
{
  ready();
  core.dispatch(Confirm{"candidate-A"});
  const auto old = core.state().token;
  core.dispatch(CommitResult{old, "candidate-A", CommitOutcome::Rejected, 1});
  EXPECT_EQ(core.state().phase, Phase::PreparingRoute);
  EXPECT_FALSE(core.state().candidate.has_value());
  core.dispatch(RouteComputed{core.state().token, candidate("B")});
  EXPECT_EQ(core.state().phase, Phase::RouteReady);
  EXPECT_FALSE(core.state().commit_pending);
  EXPECT_FALSE(core.dispatch(Confirm{"candidate-A"}).accepted);
  EXPECT_TRUE(core.dispatch(Confirm{"B"}).accepted);
}

TEST_F(Mission, RerouteUsesOldGuidanceAndCommitsAtVerifiedHandoff)
{
  navigating();
  core.dispatch(RouteObserved{2, now, true, false});
  core.dispatch(SubmitGoal{Goal{30, 40, 0}});
  EXPECT_EQ(core.state().phase, Phase::Rerouting);
  EXPECT_FALSE(core.state().hold);
  core.dispatch(RouteComputed{core.state().token, candidate("B")});
  EXPECT_FALSE(core.state().commit_pending);
  EXPECT_EQ(core.state().reason, Reason::WaitingForHandoff);
  core.dispatch(RouteObserved{2, now, true, true});
  EXPECT_TRUE(core.state().commit_pending);
  core.dispatch(CommitResult{core.state().token, "B", CommitOutcome::Committed, 3});
  EXPECT_EQ(core.state().phase, Phase::Navigating);
  ASSERT_TRUE(core.state().destination.has_value());
  EXPECT_DOUBLE_EQ(core.state().destination->x, 30);
  EXPECT_TRUE(core.state().hold);
  core.dispatch(RouteObserved{3, now, true, true});
  EXPECT_FALSE(core.state().hold);
}

TEST_F(Mission, RerouteHoldsWhenOldGuidanceExpires)
{
  navigating();
  core.dispatch(SubmitGoal{Goal{30, 40, 0}});
  advance(6);
  EXPECT_TRUE(core.state().hold);
  EXPECT_EQ(core.state().phase, Phase::Rerouting);
}

TEST_F(Mission, FailedRerouteOnlyKeepsVerifiedUsableRoute)
{
  navigating();
  core.dispatch(SubmitGoal{Goal{30, 40, 0}});
  core.dispatch(RouteComputed{core.state().token, std::nullopt});
  EXPECT_EQ(core.state().phase, Phase::Navigating);
  EXPECT_EQ(core.state().reason, Reason::RerouteFailedKeepRoute);
  EXPECT_FALSE(core.state().hold);
  core.dispatch(SubmitGoal{Goal{30, 40, 0}});
  advance(6);
  core.dispatch(RouteComputed{core.state().token, std::nullopt});
  EXPECT_EQ(core.state().phase, Phase::Stopping);
  EXPECT_TRUE(core.state().hold);
}

TEST_F(Mission, VerifiedRouteLossStartsReroutingWhileHeld)
{
  navigating();
  core.dispatch(RouteObserved{2, now, false, false});
  EXPECT_EQ(core.state().phase, Phase::Rerouting);
  EXPECT_TRUE(core.state().hold);
  EXPECT_TRUE(core.state().destination.has_value());
}

TEST_F(Mission, CancelActiveRouteStopsWithoutClearingLiveRoute)
{
  navigating();
  core.dispatch(CancelActiveRoute{});
  EXPECT_EQ(core.state().phase, Phase::Stopping);
  EXPECT_EQ(core.state().reason, Reason::RouteCancelled);
  EXPECT_TRUE(core.state().destination.has_value());
  EXPECT_EQ(core.state().route_revision, 2u);
  for (const auto & effect : core.takeEffects()) {
    EXPECT_FALSE(std::holds_alternative<Cleanup>(effect));
  }
  held();
  EXPECT_EQ(core.state().phase, Phase::Stopped);
  EXPECT_EQ(core.state().reason, Reason::RouteCancelled);
}

TEST_F(Mission, CancelRerouteRetainsLiveRouteOnlyIfUsable)
{
  navigating();
  core.dispatch(SubmitGoal{Goal{30, 40, 0}});
  core.dispatch(CancelPreview{});
  EXPECT_EQ(core.state().phase, Phase::Navigating);
  EXPECT_EQ(core.state().route_revision, 2u);
  core.dispatch(SubmitGoal{Goal{30, 40, 0}});
  advance(6);
  core.dispatch(CancelPreview{});
  EXPECT_EQ(core.state().phase, Phase::Stopping);
}

TEST_F(Mission, ArrivalRequiresFreshPostHoldStandstill)
{
  navigating();
  EXPECT_FALSE(core.dispatch(Arrived{1}).accepted);
  core.dispatch(Arrived{2});
  EXPECT_EQ(core.state().phase, Phase::Navigating);
  EXPECT_TRUE(core.state().hold);
  core.dispatch(MotionObserved{core.state().token.epoch, now, 0, true});
  EXPECT_EQ(core.state().phase, Phase::Navigating);
  held();
  EXPECT_EQ(core.state().phase, Phase::GoalReached);
  EXPECT_TRUE(core.state().hold);
  EXPECT_TRUE(core.state().destination.has_value());
}

TEST_F(Mission, TerminalMissionNeedsExplicitResetAndCleanup)
{
  navigating();
  core.dispatch(Stop{});
  EXPECT_FALSE(core.dispatch(Reset{}).accepted);
  held();
  EXPECT_EQ(core.state().phase, Phase::Stopped);
  EXPECT_FALSE(core.dispatch(SubmitGoal{Goal{1, 2, 0}}).accepted);
  advance(6);
  EXPECT_FALSE(core.dispatch(Reset{}).accepted);
  held();
  EXPECT_TRUE(core.dispatch(Reset{}).accepted);
  EXPECT_TRUE(core.state().hold);
  held();
  EXPECT_TRUE(core.state().cleanup_pending);
  core.dispatch(CleanupResult{core.state().token, true, 3});
  EXPECT_EQ(core.state().phase, Phase::Standby);
  EXPECT_FALSE(core.state().destination.has_value());
  EXPECT_TRUE(core.state().hold);
}

TEST_F(Mission, CleanupFailureRemainsHeldAndRetryable)
{
  held();
  core.dispatch(CleanupResult{core.state().token, false, 1});
  EXPECT_EQ(core.state().phase, Phase::Stopped);
  EXPECT_EQ(core.state().reason, Reason::CleanupFailed);
  EXPECT_TRUE(core.state().hold);
  EXPECT_TRUE(core.dispatch(Reset{}).accepted);
}

TEST_F(Mission, CleanupTimeoutRejectsLateAcknowledgmentAndRequiresFreshReset)
{
  held();
  ASSERT_TRUE(core.state().cleanup_pending);
  const auto old = core.state().token;
  advance(101);
  EXPECT_EQ(core.state().phase, Phase::Stopped);
  EXPECT_EQ(core.state().reason, Reason::CleanupFailed);
  EXPECT_FALSE(core.state().cleanup_pending);
  EXPECT_FALSE(core.dispatch(CleanupResult{old, true, 9}).accepted);
  EXPECT_FALSE(core.dispatch(Reset{}).accepted);
  held();
  EXPECT_TRUE(core.dispatch(Reset{}).accepted);
  EXPECT_NE(core.state().token, old);
  held();
  ASSERT_TRUE(core.state().cleanup_pending);
  EXPECT_TRUE(core.dispatch(CleanupResult{core.state().token, true, 9}).accepted);
  EXPECT_EQ(core.state().phase, Phase::Standby);
}

TEST_F(Mission, OldEpochMotionCannotCompleteStop)
{
  navigating();
  const auto old = core.state().token;
  core.dispatch(Stop{});
  for (int i = 0; i < 12; ++i) {
    advance();
    core.dispatch(MotionObserved{old.epoch, now, 0.0, true});
  }
  EXPECT_EQ(core.state().phase, Phase::Stopping);
}

TEST_F(Mission, ClockRewindInvalidatesPriorWorkAndHolds)
{
  navigating();
  const auto old = core.state().token;
  core.dispatch(Tick{1});
  EXPECT_EQ(core.state().phase, Phase::Stopping);
  EXPECT_GT(core.state().token.epoch, old.epoch);
  EXPECT_TRUE(core.state().hold);
}

TEST(Standstill, RepeatedSampleDoesNotAdvanceDwell)
{
  StandstillTracker tracker(10 * kStep, 5 * kStep, 0.1);
  for (int i = 1; i < 30; ++i) {
    EXPECT_FALSE(tracker.observe(kStep, i * kStep, 0.0, true));
  }
}

TEST(Standstill, MotionExcursionInvalidAndOutOfOrderDataResetDwell)
{
  StandstillTracker tracker(10 * kStep, 5 * kStep, 0.1);
  for (int i = 1; i <= 11; ++i) {
    tracker.observe(i * kStep, i * kStep, 0.0, true);
  }
  EXPECT_TRUE(tracker.valid(11 * kStep));
  EXPECT_FALSE(tracker.observe(12 * kStep, 12 * kStep, 0.2, true));
  EXPECT_FALSE(tracker.observe(13 * kStep, 13 * kStep, 0.0, true));
  EXPECT_FALSE(tracker.observe(12 * kStep, 13 * kStep, 0.0, true));
  EXPECT_FALSE(tracker.observe(14 * kStep, 14 * kStep, std::numeric_limits<double>::quiet_NaN(), true));
  EXPECT_FALSE(tracker.observe(15 * kStep, 15 * kStep, 0, false));
  EXPECT_FALSE(tracker.observe(20 * kStep, 16 * kStep, 0, true));
}

TEST(Standstill, DataGapAndFreshnessExpiryResetDwell)
{
  StandstillTracker tracker(10 * kStep, 5 * kStep, 0.1);
  tracker.observe(kStep, kStep, 0, true);
  EXPECT_FALSE(tracker.observe(10 * kStep, 10 * kStep, 0, true));
  for (int i = 11; i <= 20; ++i) {
    tracker.observe(i * kStep, i * kStep, 0, true);
  }
  EXPECT_TRUE(tracker.valid(20 * kStep));
  EXPECT_FALSE(tracker.valid(26 * kStep));
}
}  // namespace
}  // namespace behaviour::mission
