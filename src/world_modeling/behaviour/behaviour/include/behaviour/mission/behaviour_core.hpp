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

#ifndef BEHAVIOUR__MISSION__BEHAVIOUR_CORE_HPP_
#define BEHAVIOUR__MISSION__BEHAVIOUR_CORE_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace behaviour::mission
{
using Time = int64_t;  // Nanoseconds in the observation clock; never arrival/republish time.

enum class Phase : uint8_t
{
  Standby,
  PreparingRoute,
  RouteReady,
  Navigating,
  Rerouting,
  Stopping,
  Stopped,
  GoalReached
};

enum class Reason : uint16_t
{
  None,
  RestartReconciling,
  ReadyForGoal,
  ComputingRoute,
  AwaitingConfirmation,
  CommittingRoute,
  FollowingRoute,
  Rerouting,
  WaitingForHandoff,
  PreviewCancelled,
  RouteSolveFailed,
  CandidateInvalid,
  StaleWork,
  InvalidCommand,
  StopRequested,
  RouteCancelled,
  WaitingForStandstill,
  HoldVerified,
  ArrivalHolding,
  Arrived,
  RouteLost,
  RerouteFailedKeepRoute,
  CommitUncertain,
  ExecutionFault,
  CleanupPending,
  CleanupFailed,
  MotionDataStale
};

const char * toString(Phase phase);
const char * toString(Reason reason);

struct Token
{
  std::string session;
  uint64_t epoch{0};
  uint64_t request{0};
  bool operator==(const Token & other) const;

  bool operator!=(const Token & other) const
  {
    return !(*this == other);
  }
};

struct Goal
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct Candidate
{
  std::string id;
  uint64_t base_revision{0};
  uint64_t map_revision{0};
  int64_t start_lanelet{0};
  int64_t goal_lanelet{0};
};

// The owner passes source timestamps and the matching execution epoch. A held
// command alone is insufficient: both physical standstill and hold feedback are required.
class StandstillTracker
{
public:
  StandstillTracker(Time duration, Time max_age, double speed_threshold);
  bool observe(Time stamp, Time now, double speed, bool held);
  bool valid(Time now) const;
  void reset();

private:
  Time duration_;
  Time max_age_;
  double speed_threshold_;
  std::optional<Time> start_;
  std::optional<Time> last_;
  bool verified_{false};
};

struct SubmitGoal
{
  Goal goal;
};

struct Confirm
{
  std::string candidate_id;
};

struct CancelPreview
{};

struct Stop
{};

struct CancelActiveRoute
{};

struct Reset
{};

struct RouteComputed
{
  Token token;
  std::optional<Candidate> candidate;
};
enum class CommitOutcome
{
  Committed,
  Rejected,
  Unknown
};

struct CommitResult
{
  Token token;
  std::string candidate_id;
  CommitOutcome outcome;
  uint64_t revision{0};
};

struct MotionObserved
{
  uint64_t epoch;
  Time stamp;
  double speed;
  bool held;
};

struct RouteObserved
{
  uint64_t revision;
  Time stamp;
  bool usable;
  bool safe_handoff;
};

struct Arrived
{
  uint64_t revision;
};

struct CleanupResult
{
  Token token;
  bool success;
  uint64_t revision;
};

struct ExecutionFailed
{};

struct Tick
{
  Time now;
};

using Event = std::variant<
  SubmitGoal,
  Confirm,
  CancelPreview,
  Stop,
  CancelActiveRoute,
  Reset,
  RouteComputed,
  CommitResult,
  MotionObserved,
  RouteObserved,
  Arrived,
  CleanupResult,
  ExecutionFailed,
  Tick>;

// These are requests for side effects, not permission for callbacks to mutate phase.
// ROS and BT adapters execute them and return typed completion events to this core.
struct ComputeRoute
{
  Token token;
  Goal goal;
  uint64_t base_revision;
};

struct CommitRoute
{
  Token token;
  Candidate candidate;
};

struct InvalidateWork
{
  Token token;
};

struct RequestHold
{
  Token token;
};

struct Cleanup
{
  Token token;
  uint64_t revision;
};

using Effect = std::variant<ComputeRoute, CommitRoute, InvalidateWork, RequestHold, Cleanup>;

struct Snapshot
{
  Phase phase{Phase::Stopping};
  Reason reason{Reason::RestartReconciling};
  Token token;
  uint64_t route_revision{0};
  std::optional<Goal> destination;
  std::optional<Goal> pending_goal;
  std::optional<Candidate> candidate;
  bool commit_pending{false};
  bool cleanup_pending{false};
  bool hold{true};
  uint64_t version{0};
};

struct Result
{
  bool accepted;
  bool completed;
  Reason reason;
};

class BehaviourCore
{
public:
  explicit BehaviourCore(std::string session, Time now = 0);
  Result dispatch(const Event & event);

  const Snapshot & state() const
  {
    return state_;
  }

  std::vector<Effect> takeEffects();

private:
  Result handle(const SubmitGoal & event);
  Result handle(const Confirm & event);
  Result handle(const CancelPreview & event);
  Result handle(const Stop & event);
  Result handle(const CancelActiveRoute & event);
  Result handle(const Reset & event);
  Result handle(const RouteComputed & event);
  Result handle(const CommitResult & event);
  Result handle(const MotionObserved & event);
  Result handle(const RouteObserved & event);
  Result handle(const Arrived & event);
  Result handle(const CleanupResult & event);
  Result handle(const ExecutionFailed & event);
  Result handle(const Tick & event);
  Result accept(bool completed = false) const;
  Result reject(Reason reason) const;
  void beginRoute(const Goal & goal, bool reroute);
  void beginStop(Reason reason);
  void invalidate(bool new_epoch);
  void requestCleanup();
  void maybeCommit();
  void updateHold();
  bool usableRoute() const;
  bool fresh(Time stamp) const;

  Snapshot state_;
  std::vector<Effect> effects_;
  StandstillTracker standstill_;
  Time now_;
  Time operation_started_{0};
  Time hold_started_{0};
  Time route_stamp_{0};
  bool route_usable_{false};
  bool safe_handoff_{false};
  bool reconciling_{true};
  bool arriving_{false};
  Reason stop_reason_{Reason::StopRequested};
};
}  // namespace behaviour::mission

#endif  // BEHAVIOUR__MISSION__BEHAVIOUR_CORE_HPP_
