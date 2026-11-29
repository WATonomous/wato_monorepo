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

#include "behaviour/mission/behaviour_core.hpp"

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace behaviour::mission
{
namespace
{
constexpr Time kFreshness = 500000000;
constexpr Time kStopDwell = 1000000000;
constexpr Time kOperationTimeout = 10000000000;
}  // namespace

const char * toString(Phase phase)
{
  switch (phase) {
    case Phase::Standby:
      return "Standby";
    case Phase::PreparingRoute:
      return "PreparingRoute";
    case Phase::RouteReady:
      return "RouteReady";
    case Phase::Navigating:
      return "Navigating";
    case Phase::Rerouting:
      return "Rerouting";
    case Phase::Stopping:
      return "Stopping";
    case Phase::Stopped:
      return "Stopped";
    case Phase::GoalReached:
      return "GoalReached";
  }
  return "Unknown";
}

const char * toString(Reason reason)
{
  switch (reason) {
    case Reason::None:
      return "NONE";
    case Reason::RestartReconciling:
      return "RESTART_RECONCILING";
    case Reason::ReadyForGoal:
      return "READY_FOR_GOAL";
    case Reason::ComputingRoute:
      return "COMPUTING_ROUTE";
    case Reason::AwaitingConfirmation:
      return "AWAITING_CONFIRMATION";
    case Reason::CommittingRoute:
      return "COMMITTING_ROUTE";
    case Reason::FollowingRoute:
      return "FOLLOWING_ROUTE";
    case Reason::Rerouting:
      return "REROUTING";
    case Reason::WaitingForHandoff:
      return "WAITING_FOR_HANDOFF";
    case Reason::PreviewCancelled:
      return "PREVIEW_CANCELLED";
    case Reason::RouteSolveFailed:
      return "ROUTE_SOLVE_FAILED";
    case Reason::CandidateInvalid:
      return "CANDIDATE_INVALID";
    case Reason::StaleWork:
      return "STALE_WORK";
    case Reason::InvalidCommand:
      return "INVALID_COMMAND";
    case Reason::StopRequested:
      return "STOP_REQUESTED";
    case Reason::RouteCancelled:
      return "ROUTE_CANCELLED";
    case Reason::WaitingForStandstill:
      return "WAITING_FOR_STANDSTILL";
    case Reason::HoldVerified:
      return "HOLD_VERIFIED";
    case Reason::ArrivalHolding:
      return "ARRIVAL_HOLDING";
    case Reason::Arrived:
      return "ARRIVED";
    case Reason::RouteLost:
      return "ROUTE_LOST";
    case Reason::RerouteFailedKeepRoute:
      return "REROUTE_FAILED_KEEP_ROUTE";
    case Reason::CommitUncertain:
      return "COMMIT_UNCERTAIN";
    case Reason::ExecutionFault:
      return "EXECUTION_FAULT";
    case Reason::CleanupPending:
      return "CLEANUP_PENDING";
    case Reason::CleanupFailed:
      return "CLEANUP_FAILED";
    case Reason::MotionDataStale:
      return "MOTION_DATA_STALE";
  }
  return "UNKNOWN";
}

bool Token::operator==(const Token & other) const
{
  return session == other.session && epoch == other.epoch && request == other.request;
}

StandstillTracker::StandstillTracker(Time duration, Time max_age, double speed_threshold)
: duration_(duration)
, max_age_(max_age)
, speed_threshold_(speed_threshold)
{
  if (duration < 0 || max_age <= 0 || !std::isfinite(speed_threshold) || speed_threshold < 0) {
    throw std::invalid_argument("Invalid standstill limits");
  }
}

void StandstillTracker::reset()
{
  start_.reset();
  last_.reset();
  verified_ = false;
}

bool StandstillTracker::observe(Time stamp, Time now, double speed, bool held)
{
  if (
    stamp <= 0 || stamp > now || now - stamp > max_age_ || !std::isfinite(speed) ||
    std::abs(speed) > speed_threshold_ || !held)
  {
    reset();
    return false;
  }
  if (last_ && stamp < *last_) {
    reset();
    return false;
  }
  if (last_ && stamp == *last_) {
    return valid(now);  // A repeated sample cannot advance dwell.
  }
  if (last_ && stamp - *last_ > max_age_) {
    reset();
  }
  if (!start_) {
    start_ = stamp;
  }
  last_ = stamp;
  verified_ = stamp - *start_ >= duration_;
  return valid(now);
}

bool StandstillTracker::valid(Time now) const
{
  return verified_ && last_ && now >= *last_ && now - *last_ <= max_age_;
}

BehaviourCore::BehaviourCore(std::string session, Time now)
: standstill_(kStopDwell, kFreshness, 0.1)
, now_(now)
, hold_started_(now)
{
  if (session.empty()) {
    throw std::invalid_argument("Mission session must be unique and nonempty");
  }
  state_.token = Token{std::move(session), 1, 1};
  effects_.push_back(RequestHold{state_.token});
  effects_.push_back(InvalidateWork{state_.token});
}

Result BehaviourCore::dispatch(const Event & event)
{
  auto result = std::visit([this](const auto & value) { return handle(value); }, event);
  updateHold();
  if (result.accepted) {
    ++state_.version;
  }
  return result;
}

std::vector<Effect> BehaviourCore::takeEffects()
{
  auto effects = std::move(effects_);
  effects_.clear();
  return effects;
}

Result BehaviourCore::accept(bool completed) const
{
  return {true, completed, state_.reason};
}

Result BehaviourCore::reject(Reason reason) const
{
  return {false, false, reason};
}

bool BehaviourCore::fresh(Time stamp) const
{
  return stamp > 0 && stamp <= now_ && now_ - stamp <= kFreshness;
}

bool BehaviourCore::usableRoute() const
{
  return state_.destination && route_usable_ && fresh(route_stamp_);
}

void BehaviourCore::updateHold()
{
  state_.hold =
    arriving_ || !((state_.phase == Phase::Navigating || state_.phase == Phase::Rerouting) && usableRoute());
}

void BehaviourCore::invalidate(bool new_epoch)
{
  if (new_epoch) {
    ++state_.token.epoch;
    standstill_.reset();
    hold_started_ = now_;
  }
  ++state_.token.request;
  state_.candidate.reset();
  state_.pending_goal.reset();
  state_.commit_pending = false;
  effects_.push_back(InvalidateWork{state_.token});
}

void BehaviourCore::beginRoute(const Goal & goal, bool reroute)
{
  invalidate(false);
  state_.pending_goal = goal;
  state_.phase = reroute ? Phase::Rerouting : Phase::PreparingRoute;
  state_.reason = reroute ? Reason::Rerouting : Reason::ComputingRoute;
  operation_started_ = now_;
  effects_.push_back(ComputeRoute{state_.token, goal, state_.route_revision});
}

Result BehaviourCore::handle(const SubmitGoal & event)
{
  if (
    !std::isfinite(event.goal.x) || !std::isfinite(event.goal.y) || !std::isfinite(event.goal.z) || arriving_ ||
    state_.cleanup_pending || state_.commit_pending || state_.phase == Phase::Stopping ||
    state_.phase == Phase::Stopped || state_.phase == Phase::GoalReached)
  {
    return reject(Reason::InvalidCommand);
  }
  beginRoute(event.goal, state_.destination.has_value());
  return accept();
}

void BehaviourCore::maybeCommit()
{
  if (!state_.candidate || state_.commit_pending) {
    return;
  }
  if (state_.phase == Phase::Rerouting && !(fresh(route_stamp_) && safe_handoff_)) {
    state_.reason = Reason::WaitingForHandoff;
    return;
  }
  state_.commit_pending = true;
  state_.reason = Reason::CommittingRoute;
  operation_started_ = now_;
  effects_.push_back(CommitRoute{state_.token, *state_.candidate});
}

Result BehaviourCore::handle(const Confirm & event)
{
  if (
    state_.phase != Phase::RouteReady || !state_.candidate || event.candidate_id != state_.candidate->id ||
    state_.commit_pending)
  {
    return reject(Reason::CandidateInvalid);
  }
  maybeCommit();
  return accept();
}

Result BehaviourCore::handle(const CancelPreview &)
{
  if (
    state_.commit_pending ||
    (state_.phase != Phase::PreparingRoute && state_.phase != Phase::RouteReady && state_.phase != Phase::Rerouting))
  {
    return reject(Reason::InvalidCommand);
  }
  invalidate(false);
  if (state_.destination && !usableRoute()) {
    beginStop(Reason::RouteLost);
  } else {
    state_.phase = state_.destination ? Phase::Navigating : Phase::Standby;
    state_.reason = Reason::PreviewCancelled;
  }
  return accept(true);
}

void BehaviourCore::beginStop(Reason reason)
{
  // The hold effect precedes the world-model invalidation. Neither operation clears a live route.
  invalidate(true);
  effects_.insert(effects_.end() - 1, RequestHold{state_.token});
  state_.phase = Phase::Stopping;
  state_.cleanup_pending = false;
  state_.reason = reason;
  stop_reason_ = reason;
  reconciling_ = false;
  arriving_ = false;
}

Result BehaviourCore::handle(const Stop &)
{
  if (state_.phase == Phase::Stopped || state_.phase == Phase::GoalReached) {
    return accept(true);
  }
  if (state_.phase != Phase::Stopping || reconciling_) {
    beginStop(Reason::StopRequested);
  }
  return accept();
}

Result BehaviourCore::handle(const CancelActiveRoute &)
{
  if (!state_.destination || state_.phase == Phase::Stopped || state_.phase == Phase::GoalReached) {
    return reject(Reason::InvalidCommand);
  }
  if (state_.phase != Phase::Stopping || reconciling_) {
    beginStop(Reason::RouteCancelled);
  }
  return accept();
}

void BehaviourCore::requestCleanup()
{
  state_.cleanup_pending = true;
  state_.reason = Reason::CleanupPending;
  operation_started_ = now_;
  effects_.push_back(Cleanup{state_.token, state_.route_revision});
}

Result BehaviourCore::handle(const Reset &)
{
  if (
    (state_.phase != Phase::Stopped && state_.phase != Phase::GoalReached) || !standstill_.valid(now_) ||
    state_.cleanup_pending)
  {
    return reject(Reason::InvalidCommand);
  }
  invalidate(true);
  effects_.insert(effects_.end() - 1, RequestHold{state_.token});
  // Cleanup begins only after fresh hold feedback for this new epoch.
  reconciling_ = true;
  state_.phase = Phase::Stopping;
  state_.reason = Reason::WaitingForStandstill;
  return accept();
}

Result BehaviourCore::handle(const RouteComputed & event)
{
  if (
    event.token != state_.token || (state_.phase != Phase::PreparingRoute && state_.phase != Phase::Rerouting) ||
    state_.candidate)
  {
    return reject(Reason::StaleWork);
  }
  if (
    !event.candidate || event.candidate->id.empty() || event.candidate->base_revision != state_.route_revision ||
    event.candidate->start_lanelet == 0 || event.candidate->goal_lanelet == 0)
  {
    invalidate(false);
    if (state_.destination && !usableRoute()) {
      beginStop(Reason::RouteLost);
    } else {
      state_.phase = state_.destination ? Phase::Navigating : Phase::Standby;
      state_.reason = state_.destination ? Reason::RerouteFailedKeepRoute : Reason::RouteSolveFailed;
    }
    return accept(true);
  }
  state_.candidate = event.candidate;
  if (state_.phase == Phase::Rerouting) {
    maybeCommit();
  } else {
    state_.phase = Phase::RouteReady;
    state_.reason = Reason::AwaitingConfirmation;
  }
  return accept(true);
}

Result BehaviourCore::handle(const CommitResult & event)
{
  if (
    event.token != state_.token || !state_.commit_pending || !state_.candidate ||
    event.candidate_id != state_.candidate->id)
  {
    return reject(Reason::StaleWork);
  }
  if (
    event.outcome == CommitOutcome::Unknown ||
    (event.outcome == CommitOutcome::Committed && event.revision <= state_.route_revision))
  {
    beginStop(Reason::CommitUncertain);
    return accept();
  }
  if (event.outcome == CommitOutcome::Rejected) {
    const auto goal = *state_.pending_goal;
    // A rejected candidate may have moved with ego/map context. Its replacement
    // is always displayed for fresh approval, even for a previously authorized reroute.
    beginRoute(goal, false);
    state_.reason = Reason::CandidateInvalid;
    return accept();
  }
  state_.route_revision = event.revision;
  state_.destination = state_.pending_goal;
  state_.pending_goal.reset();
  state_.candidate.reset();
  state_.commit_pending = false;
  state_.phase = Phase::Navigating;
  state_.reason = Reason::FollowingRoute;
  route_usable_ = false;  // Require guidance bearing the newly committed revision.
  safe_handoff_ = false;
  return accept(true);
}

Result BehaviourCore::handle(const MotionObserved & event)
{
  if (event.epoch != state_.token.epoch || event.stamp <= hold_started_) {
    return reject(Reason::StaleWork);
  }
  if (!standstill_.observe(event.stamp, now_, event.speed, event.held)) {
    return accept();
  }
  if (state_.phase == Phase::Stopping) {
    if (reconciling_) {
      if (!state_.cleanup_pending) {
        requestCleanup();
      }
    } else {
      state_.phase = Phase::Stopped;
      state_.reason = stop_reason_;
    }
  } else if (arriving_ && state_.phase == Phase::Navigating) {
    state_.phase = Phase::GoalReached;
    state_.reason = Reason::Arrived;
    arriving_ = false;
  }
  return accept(true);
}

Result BehaviourCore::handle(const RouteObserved & event)
{
  if (
    event.revision != state_.route_revision || !state_.destination || !fresh(event.stamp) || event.stamp < route_stamp_)
  {
    return reject(Reason::StaleWork);
  }
  route_stamp_ = event.stamp;
  route_usable_ = event.usable;
  safe_handoff_ = event.safe_handoff;
  if (!arriving_ && state_.phase == Phase::Navigating && !event.usable) {
    beginRoute(*state_.destination, true);
  } else if (state_.phase == Phase::Rerouting) {
    maybeCommit();
  }
  return accept();
}

Result BehaviourCore::handle(const Arrived & event)
{
  if (state_.phase != Phase::Navigating || event.revision != state_.route_revision || !usableRoute()) {
    return reject(Reason::StaleWork);
  }
  if (!arriving_) {
    arriving_ = true;
    state_.reason = Reason::ArrivalHolding;
    standstill_.reset();
    hold_started_ = now_;
    effects_.push_back(RequestHold{state_.token});
  }
  return accept();
}

Result BehaviourCore::handle(const CleanupResult & event)
{
  if (event.token != state_.token || !state_.cleanup_pending) {
    return reject(Reason::StaleWork);
  }
  state_.cleanup_pending = false;
  if (!event.success || !standstill_.valid(now_)) {
    state_.phase = Phase::Stopped;
    state_.reason = Reason::CleanupFailed;
    reconciling_ = false;
    return accept(true);
  }
  state_.destination.reset();
  state_.pending_goal.reset();
  state_.candidate.reset();
  state_.route_revision = event.revision;
  state_.phase = Phase::Standby;
  state_.reason = Reason::ReadyForGoal;
  route_usable_ = false;
  reconciling_ = false;
  return accept(true);
}

Result BehaviourCore::handle(const ExecutionFailed &)
{
  if (state_.phase != Phase::Stopping && state_.phase != Phase::Stopped && state_.phase != Phase::GoalReached) {
    beginStop(Reason::ExecutionFault);
  }
  return accept();
}

Result BehaviourCore::handle(const Tick & event)
{
  if (event.now < now_) {
    now_ = event.now;
    beginStop(Reason::MotionDataStale);
    return accept();
  }
  now_ = event.now;
  if (state_.commit_pending && now_ - operation_started_ > kOperationTimeout) {
    beginStop(Reason::CommitUncertain);
  } else if (state_.cleanup_pending && now_ - operation_started_ > kOperationTimeout) {
    state_.cleanup_pending = false;
    state_.phase = Phase::Stopped;
    state_.reason = Reason::CleanupFailed;
    reconciling_ = false;
  } else if (
    (state_.phase == Phase::PreparingRoute || state_.phase == Phase::Rerouting) && !state_.candidate &&
    now_ - operation_started_ > kOperationTimeout)
  {
    return handle(RouteComputed{state_.token, std::nullopt});
  }
  return accept();
}
}  // namespace behaviour::mission
