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

#pragma once

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

namespace eidos
{

/// How EidosNode schedules its SLAM step (node parameter tick_mode).
enum class TickMode
{
  WALL,  ///< "wall": timer at slam_rate on the steady wall clock; ignores /clock.
  ROS_TIME,  ///< "ros_time": timer at slam_rate on the node's ROS clock; follows /clock with use_sim_time.
  ON_DATA  ///< "on_data": the ros_time timer, plus a tracking step as soon as a plugin calls requestStep().
};

/// @brief Parse a tick_mode value ("wall", "ros_time", "on_data"); std::nullopt if unknown.
inline std::optional<TickMode> parseTickMode(const std::string & text)
{
  if (text == "wall") return TickMode::WALL;
  if (text == "ros_time") return TickMode::ROS_TIME;
  if (text == "on_data") return TickMode::ON_DATA;
  return std::nullopt;
}

/// @brief The tick_mode value of a TickMode.
inline const char * toString(TickMode mode)
{
  switch (mode) {
    case TickMode::WALL:
      return "wall";
    case TickMode::ROS_TIME:
      return "ros_time";
    case TickMode::ON_DATA:
      return "on_data";
  }
  return "?";
}

/**
 * @brief Hand-off between plugins that have something to deliver and the SLAM step that consumes it
 *        (tick_mode on_data). Thread-safe.
 *
 * A plugin calls request() right after it cached a result (e.g. a new keyframe) and gets a ticket. Every
 * step brackets its work with beginStep() / endStep(), usually through StepScope. A ticket is done once a
 * step that began after the request has finished: the result was then consumed and optimized, and
 * onOptimizationComplete() was delivered.
 *
 * While requests are not served (other tick modes, node inactive) request() returns ticket 0 and
 * waitDone(0) returns false at once, so plugins need no mode check.
 */
class StepScheduler
{
public:
  using Clock = std::chrono::steady_clock;

  /// @brief Whether start() makes requests served (tick_mode on_data). Set at configure.
  void setEnabled(bool enabled)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    enabled_ = enabled;
  }

  /// @brief Whether tick_mode is on_data.
  bool enabled() const
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return enabled_;
  }

  /// @brief Start serving requests (activation). Requests made before are dropped.
  void start()
  {
    std::lock_guard<std::mutex> lock(mtx_);
    serving_ = enabled_;
    taken_ = requested_;
    done_ = requested_;
  }

  /// @brief Stop serving (deactivation): wakes the step thread and every waiting plugin.
  void stop()
  {
    {
      std::lock_guard<std::mutex> lock(mtx_);
      serving_ = false;
    }
    cv_.notify_all();
  }

  /**
   * @brief Plugin side: ask for a step. Call it after the result to deliver is in place.
   * @return Ticket for waitDone(); 0 when requests are not served.
   */
  uint64_t request()
  {
    uint64_t ticket = 0;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      if (!serving_) return 0;
      ticket = ++requested_;
    }
    cv_.notify_all();
    return ticket;
  }

  /**
   * @brief Plugin side: wait until a step that began after the request has finished.
   * @return True if it has; false for ticket 0, on timeout, or when serving stops first.
   */
  bool waitDone(uint64_t ticket, std::chrono::nanoseconds timeout)
  {
    if (ticket == 0) return false;
    std::unique_lock<std::mutex> lock(mtx_);
    cv_.wait_until(lock, Clock::now() + timeout, [&] { return done_ >= ticket || !serving_; });
    return done_ >= ticket;
  }

  /**
   * @brief Step thread: block until a request is pending that no step has taken yet.
   * @return True if one is pending; false once serving stopped (the thread should exit).
   */
  bool waitForRequest()
  {
    std::unique_lock<std::mutex> lock(mtx_);
    cv_.wait(lock, [&] { return taken_ < requested_ || !serving_; });
    return serving_;
  }

  /// @brief A request is pending that no step has taken yet.
  bool pending() const
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return taken_ < requested_;
  }

  /// @brief Every step, before it polls the plugins: the requests made so far are covered by it.
  /// @return Value to pass to endStep().
  uint64_t beginStep()
  {
    std::lock_guard<std::mutex> lock(mtx_);
    taken_ = requested_;
    return taken_;
  }

  /// @brief Whether the running step covers a request that no finished step did.
  bool servesRequest(uint64_t covered) const
  {
    std::lock_guard<std::mutex> lock(mtx_);
    return covered > done_;
  }

  /// @brief Every step, when it has finished: the requests it covered are done.
  void endStep(uint64_t covered)
  {
    {
      std::lock_guard<std::mutex> lock(mtx_);
      done_ = std::max(done_, covered);
    }
    cv_.notify_all();
  }

private:
  mutable std::mutex mtx_;
  std::condition_variable cv_;
  bool enabled_ = false;
  bool serving_ = false;
  uint64_t requested_ = 0;  ///< Tickets issued (the newest one).
  uint64_t taken_ = 0;  ///< Newest ticket a step has begun to cover.
  uint64_t done_ = 0;  ///< Newest ticket a finished step covered.
};

/**
 * @brief Run one tracking poll, then poll again while the previous poll committed something.
 *
 * A commit can produce results that only the next produceFactor() call delivers, e.g. GPS factors gated
 * in onOptimizationComplete() or a loop closure registered in latchFactor(). Polling again puts them into
 * the graph before the plugin that waits for the step goes on (or before a save), not at the next
 * periodic tick, whose phase against the data differs on every run.
 * @param poll One tracking poll; returns true if it committed something to the graph.
 * @param max_followups Extra polls allowed after the first (0: poll once).
 * @return Number of polls run.
 */
template <typename Poll>
int pollWithFollowUps(Poll && poll, int max_followups)
{
  int polls = 1;
  for (bool committed = poll(); committed && polls <= max_followups; ++polls) committed = poll();
  return polls;
}

/// @brief beginStep() / endStep() around one step (also when the step throws).
class StepScope
{
public:
  explicit StepScope(StepScheduler & scheduler)
  : scheduler_(scheduler)
  , covered_(scheduler.beginStep())
  {}

  ~StepScope()
  {
    scheduler_.endStep(covered_);
  }

  /// @brief Whether a plugin requested this step (also if the periodic tick runs it).
  bool servesRequest() const
  {
    return scheduler_.servesRequest(covered_);
  }

  StepScope(const StepScope &) = delete;
  StepScope & operator=(const StepScope &) = delete;

private:
  StepScheduler & scheduler_;
  uint64_t covered_;
};

}  // namespace eidos
