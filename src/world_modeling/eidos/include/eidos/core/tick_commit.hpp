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

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Key.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "eidos/core/graph_optimizer.hpp"

namespace eidos
{

class FactorPlugin;

/**
 * @brief Everything the factor plugins delivered in one SLAM tick, before it enters the graph.
 *
 * Plain data from collectTick() to commitTick(), so the commit logic can be tested without plugins.
 */
struct TickInput
{
  /// Where a factor came from. Decides which fallback attempt still includes it.
  enum class Role
  {
    CREATOR,  ///< In a state creator's own result (its chain; kept by the creators-only retry).
    LATCHED,  ///< From latchFactor() for one of this tick's new states.
    STANDALONE  ///< From produceFactor() without a timestamp (e.g. a loop closure).
  };

  /// One factor with its provenance.
  struct Factor
  {
    gtsam::NonlinearFactor::shared_ptr factor;
    std::string owner;  ///< Plugin name (MapManager edge owner).
    Role role = Role::STANDALONE;
    bool loop_closure = false;  ///< The result it came in was flagged loop_closure.
    bool correction = false;  ///< The result it came in was flagged correction.
  };

  /// One new state.
  struct State
  {
    gtsam::Key key;
    double timestamp = 0.0;
    std::string owner;  ///< Plugin that created it.
    gtsam::Pose3 initial;  ///< Initial estimate (the creator's value, else the node's fallback).
  };

  std::vector<State> states;  ///< New states, in time order.
  std::vector<Factor> factors;  ///< Every factor of the tick.
  gtsam::Values values;  ///< Initial values of other new variables (e.g. bias keys). State keys are ignored.
};

/// Result of collectTick().
struct CollectedTick
{
  TickInput input;
  /// New states whose creator gave no finite initial pose and got the fallback: (owner, key).
  std::vector<std::pair<std::string, gtsam::Key>> replaced_initial;
};

/**
 * @brief Poll the factor plugins for one tracking step (before commitTick()).
 *
 * - Calls every plugin's produceFactor() once, in plugin order, with the next free state key. A result
 *   with a timestamp creates a state (so keys follow plugin order); one without is standalone (e.g. a
 *   loop closure).
 * - Then, for each new state in time order: its initial estimate, its creator's factors, and every
 *   plugin's latchFactor() result.
 *
 * @param fallback_pose Initial estimate for a state whose creator gives none, or a non-finite one.
 * @param before_latch Runs for each state right before its latches (tick_mode on_data waits there until
 *        the plugins are readyForLatch()).
 */
CollectedTick collectTick(
  const std::vector<std::shared_ptr<FactorPlugin>> & plugins,
  GraphOptimizer & optimizer,
  double timestamp,
  const gtsam::Pose3 & fallback_pose,
  const std::function<void(const TickInput::State &)> & before_latch = nullptr);

/// How commitTick() treats a tick.
struct TickPolicy
{
  bool anchor_due = false;  ///< The first new state starts a session: give it the anchor prior.
  gtsam::SharedNoiseModel anchor_noise;  ///< Noise of the anchor prior (prior.pose_cov).
  gtsam::SharedNoiseModel bridge_noise;  ///< Noise of a fallback bridge (weak).
  std::optional<gtsam::Key> last_state;  ///< Newest state already in the graph (origin of a bridge).
  int update_iterations = 1;
  int correction_iterations = 0;
  int loop_closure_iterations = 0;
};

/// What commitTick() did.
struct TickOutcome
{
  /// Which factor set entered the graph.
  enum class Commit
  {
    NONE,  ///< Nothing entered the graph.
    ALL,  ///< Every factor of the tick (minus those naming unknown keys).
    CREATORS,  ///< Only the state creators' own factors (latched / standalone ones were dropped).
    BRIDGES  ///< Only fallback bridges: each new state linked to the one before it.
  };

  /// Optimized values after the update that entered the graph; nullopt if nothing did.
  std::optional<gtsam::Values> optimized;
  Commit committed = Commit::NONE;
  gtsam::NonlinearFactorGraph factors;  ///< Factors that entered the graph (incl. the core's own).
  std::vector<std::string> owners;  ///< Owner per entry of factors ("prior" / "bridge" for the core's).
  bool loop_closure = false;  ///< A factor flagged loop_closure entered the graph.
  bool correction = false;  ///< A factor flagged correction entered the graph.
  bool anchored = false;  ///< A prior on a new state (the session anchor) entered the graph.
  bool nothing_to_commit = false;  ///< No new state and no usable factor: the graph was not touched.
  bool graph_cleared = false;  ///< A rollback could not rebuild the previous graph; it restarted empty.
  std::size_t bridged_states = 0;  ///< New states that only a fallback bridge connects (committed update).
  std::vector<std::string> errors;  ///< Message of each failed attempt, in order.
  std::vector<std::pair<std::string, gtsam::Key>> dropped;  ///< (owner, missing key) per dropped factor.
};

/**
 * @brief Put one tick into the graph without ever losing a new state.
 *
 * - A factor that names a key neither new in this tick nor in the graph is dropped; an extra value that
 *   no surviving factor uses is not inserted.
 * - The first new state gets the anchor prior when policy.anchor_due.
 * - A new state that no 6-DoF factor ties to the graph is linked by a weak BetweenFactor (a "bridge") to
 *   the previous new state or policy.last_state, with the relative pose of the initial estimates.
 *   Without such an origin it gets the anchor prior.
 * - If the update fails it is retried with the state creators' own factors only, then with bridges
 *   only. An attempt with the same factors as the failed one is skipped; a tick without new states is
 *   not retried. If a rollback had to clear the graph, the next attempt anchors the first new state.
 */
TickOutcome commitTick(GraphOptimizer & optimizer, const TickInput & input, const TickPolicy & policy);

}  // namespace eidos
