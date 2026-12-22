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

#include "eidos/core/tick_commit.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "eidos/plugins/base_factor_plugin.hpp"

namespace eidos
{

namespace
{

using Commit = TickOutcome::Commit;

/// Append a plugin result's factors (with their provenance) and extra values to a tick.
void addResult(TickInput & input, const StampedFactorResult & result, const std::string & owner, TickInput::Role role)
{
  for (const auto & f : result.factors) {
    input.factors.push_back({f, owner, role, result.loop_closure, result.correction});
  }
  for (const auto & kv : result.values) {
    if (!input.values.exists(kv.key)) input.values.insert(kv.key, kv.value);
  }
}

bool isFinite(const gtsam::Pose3 & pose)
{
  return pose.translation().allFinite() && pose.rotation().matrix().allFinite();
}

/// Disjoint sets of keys, each set either grounded (tied to the graph or to a full prior) or not.
class KeySets
{
public:
  gtsam::Key find(gtsam::Key key)
  {
    auto it = parent_.find(key);
    if (it == parent_.end()) {
      parent_.emplace(key, key);
      return key;
    }
    if (it->second == key) return key;
    const gtsam::Key root = find(it->second);
    parent_[key] = root;
    return root;
  }

  void unite(gtsam::Key a, gtsam::Key b)
  {
    a = find(a);
    b = find(b);
    if (a == b) return;
    parent_[a] = b;
    if (grounded_.count(a)) grounded_.insert(b);
  }

  void ground(gtsam::Key key)
  {
    grounded_.insert(find(key));
  }

  bool grounded(gtsam::Key key)
  {
    return grounded_.count(find(key)) > 0;
  }

private:
  std::unordered_map<gtsam::Key, gtsam::Key> parent_;
  std::set<gtsam::Key> grounded_;
};

/// One candidate update of the graph.
struct Attempt
{
  gtsam::NonlinearFactorGraph graph;
  std::vector<std::string> owners;
  gtsam::Values values;
  std::vector<std::size_t> included;  ///< Indices into TickInput::factors.
  bool loop_closure = false;
  bool correction = false;
  bool anchored = false;
  std::size_t bridged = 0;
};

bool includes(Commit mode, TickInput::Role role)
{
  switch (mode) {
    case Commit::ALL:
      return true;
    case Commit::CREATORS:
      return role == TickInput::Role::CREATOR;
    default:
      return false;
  }
}

Attempt build(
  Commit mode,
  bool anchor_due,
  const std::optional<gtsam::Key> & last_state,
  const GraphOptimizer & optimizer,
  const TickInput & input,
  const TickPolicy & policy,
  std::map<std::size_t, gtsam::Key> & dropped)
{
  Attempt a;
  gtsam::KeySet state_keys;
  for (const auto & s : input.states) state_keys.insert(s.key);
  auto known = [&](gtsam::Key k) { return state_keys.count(k) || input.values.exists(k) || optimizer.hasKey(k); };

  if (anchor_due && !input.states.empty()) {
    a.graph.addPrior(input.states.front().key, input.states.front().initial, policy.anchor_noise);
    a.owners.push_back("prior");
    a.anchored = true;
  }

  for (std::size_t i = 0; i < input.factors.size(); ++i) {
    const auto & f = input.factors[i];
    if (!f.factor || !includes(mode, f.role)) continue;
    std::optional<gtsam::Key> missing;
    for (auto k : f.factor->keys()) {
      if (!known(k)) {
        missing = k;
        break;
      }
    }
    if (missing) {
      dropped.emplace(i, *missing);
      continue;
    }
    a.graph.add(f.factor);
    a.owners.push_back(f.owner);
    a.included.push_back(i);
    a.loop_closure = a.loop_closure || f.loop_closure;
    a.correction = a.correction || f.correction;
  }

  // Connectivity of the new states. Only factors that constrain a full pose count: a GPS position
  // factor alone leaves the rotation free and ISAM2 would reject the update.
  KeySets sets;
  for (const auto & factor : a.graph) {
    if (!factor) continue;
    const auto & keys = factor->keys();
    for (auto k : keys) {
      if (optimizer.hasKey(k)) sets.ground(k);
    }
    if (factor->dim() < 6 || keys.empty()) continue;
    if (keys.size() == 1) {
      sets.ground(keys.front());
    } else {
      for (std::size_t j = 1; j < keys.size(); ++j) sets.unite(keys.front(), keys[j]);
    }
  }
  for (std::size_t i = 0; i < input.states.size(); ++i) {
    const auto & s = input.states[i];
    if (sets.grounded(s.key)) continue;
    std::optional<gtsam::Key> origin;
    gtsam::Pose3 origin_pose;
    if (i > 0) {
      origin = input.states[i - 1].key;
      origin_pose = input.states[i - 1].initial;
    } else if (last_state && optimizer.hasKey(*last_state)) {
      origin = *last_state;
      origin_pose = optimizer.getPose(*last_state);
    }
    if (origin) {
      a.graph.add(gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        *origin, s.key, origin_pose.between(s.initial), policy.bridge_noise));
      a.owners.push_back("bridge");
      // An origin already in the graph is grounded even if no factor of this tick names it, so the bridge
      // grounds every new state tied to s.
      if (optimizer.hasKey(*origin)) sets.ground(*origin);
      sets.unite(*origin, s.key);
    } else {
      // Nothing to link to: this state anchors the graph.
      a.graph.addPrior(s.key, s.initial, policy.anchor_noise);
      a.owners.push_back("prior");
      sets.ground(s.key);
      a.anchored = true;
    }
    ++a.bridged;
  }

  // Every new state, plus the extra values a surviving factor uses and the graph lacks.
  for (const auto & s : input.states) a.values.insert(s.key, s.initial);
  const gtsam::KeySet used = a.graph.keys();
  for (const auto & kv : input.values) {
    if (state_keys.count(kv.key) || !used.count(kv.key) || optimizer.hasKey(kv.key)) continue;
    a.values.insert(kv.key, kv.value);
  }
  return a;
}

}  // namespace

CollectedTick collectTick(
  const std::vector<std::shared_ptr<FactorPlugin>> & plugins,
  GraphOptimizer & optimizer,
  double timestamp,
  const gtsam::Pose3 & fallback_pose,
  const std::function<void(const TickInput::State &)> & before_latch)
{
  struct Created
  {
    gtsam::Key key;
    double ts;
    StampedFactorResult result;
    std::string owner;
  };

  CollectedTick out;
  std::vector<Created> created;

  for (const auto & plugin : plugins) {
    const gtsam::Key next_key = gtsam::Symbol('x', optimizer.getNextStateIndex());
    auto result = plugin->produceFactor(next_key, timestamp);
    if (result.factors.empty() && !result.timestamp.has_value()) continue;
    if (result.timestamp.has_value()) {
      const gtsam::Key key = optimizer.createState(*result.timestamp, plugin->getName());
      created.push_back({key, *result.timestamp, std::move(result), plugin->getName()});
    } else {
      addResult(out.input, result, plugin->getName(), TickInput::Role::STANDALONE);
    }
  }

  // Stable: states with equal stamps keep plugin order.
  std::stable_sort(created.begin(), created.end(), [](const Created & a, const Created & b) { return a.ts < b.ts; });

  for (const auto & c : created) {
    gtsam::Pose3 initial = fallback_pose;
    if (c.result.values.exists(c.key)) {
      const gtsam::Pose3 given = c.result.values.at<gtsam::Pose3>(c.key);
      if (isFinite(given)) {
        initial = given;
      } else {
        out.replaced_initial.emplace_back(c.owner, c.key);
      }
    }
    const TickInput::State state{c.key, c.ts, c.owner, initial};
    out.input.states.push_back(state);

    // A creator's result can also carry a loop closure or correction.
    addResult(out.input, c.result, c.owner, TickInput::Role::CREATOR);

    if (before_latch) before_latch(state);
    const LatchContext latch_ctx{c.key, c.ts, initial, c.owner, c.result.loose_link_variance};
    for (const auto & plugin : plugins) {
      auto latch = plugin->latchFactor(latch_ctx);
      if (latch.factors.empty()) continue;
      addResult(out.input, latch, plugin->getName(), TickInput::Role::LATCHED);
    }
  }
  return out;
}

TickOutcome commitTick(GraphOptimizer & optimizer, const TickInput & input, const TickPolicy & policy)
{
  TickOutcome out;
  std::map<std::size_t, gtsam::Key> dropped;  // first unknown key per factor index
  bool anchor_due = policy.anchor_due;
  std::optional<gtsam::Key> last_state = policy.last_state;

  std::vector<Commit> modes{Commit::ALL};
  if (!input.states.empty()) {
    modes.push_back(Commit::CREATORS);
    modes.push_back(Commit::BRIDGES);
  }

  std::optional<std::vector<std::size_t>> failed_included;  // factors of the last failed attempt
  bool cleared_since_failure = false;
  for (Commit mode : modes) {
    Attempt a = build(mode, anchor_due, last_state, optimizer, input, policy, dropped);
    if (mode == Commit::ALL && input.states.empty() && a.graph.empty()) {
      out.nothing_to_commit = true;
      break;
    }
    // The same factors on the same graph would fail the same way.
    if (failed_included && *failed_included == a.included && !cleared_since_failure) continue;

    const gtsam::Key latest_key = !input.states.empty() ? input.states.back().key : last_state.value_or(gtsam::Key{0});
    const int extra = a.loop_closure ? policy.loop_closure_iterations : a.correction ? policy.correction_iterations : 0;
    auto result = optimizer.optimize(a.graph, a.values, latest_key, policy.update_iterations, extra);
    if (result) {
      out.optimized = std::move(result);
      out.committed = mode;
      out.factors = std::move(a.graph);
      out.owners = std::move(a.owners);
      out.loop_closure = a.loop_closure;
      out.correction = a.correction;
      out.anchored = a.anchored;
      out.bridged_states = a.bridged;
      break;
    }
    out.errors.push_back(optimizer.lastError());
    failed_included = a.included;
    cleared_since_failure = false;
    if (optimizer.lastRollbackClearedGraph()) {
      // The next attempt starts a new graph at this tick's first state.
      out.graph_cleared = true;
      cleared_since_failure = true;
      anchor_due = true;
      last_state.reset();
    }
  }

  for (const auto & [index, key] : dropped) out.dropped.emplace_back(input.factors[index].owner, key);
  return out;
}

}  // namespace eidos
