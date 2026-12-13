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
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>

#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "eidos/core/graph_optimizer.hpp"
#include "eidos/core/tick_commit.hpp"
#include "eidos/plugins/base_factor_plugin.hpp"

namespace
{

using eidos::commitTick;
using eidos::GraphOptimizer;
using eidos::TickInput;
using eidos::TickOutcome;
using eidos::TickPolicy;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;
using gtsam::Symbol;
using Role = TickInput::Role;

gtsam::Key X(int i)
{
  return Symbol('x', i);
}

auto noise()
{
  return gtsam::noiseModel::Isotropic::Sigma(6, 0.1);
}

Pose3 at(double x)
{
  return Pose3(Rot3(), Point3(x, 0, 0));
}

/// A pose prior that throws from evaluateError while `armed` is true (a factor ISAM2 cannot take).
class ArmedPrior : public gtsam::PriorFactor<Pose3>
{
public:
  ArmedPrior(gtsam::Key key, const Pose3 & prior, const bool & armed)
  : gtsam::PriorFactor<Pose3>(key, prior, noise())
  , armed_(armed)
  {}

  gtsam::Vector evaluateError(const Pose3 & x, boost::optional<gtsam::Matrix &> H = boost::none) const override
  {
    if (armed_) throw std::runtime_error("armed test factor");
    return gtsam::PriorFactor<Pose3>::evaluateError(x, H);
  }

private:
  const bool & armed_;
};

const bool kAlwaysThrows = true;

TickInput::Factor between(int a, int b, double dx, Role role, const std::string & owner = "creator")
{
  return {gtsam::make_shared<gtsam::BetweenFactor<Pose3>>(X(a), X(b), at(dx), noise()), owner, role};
}

TickInput::Factor throwing(int key, Role role, const std::string & owner = "creator")
{
  return {gtsam::make_shared<ArmedPrior>(X(key), Pose3(), kAlwaysThrows), owner, role};
}

/// Factor plugin with no-op lifecycle.
class TestPlugin : public eidos::FactorPlugin
{
public:
  explicit TestPlugin(const std::string & name)
  {
    name_ = name;
  }

  void onInitialize() override
  {}

  void activate() override
  {}

  void deactivate() override
  {}
};

/// State creator: one state per queued stamp, at x = stamp, chained to its own previous state.
class FakeCreator : public TestPlugin
{
public:
  using TestPlugin::TestPlugin;

  bool createsStates() const override
  {
    return true;
  }

  eidos::StampedFactorResult produceFactor(gtsam::Key key, double /*timestamp*/) override
  {
    eidos::StampedFactorResult r;
    if (pending.empty()) return r;
    const double stamp = pending.front();
    pending.pop_front();
    r.timestamp = stamp;
    r.values.insert(key, at(stamp));
    if (prev) {
      r.factors.push_back(
        gtsam::make_shared<gtsam::BetweenFactor<Pose3>>(*prev, key, at(prev_stamp).between(at(stamp)), noise()));
    }
    prev = key;
    prev_stamp = stamp;
    keys.push_back(key);
    return r;
  }

  std::deque<double> pending;
  std::optional<gtsam::Key> prev;
  double prev_stamp = 0.0;
  std::vector<gtsam::Key> keys;
};

/// Records every latch; returns whatever `respond` gives.
class RecordingLatcher : public TestPlugin
{
public:
  using TestPlugin::latchFactor;
  using TestPlugin::TestPlugin;

  eidos::StampedFactorResult latchFactor(const eidos::LatchContext & ctx) override
  {
    latches.push_back(ctx);
    return respond ? respond(ctx) : eidos::StampedFactorResult{};
  }

  std::vector<eidos::LatchContext> latches;
  std::function<eidos::StampedFactorResult(const eidos::LatchContext &)> respond;
};

/// produceFactor() returns what `produce` gives.
class ScriptedPlugin : public TestPlugin
{
public:
  using TestPlugin::TestPlugin;

  eidos::StampedFactorResult produceFactor(gtsam::Key key, double /*timestamp*/) override
  {
    return produce ? produce(key) : eidos::StampedFactorResult{};
  }

  std::function<eidos::StampedFactorResult(gtsam::Key)> produce;
};

using Plugins = std::vector<std::shared_ptr<eidos::FactorPlugin>>;

class TickCommitTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    opt.configure(rclcpp::get_logger("test_tick_commit"), 0.1, 1, {1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2});
    policy.anchor_noise = gtsam::noiseModel::Isotropic::Sigma(6, 0.1);
    policy.bridge_noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 0.2, 0.2, 0.2, 1, 1, 1).finished());
    policy.update_iterations = 2;
    policy.loop_closure_iterations = 3;
  }

  /// Commit a tick the way EidosNode does, and keep the policy's session bookkeeping.
  TickOutcome commit(const TickInput & input)
  {
    auto out = commitTick(opt, input, policy);
    if (out.optimized) {
      if (out.anchored) policy.anchor_due = false;
      if (!input.states.empty()) policy.last_state = input.states.back().key;
    } else if (out.graph_cleared) {
      policy.anchor_due = true;
      policy.last_state.reset();
    }
    return out;
  }

  /// x0 anchored at the origin, x1 one metre ahead (a creator chain).
  void buildTwoStates()
  {
    policy.anchor_due = true;
    TickInput t0;
    t0.states.push_back({X(0), 0.0, "creator", Pose3()});
    ASSERT_TRUE(commit(t0).anchored);
    TickInput t1;
    t1.states.push_back({X(1), 0.1, "creator", at(0.9)});
    t1.factors.push_back(between(0, 1, 1.0, Role::CREATOR));
    auto out = commit(t1);
    ASSERT_TRUE(out.optimized.has_value());
    ASSERT_EQ(out.committed, TickOutcome::Commit::ALL);
  }

  double xOf(const TickOutcome & out, int i)
  {
    return out.optimized->at<Pose3>(X(i)).translation().x();
  }

  GraphOptimizer opt;
  TickPolicy policy;
};

TEST_F(TickCommitTest, FirstStateOfASessionGetsTheAnchor)
{
  policy.anchor_due = true;
  TickInput t;
  t.states.push_back({X(10), 1.0, "creator", at(5.0)});
  auto out = commit(t);
  ASSERT_TRUE(out.optimized.has_value());
  EXPECT_TRUE(out.anchored);
  EXPECT_EQ(out.bridged_states, 0u);
  EXPECT_NEAR(xOf(out, 10), 5.0, 1e-6);
  EXPECT_EQ(out.owners, std::vector<std::string>{"prior"});
}

TEST_F(TickCommitTest, StateOnAnEmptyGraphIsAnchoredEvenIfNoAnchorIsDue)
{
  TickInput t;
  t.states.push_back({X(0), 1.0, "creator", at(2.0)});
  auto out = commit(t);
  ASSERT_TRUE(out.optimized.has_value());
  EXPECT_TRUE(out.anchored);
  EXPECT_EQ(out.bridged_states, 1u);
}

TEST_F(TickCommitTest, LatchedFailureKeepsTheCreatorFactors)
{
  buildTwoStates();
  TickInput t;
  t.states.push_back({X(2), 0.2, "creator", at(2.1)});
  t.factors.push_back(between(1, 2, 1.0, Role::CREATOR));
  t.factors.push_back(throwing(2, Role::LATCHED, "latcher"));
  auto out = commit(t);
  ASSERT_TRUE(out.optimized.has_value());
  EXPECT_EQ(out.committed, TickOutcome::Commit::CREATORS);
  EXPECT_EQ(out.errors.size(), 1u);
  EXPECT_EQ(out.bridged_states, 0u);
  EXPECT_EQ(out.owners, std::vector<std::string>{"creator"});
  EXPECT_NEAR(xOf(out, 2), 2.0, 1e-3);
}

TEST_F(TickCommitTest, CreatorFailureBridgesTheStateAndTheChainReconnects)
{
  buildTwoStates();
  const int factors_before = opt.numFactors();

  // The creators-only retry would fail the same way and is skipped; the state still enters the graph.
  TickInput t2;
  t2.states.push_back({X(2), 0.2, "creator", at(2.0)});
  t2.factors.push_back(between(1, 2, 1.0, Role::CREATOR));
  t2.factors.push_back(throwing(2, Role::CREATOR));
  auto out2 = commit(t2);
  ASSERT_TRUE(out2.optimized.has_value());
  EXPECT_EQ(out2.committed, TickOutcome::Commit::BRIDGES);
  EXPECT_EQ(out2.errors.size(), 1u);
  EXPECT_EQ(out2.bridged_states, 1u);
  EXPECT_EQ(out2.owners, std::vector<std::string>{"bridge"});
  EXPECT_TRUE(opt.hasKey(X(2)));
  EXPECT_NEAR(xOf(out2, 2), 2.0, 1e-3);  // where the initial estimate put it, relative to x1
  EXPECT_EQ(opt.numFactors(), factors_before + 1);

  // The creator chains its next state to x2 as usual: it connects, nothing is dropped or bridged.
  TickInput t3;
  t3.states.push_back({X(3), 0.3, "creator", at(3.1)});
  t3.factors.push_back(between(2, 3, 1.0, Role::CREATOR));
  auto out3 = commit(t3);
  ASSERT_TRUE(out3.optimized.has_value());
  EXPECT_EQ(out3.committed, TickOutcome::Commit::ALL);
  EXPECT_TRUE(out3.errors.empty());
  EXPECT_TRUE(out3.dropped.empty());
  EXPECT_EQ(out3.bridged_states, 0u);
  EXPECT_NEAR(xOf(out3, 3), 3.0, 1e-3);
}

TEST_F(TickCommitTest, StateWhoseCreatorFactorNamesAnUnknownKeyIsBridged)
{
  buildTwoStates();
  // x50 is not in the graph, e.g. a key of an earlier session.
  TickInput t;
  t.states.push_back({X(2), 0.2, "creator", at(2.0)});
  t.factors.push_back(between(50, 2, 1.0, Role::CREATOR));
  auto out = commit(t);
  ASSERT_TRUE(out.optimized.has_value());
  EXPECT_EQ(out.committed, TickOutcome::Commit::ALL);
  ASSERT_EQ(out.dropped.size(), 1u);
  EXPECT_EQ(out.dropped[0].first, "creator");
  EXPECT_EQ(out.dropped[0].second, X(50));
  EXPECT_EQ(out.bridged_states, 1u);
  EXPECT_NEAR(xOf(out, 2), 2.0, 1e-3);
}

TEST_F(TickCommitTest, DroppedFactorsDoNotLeaveTheirValuesBehind)
{
  buildTwoStates();
  const gtsam::Key bias = Symbol('b', 5);
  TickInput t;
  t.states.push_back({X(2), 0.2, "creator", at(2.0)});
  t.factors.push_back(between(1, 2, 1.0, Role::CREATOR));
  // A latched factor between a stale key and a new variable: the factor goes, and so must b5.
  t.factors.push_back(
    {gtsam::make_shared<gtsam::BetweenFactor<Pose3>>(X(77), bias, Pose3(), noise()), "latcher", Role::LATCHED});
  t.values.insert(bias, Pose3());
  auto out = commit(t);
  ASSERT_TRUE(out.optimized.has_value());
  EXPECT_EQ(out.committed, TickOutcome::Commit::ALL);
  ASSERT_EQ(out.dropped.size(), 1u);
  EXPECT_EQ(out.dropped[0].first, "latcher");
  EXPECT_FALSE(opt.hasKey(bias));
  EXPECT_FALSE(out.optimized->exists(bias));
}

TEST_F(TickCommitTest, LoopClosureFlagsFollowWhatEnteredTheGraph)
{
  buildTwoStates();
  TickInput t;
  t.states.push_back({X(2), 0.2, "creator", at(2.0)});
  auto creator = between(1, 2, 1.0, Role::CREATOR);
  creator.loop_closure = true;  // a keyframe result that carries a loop edge
  t.factors.push_back(creator);
  auto out = commit(t);
  ASSERT_TRUE(out.optimized.has_value());
  EXPECT_TRUE(out.loop_closure);

  // A loop closure on unknown keys is dropped, so it does not count.
  TickInput t2;
  auto lc = between(90, 91, 1.0, Role::STANDALONE, "loop");
  lc.loop_closure = true;
  t2.factors.push_back(lc);
  auto out2 = commit(t2);
  EXPECT_TRUE(out2.nothing_to_commit);
  EXPECT_FALSE(out2.loop_closure);
  EXPECT_EQ(out2.dropped.size(), 1u);
}

TEST_F(TickCommitTest, FailedStandaloneFactorLeavesTheGraphIntact)
{
  buildTwoStates();
  const int factors_before = opt.numFactors();
  TickInput t;
  t.factors.push_back(throwing(1, Role::STANDALONE, "loop"));
  auto out = commit(t);
  EXPECT_FALSE(out.optimized.has_value());
  EXPECT_EQ(out.committed, TickOutcome::Commit::NONE);
  EXPECT_EQ(out.errors.size(), 1u);  // no retry without new states
  EXPECT_FALSE(out.graph_cleared);
  EXPECT_EQ(opt.numFactors(), factors_before);
  EXPECT_TRUE(opt.hasKey(X(1)));
}

TEST_F(TickCommitTest, ClearedGraphRestartsAnchoredAtTheNewState)
{
  // x0 carries a factor that cannot be linearized again once `broken` is set, so the rollback after a failed
  // update cannot rebuild the graph and clears it.
  bool broken = false;
  policy.anchor_due = true;
  TickInput t0;
  t0.states.push_back({X(0), 0.0, "creator", Pose3()});
  t0.factors.push_back({gtsam::make_shared<ArmedPrior>(X(0), Pose3(), broken), "creator", Role::CREATOR});
  ASSERT_TRUE(commit(t0).optimized.has_value());

  broken = true;
  TickInput t1;
  t1.states.push_back({X(1), 0.1, "creator", at(1.0)});
  t1.factors.push_back(between(0, 1, 1.0, Role::CREATOR));
  t1.factors.push_back(throwing(1, Role::LATCHED, "latcher"));
  auto out = commit(t1);
  ASSERT_TRUE(out.optimized.has_value());
  EXPECT_TRUE(out.graph_cleared);
  EXPECT_EQ(out.committed, TickOutcome::Commit::CREATORS);
  EXPECT_TRUE(out.anchored);
  EXPECT_TRUE(opt.hasKey(X(1)));
  EXPECT_FALSE(opt.hasKey(X(0)));
  ASSERT_EQ(out.dropped.size(), 1u);  // the creator's link to x0, which is gone
  EXPECT_EQ(out.dropped[0].second, X(0));
  EXPECT_NEAR(xOf(out, 1), 1.0, 1e-6);
}

// Two state creators: their states are latched in time order, enter the graph connected, and a late, older
// state is accepted.
TEST_F(TickCommitTest, TwoCreatorsAreLatchedInTimeOrderAndStayConnected)
{
  auto a = std::make_shared<FakeCreator>("a");
  auto b = std::make_shared<FakeCreator>("b");
  auto latcher = std::make_shared<RecordingLatcher>("latcher");
  const Plugins plugins{a, b, latcher};
  policy.anchor_due = true;

  // Tick 1: a's state is newer than b's. Keys follow plugin order, latching follows time.
  a->pending = {2.0};
  b->pending = {1.0};
  std::vector<double> waited_for;
  auto c1 = eidos::collectTick(
    plugins, opt, 10.0, Pose3(), [&](const TickInput::State & s) { waited_for.push_back(s.timestamp); });
  ASSERT_EQ(c1.input.states.size(), 2u);
  EXPECT_EQ(c1.input.states[0].owner, "b");
  EXPECT_EQ(c1.input.states[0].key, X(1));
  EXPECT_EQ(c1.input.states[1].owner, "a");
  EXPECT_EQ(c1.input.states[1].key, X(0));
  EXPECT_EQ(waited_for, (std::vector<double>{1.0, 2.0}));
  ASSERT_EQ(latcher->latches.size(), 2u);
  EXPECT_EQ(latcher->latches[0].key, X(1));
  EXPECT_DOUBLE_EQ(latcher->latches[0].timestamp, 1.0);
  EXPECT_NEAR(latcher->latches[0].initial_pose.x(), 1.0, 1e-9);
  EXPECT_EQ(latcher->latches[0].owner, "b");
  EXPECT_EQ(latcher->latches[1].key, X(0));
  auto out1 = commit(c1.input);
  ASSERT_TRUE(out1.optimized.has_value());
  EXPECT_TRUE(out1.anchored);  // on the older state
  EXPECT_EQ(out1.bridged_states, 1u);  // a's first state has no factor of its own

  // Tick 2: interleaved stamps; both chain from their own previous state, nothing is bridged.
  a->pending = {4.0};
  b->pending = {3.0};
  auto out2 = commit(eidos::collectTick(plugins, opt, 10.1, Pose3()).input);
  ASSERT_TRUE(out2.optimized.has_value());
  EXPECT_EQ(out2.committed, TickOutcome::Commit::ALL);
  EXPECT_EQ(out2.bridged_states, 0u);
  EXPECT_TRUE(out2.dropped.empty());

  // Tick 3: b delivers a state older than the newest one in the graph (higher latency).
  b->pending = {2.5};
  auto out3 = commit(eidos::collectTick(plugins, opt, 10.2, Pose3()).input);
  ASSERT_TRUE(out3.optimized.has_value());
  EXPECT_TRUE(out3.errors.empty());
  EXPECT_EQ(out3.bridged_states, 0u);
  for (auto k : a->keys) EXPECT_TRUE(opt.hasKey(k));
  for (auto k : b->keys) EXPECT_TRUE(opt.hasKey(k));
  EXPECT_NEAR(out3.optimized->at<Pose3>(a->keys.back()).x(), 4.0, 1e-3);
  EXPECT_NEAR(out3.optimized->at<Pose3>(b->keys.back()).x(), 2.5, 1e-3);
}

TEST_F(TickCommitTest, CollectSeparatesStandaloneResultsAndReplacesNonFiniteInitialPoses)
{
  auto creator = std::make_shared<ScriptedPlugin>("creator");
  creator->produce = [](gtsam::Key key) {
    eidos::StampedFactorResult r;
    r.timestamp = 5.0;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    r.values.insert(key, Pose3(Rot3(), Point3(nan, 0, 0)));
    r.loose_link_variance = 16.0;
    return r;
  };
  auto loop = std::make_shared<ScriptedPlugin>("loop");
  loop->produce = [](gtsam::Key) {
    eidos::StampedFactorResult r;  // no timestamp: between existing keys
    r.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<Pose3>>(X(90), X(91), Pose3(), noise()));
    r.loop_closure = true;
    return r;
  };
  auto latcher = std::make_shared<RecordingLatcher>("gps");
  latcher->respond = [](const eidos::LatchContext & ctx) {
    eidos::StampedFactorResult r;
    r.factors.push_back(gtsam::make_shared<gtsam::PriorFactor<Pose3>>(ctx.key, ctx.initial_pose, noise()));
    r.correction = true;
    return r;
  };
  const Pose3 fallback = at(7.0);
  auto c = eidos::collectTick({creator, loop, latcher}, opt, 1.0, fallback);

  ASSERT_EQ(c.input.states.size(), 1u);
  EXPECT_EQ(c.input.states[0].key, X(0));
  EXPECT_TRUE(c.input.states[0].initial.equals(fallback));
  ASSERT_EQ(c.replaced_initial.size(), 1u);
  EXPECT_EQ(c.replaced_initial[0].first, "creator");
  EXPECT_EQ(c.replaced_initial[0].second, X(0));
  ASSERT_EQ(latcher->latches.size(), 1u);
  EXPECT_TRUE(latcher->latches[0].initial_pose.equals(fallback));
  EXPECT_EQ(latcher->latches[0].loose_link_variance, 16.0);  // the creator's, for every latching plugin

  ASSERT_EQ(c.input.factors.size(), 2u);
  EXPECT_EQ(c.input.factors[0].owner, "loop");
  EXPECT_EQ(c.input.factors[0].role, Role::STANDALONE);
  EXPECT_TRUE(c.input.factors[0].loop_closure);
  EXPECT_EQ(c.input.factors[1].owner, "gps");
  EXPECT_EQ(c.input.factors[1].role, Role::LATCHED);
  EXPECT_TRUE(c.input.factors[1].correction);
}

TEST_F(TickCommitTest, CollectWithNothingDeliveredIsEmpty)
{
  auto creator = std::make_shared<FakeCreator>("creator");
  auto latcher = std::make_shared<RecordingLatcher>("latcher");
  auto c = eidos::collectTick({creator, latcher}, opt, 1.0, Pose3());
  EXPECT_TRUE(c.input.states.empty());
  EXPECT_TRUE(c.input.factors.empty());
  EXPECT_TRUE(latcher->latches.empty());
  EXPECT_EQ(opt.getNextStateIndex(), 0u);  // no key was used up
}

}  // namespace
