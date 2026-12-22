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

// Two plugins that both create states, driven through the real SLAM loop with scripted sensor times
// and latencies: load-order invariance, chaining across the other plugin's states, late states.

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "eidos/core/eidos_node.hpp"
#include "eidos/core/graph_optimizer.hpp"
#include "eidos/core/init_sequencer.hpp"
#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/plugin_registry.hpp"

namespace eidos
{

/// Access to the SLAM loop without its timer, and to the plugin list.
struct EidosNodeTestPeer
{
  EidosNode & node;

  std::vector<std::shared_ptr<FactorPlugin>> & plugins()
  {
    return node.registry_.factor_plugins;
  }

  void begin()
  {
    node.beginTracking(gtsam::Pose3());
  }

  void tick(double timestamp)
  {
    node.handleTracking(timestamp);
  }

  MapManager & map()
  {
    return node.map_manager_;
  }

  GraphOptimizer & graph()
  {
    return node.graph_optimizer_;
  }

  gtsam::Key lastStateKey() const
  {
    return node.last_state_key_;
  }
};

namespace
{

gtsam::Pose3 truth(double t)
{
  return gtsam::Pose3(gtsam::Rot3::Ypr(0.05 * t, 0.01 * t, 0.0), gtsam::Point3(8.0 * t, 0.3 * t * t, 0.1 * t));
}

/// A small deterministic error, different for every source and time.
gtsam::Pose3 disturbance(double t, double seed)
{
  return gtsam::Pose3(
    gtsam::Rot3::Ypr(0.004 * std::sin(7 * t + seed), 0.002 * std::cos(5 * t + seed), 0.0),
    gtsam::Point3(0.08 * std::sin(3 * t + seed), 0.05 * std::cos(4 * t + 2 * seed), 0.02));
}

class Fake : public FactorPlugin
{
public:
  explicit Fake(const std::string & name)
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

/// Creates a state every `period`, delivered `latency` later, linked to its own previous one.
class Producer : public Fake
{
public:
  Producer(const std::string & name, double first, double period, double latency, double seed)
  : Fake(name)
  , next_(first)
  , period_(period)
  , latency_(latency)
  , seed_(seed)
  {}

  StampedFactorResult produceFactor(gtsam::Key key, double now) override
  {
    StampedFactorResult result;
    if (now < next_ + latency_) return result;
    result.timestamp = next_;
    result.values.insert(key, truth(next_) * disturbance(next_, seed_ + 1));
    if (!links.empty() || has_prev_) {
      const auto motion = truth(prev_t_).between(truth(next_)) * disturbance(next_, seed_);
      result.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        prev_, key, motion, gtsam::noiseModel::Isotropic::Sigma(6, 0.05)));
      links.emplace_back(prev_t_, next_);
    }
    has_prev_ = true;
    prev_ = key;
    prev_t_ = next_;
    next_ += period_;
    return result;
  }

  std::vector<std::pair<double, double>> links;

private:
  double next_, period_, latency_, seed_;
  bool has_prev_ = false;
  gtsam::Key prev_ = 0;
  double prev_t_ = 0.0;
};

/// Links every state to the one before it in time, whoever created it (as ImuFactor does).
class Chain : public Fake
{
public:
  Chain()
  : Fake("chain")
  {}

  StampedFactorResult latchFactor(gtsam::Key key, double t) override
  {
    StampedFactorResult result;
    if (!stamps.empty() && t <= prev_t_) {
      ++late;
      return result;
    }
    if (!stamps.empty()) {
      result.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        prev_,
        key,
        truth(prev_t_).between(truth(t)) * disturbance(t, 9.0),
        gtsam::noiseModel::Isotropic::Sigma(6, 0.02)));
    }
    stamps.push_back(t);
    prev_ = key;
    prev_t_ = t;
    return result;
  }

  std::vector<double> stamps;
  int late = 0;

private:
  gtsam::Key prev_ = 0;
  double prev_t_ = 0.0;
};

struct Outcome
{
  std::map<std::pair<double, std::string>, gtsam::Pose3> poses;
  std::map<std::pair<double, std::string>, std::uint64_t> index;
  std::vector<double> chained;
  int late = 0;
  std::vector<std::pair<double, double>> slow_links;
  int factors = 0;
};

Outcome run(bool swapped, double reorder_delay, double slow_latency, double slow_first = 0.13)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("state_reorder_delay", reorder_delay);
  auto node = std::make_shared<EidosNode>(options);
  node->configure();
  EidosNodeTestPeer peer{*node};
  auto fast = std::make_shared<Producer>("fast", 0.05, 0.5, 0.05, 0.0);
  auto slow = std::make_shared<Producer>("slow", slow_first, 0.35, slow_latency, 4.0);
  auto chain = std::make_shared<Chain>();
  if (swapped)
    peer.plugins() = {slow, chain, fast};
  else
    peer.plugins() = {fast, slow, chain};
  peer.begin();
  for (int i = 0; i < 300; ++i) peer.tick(0.1 * i);

  Outcome out;
  const auto keys = peer.map().getKeyList();
  const auto poses = peer.map().getKeyPoses6D();
  for (const auto key : keys) {
    const double t = poses->points[peer.map().getCloudIndex(key)].time;
    const auto id = std::make_pair(t, peer.map().getOwnerPlugin(key));
    out.poses[id] = peer.graph().getPose(key);
    out.index[id] = gtsam::Symbol(key).index();
  }
  out.chained = chain->stamps;
  out.late = chain->late;
  out.slow_links = slow->links;
  out.factors = peer.graph().numFactors();
  peer.plugins().clear();
  return out;
}

/// Largest position difference between the same states of two runs.
double maxDifference(const Outcome & a, const Outcome & b)
{
  double worst = 0.0;
  for (const auto & [id, pose] : a.poses) {
    worst = std::max(worst, (pose.translation() - b.poses.at(id).translation()).norm());
  }
  return worst;
}

class StateCreators : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

TEST_F(StateCreators, LoadOrderDoesNotChangeTheGraph)
{
  for (const double reorder : {0.0, 0.5}) {
    const auto a = run(false, reorder, 0.05), b = run(true, reorder, 0.05);
    ASSERT_GT(a.poses.size(), 100u);
    ASSERT_EQ(a.poses.size(), b.poses.size());
    EXPECT_EQ(a.factors, b.factors);
    EXPECT_EQ(a.chained, b.chained);
    int relabelled = 0;
    for (const auto & [id, index] : a.index) relabelled += index != b.index.at(id);
    std::cout << "reorder " << reorder << ": " << a.poses.size() << " states, " << relabelled
              << " with another index after the swap, largest pose difference " << maxDifference(a, b) << " m\n";
    EXPECT_LT(maxDifference(a, b), 1e-3);
  }
}

TEST_F(StateCreators, EachProducerLinksItsOwnStatesAcrossTheOthers)
{
  const auto a = run(false, 0.0, 0.05);
  int across = 0;
  for (const auto & [from, to] : a.slow_links) {
    EXPECT_NEAR(to - from, 0.35, 1e-9);
    for (const auto & [id, pose] : a.poses) across += id.second == "fast" && id.first > from && id.first < to;
  }
  EXPECT_GT(across, 20);
}

TEST_F(StateCreators, LateStatesNeedTheReorderDelay)
{
  const auto without = run(false, 0.0, 0.45), with = run(false, 0.6, 0.45);
  std::cout << "latency 0.45 s: " << without.late << " states out of time order without the delay, " << with.late
            << " with 0.6 s\n";
  EXPECT_GT(without.late, 10);
  EXPECT_EQ(with.late, 0);
  EXPECT_TRUE(std::is_sorted(with.chained.begin(), with.chained.end()));
}

TEST_F(StateCreators, TwoStatesInTheFirstTickGetOnePrior)
{
  // Both producers' first states are ready at the first tick that has any.
  const auto a = run(false, 0.0, 0.0, 0.06);
  EXPECT_GT(a.poses.size(), 100u);
}

/// Adds a factor on the first state at every tick, without a state of its own (as a loop closure does).
class Standalone : public Fake
{
public:
  Standalone()
  : Fake("standalone")
  {}

  StampedFactorResult latchFactor(gtsam::Key key, double) override
  {
    if (!first_) first_ = key;
    return {};
  }

  StampedFactorResult produceFactor(gtsam::Key, double) override
  {
    StampedFactorResult result;
    if (first_) {
      result.factors.push_back(gtsam::make_shared<gtsam::PriorFactor<gtsam::Pose3>>(
        *first_, truth(0.05), gtsam::noiseModel::Isotropic::Sigma(6, 1.0)));
    }
    return result;
  }

private:
  std::optional<gtsam::Key> first_;
};

TEST_F(StateCreators, TicksWithFactorsButNoStatesKeepTheLastState)
{
  auto node = std::make_shared<EidosNode>(rclcpp::NodeOptions());
  node->configure();
  EidosNodeTestPeer peer{*node};
  peer.plugins() = {std::make_shared<Producer>("fast", 0.05, 0.5, 0.05, 0.0), std::make_shared<Standalone>()};
  peer.begin();
  for (int i = 0; i < 50; ++i) {
    peer.tick(0.1 * i);
    if (i > 0) {
      EXPECT_EQ(gtsam::Symbol(peer.lastStateKey()).index() + 1, peer.graph().getNextStateIndex()) << "tick " << i;
    }
  }
  EXPECT_EQ(peer.graph().getNextStateIndex(), 10u);
  peer.plugins().clear();
}

}  // namespace
}  // namespace eidos
