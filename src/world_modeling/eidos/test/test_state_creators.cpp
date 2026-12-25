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
// and latencies: load-order invariance, chaining across the other plugin's states, late states, states
// whose pose no factor constrains.

#include <gtest/gtest.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/linearExceptions.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <rcutils/logging.h>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <set>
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

  std::size_t looseTies() const
  {
    return node.loose_ties_;
  }

  double lastStateStamp() const
  {
    return node.last_state_ts_;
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
    if (now < next_ + (has_prev_ ? latency_ : first_latency.value_or(latency_))) return result;
    result.timestamp = next_;
    // A rejected measurement: the state is created with neither a factor nor a value
    const bool rejected = reject.count(count_++) > 0;
    if (!rejected) result.values.insert(key, truth(next_) * disturbance(next_, seed_ + 1));
    if (!rejected && has_prev_) {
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
  std::optional<double> first_latency;  ///< latency of its first state, if another
  std::set<int> reject;  ///< which of its states (0, 1, ...) have a rejected measurement

private:
  int count_ = 0;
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

/// Position-only factor on every state, as GpsFactor's.
class Gnss : public Fake
{
public:
  Gnss()
  : Fake("gnss")
  {}

  StampedFactorResult latchFactor(gtsam::Key key, double t) override
  {
    StampedFactorResult result;
    result.factors.push_back(
      gtsam::make_shared<gtsam::GPSFactor>(key, truth(t).translation(), gtsam::noiseModel::Isotropic::Sigma(3, 1.0)));
    return result;
  }
};

struct Outcome
{
  std::map<std::pair<double, std::string>, gtsam::Pose3> poses;
  std::map<std::pair<double, std::string>, std::uint64_t> index;
  std::vector<double> chained;
  int late = 0;
  std::vector<std::pair<double, double>> slow_links;
  int factors = 0;
  std::size_t ties = 0;
  int tie_edges = 0;
};

Outcome run(
  bool swapped,
  double reorder_delay,
  double slow_latency,
  double slow_first = 0.13,
  const std::set<int> & rejected = {},
  const std::string & solver = "cholesky",
  bool gnss = false,
  bool first_on_time = true)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("state_reorder_delay", reorder_delay);
  options.append_parameter_override("isam2.factorization", solver);
  auto node = std::make_shared<EidosNode>(options);
  node->configure();
  EidosNodeTestPeer peer{*node};
  auto fast = std::make_shared<Producer>("fast", 0.05, 0.5, 0.05, 0.0);
  auto slow = std::make_shared<Producer>("slow", slow_first, 0.35, slow_latency, 4.0);
  slow->reject = rejected;
  // Its first state on time: the chain must link that one, nothing else does
  if (slow_latency > 0.5 && first_on_time) slow->first_latency = 0.05;
  auto chain = std::make_shared<Chain>();
  if (swapped)
    peer.plugins() = {slow, chain, fast};
  else
    peer.plugins() = {fast, slow, chain};
  if (gnss) peer.plugins().push_back(std::make_shared<Gnss>());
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
  out.ties = peer.looseTies();
  for (const auto & [key, neighbours] : peer.map().getAdjacency()) {
    for (const auto other : neighbours)
      out.tie_edges += key < other && peer.map().getEdgeOwner(key, other) == "loose_tie";
  }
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

/// Largest distance of a state from the true path.
double maxError(const Outcome & a)
{
  double worst = 0.0;
  for (const auto & [id, pose] : a.poses) {
    worst = std::max(worst, (pose.translation() - truth(id.first).translation()).norm());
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

/// x0 - x1 is the graph; x2 has no factor (late and rejected), x3 only one to x2 (late).
void addFloatingPair(gtsam::ISAM2 & isam, bool tie)
{
  using gtsam::symbol_shorthand::X;
  const auto noise = gtsam::noiseModel::Isotropic::Sigma(6, 0.05);
  const auto step = [&](int i, int j) {
    return gtsam::BetweenFactor<gtsam::Pose3>(X(i), X(j), truth(i).between(truth(j)), noise);
  };
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values values;
  graph.addPrior(X(0), truth(0), noise);
  graph.add(step(0, 1));
  values.insert(X(0), truth(0));
  values.insert(X(1), truth(1));
  isam.update(graph, values);
  graph = {};
  values.clear();
  if (tie) {
    graph.add(gtsam::BetweenFactor<gtsam::Pose3>(
      X(1), X(2), truth(1).between(truth(2)), gtsam::noiseModel::Isotropic::Sigma(6, 10.0)));
  }
  graph.add(step(2, 3));
  values.insert(X(2), truth(2));
  values.insert(X(3), truth(3));
  isam.update(graph, values);
  isam.calculateEstimate();
}

TEST_F(StateCreators, AFloatingPairThrowsAndATieSolvesIt)
{
  for (const auto solver : {gtsam::ISAM2Params::CHOLESKY, gtsam::ISAM2Params::QR}) {
    gtsam::ISAM2Params params;
    params.factorization = solver;
    gtsam::ISAM2 without(params), with(params);
    EXPECT_THROW(addFloatingPair(without, false), gtsam::IndeterminantLinearSystemException);
    EXPECT_NO_THROW(addFloatingPair(with, true));
  }
}

TEST_F(StateCreators, LateRejectedStatesAreTiedLoosely)
{
  // With this latency the slow producer's states are late, so the chain does not link them. After the
  // rejected ones the next is linked only to a state that nothing else holds.
  for (const std::string solver : {"cholesky", "qr"}) {
    for (const bool swapped : {false, true}) {
      const auto clean = run(swapped, 0.0, 0.8, 0.13, {}, solver);
      const auto one = run(swapped, 0.0, 0.8, 0.13, {20}, solver);
      const auto three = run(swapped, 0.0, 0.8, 0.13, {20, 21, 22}, solver);
      ASSERT_GT(clean.late, 50);
      EXPECT_EQ(clean.ties, 0u);
      EXPECT_EQ(one.ties, 1u);
      EXPECT_EQ(one.tie_edges, 1);
      EXPECT_EQ(three.ties, 3u);
      EXPECT_EQ(one.poses.size(), clean.poses.size());
      EXPECT_EQ(one.factors, clean.factors);  // one measurement less, one tie more

      // The tie does not pull the rest of the graph
      double other = 0.0;
      for (const auto & [id, pose] : one.poses) {
        if (id.second == "fast")
          other = std::max(other, (pose.translation() - clean.poses.at(id).translation()).norm());
      }
      std::cout << solver << (swapped ? " swapped" : "") << ": other producer's states moved by " << other
                << " m; largest error without a rejected state " << maxError(clean) << ", with one " << maxError(one)
                << ", with three " << maxError(three) << " m\n";
      EXPECT_LT(other, 0.01);
      EXPECT_LT(maxError(one), maxError(clean) + 1.0);
      EXPECT_LT(maxError(three), maxError(clean) + 1.0);
    }
  }
}

TEST_F(StateCreators, APositionFactorAloneDoesNotConstrainAPose)
{
  const auto a = run(false, 0.0, 0.8, 0.13, {20}, "cholesky", true);
  EXPECT_EQ(a.ties, 1u);
}

TEST_F(StateCreators, StatesNewInTheSameTickAreTiedAsAGroup)
{
  // All of them wait for the delay and are released together, linked only to each other: no chain plugin.
  auto node = std::make_shared<EidosNode>(rclcpp::NodeOptions());
  node->configure();
  EidosNodeTestPeer peer{*node};
  auto fast = std::make_shared<Producer>("fast", 0.05, 0.5, 0.05, 0.0);
  auto a = std::make_shared<Producer>("a", 2.31, 100.0, 0.0, 1.0);
  auto b = std::make_shared<Producer>("b", 2.35, 100.0, 0.0, 2.0);

  class Join : public Fake
  {
  public:
    Join()
    : Fake("join")
    {}

    StampedFactorResult latchFactor(gtsam::Key key, double t) override
    {
      StampedFactorResult result;
      if (t == 2.31) first_ = key;
      if (t == 2.35) {
        result.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
          first_, key, truth(2.31).between(truth(2.35)), gtsam::noiseModel::Isotropic::Sigma(6, 0.05)));
      }
      return result;
    }

  private:
    gtsam::Key first_ = 0;
  };

  peer.plugins() = {fast, a, b, std::make_shared<Join>()};
  peer.begin();
  for (int i = 0; i < 60; ++i) peer.tick(0.1 * i);
  EXPECT_EQ(peer.looseTies(), 1u);
  peer.plugins().clear();
}

TEST_F(StateCreators, AProducerMayJoinLongAfterTheOther)
{
  // As the camera does when its model service comes up while LISO is tracking already.
  constexpr double kJoin = 12.13;
  // Largest distance of the other producer's states from where they are without the one that joins
  const auto moved = [](const Outcome & a, const Outcome & alone, double until) {
    double worst = 0.0;
    for (const auto & [id, pose] : alone.poses) {
      if (id.first < until) worst = std::max(worst, (pose.translation() - a.poses.at(id).translation()).norm());
    }
    return worst;
  };
  for (const std::string solver : {"cholesky", "qr"}) {
    const auto alone = run(false, 0.5, 0.05, 1000.0, {}, solver);
    for (const bool swapped : {false, true}) {
      // The chain links its first state when that is on time; the producer itself has no factor for it.
      // Later the runs drift apart: every link of the chain has an error of its own.
      const auto on_time = run(swapped, 0.5, 0.05, kJoin, {}, solver);
      EXPECT_GT(on_time.slow_links.size(), 40u);
      EXPECT_EQ(on_time.late, 0);
      EXPECT_EQ(on_time.ties, 0u);
      EXPECT_LT(moved(on_time, alone, kJoin + 1.0), 0.5);

      // Late, so the chain does not link it either
      const auto late = run(swapped, 0.0, 0.8, kJoin, {}, solver, false, false);
      EXPECT_GT(late.late, 40);
      EXPECT_EQ(late.ties, 1u);
      EXPECT_LT(moved(late, alone, 1000.0), 0.01);
      EXPECT_LT(maxError(late), maxError(alone) + 0.5);
      std::cout << solver << (swapped ? " swapped" : "") << ": other producer's states moved by "
                << moved(on_time, alone, kJoin + 1.0) << " m in the first second when on time, "
                << moved(late, alone, 1000.0) << " m overall when late\n";
    }
  }
}

TEST_F(StateCreators, NormalRunsGetNoTie)
{
  // On time, late, both load orders, and rejected but on time (the chain links that state)
  for (const bool swapped : {false, true}) {
    for (const auto & a :
         {run(swapped, 0.0, 0.05),
          run(swapped, 0.5, 0.05),
          run(swapped, 0.0, 0.8),
          run(swapped, 0.6, 0.45, 0.13, {20, 21})})
    {
      EXPECT_EQ(a.ties, 0u);
      EXPECT_EQ(a.tie_edges, 0);
    }
  }
}

TEST_F(StateCreators, ANewestStateWithoutFactorsIsPublishedWhereTheVehicleIs)
{
  // Its measurement is rejected and nothing else links or predicts it. At 14 m/s, states 1 s apart.
  // `close`: two other plugins' states are 1 ms apart, so the last two say nothing about the speed.
  for (const bool close : {false, true}) {
    auto node = std::make_shared<EidosNode>(rclcpp::NodeOptions());
    node->configure();
    EidosNodeTestPeer peer{*node};
    auto a = std::make_shared<Producer>("a", 0.13, 1.0, 0.05, 4.0);
    auto once = std::make_shared<Producer>("once", 20.93, 1000.0, 0.05, 1.0);
    once->reject = {0};
    if (close) {
      peer.plugins() = {a, std::make_shared<Producer>("b", 0.129, 1.0, 0.05, 2.0), once};
    } else {
      a->reject = {20, 21};
      peer.plugins() = {a};
    }
    peer.begin();
    double worst = 0.0;
    for (int i = 0; i < (close ? 211 : 222); ++i) {
      peer.tick(0.1 * i);
      if (peer.map().getCloudIndex(peer.lastStateKey()) < 0 || peer.lastStateStamp() < 20.0) continue;
      const auto published = peer.graph().getOptimizedPose().load();
      ASSERT_TRUE(published);
      worst = std::max(worst, (published->translation() - truth(peer.lastStateStamp()).translation()).norm());
    }
    std::cout << "published " << worst << " m off\n";
    EXPECT_EQ(peer.looseTies(), 2u);  // close: the first state of "b" too
    EXPECT_LT(worst, 3.0) << (close ? "states close together" : "states apart");
    peer.plugins().clear();
  }
}

TEST_F(StateCreators, TheTieGivesWayToALaterMeasurement)
{
  // A state nothing holds, whose guess is wrong (10 m to the side), and 1 s later an absolute pose for it.
  static constexpr double kStamp = 0.95;  // newer than the other producer's last state

  class Once : public Fake
  {
  public:
    Once()
    : Fake("once")
    {}

    StampedFactorResult produceFactor(gtsam::Key key, double now) override
    {
      StampedFactorResult result;
      if (!key_ && now > 1.0) {
        key_ = key;
        result.timestamp = kStamp;
        result.values.insert(key, truth(kStamp) * gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.0, 10.0, 0.0)));
      } else if (key_ && !measured_ && now > 2.0) {
        measured_ = true;
        result.factors.push_back(gtsam::make_shared<gtsam::PriorFactor<gtsam::Pose3>>(
          *key_, truth(kStamp), gtsam::noiseModel::Isotropic::Sigma(6, 0.05)));
        result.correction = true;
      }
      return result;
    }

    std::optional<gtsam::Key> key_;

  private:
    bool measured_ = false;
  };

  std::map<double, gtsam::Pose3> alone;
  for (const bool with : {false, true}) {
    auto node = std::make_shared<EidosNode>(rclcpp::NodeOptions());
    node->configure();
    EidosNodeTestPeer peer{*node};
    auto once = std::make_shared<Once>();
    peer.plugins() = {std::make_shared<Producer>("fast", 0.05, 0.5, 0.05, 0.0)};
    if (with) peer.plugins().push_back(once);
    peer.begin();
    for (int i = 0; i < 100; ++i) peer.tick(0.1 * i);
    double moved = 0.0;
    for (const auto key : peer.map().getKeyList()) {
      if (peer.map().getOwnerPlugin(key) != "fast") continue;
      const double t = peer.map().getKeyPoses6D()->points[peer.map().getCloudIndex(key)].time;
      if (!with) alone[t] = peer.graph().getPose(key);
      moved = std::max(moved, (peer.graph().getPose(key).translation() - alone.at(t).translation()).norm());
    }
    if (with) {
      EXPECT_EQ(peer.looseTies(), 1u);
      EXPECT_LT((peer.graph().getPose(*once->key_).translation() - truth(kStamp).translation()).norm(), 0.1);
      std::cout << "other producer's states moved by " << moved << " m\n";
      EXPECT_LT(moved, 0.3);
    }
    peer.plugins().clear();
  }
}

TEST_F(StateCreators, QrSolvesWhatCholeskyCannot)
{
  // States joined so tightly, for how loosely the first is held, that squaring the ratio leaves no digits.
  class Stiff : public Fake
  {
  public:
    Stiff()
    : Fake("stiff")
    {}

    StampedFactorResult produceFactor(gtsam::Key key, double now) override
    {
      StampedFactorResult result;
      result.timestamp = now;
      result.values.insert(key, truth(now));
      if (prev_) {
        result.factors.push_back(gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
          *prev_, key, truth(prev_t_).between(truth(now)), gtsam::noiseModel::Isotropic::Sigma(6, 1e-10)));
      }
      prev_ = key;
      prev_t_ = now;
      return result;
    }

  private:
    std::optional<gtsam::Key> prev_;
    double prev_t_ = 0.0;
  };

  const auto drive = [](const std::string & solver) {
    rclcpp::NodeOptions options;
    options.append_parameter_override("isam2.factorization", solver);
    options.append_parameter_override("prior.pose_cov", std::vector<double>(6, 100.0));
    auto node = std::make_shared<EidosNode>(options);
    node->configure();
    EidosNodeTestPeer peer{*node};
    peer.plugins() = {std::make_shared<Stiff>()};
    peer.begin();
    for (int i = 0; i < 50; ++i) peer.tick(0.1 * i);
    const double error = (peer.graph().getPose(peer.lastStateKey()).translation() - truth(4.9).translation()).norm();
    peer.plugins().clear();
    return error;
  };
  EXPECT_LT(drive("qr"), 1e-3);
  EXPECT_THROW(drive("cholesky"), gtsam::IndeterminantLinearSystemException);
}

/// Warnings printed while a test runs.
std::vector<std::string> warnings;

void keepWarnings(
  const rcutils_log_location_t *,
  int severity,
  const char *,
  rcutils_time_point_value_t,
  const char * format,
  va_list * args)
{
  if (severity < RCUTILS_LOG_SEVERITY_WARN) return;
  char text[1024];
  va_list copy;
  va_copy(copy, *args);
  std::vsnprintf(text, sizeof(text), format, copy);
  va_end(copy);
  warnings.emplace_back(text);
}

TEST_F(StateCreators, AStateFromAheadOfTheClockIsReportedAndDoesNotWaitForEver)
{
  // Also next to a creator whose states come faster than the delay ends, so that some always wait
  for (const auto & [ahead, period] : {std::pair{0.0, 0.5}, {3600.0, 0.5}, {3600.0, 0.1}}) {
    SCOPED_TRACE(std::to_string(ahead) + " s ahead, other creator every " + std::to_string(period) + " s");
    rclcpp::NodeOptions options;
    options.append_parameter_override("state_reorder_delay", 0.5);
    auto node = std::make_shared<EidosNode>(options);
    node->configure();
    EidosNodeTestPeer peer{*node};
    peer.plugins() = {
      std::make_shared<Producer>("on_time", 0.05, period, 0.05, 0.0),
      std::make_shared<Producer>("other", 0.07 + ahead, 0.5, 0.05 - ahead, 1.0)};
    warnings.clear();
    const auto handler = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(keepWarnings);
    peer.begin();
    for (int i = 0; i < 100; ++i) peer.tick(0.1 * i);
    rcutils_logging_set_output_handler(handler);
    // All but the last ones, which still wait for the delay
    int other = 0;
    for (const auto key : peer.map().getKeyList()) other += peer.map().getOwnerPlugin(key) == "other";
    EXPECT_GE(other, 17) << ahead;
    const auto reports = std::count_if(warnings.begin(), warnings.end(), [](const std::string & w) {
      return w.find("ahead of") != std::string::npos && w.find("other") != std::string::npos;
    });
    // The third run comes within the 5 s in which the message is not repeated
    if (period == 0.5) {
      EXPECT_EQ(reports > 0, ahead > 0.0);
    }
    peer.plugins().clear();
  }
}

}  // namespace
}  // namespace eidos
