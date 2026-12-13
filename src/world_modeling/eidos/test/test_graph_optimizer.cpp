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
#include <gtsam/slam/BetweenFactor.h>

#include "eidos/core/graph_optimizer.hpp"

namespace
{

using eidos::GraphOptimizer;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;
using gtsam::Symbol;

auto noise()
{
  return gtsam::noiseModel::Isotropic::Sigma(6, 0.1);
}

gtsam::NonlinearFactor::shared_ptr between(int a, int b, double dx)
{
  return gtsam::make_shared<gtsam::BetweenFactor<Pose3>>(
    Symbol('x', a), Symbol('x', b), Pose3(Rot3(), Point3(dx, 0, 0)), noise());
}

class GraphOptimizerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    opt.configure(rclcpp::get_logger("test_graph_optimizer"), 0.1, 1, {1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2});
  }

  /// x0 anchored at the origin, x1 one metre ahead.
  void buildTwoStates()
  {
    gtsam::NonlinearFactorGraph f;
    gtsam::Values v;
    f.addPrior(Symbol('x', 0), Pose3(), noise());
    f.add(between(0, 1, 1.0));
    v.insert(Symbol('x', 0), Pose3());
    v.insert(Symbol('x', 1), Pose3(Rot3(), Point3(0.9, 0, 0)));
    ASSERT_TRUE(opt.optimize(f, v, Symbol('x', 1), 2).has_value());
  }

  GraphOptimizer opt;
};

TEST_F(GraphOptimizerTest, FactorOnUnknownKeyIsRolledBack)
{
  buildTwoStates();
  const int factors_before = opt.numFactors();

  gtsam::NonlinearFactorGraph bad;
  bad.add(between(1, 27, 3.0));  // x27 is in neither the graph nor the new values
  EXPECT_FALSE(opt.optimize(bad, gtsam::Values(), Symbol('x', 1), 2).has_value());
  EXPECT_FALSE(opt.lastError().empty());
  EXPECT_EQ(opt.numFactors(), factors_before);
  EXPECT_FALSE(opt.hasKey(Symbol('x', 27)));

  // The optimizer keeps working after the rollback.
  gtsam::NonlinearFactorGraph next;
  gtsam::Values v;
  next.add(between(1, 2, 1.0));
  v.insert(Symbol('x', 2), Pose3(Rot3(), Point3(2.1, 0, 0)));
  auto result = opt.optimize(next, v, Symbol('x', 2), 2);
  ASSERT_TRUE(result.has_value());
  EXPECT_NEAR(result->at<Pose3>(Symbol('x', 2)).translation().x(), 2.0, 1e-3);
  EXPECT_EQ(opt.numFactors(), factors_before + 1);
  EXPECT_NEAR(opt.getOptimizedPose().load()->translation().x(), 2.0, 1e-3);
}

TEST_F(GraphOptimizerTest, UnderdeterminedUpdateIsRolledBack)
{
  buildTwoStates();
  const int factors_before = opt.numFactors();

  // x5 and x6 form a component with no connection to the anchored graph.
  gtsam::NonlinearFactorGraph floating;
  gtsam::Values v;
  floating.add(between(5, 6, 1.0));
  v.insert(Symbol('x', 5), Pose3(Rot3(), Point3(10, 0, 0)));
  v.insert(Symbol('x', 6), Pose3(Rot3(), Point3(11, 0, 0)));
  EXPECT_FALSE(opt.optimize(floating, v, Symbol('x', 6), 2).has_value());
  EXPECT_EQ(opt.numFactors(), factors_before);
  EXPECT_FALSE(opt.hasKey(Symbol('x', 5)));
  EXPECT_TRUE(opt.hasKey(Symbol('x', 1)));

  gtsam::NonlinearFactorGraph next;
  gtsam::Values v2;
  next.add(between(1, 2, 1.0));
  v2.insert(Symbol('x', 2), Pose3(Rot3(), Point3(2.0, 0, 0)));
  EXPECT_TRUE(opt.optimize(next, v2, Symbol('x', 2), 2).has_value());
}

TEST_F(GraphOptimizerTest, ResetKeepsKeysUniqueAndClearsThePose)
{
  buildTwoStates();
  EXPECT_EQ(Symbol(opt.createState(1.0, "a")).index(), 0u);
  EXPECT_EQ(Symbol(opt.createState(2.0, "a")).index(), 1u);
  ASSERT_TRUE(opt.getOptimizedPose().load().has_value());

  opt.reset();
  EXPECT_FALSE(opt.getOptimizedPose().load().has_value());
  EXPECT_TRUE(opt.getOptimizedValues().load() == nullptr);
  EXPECT_FALSE(opt.hasKey(Symbol('x', 0)));
  EXPECT_EQ(Symbol(opt.createState(3.0, "a")).index(), 2u);  // not x0 again

  opt.reserveStateIndices(100);
  EXPECT_EQ(Symbol(opt.createState(4.0, "a")).index(), 100u);
  opt.reserveStateIndices(5);  // never lowers
  EXPECT_EQ(Symbol(opt.createState(5.0, "a")).index(), 101u);
}

}  // namespace
