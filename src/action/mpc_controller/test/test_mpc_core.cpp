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

#include <algorithm>
#include <cmath>
#include <vector>

#include <catch2/catch_all.hpp>
#include <wato_test/wato_test.hpp>

#include "mpc_controller/mpc_core.hpp"

namespace wato
{

using mpc_controller::MpcConfig;
using mpc_controller::MpcCore;
using mpc_controller::StateVec;

// Returns a fully-populated MpcConfig with reasonable test defaults.
static MpcConfig make_test_config()
{
  MpcConfig config{};
  config.horizon_distance = 20.0;
  config.point_spacing = 1.0;
  config.max_horizon_steps = 15;

  config.w_lateral = 50.0;
  config.w_heading = 20.0;
  config.w_progress = 5.0;
  config.w_steering = 1.0;
  config.w_accel = 1.0;
  config.w_dsteering = 100.0;
  config.w_daccel = 50.0;
  config.w_terminal = 5.0;

  config.max_steering_angle = 0.5;
  config.max_accel = 2.5;
  config.max_decel = -4.0;
  config.max_speed = 10.0;

  config.max_steering_rate = 0.3;
  config.max_jerk = 5.0;

  config.dt_min = 0.5;
  config.max_solver_iterations = 200;
  config.solver_eps_abs = 1e-3;
  config.solver_eps_rel = 1e-3;
  config.warm_start = true;

  return config;
}

static wato_trajectory_msgs::msg::Trajectory make_straight_trajectory(double length, double spacing, double speed)
{
  wato_trajectory_msgs::msg::Trajectory traj;
  for (double x = 0.0; x <= length; x += spacing) {
    wato_trajectory_msgs::msg::TrajectoryPoint pt;
    pt.pose.position.x = x;
    pt.pose.position.y = 0.0;
    pt.pose.orientation.w = 1.0;  // yaw = 0
    pt.max_speed = speed;
    traj.points.push_back(pt);
  }
  return traj;
}

static wato_trajectory_msgs::msg::Trajectory make_stop_trajectory(
  double length, double spacing, double initial_speed, double stop_distance)
{
  wato_trajectory_msgs::msg::Trajectory traj;
  for (double x = 0.0; x <= length; x += spacing) {
    wato_trajectory_msgs::msg::TrajectoryPoint pt;
    pt.pose.position.x = x;
    pt.pose.position.y = 0.0;
    pt.pose.orientation.w = 1.0;
    if (x >= stop_distance) {
      pt.max_speed = 0.0;
    } else {
      double ratio = (stop_distance - x) / stop_distance;
      pt.max_speed = initial_speed * ratio;
    }
    traj.points.push_back(pt);
  }
  return traj;
}

TEST_CASE_METHOD(test::TestExecutorFixture, "MpcCore sample_reference - basic", "[mpc]")
{
  auto config = make_test_config();
  config.max_horizon_steps = 10;
  config.horizon_distance = 15.0;
  MpcCore mpc(config, 2.5);

  auto traj = make_straight_trajectory(20.0, 0.5, 5.0);
  StateVec state;
  state << 0.0, 0.0, 0.0, 5.0;

  auto ref = mpc.sample_reference(traj, state);

  CHECK(ref.size() > 2);
  CHECK(ref.size() <= 11);  // max_horizon_steps + 1

  // All reference points should be along x axis
  for (const auto & rp : ref) {
    CHECK(rp.state(1) == Catch::Approx(0.0).margin(1e-6));
    CHECK(rp.max_speed == Catch::Approx(5.0));
  }
}

TEST_CASE_METHOD(test::TestExecutorFixture, "MpcCore solve - straight line tracking", "[mpc]")
{
  auto config = make_test_config();
  MpcCore mpc(config, 2.5);

  auto traj = make_straight_trajectory(30.0, 0.5, 5.0);
  StateVec state;
  state << 0.0, 0.0, 0.0, 3.0;  // starting at 3 m/s, target is 5 m/s

  auto ref = mpc.sample_reference(traj, state);
  auto sol = mpc.solve(state, ref, 0.0, 0.0);

  CHECK(sol.solved);
  // Should accelerate (positive acceleration since below speed limit)
  CHECK(sol.acceleration > 0.0);
  // Steering should be near zero on straight line
  CHECK(std::abs(sol.steering_angle) < 0.1);
  // Should have predicted states
  CHECK(sol.predicted_states.size() > 0);
}

TEST_CASE_METHOD(test::TestExecutorFixture, "MpcCore solve - speed limit enforcement", "[mpc]")
{
  auto config = make_test_config();
  MpcCore mpc(config, 2.5);

  auto traj = make_straight_trajectory(30.0, 0.5, 3.0);  // speed limit is 3.0
  StateVec state;
  state << 0.0, 0.0, 0.0, 3.0;  // already at speed limit

  auto ref = mpc.sample_reference(traj, state);
  auto sol = mpc.solve(state, ref, 0.0, 0.0);

  CHECK(sol.solved);
  // All predicted velocities should respect the speed limit
  for (const auto & s : sol.predicted_states) {
    CHECK(s(3) <= 3.0 + 0.1);  // small tolerance for solver
  }
}

TEST_CASE_METHOD(test::TestExecutorFixture, "MpcCore solve - stop at zero speed", "[mpc]")
{
  auto config = make_test_config();
  config.max_horizon_steps = 20;
  config.horizon_distance = 25.0;
  config.max_decel = -6.0;
  config.max_jerk = 10.0;
  config.max_solver_iterations = 500;
  MpcCore mpc(config, 2.5);

  // Gentle stop: ramp from 5 m/s to 0 over 20m with a long trajectory
  auto traj = make_stop_trajectory(40.0, 0.5, 5.0, 20.0);
  StateVec state;
  state << 0.0, 0.0, 0.0, 5.0;

  auto ref = mpc.sample_reference(traj, state);
  auto sol = mpc.solve(state, ref, 0.0, 0.0);

  CHECK(sol.solved);
  // Should be decelerating (negative or near-zero acceleration)
  // The trajectory ramps speed to 0, so MPC should start braking
  CHECK(sol.acceleration < 1.0);
}

TEST_CASE_METHOD(test::TestExecutorFixture, "MpcCore rebuilds safely when a stop changes model sparsity", "[mpc]")
{
  auto config = make_test_config();
  config.max_solver_iterations = 1000;
  MpcCore mpc(config, 2.5);
  StateVec state;
  state << 17.0, 0.0, 0.0, 0.0;
  for (int iteration = 0; iteration < 8; ++iteration) {
    auto trajectory = make_straight_trajectory(40.0, 0.5, 5.0);
    if (iteration % 2) {
      for (auto & point : trajectory.points) {
        const double remaining = 24.0 - point.pose.position.x;
        point.max_speed = remaining > 0 ? std::min(5.0, std::sqrt(4.0 * remaining)) : 0.0;
      }
    }
    // Reuse the same solver through nonzero/zero velocity coefficients and
    // varying horizon sizes; a new standalone solve does not expose this bug.
    auto reference = mpc.sample_reference(trajectory, state);
    const auto solution = mpc.solve(state, reference, 0.0, 0.0);
    REQUIRE(solution.solved);
    CHECK(std::isfinite(solution.target_speed));
    CHECK(solution.target_speed >= 0);
  }
}

TEST_CASE_METHOD(test::TestExecutorFixture, "MpcCore failed solve has deterministic zero output", "[mpc]")
{
  MpcCore mpc(make_test_config(), 2.5);
  StateVec state = StateVec::Zero();
  const auto reference = mpc.sample_reference(make_straight_trajectory(10.0, 0.5, 0.0), state);
  state(3) = 20.0;  // Infeasible initial speed above every hard speed bound.
  const auto solution = mpc.solve(state, reference, 0.0, 0.0);
  CHECK_FALSE(solution.solved);
  CHECK(solution.target_speed == 0);
  CHECK(solution.acceleration == 0);
  CHECK(solution.steering_angle == 0);
}

TEST_CASE_METHOD(test::TestExecutorFixture, "MpcCore recovers after an infeasible previous speed", "[mpc]")
{
  auto config = make_test_config();
  config.max_solver_iterations = 1000;
  MpcCore mpc(config, 2.5);
  auto trajectory = make_straight_trajectory(20.0, 0.5, 0.0);
  StateVec state = StateVec::Zero();
  auto reference = mpc.sample_reference(trajectory, state);
  state(3) = 10.0;
  REQUIRE_FALSE(mpc.solve(state, reference, 0.0, 0.0).solved);
  state(3) = 0.0;
  const auto recovered = mpc.solve(state, reference, 0.0, 0.0);
  REQUIRE(recovered.solved);
  CHECK(recovered.target_speed <= 0.01);
}

}  // namespace wato
