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

#include "trajectory_planner/distance_field.hpp"
#include "trajectory_planner/elastic_band.hpp"
#include "trajectory_planner/trajectory_core.hpp"

namespace wato
{

using trajectory_planner::DistanceField;
using trajectory_planner::ElasticBand;
using trajectory_planner::ElasticBandConfig;
using trajectory_planner::FootprintBox;
using trajectory_planner::Pose2D;
using trajectory_planner::TrajectoryConfig;
using trajectory_planner::TrajectoryCore;

// ---------------------------------------------------------------------------
// Helpers. Everything is in the costmap frame: car at the origin facing +x, like base_footprint.
// ---------------------------------------------------------------------------

// Free grid covering x -10..50, y -6..6 with 0.1 m cells (the sim costmap is 0.1 m).
static nav_msgs::msg::OccupancyGrid make_grid()
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.resolution = 0.1;
  grid.info.width = 600;
  grid.info.height = 120;
  grid.info.origin.position.x = -10.0;
  grid.info.origin.position.y = -6.0;
  grid.data.assign(600 * 120, 0);
  return grid;
}

// Mark every cell whose centre lies in [x0, x1] x [y0, y1] as lethal.
static void add_box(nav_msgs::msg::OccupancyGrid & grid, double x0, double x1, double y0, double y1)
{
  const double res = grid.info.resolution;
  for (unsigned cy = 0; cy < grid.info.height; ++cy) {
    for (unsigned cx = 0; cx < grid.info.width; ++cx) {
      const double x = grid.info.origin.position.x + (cx + 0.5) * res;
      const double y = grid.info.origin.position.y + (cy + 0.5) * res;
      if (x >= x0 && x <= x1 && y >= y0 && y <= y1) {
        grid.data[cy * grid.info.width + cx] = 100;
      }
    }
  }
}

// Straight lattice-like path along +x at height y, one pose per metre.
static nav_msgs::msg::Path make_path(double x0, double x1, double y)
{
  nav_msgs::msg::Path path;
  for (double x = x0; x <= x1 + 1e-9; x += 1.0) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  return path;
}

// Parked car on the right: 4.5 x 1.9 m, inner edge 1.0 m right of the lane centre lane_y.
static void add_parked_car(nav_msgs::msg::OccupancyGrid & grid, double rear_x, double lane_y)
{
  add_box(grid, rear_x, rear_x + 4.5, lane_y - 2.9, lane_y - 1.0);
}

// Sim trajectory-planner footprint (action_sim.yaml).
static const FootprintBox kFootprint{-0.5, 3.5, -1.2, 1.2};

static ElasticBandConfig band_config()
{
  ElasticBandConfig cfg;
  cfg.enabled = true;
  return cfg;
}

// Sim speed limits and footprint; also used for its exact footprint collision check.
static TrajectoryConfig core_config()
{
  TrajectoryConfig cfg;
  cfg.stop_distance = 0.3;
  cfg.max_speed = 10.0;
  cfg.max_tangential_accel = 2.2;
  cfg.max_emergency_accel = 5.0;
  cfg.max_lateral_accel = 1.0;
  cfg.interpolation_resolution = 0.1;
  cfg.footprint_x_min = kFootprint.x_min;
  cfg.footprint_x_max = kFootprint.x_max;
  cfg.footprint_y_min = kFootprint.y_min;
  cfg.footprint_y_max = kFootprint.y_max;
  return cfg;
}

// Largest y of band poses with x in [x0, x1].
static double max_y(const nav_msgs::msg::Path & band, double x0, double x1)
{
  double best = -1e9;
  for (const auto & p : band.poses) {
    if (p.pose.position.x >= x0 && p.pose.position.x <= x1) {
      best = std::max(best, p.pose.position.y);
    }
  }
  return best;
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "distance field measures metres to the nearest lethal cell", "[distance_field]")
{
  auto grid = make_grid();
  add_box(grid, 5.0, 5.1, 0.0, 0.1);  // one lethal cell, centre (5.05, 0.05)
  const DistanceField field(grid, 100, 5.0);

  REQUIRE(field.distance(5.05, 0.05) == Catch::Approx(0.0).margin(1e-6));
  REQUIRE(field.distance(6.05, 0.05) == Catch::Approx(1.0).margin(0.01));  // along a grid axis: exact
  REQUIRE(field.distance(5.65, 0.85) == Catch::Approx(1.0).margin(0.1));  // diagonal: chamfer within ~8%
  REQUIRE(field.distance(40.0, 0.0) == Catch::Approx(5.0));  // capped at max_distance
  REQUIRE(field.distance(100.0, 0.0) == Catch::Approx(5.0));  // outside the grid

  double gx = 0.0;
  double gy = 0.0;
  field.gradient(6.05, 0.05, gx, gy);
  REQUIRE(gx > 0.9);  // points away from the obstacle
  REQUIRE(std::fabs(gy) < 0.1);

  REQUIRE(field.distance(4.05, 0.05) == Catch::Approx(1.0).margin(0.01));
  REQUIRE(field.distance(5.05, 1.05) == Catch::Approx(1.0).margin(0.01));
  REQUIRE(field.distance(5.05, -0.95) == Catch::Approx(1.0).margin(0.01));
  REQUIRE(field.distance(4.45, 0.85) == Catch::Approx(1.0).margin(0.1));
  REQUIRE(field.distance(4.45, -0.75) == Catch::Approx(1.0).margin(0.1));
  REQUIRE(field.distance(5.65, -0.75) == Catch::Approx(1.0).margin(0.1));
  field.gradient(5.05, -0.95, gx, gy);  // sideways component, the one the band uses
  REQUIRE(gy < -0.9);
  REQUIRE(std::fabs(gx) < 0.1);
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "band lies on the lattice path when nothing is near", "[elastic_band]")
{
  ElasticBand band(band_config(), kFootprint);
  const auto out = band.update(make_path(-2.0, 35.0, 0.0), make_grid(), Pose2D{});

  REQUIRE(out.poses.size() == 75u);  // 37 m, a point every 0.5 m, both ends included
  for (const auto & p : out.poses) {
    REQUIRE(std::fabs(p.pose.position.y) < 1e-9);
  }
}

TEST_CASE_METHOD(wato::test::TestExecutorFixture, "band does not cut road curves", "[elastic_band]")
{
  // 25 m radius left curve starting at the car; centre (0, 25).
  nav_msgs::msg::Path path;
  for (double a = 0.0; a <= 1.4 + 1e-9; a += 0.04) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = 25.0 * std::sin(a);
    pose.pose.position.y = 25.0 - 25.0 * std::cos(a);
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  ElasticBand band(band_config(), kFootprint);
  nav_msgs::msg::Path out;
  for (int k = 0; k < 10; ++k) {
    out = band.update(path, make_grid(), Pose2D{});
  }
  for (const auto & p : out.poses) {
    // 1 m chords sit at most 0.005 m inside the arc
    REQUIRE(std::hypot(p.pose.position.x, p.pose.position.y - 25.0) == Catch::Approx(25.0).margin(0.01));
  }
}

TEST_CASE_METHOD(wato::test::TestExecutorFixture, "band swerves around a parked car and comes back", "[elastic_band]")
{
  auto grid = make_grid();
  add_parked_car(grid, 15.0, 0.0);  // x 15..19.5, y -2.9..-1.0
  ElasticBand band(band_config(), kFootprint);
  TrajectoryCore checker(core_config());

  nav_msgs::msg::Path out;
  for (int k = 0; k < 20; ++k) {
    out = band.update(make_path(-2.0, 35.0, 0.0), grid, Pose2D{});
  }

  REQUIRE_FALSE(checker.find_first_collision(out, grid).has_value());  // whole footprint clears the car
  REQUIRE(max_y(out, 12.0, 19.5) > 0.4);  // swerved left beside it
  REQUIRE(max_y(out, 12.0, 19.5) <= 1.0 + 1e-9);  // within max_lateral_offset
  REQUIRE(std::fabs(max_y(out, 30.0, 35.0)) < 0.15);  // back on the lane centre
  REQUIRE(std::fabs(out.poses.front().pose.position.y) < 1e-9);  // still starts at the car
}

}  // namespace wato
