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

#include <cmath>
#include <vector>

#include <catch2/catch_all.hpp>
#include <wato_test/wato_test.hpp>

#include "trajectory_planner/distance_field.hpp"

namespace wato
{

using trajectory_planner::DistanceField;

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

}  // namespace wato
