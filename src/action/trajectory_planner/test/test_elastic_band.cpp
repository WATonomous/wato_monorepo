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
#include <limits>
#include <optional>
#include <stdexcept>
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

// Mark cells whose centre, moved into the map from a car at `car`, lies in the map box [x0, x1] x [y0, y1].
static void add_map_box(
  nav_msgs::msg::OccupancyGrid & grid, const Pose2D & car, double x0, double x1, double y0, double y1)
{
  const double res = grid.info.resolution;
  const double c = std::cos(car.yaw);
  const double s = std::sin(car.yaw);
  for (unsigned cy = 0; cy < grid.info.height; ++cy) {
    for (unsigned cx = 0; cx < grid.info.width; ++cx) {
      const double x = grid.info.origin.position.x + (cx + 0.5) * res;
      const double y = grid.info.origin.position.y + (cy + 0.5) * res;
      const double mx = car.x + c * x - s * y;
      const double my = car.y + s * x + c * y;
      if (mx >= x0 && mx <= x1 && my >= y0 && my <= y1) {
        grid.data[cy * grid.info.width + cx] = 100;
      }
    }
  }
}

// Map path along y = 0 from map x0 to x1 (one pose per metre), as seen from a car at `car`.
static nav_msgs::msg::Path make_map_path(double x0, double x1, const Pose2D & car)
{
  nav_msgs::msg::Path path;
  const double c = std::cos(car.yaw);
  const double s = std::sin(car.yaw);
  for (double x = x0; x <= x1 + 1e-9; x += 1.0) {
    const double dx = x - car.x;
    const double dy = -car.y;
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = c * dx + s * dy;
    pose.pose.position.y = -s * dx + c * dy;
    pose.pose.orientation.z = std::sin(-0.5 * car.yaw);
    pose.pose.orientation.w = std::cos(-0.5 * car.yaw);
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

// Core with the band switched on (default band parameters).
static TrajectoryConfig band_core_config()
{
  TrajectoryConfig cfg = core_config();
  cfg.elastic_band = band_config();
  return cfg;
}

// The band after `updates` costmaps with the car at the origin.
static std::optional<nav_msgs::msg::Path> settle(
  ElasticBand & band, const nav_msgs::msg::Path & path, const nav_msgs::msg::OccupancyGrid & grid, int updates = 20)
{
  std::optional<nav_msgs::msg::Path> out;
  for (int k = 0; k < updates; ++k) {
    out = band.update(path, grid, Pose2D{});
  }
  return out;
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
  DistanceField field(100, 4.8);  // capped two cells further out, at 5.0 m
  field.update(grid);

  REQUIRE(field.distance(5.05, 0.05) == Catch::Approx(0.0).margin(1e-6));
  REQUIRE(field.distance(6.05, 0.05) == Catch::Approx(1.0).margin(0.01));  // along a grid axis: exact
  REQUIRE(field.distance(5.65, 0.85) == Catch::Approx(1.0).margin(0.1));  // diagonal: chamfer within ~8%
  REQUIRE(field.distance(40.0, 0.0) == Catch::Approx(5.0));  // capped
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
  wato::test::TestExecutorFixture, "distance field keeps nothing from the previous costmap", "[distance_field]")
{
  // The band keeps one field and refills it for every costmap.
  auto grid = make_grid();
  add_box(grid, 5.0, 5.1, 0.0, 0.1);
  DistanceField field(100, 4.8);
  field.update(grid);
  REQUIRE(field.distance(5.05, 0.05) == Catch::Approx(0.0).margin(1e-6));

  field.update(make_grid());  // the obstacle is gone
  REQUIRE(field.distance(5.05, 0.05) == Catch::Approx(5.0));

  nav_msgs::msg::OccupancyGrid coarse;  // other cell size, grid size and origin: x 0..20, y -2..2
  coarse.info.resolution = 0.5;
  coarse.info.width = 40;
  coarse.info.height = 8;
  coarse.info.origin.position.y = -2.0;
  coarse.data.assign(40 * 8, 0);
  coarse.data[4 * 40 + 20] = 100;  // cell centred on (10.25, 0.25)
  field.update(coarse);
  REQUIRE(field.distance(10.25, 0.25) == Catch::Approx(0.0).margin(1e-6));
  REQUIRE(field.distance(12.25, 0.25) == Catch::Approx(2.0));
  REQUIRE(field.distance(30.0, 0.25) == Catch::Approx(5.8));  // outside the grid: 4.8 m + two 0.5 m cells

  coarse.data.clear();  // a broken costmap reads as free, not as the one before it
  field.update(coarse);
  REQUIRE(field.distance(10.25, 0.25) > 4.0);
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "distance field gradient is full up to max_distance", "[distance_field]")
{
  // gradient() samples one cell either side, so a cap right at max_distance would weaken the push out there.
  auto grid = make_grid();
  add_box(grid, 5.0, 5.1, -6.0, 6.0);  // wall across the grid
  DistanceField field(100, 2.0);
  field.update(grid);
  double gx = 0.0;
  double gy = 0.0;
  field.gradient(7.05, 0.05, gx, gy);  // 2.0 m from the wall
  REQUIRE(gx == Catch::Approx(1.0).margin(0.01));
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "band lies on the lattice path when nothing is near", "[elastic_band]")
{
  ElasticBand band(band_config(), kFootprint);
  const auto out = band.update(make_path(-2.0, 35.0, 0.0), make_grid(), Pose2D{});

  REQUIRE(out.has_value());
  REQUIRE(out->poses.size() == 75u);  // 37 m, a point every 0.5 m, both ends included
  for (const auto & p : out->poses) {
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
  std::optional<nav_msgs::msg::Path> out;
  for (int k = 0; k < 10; ++k) {
    out = band.update(path, make_grid(), Pose2D{});
  }
  REQUIRE(out.has_value());
  for (const auto & p : out->poses) {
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

  std::optional<nav_msgs::msg::Path> out;
  for (int k = 0; k < 20; ++k) {
    out = band.update(make_path(-2.0, 35.0, 0.0), grid, Pose2D{});
  }

  REQUIRE(out.has_value());  // every footprint circle ahead of the car is clear
  REQUIRE_FALSE(checker.find_first_collision(*out, grid).has_value());  // and so is the exact footprint box
  REQUIRE(max_y(*out, 12.0, 19.5) > 0.6);  // swerved left beside it (settles ~0.8)
  REQUIRE(max_y(*out, 12.0, 19.5) <= 1.0 + 1e-9);  // within max_lateral_offset
  for (const auto & p : out->poses) {
    if (p.pose.position.x >= 30.0) {
      REQUIRE(std::fabs(p.pose.position.y) < 0.15);  // back on the lane centre
    }
  }
  REQUIRE(std::fabs(out->poses.front().pose.position.y) < 1e-9);  // still starts at the car
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "band keeps its shape in the map while the car moves and turns", "[elastic_band]")
{
  // Learn the swerve with the car turned, then move and turn the car over an empty costmap: only the stored
  // band can still bend the new one, so this pins down both frame transforms and the warm start.
  ElasticBand band(band_config(), kFootprint);
  const Pose2D first{0.0, 0.1, 0.25};
  auto grid = make_grid();
  add_map_box(grid, first, 15.0, 19.5, -2.9, -1.0);
  for (int k = 0; k < 20; ++k) {
    band.update(make_map_path(-2.0, 35.0, first), grid, first);
  }

  const Pose2D second{3.0, 0.0, -0.1};
  const auto out = band.update(make_map_path(-2.0, 38.0, second), make_grid(), second);
  REQUIRE(out.has_value());
  double y_at_17 = 0.0;
  for (const auto & p : out->poses) {
    const double mx = second.x + std::cos(second.yaw) * p.pose.position.x - std::sin(second.yaw) * p.pose.position.y;
    const double my = second.y + std::sin(second.yaw) * p.pose.position.x + std::cos(second.yaw) * p.pose.position.y;
    if (std::fabs(mx - 17.0) < 0.26) {
      y_at_17 = my;
    }
  }
  REQUIRE(y_at_17 > 0.5);  // the swerve is still there, at the same place in the map

  // Every pose faces along the band.
  for (size_t i = 1; i + 1 < out->poses.size(); ++i) {
    const auto & q = out->poses[i].pose.orientation;
    const double yaw = std::atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z * q.z);
    const auto & a = out->poses[i - 1].pose.position;
    const auto & c = out->poses[i + 1].pose.position;
    REQUIRE(std::fabs(std::remainder(yaw - std::atan2(c.y - a.y, c.x - a.x), 2.0 * M_PI)) < 1e-6);
  }
}

TEST_CASE_METHOD(wato::test::TestExecutorFixture, "band rejects a config that would hang the planner", "[elastic_band]")
{
  ElasticBandConfig cfg = band_config();
  cfg.spacing = 0.0;
  bool threw = false;
  try {
    ElasticBand band(cfg, kFootprint);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  REQUIRE(threw);
}

TEST_CASE_METHOD(wato::test::TestExecutorFixture, "band behind the car keeps where the car drove", "[elastic_band]")
{
  // After the swerve, put the car 2 m past the parked car, on the band: the trajectory's tail 2 m behind the car
  // must be where the band was (where the car drove), not at the car's current offset (that ghost footprint would
  // sit on the parked car).
  auto grid = make_grid();
  add_parked_car(grid, 15.0, 0.0);
  ElasticBand band(band_config(), kFootprint);
  std::optional<nav_msgs::msg::Path> first;
  for (int k = 0; k < 20; ++k) {
    first = band.update(make_path(-2.0, 35.0, 0.0), grid, Pose2D{});
  }
  REQUIRE(first.has_value());
  double y19 = 0.0;
  double y21 = 0.0;
  for (const auto & p : first->poses) {
    if (std::fabs(p.pose.position.x - 19.0) < 0.01) {
      y19 = p.pose.position.y;
    }
    if (std::fabs(p.pose.position.x - 21.0) < 0.01) {
      y21 = p.pose.position.y;
    }
  }

  auto grid_at_21 = make_grid();
  add_parked_car(grid_at_21, 15.0 - 21.0, -y21);
  const auto out = band.update(make_path(17.0 - 21.0, 56.0 - 21.0, -y21), grid_at_21, Pose2D{21.0, y21, 0.0});
  REQUIRE(out.has_value());
  double tail = 0.0;
  for (const auto & p : out->poses) {
    if (std::fabs(p.pose.position.x + 2.0) < 0.01) {
      tail = y21 + p.pose.position.y;  // map y of the band at map x = 19
    }
  }
  INFO("band at x=19 before: " << y19 << ", car y: " << y21 << ", tail now: " << tail);
  REQUIRE(tail == Catch::Approx(y19).margin(0.05));
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "band leaves a car that is off the lattice path smoothly", "[elastic_band]")
{
  // The car is 1.5 m left of the lattice path, beyond the 1.0 m cap: the cap tapers down ahead of it instead of
  // yanking the band to 1.0 m at the first free station.
  ElasticBand band(band_config(), kFootprint);
  std::optional<nav_msgs::msg::Path> out;
  for (int k = 0; k < 20; ++k) {
    out = band.update(make_path(-2.0, 35.0, -1.5), make_grid(), Pose2D{});
  }
  REQUIRE(out.has_value());
  double max_jump = 0.0;
  for (size_t i = 1; i < out->poses.size(); ++i) {
    max_jump = std::max(max_jump, std::fabs(out->poses[i].pose.position.y - out->poses[i - 1].pose.position.y));
  }
  REQUIRE(max_jump < 0.25);
}

TEST_CASE_METHOD(wato::test::TestExecutorFixture, "band stops at 400 points on an absurdly long path", "[elastic_band]")
{
  nav_msgs::msg::Path path;
  for (const double x : {0.0, 1e6}) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = x;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  ElasticBand band(band_config(), kFootprint);
  const auto out = band.update(path, make_grid(), Pose2D{});
  REQUIRE(out.has_value());
  REQUIRE(out->poses.size() == 400u);
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture,
  "band still swerves past a parked car when the lane is blocked further on",
  "[elastic_band]")
{
  // A queue (a car across the lane) further on must not cancel the swerve around a nearer parked car: the band
  // stays usable, and the collision check along it stops the car at the queue, not behind the parked car.
  auto grid = make_grid();
  add_parked_car(grid, 15.0, 0.0);
  add_box(grid, 30.0, 34.5, -1.0, 1.0);  // stopped car straddling the lane centre
  ElasticBand band(band_config(), kFootprint);
  TrajectoryCore checker(core_config());
  std::optional<nav_msgs::msg::Path> out;
  for (int k = 0; k < 20; ++k) {
    out = band.update(make_path(-2.0, 35.0, 0.0), grid, Pose2D{});
  }
  REQUIRE(out.has_value());
  REQUIRE(max_y(*out, 12.0, 19.5) > 0.6);  // still passes the parked car
  const auto hit = checker.find_first_collision(*out, grid);
  REQUIRE(hit.has_value());
  REQUIRE(*hit > 25.0);  // first contact is the queue (~28.5 m along the band), not the parked car (~13.5 m)
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture,
  "band stays usable past a parked car with a queue ahead while the car is yawed",
  "[elastic_band]")
{
  // With the costmap yawed against the lane, grid-snapped gradients slide the band sideways where it meets a car
  // stopped across the lane. That drift must not count as a blocked swerve and drop the band beside the parked car.
  const Pose2D car{0.0, 0.0, 0.05};
  auto grid = make_grid();
  add_map_box(grid, car, 15.0, 19.5, -2.9, -1.0);  // parked car
  add_map_box(grid, car, 30.0, 34.5, -1.0, 1.0);  // queue across the lane
  ElasticBand band(band_config(), kFootprint);
  int dropped = 0;
  for (int k = 0; k < 60; ++k) {
    if (!band.update(make_map_path(-2.0, 35.0, car), grid, car).has_value()) {
      ++dropped;
    }
  }
  INFO("dropped " << dropped << " of 60");
  REQUIRE(dropped == 0);
}

TEST_CASE_METHOD(wato::test::TestExecutorFixture, "band skips a broken path segment", "[elastic_band]")
{
  auto path = make_path(-2.0, 35.0, 0.0);
  path.poses[10].pose.position.x = std::numeric_limits<double>::infinity();
  ElasticBand band(band_config(), kFootprint);
  const auto out = band.update(path, make_grid(), Pose2D{});
  REQUIRE(out.has_value());
  for (const auto & p : out->poses) {
    REQUIRE(std::isfinite(p.pose.position.x));
    REQUIRE(std::isfinite(p.pose.position.y));
  }
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "band keeps the swerve as the car closes in and passes", "[elastic_band]")
{
  // An earlier approach dropped its swerve ~4 m before the obstacle and stopped. Here the car follows the
  // band 1 m at a time until it is well past the parked car; every band it sees must stay usable, and the
  // footprint check along it (front edge and rear corners), tail behind the car included, must miss the parked car.
  ElasticBand band(band_config(), kFootprint);
  TrajectoryCore checker(core_config());
  double ego_x = 0.0;  // car position in the map
  double ego_y = 0.0;
  double widest = 0.0;
  for (int step = 0; step <= 26; ++step, ego_x += 1.0) {
    auto grid = make_grid();
    add_parked_car(grid, 15.0 - ego_x, -ego_y);  // map-fixed parked car, seen from the moving car
    const auto path = make_path(-2.0, 35.0, -ego_y);  // lane centre (map y = 0), seen from the car

    std::optional<nav_msgs::msg::Path> out;
    for (int k = 0; k < 3; ++k) {
      out = band.update(path, grid, Pose2D{ego_x, ego_y, 0.0});
    }
    INFO("car at map x = " << ego_x << ", y = " << ego_y);
    REQUIRE(out.has_value());
    REQUIRE_FALSE(checker.find_first_collision(*out, grid).has_value());

    // Drive 1 m along the band: the band point 1 m ahead becomes the next car position.
    for (const auto & p : out->poses) {
      if (std::fabs(p.pose.position.x - 1.0) < 0.25) {
        ego_y += p.pose.position.y;
        break;
      }
    }
    widest = std::max(widest, ego_y);
  }
  REQUIRE(widest > 0.2);  // the car really moved over to pass
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture,
  "band reports a blocked lane so the planner brakes on the lattice path",
  "[elastic_band]")
{
  auto grid = make_grid();
  add_box(grid, 15.0, 19.5, -2.9, -0.1);  // passing needs a 1.1 m swerve; the cap is 1.0 m
  ElasticBand band(band_config(), kFootprint);
  std::optional<nav_msgs::msg::Path> out;
  for (int k = 0; k < 20; ++k) {
    out = band.update(make_path(-2.0, 35.0, 0.0), grid, Pose2D{});
  }
  REQUIRE_FALSE(out.has_value());
}

TEST_CASE_METHOD(wato::test::TestExecutorFixture, "band forgets its old shape after a lane change", "[elastic_band]")
{
  auto grid = make_grid();
  add_parked_car(grid, 15.0, 0.0);
  ElasticBand band(band_config(), kFootprint);
  for (int k = 0; k < 20; ++k) {
    band.update(make_path(-2.0, 35.0, 0.0), grid, Pose2D{});
  }

  // The car is now 3.5 m to the left in the next lane, which is empty.
  const auto out = band.update(make_path(-2.0, 35.0, 0.0), make_grid(), Pose2D{0.0, 3.5, 0.0});
  REQUIRE(out.has_value());
  for (const auto & p : out->poses) {
    REQUIRE(std::fabs(p.pose.position.y) < 1e-9);
  }
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture,
  "compute_trajectory with the band drives past a parked car",
  "[elastic_band][trajectory_core]")
{
  auto grid = make_grid();
  add_parked_car(grid, 15.0, 0.0);
  TrajectoryCore core(band_core_config());

  wato_trajectory_msgs::msg::Trajectory traj;
  for (int k = 0; k < 20; ++k) {
    traj = core.compute_trajectory(make_path(-2.0, 35.0, 0.0), grid, 10.0, 5.0);
  }
  REQUIRE(traj.points.size() == 75u);  // the band's points, not the lattice path's 38
  for (const auto & pt : traj.points) {
    INFO("x = " << pt.pose.position.x);
    REQUIRE(pt.max_speed > 2.0);  // never told to stop (the swerve's own curvature slows it to ~2.4-3.4 m/s)
  }
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture,
  "compute_trajectory brakes on the lattice path when the band is blocked",
  "[elastic_band][trajectory_core]")
{
  auto grid = make_grid();
  add_box(grid, 15.0, 19.5, -2.9, -0.1);  // passing needs a 1.1 m swerve; the cap is 1.0 m
  TrajectoryCore core(band_core_config());

  wato_trajectory_msgs::msg::Trajectory traj;
  for (int k = 0; k < 20; ++k) {
    traj = core.compute_trajectory(make_path(-2.0, 35.0, 0.0), grid, 10.0, 5.0);
  }
  REQUIRE(traj.points.size() == 38u);  // the lattice path's own poses
  bool stops = false;
  for (const auto & pt : traj.points) {
    REQUIRE(std::fabs(pt.pose.position.y) < 1e-9);  // stays in its lane
    stops = stops || pt.max_speed == 0.0;
  }
  REQUIRE(stops);  // and brakes before the obstacle
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture,
  "compute_trajectory keeps the swerve fixed in the map when the car moves",
  "[elastic_band][trajectory_core]")
{
  // The core must give the band the costmap's pose in the map (the output is converted back here, as the node does).
  // Learn the swerve, then move and turn the car 10 m over an empty costmap: only a band kept in the map is still
  // beside the parked car.
  TrajectoryCore core(band_core_config());
  const Pose2D first{0.0, 0.0, 0.1};
  auto grid = make_grid();
  add_map_box(grid, first, 15.0, 19.5, -2.9, -1.0);
  for (int k = 0; k < 20; ++k) {
    core.compute_trajectory(make_map_path(-2.0, 35.0, first), grid, 10.0, 5.0, first);
  }

  const Pose2D second{10.0, 0.0, -0.1};
  const auto traj = core.compute_trajectory(make_map_path(8.0, 45.0, second), make_grid(), 10.0, 5.0, second);
  double y_at_17 = -1e9;
  for (const auto & pt : traj.points) {
    const double mx = second.x + std::cos(second.yaw) * pt.pose.position.x - std::sin(second.yaw) * pt.pose.position.y;
    const double my = second.y + std::sin(second.yaw) * pt.pose.position.x + std::cos(second.yaw) * pt.pose.position.y;
    if (std::fabs(mx - 17.0) < 0.26) {
      y_at_17 = my;
    }
  }
  REQUIRE(y_at_17 > 0.5);  // still swerved left beside the parked car's map position
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "band waits a moment before coming back after being blocked", "[elastic_band]")
{
  auto blocked = make_grid();
  add_box(blocked, 15.0, 19.5, -2.9, -0.1);  // needs more than the 1.0 m cap
  ElasticBand band(band_config(), kFootprint);
  for (int k = 0; k < 5; ++k) {
    band.update(make_path(-2.0, 35.0, 0.0), blocked, Pose2D{});
  }
  int waited = 0;
  while (!band.update(make_path(-2.0, 35.0, 0.0), make_grid(), Pose2D{}).has_value() && waited < 100) {
    ++waited;
  }
  REQUIRE(waited == 10);
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "band needs a fully clear update to come back after being blocked", "[elastic_band]")
{
  // After a block the band must be fully clear again (circle clearance >= 0) before it is used; the -0.15 m tolerance
  // only applies while it is in use. A clear update during the debounce must not lower that bar.
  auto blocked = make_grid();
  add_box(blocked, 15.0, 19.5, -2.9, -0.1);  // needs more than the 1.0 m cap
  auto marginal = make_grid();
  add_box(marginal, 15.0, 19.5, -2.9, -0.3);  // at the cap the circles overlap by ~0.07 m: inside the tolerance
  ElasticBand band(band_config(), kFootprint);
  const auto path = make_path(-2.0, 35.0, 0.0);
  for (int k = 0; k < 5; ++k) {
    band.update(path, blocked, Pose2D{});
  }
  band.update(path, make_grid(), Pose2D{});  // one clear update during the debounce
  for (int k = 0; k < 20; ++k) {
    REQUIRE_FALSE(band.update(path, marginal, Pose2D{}).has_value());
  }
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture,
  "band stays in use when blocked mid-swerve so the car brakes on it",
  "[elastic_band]")
{
  // Beside the parked car the lattice path runs through it. If the swerve gets blocked further on, the plan must stay
  // on the band (and brake there) instead of jumping back onto the lattice path.
  auto grid = make_grid();
  add_parked_car(grid, 15.0, 0.0);
  ElasticBand band(band_config(), kFootprint);
  std::optional<nav_msgs::msg::Path> out;
  for (int k = 0; k < 20; ++k) {
    out = band.update(make_path(-2.0, 35.0, 0.0), grid, Pose2D{});
  }
  REQUIRE(out.has_value());
  double car_y = 0.0;  // the band beside the parked car, where the car now is
  for (const auto & p : out->poses) {
    if (std::fabs(p.pose.position.x - 16.0) < 0.01) {
      car_y = p.pose.position.y;
    }
  }
  REQUIRE(car_y > 0.5);

  // Car at map (16, car_y); something now blocks the way on: map box x 22..26, y -0.5..2.5.
  auto blocked = make_grid();
  add_parked_car(blocked, 15.0 - 16.0, -car_y);
  add_box(blocked, 22.0 - 16.0, 26.0 - 16.0, -0.5 - car_y, 2.5 - car_y);
  const auto next = band.update(make_path(-4.0, 35.0, -car_y), blocked, Pose2D{16.0, car_y, 0.0});
  REQUIRE(next.has_value());  // the band, not the lattice path through the parked car beside us
}

TEST_CASE_METHOD(wato::test::TestExecutorFixture, "band poses keep the lattice path's height", "[elastic_band]")
{
  // In a tilted vehicle frame the lattice path's z varies; band poses must carry it so the node's 3-D inverse
  // transform returns them exactly.
  auto path = make_path(-2.0, 35.0, 0.0);
  for (auto & p : path.poses) {
    p.pose.position.z = 0.3 + 0.01 * p.pose.position.x;
  }
  ElasticBand band(band_config(), kFootprint);
  const auto out = band.update(path, make_grid(), Pose2D{});
  REQUIRE(out.has_value());
  for (const auto & p : out->poses) {
    REQUIRE(p.pose.position.z == Catch::Approx(0.3 + 0.01 * p.pose.position.x).margin(1e-9));
  }
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture,
  "band stays in use after a block mid-swerve clears and the car returns to its lane",
  "[elastic_band]")
{
  // A block while swerved must not leave the re-entry debounce armed: once the car is back near the lattice path after
  // the pass, falling back to it would put the footprint behind the car on the parked car and stop the car dead.
  ElasticBand band(band_config(), kFootprint);
  double ego_x = 0.0;
  double ego_y = 0.0;
  bool seen_swerve = false;
  for (int step = 0; step <= 30; ++step, ego_x += 1.0) {
    auto grid = make_grid();
    add_parked_car(grid, 15.0 - ego_x, -ego_y);
    if (step >= 16 && step <= 18) {
      add_box(grid, 22.0 - ego_x, 26.0 - ego_x, -0.5 - ego_y, 2.5 - ego_y);  // briefly blocks the way on
    }
    const auto path = make_path(-2.0, 35.0, -ego_y);
    std::optional<nav_msgs::msg::Path> out;
    for (int k = 0; k < 3; ++k) {
      out = band.update(path, grid, Pose2D{ego_x, ego_y, 0.0});
      INFO("step " << step << " update " << k << ", car at map (" << ego_x << ", " << ego_y << ")");
      if (seen_swerve) {
        REQUIRE(out.has_value());
      }
    }
    REQUIRE(out.has_value());
    for (const auto & p : out->poses) {
      if (std::fabs(p.pose.position.x - 1.0) < 0.25) {
        ego_y += p.pose.position.y;
        break;
      }
    }
    seen_swerve = seen_swerve || ego_y > 0.5;
  }
}

// ---------------------------------------------------------------------------
// Settings that used to be constants. The cases above run on their defaults.
// ---------------------------------------------------------------------------

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "cap_taper sets how fast the cap shrinks ahead of the car", "[elastic_band]")
{
  // Car 1.5 m left of the path, cap 1.0 m. At 1 m per m the cap is back to 1.0 m at the first point ahead.
  ElasticBandConfig cfg = band_config();
  cfg.cap_taper = 1.0;
  ElasticBand band(cfg, kFootprint);
  const auto out = settle(band, make_path(-2.0, 35.0, -1.5), make_grid());
  REQUIRE(out.has_value());
  REQUIRE(max_y(*out, 0.25, 35.0) + 1.5 <= 1.0 + 1e-9);
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "warm_start_reach sets how far away an old band is still reused", "[elastic_band]")
{
  // Same lane change as above (3.5 m), but the old band is now within reach, so the new one starts bent towards it.
  auto grid = make_grid();
  add_parked_car(grid, 15.0, 0.0);
  ElasticBandConfig cfg = band_config();
  cfg.warm_start_reach = 5.0;
  ElasticBand band(cfg, kFootprint);
  const auto path = make_path(-2.0, 35.0, 0.0);
  settle(band, path, grid);
  const auto out = band.update(path, make_grid(), Pose2D{0.0, 3.5, 0.0});
  REQUIRE(out.has_value());
  REQUIRE(max_y(*out, 5.0, 30.0) < -0.5);
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "swerve_threshold sets which points can block the band", "[elastic_band]")
{
  // A gap too narrow for the car, centred 0.7 m left of the path: the band settles there and overlaps both sides.
  auto grid = make_grid();
  add_box(grid, 15.0, 19.5, -2.9, -0.3);
  add_box(grid, 15.0, 19.5, 1.7, 3.6);
  for (const double threshold : {0.5, 0.9}) {
    ElasticBandConfig cfg = band_config();
    cfg.swerve_threshold = threshold;
    ElasticBand band(cfg, kFootprint);
    INFO("threshold " << threshold);
    REQUIRE(settle(band, make_path(-2.0, 35.0, 0.0), grid).has_value() == (threshold > 0.7));
  }
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture,
  "swerve_threshold sets how far off its path a blocked car still brakes in its lane",
  "[elastic_band]")
{
  // The lane is blocked (passing needs 1.1 m, the cap is 1.0 m) and the car is 0.6 m left of the path.
  auto grid = make_grid();
  add_box(grid, 15.0, 19.5, -3.5, -0.7);
  for (const double threshold : {0.5, 0.7}) {
    ElasticBandConfig cfg = band_config();
    cfg.swerve_threshold = threshold;
    ElasticBand band(cfg, kFootprint);
    INFO("threshold " << threshold);
    REQUIRE(settle(band, make_path(-2.0, 35.0, -0.6), grid).has_value() == (threshold < 0.6));
  }
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "usable_hysteresis sets the overlap a band in use may have", "[elastic_band]")
{
  // The obstacle creeps towards the lane until the circles overlap it by ~0.07 m with the band at its 1.0 m cap.
  for (const double tolerance : {0.15, 0.0}) {
    ElasticBandConfig cfg = band_config();
    cfg.usable_hysteresis = tolerance;
    ElasticBand band(cfg, kFootprint);
    std::optional<nav_msgs::msg::Path> out;
    for (const double edge : {-0.7, -0.6, -0.5, -0.4, -0.3}) {
      auto grid = make_grid();
      add_box(grid, 15.0, 19.5, -2.9, edge);
      out = settle(band, make_path(-2.0, 35.0, 0.0), grid);
    }
    INFO("tolerance " << tolerance);
    REQUIRE(out.has_value() == (tolerance > 0.07));
  }
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "reentry_updates sets the wait after a blocked band", "[elastic_band]")
{
  auto blocked = make_grid();
  add_box(blocked, 15.0, 19.5, -2.9, -0.1);  // needs more than the 1.0 m cap
  const auto path = make_path(-2.0, 35.0, 0.0);
  for (const int updates : {0, 3}) {
    ElasticBandConfig cfg = band_config();
    cfg.reentry_updates = updates;
    ElasticBand band(cfg, kFootprint);
    REQUIRE_FALSE(settle(band, path, blocked, 5).has_value());
    int waited = 0;
    while (!band.update(path, make_grid(), Pose2D{}).has_value() && waited < 100) {
      ++waited;
    }
    REQUIRE(waited == updates);
  }
}

TEST_CASE_METHOD(wato::test::TestExecutorFixture, "band may be capped below swerve_threshold", "[elastic_band]")
{
  // No point then counts as swerving, so the band is always used and the collision check along it does the braking.
  auto grid = make_grid();
  add_parked_car(grid, 15.0, 0.0);
  ElasticBandConfig cfg = band_config();
  cfg.max_lateral_offset = 0.4;
  ElasticBand band(cfg, kFootprint);
  TrajectoryCore checker(core_config());
  const auto out = settle(band, make_path(-2.0, 35.0, 0.0), grid);
  REQUIRE(out.has_value());
  REQUIRE_FALSE(checker.find_first_collision(*out, grid).has_value());  // 0.4 m is enough for this one
}

TEST_CASE_METHOD(wato::test::TestExecutorFixture, "band rejects negative settings", "[elastic_band]")
{
  for (double ElasticBandConfig::* setting :
       {&ElasticBandConfig::cap_taper,
        &ElasticBandConfig::warm_start_reach,
        &ElasticBandConfig::swerve_threshold,
        &ElasticBandConfig::usable_hysteresis})
  {
    ElasticBandConfig cfg = band_config();
    cfg.*setting = -0.1;
    REQUIRE_THROWS_AS(ElasticBand(cfg, kFootprint), std::invalid_argument);
  }
  ElasticBandConfig cfg = band_config();
  cfg.reentry_updates = -1;
  REQUIRE_THROWS_AS(ElasticBand(cfg, kFootprint), std::invalid_argument);
}

}  // namespace wato
