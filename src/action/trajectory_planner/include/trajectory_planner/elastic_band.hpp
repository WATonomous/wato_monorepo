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

#include <array>
#include <optional>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"

namespace trajectory_planner
{

/// Planar pose of one frame inside another (m, m, rad).
struct Pose2D
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

/// Vehicle footprint box in the vehicle frame (m); same numbers as TrajectoryConfig.
struct FootprintBox
{
  double x_min = 0.0;
  double x_max = 0.0;
  double y_min = 0.0;
  double y_max = 0.0;
};

struct ElasticBandConfig
{
  bool enabled = false;
  double spacing = 0.5;  // distance between band points along the path (m)
  int iterations = 15;  // force iterations per costmap update
  double influence_distance = 0.5;  // rho0: obstacles push the band when clearance is below this (m)
  double k_contraction = 4.0;  // smooths the swerve; higher = rounder swerve corners, faster passing
  double k_repulsion = 2.0;  // push away from obstacles
  double k_anchor = 0.1;  // pull back onto the lattice path once past an obstacle
  // m moved per unit force; stable while step_gain * (k_repulsion + k_anchor + 4 * k_contraction / spacing) < 2
  double step_gain = 0.05;
  double max_step = 0.1;  // cap on the sideways move per iteration (m)
  double max_lateral_offset = 1.0;  // cap on the distance from the lattice path (m)
};

/**
 * @brief Elastic band (Quinlan & Khatib 1993) laid over the lattice path.
 *
 * Each band point only moves along its path normal, which removes the paper's tangential force by
 * construction. Forces: repulsion from obstacles closer than influence_distance, contraction on the
 * sideways offsets, and an anchor back to the lattice path. The vehicle's station is pinned to its
 * sideways offset, and stations behind it keep the band's history (where the vehicle drove). The band is
 * kept between calls in the path frame, so a swerve carries on as the car approaches an obstacle instead
 * of being re-decided on every costmap.
 */
class ElasticBand
{
public:
  /// @throws std::invalid_argument if spacing <= 0, or iterations, step_gain, max_step or max_lateral_offset is
  /// negative.
  ElasticBand(const ElasticBandConfig & config, const FootprintBox & footprint);

  /**
   * @param path Lattice path in the costmap frame. The vehicle is at the costmap frame origin.
   * @param costmap Costmap; cells >= 100 are obstacles.
   * @param costmap_in_path Pose of the costmap frame in the path frame (map). Carries the band between calls.
   * @return The band in the costmap frame, one pose every `spacing` m. nullopt when the path is too short, or when
   *         the part of the band that swerves (more than 0.5 m off the lattice path) is not clear: some footprint
   *         circle there overlaps an obstacle. While the band is in use it tolerates circle clearance down to -0.15 m
   *         so marginal passes don't flicker; after a nullopt or reset() it must be fully clear (>= 0) again. After
   *         a blocked update the band must stay clear for 10 updates before it is used again, so a band that keeps
   *         hitting an obstacle doesn't flicker. On nullopt plan on the lattice path, so the vehicle brakes in its
   *         lane. Obstacles the band does not swerve around are left to a collision check along the band.
   */
  std::optional<nav_msgs::msg::Path> update(
    const nav_msgs::msg::Path & path, const nav_msgs::msg::OccupancyGrid & costmap, const Pose2D & costmap_in_path);

  /// Forget the previous band.
  void reset();

private:
  ElasticBandConfig config_;
  std::vector<double> circle_x_;  // footprint circle centres along the vehicle x axis (m)
  double circle_y_;  // lateral position of the circle centres (m)
  double circle_radius_;  // radius that makes the circles cover the footprint box (m)
  std::vector<std::array<double, 2>> previous_band_;  // last band, path frame
  bool usable_ = false;  // last decision, for hysteresis (see update())
  int reentry_wait_ = 0;  // updates still to wait after a blocked band before using it again
};

}  // namespace trajectory_planner
