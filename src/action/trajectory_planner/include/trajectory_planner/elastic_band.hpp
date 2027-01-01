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

#include <optional>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "trajectory_planner/distance_field.hpp"

namespace trajectory_planner
{

/// Point in the plane (m).
struct Point2D
{
  double x = 0.0;
  double y = 0.0;
};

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
  // Ahead of a vehicle that sits beyond max_lateral_offset, the cap tapers down to it at this rate (m per m),
  // so the band leaves the vehicle smoothly instead of jumping to the cap.
  double cap_taper = 0.2;
  // Previous band points farther than this beyond a station's cap belong to another path (lane change) (m).
  double warm_start_reach = 0.5;
  // Only stations swerved more than this off the lattice path decide whether the band is usable, and while the vehicle
  // is within this of the lattice path a blocked band falls back to it (m). An obstacle the band does not swerve around
  // (a queue across the lane) is left to the collision check along the band.
  // Too low drops the band at a car stopped across the lane: grid-snapped gradients slide it sideways by up to about
  // 0.5 m there when the costmap is yawed against the lane. Below the vehicle's tracking error, or not below
  // max_lateral_offset, the fallback is lost: a blocked vehicle brakes along the band, out of its lane.
  double swerve_threshold = 0.5;
  // Hysteresis on footprint-circle clearance (m): usable from >= 0, stays usable down to -this, so a marginal pass
  // doesn't flicker between band and lattice path. The exact footprint check along the band has the last word.
  double usable_hysteresis = 0.15;
  // After a blocked update, the band must stay clear this many updates (10 is 1/3 s at 30 Hz) before it is used again,
  // so a band that keeps hitting a newly seen obstacle beside a swerve doesn't flip the plan between band and lattice
  // path.
  int reentry_updates = 10;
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
  /// @throws std::invalid_argument if spacing <= 0, iterations is outside [0, 1000], or any other number is negative.
  ElasticBand(const ElasticBandConfig & config, const FootprintBox & footprint);

  /**
   * @param path Lattice path in the costmap frame. The vehicle is at the costmap frame origin.
   * @param costmap Costmap; cells >= 100 are obstacles.
   * @param costmap_in_path Pose of the costmap frame in the path frame (map). Carries the band between calls.
   * @return The band in the costmap frame, one pose every `spacing` m; nullopt means "plan on the lattice path".
   *         nullopt when the path is too short, or while the vehicle is still near the lattice path and either the
   *         swerving part of the band (stations off the path by more than swerve_threshold) overlaps an obstacle,
   *         or the band was blocked in the last reentry_updates updates. Once the vehicle is swerved, a blocked band
   *         is still returned so the caller's collision check brakes along it. Circle clearance must be >= 0 to start
   *         using the band, and may drop to -usable_hysteresis while it is in use, so marginal passes don't flicker.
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
  DistanceField distance_field_;  // refilled every update; declared after circle_radius_, which sizes it
  std::vector<Point2D> previous_band_;  // last band, path frame
  bool usable_ = false;  // last decision, for hysteresis (see update())
  int reentry_wait_ = 0;  // updates still to wait after a blocked band before using it again
};

}  // namespace trajectory_planner
