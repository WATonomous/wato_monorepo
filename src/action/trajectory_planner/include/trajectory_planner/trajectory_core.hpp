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
#include "trajectory_planner/elastic_band.hpp"
#include "wato_trajectory_msgs/msg/trajectory.hpp"

namespace trajectory_planner
{

struct TrajectoryConfig
{
  double stop_distance = 0.0;
  double max_speed = 0.0;
  double max_tangential_accel = 0.0;
  double max_emergency_accel = 0.0;
  double max_lateral_accel = 0.0;
  double interpolation_resolution = 0.1;
  double footprint_x_min = 0.0;  // rear extent (m)
  double footprint_y_min = 0.0;  // right extent (m)
  double footprint_x_max = 0.0;  // front extent (m)
  double footprint_y_max = 0.0;  // left extent (m)
  ElasticBandConfig elastic_band;  // off unless enabled
};

class TrajectoryCore
{
public:
  explicit TrajectoryCore(const TrajectoryConfig & config);

  /**
   * @brief Computes a velocity-profiled trajectory from a path and costmap.
   *
   * @param path The lattice path, already transformed into the costmap frame.
   * @param costmap The current costmap.
   * @param limit_speed The lane speed limit (m/s).
   * @param current_speed Current vehicle speed (m/s).
   * @param costmap_in_path Pose of the costmap frame in the path's own frame (map). Output poses are
   *        returned in that frame, and the elastic band uses it to keep its shape between costmaps.
   *        Required when the band is enabled.
   * @return Trajectory with poses in the path's own frame; its header is the input path's, so the caller sets
   *         frame_id.
   */
  wato_trajectory_msgs::msg::Trajectory compute_trajectory(
    const nav_msgs::msg::Path & path,
    const nav_msgs::msg::OccupancyGrid & costmap,
    double limit_speed,
    double current_speed = 0.0,
    const Pose2D & costmap_in_path = Pose2D{});

  /**
   * @brief Finds the distance to the first lethal obstacle along the path.
   *
   * @param path The path to check.
   * @param costmap The costmap to check against.
   * @return std::optional<double> Distance in meters, or nullopt if no obstacle.
   */
  std::optional<double> find_first_collision(
    const nav_msgs::msg::Path & path, const nav_msgs::msg::OccupancyGrid & costmap);

private:
  int8_t get_max_footprint_cost(double x, double y, double yaw, const nav_msgs::msg::OccupancyGrid & costmap) const;

  TrajectoryConfig config_;
  ElasticBand band_;  // kept between costmaps; unused while config_.elastic_band.enabled is false
};

}  // namespace trajectory_planner
