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
#include <cstddef>
#include <cstdint>

#include "trajectory_planner/trajectory_core.hpp"

// WatoPlan packs one [x, y, yaw] row per waypoint and a row-major occupancy grid.
// Both use the same map frame. Never propagate C++ exceptions through ctypes.
extern "C" int velocity_plan(
  const double * line,
  int count,
  const std::int8_t * cells,
  int width,
  int height,
  double resolution,
  double origin_x,
  double origin_y,
  double limit,
  double speed,
  double * out) noexcept
{
  if (!line || !cells || !out || count < 2 || width <= 0 || height <= 0 || !(resolution > 0)) return 1;
  try {
    nav_msgs::msg::Path path;
    path.poses.resize(count);
    for (auto & waypoint : path.poses) {
      auto & pose = waypoint.pose;
      pose.position.x = line[0];
      pose.position.y = line[1];
      pose.orientation.z = std::sin(line[2] * 0.5);
      pose.orientation.w = std::cos(line[2] * 0.5);
      line += 3;
    }

    nav_msgs::msg::OccupancyGrid grid;
    grid.info.width = width;
    grid.info.height = height;
    grid.info.resolution = resolution;
    grid.info.origin.position.x = origin_x;
    grid.info.origin.position.y = origin_y;
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign(cells, cells + static_cast<std::size_t>(width) * height);

    // Match the trajectory_planner_node parameters in src/action/action_bringup/config/action.yaml.
    const trajectory_planner::TrajectoryConfig config{0.4, 30.0, 0.5, 4.0, 2.0, 0.05, -0.5, -1.2, 3.5, 1.2};
    trajectory_planner::TrajectoryCore planner(config);
    const auto trajectory = planner.compute_trajectory(path, grid, limit, speed);
    if (trajectory.points.size() != path.poses.size()) return 2;
    for (const auto & point : trajectory.points) {
      *out++ = point.max_speed;
    }
    return 0;
  } catch (...) {
    return 3;
  }
}
