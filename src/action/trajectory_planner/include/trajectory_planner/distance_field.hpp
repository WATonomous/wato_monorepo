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

#include <cstdint>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"

namespace trajectory_planner
{

/**
 * @brief Distance (m) from every costmap cell to the nearest obstacle cell.
 *
 * ponytail: two-pass chamfer (steps 1 and sqrt(2)) overestimates by up to ~8% off the grid axes.
 * Swap in an exact Euclidean transform if band clearances need to be tighter.
 */
class DistanceField
{
public:
  /**
   * @param costmap Grid to measure. Cells with cost >= lethal_cost are obstacles; unknown (-1) is free.
   * @param lethal_cost Obstacle threshold.
   * @param max_distance Distances are capped here (m). Also returned outside the grid.
   */
  DistanceField(const nav_msgs::msg::OccupancyGrid & costmap, int8_t lethal_cost, double max_distance);

  /// Distance (m) to the nearest obstacle from the cell holding (x, y), costmap frame.
  double distance(double x, double y) const;

  /// Central-difference gradient of distance(). Points away from the nearest obstacle.
  void gradient(double x, double y, double & gx, double & gy) const;

private:
  double origin_x_;
  double origin_y_;
  double resolution_;
  double max_distance_;
  int width_;
  int height_;
  std::vector<float> dist_;  // metres, row-major like OccupancyGrid::data
};

}  // namespace trajectory_planner
