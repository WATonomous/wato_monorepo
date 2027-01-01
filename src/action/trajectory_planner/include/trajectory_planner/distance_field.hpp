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
 * The overestimate is relative to the distance: about 0.15 m at 1.9 m.
 *
 * The distance is 0 everywhere inside an obstacle, so gradient() is zero more than one cell inside one: there is no
 * push direction there. Within one cell of the grid edge it reads the cap outside the grid and points outward.
 */
class DistanceField
{
public:
  /**
   * @param lethal_cost Cells with at least this cost are obstacles; unknown (-1) is free.
   * @param max_distance Largest distance the caller acts on (m). Distances are capped two cells beyond it: gradient()
   *        samples +-1 cell, so a cap right at max_distance would flatten it there.
   */
  DistanceField(int8_t lethal_cost, double max_distance);

  /// Measure a costmap in place of the previous one. Reuses the buffer, so keep one field between costmaps.
  /// Everything reads as free before the first update and after a broken costmap.
  void update(const nav_msgs::msg::OccupancyGrid & costmap);

  /// Distance (m) to the nearest obstacle from the cell holding (x, y), costmap frame. The cap outside the grid.
  double distance(double x, double y) const;

  /// Central-difference gradient of distance(). Points away from the nearest obstacle.
  void gradient(double x, double y, double & gx, double & gy) const;

private:
  int8_t lethal_cost_;
  double max_distance_;
  double cap_;  // max_distance_ plus two cells
  double origin_x_ = 0.0;
  double origin_y_ = 0.0;
  double resolution_ = 0.0;
  int width_ = 0;  // 0 without a valid costmap
  int height_ = 0;
  std::vector<float> dist_;  // metres, row-major like OccupancyGrid::data
};

}  // namespace trajectory_planner
