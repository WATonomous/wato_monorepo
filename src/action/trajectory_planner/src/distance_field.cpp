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

#include "trajectory_planner/distance_field.hpp"

#include <algorithm>
#include <cmath>

namespace trajectory_planner
{

DistanceField::DistanceField(int8_t lethal_cost, double max_distance)
: lethal_cost_(lethal_cost)
, max_distance_(max_distance)
, cap_(max_distance)
{}

void DistanceField::update(const nav_msgs::msg::OccupancyGrid & costmap)
{
  origin_x_ = costmap.info.origin.position.x;
  origin_y_ = costmap.info.origin.position.y;
  resolution_ = costmap.info.resolution;
  width_ = static_cast<int>(costmap.info.width);
  height_ = static_cast<int>(costmap.info.height);
  const size_t cells = static_cast<size_t>(width_) * static_cast<size_t>(height_);
  if (!std::isfinite(resolution_) || resolution_ <= 0.0 || cells == 0 || costmap.data.size() < cells) {
    width_ = 0;
    height_ = 0;
    return;
  }
  cap_ = max_distance_ + 2.0 * resolution_;

  // Work in cell units, convert to metres at the end.
  const float cap = static_cast<float>(cap_ / resolution_);
  const float straight = 1.0f;
  const float diagonal = std::sqrt(2.0f);
  dist_.assign(cells, cap);
  for (size_t i = 0; i < cells; ++i) {
    if (costmap.data[i] >= lethal_cost_) {
      dist_[i] = 0.0f;
    }
  }
  auto at = [this](int x, int y) -> float & { return dist_[static_cast<size_t>(y) * width_ + x]; };

  // Accumulate in a local and write once: writing back after every min stops the compiler keeping d in a register.
  // Forward pass: neighbours left, down-left, down, down-right.
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      float d = at(x, y);
      if (y > 0) {
        d = std::min(d, at(x, y - 1) + straight);
        if (x > 0) {
          d = std::min(d, at(x - 1, y - 1) + diagonal);
        }
        if (x + 1 < width_) {
          d = std::min(d, at(x + 1, y - 1) + diagonal);
        }
      }
      if (x > 0) {
        d = std::min(d, at(x - 1, y) + straight);  // last: reads the cell written just before this one
      }
      at(x, y) = d;
    }
  }
  // Backward pass: the mirrored neighbours.
  for (int y = height_ - 1; y >= 0; --y) {
    for (int x = width_ - 1; x >= 0; --x) {
      float d = at(x, y);
      if (y + 1 < height_) {
        d = std::min(d, at(x, y + 1) + straight);
        if (x + 1 < width_) {
          d = std::min(d, at(x + 1, y + 1) + diagonal);
        }
        if (x > 0) {
          d = std::min(d, at(x - 1, y + 1) + diagonal);
        }
      }
      if (x + 1 < width_) {
        d = std::min(d, at(x + 1, y) + straight);  // last: reads the cell written just before this one
      }
      at(x, y) = d;
    }
  }
  for (auto & d : dist_) {
    d *= static_cast<float>(resolution_);
  }
}

double DistanceField::distance(double x, double y) const
{
  if (width_ == 0) {
    return cap_;
  }
  const int cx = static_cast<int>(std::floor((x - origin_x_) / resolution_));
  const int cy = static_cast<int>(std::floor((y - origin_y_) / resolution_));
  if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) {
    return cap_;
  }
  return dist_[static_cast<size_t>(cy) * width_ + cx];
}

void DistanceField::gradient(double x, double y, double & gx, double & gy) const
{
  if (width_ == 0) {
    gx = 0.0;
    gy = 0.0;
    return;
  }
  const double h = resolution_;
  gx = (distance(x + h, y) - distance(x - h, y)) / (2.0 * h);
  gy = (distance(x, y + h) - distance(x, y - h)) / (2.0 * h);
}

}  // namespace trajectory_planner
