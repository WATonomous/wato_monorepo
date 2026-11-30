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

#include "trajectory_planner/elastic_band.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include "trajectory_planner/distance_field.hpp"

namespace trajectory_planner
{

namespace
{
constexpr int8_t LETHAL_COST = 100;
// ponytail: 3 circles over-cover a 4 x 2.4 m box by ~0.17 m at the sides; more circles fit tighter.
constexpr int FOOTPRINT_CIRCLES = 3;

struct Station
{
  double x;  // point on the lattice path (costmap frame)
  double y;
  double nx;  // left normal
  double ny;
  double s;  // arc length from the path start (m)
};

// A station every `spacing` m along the path polyline, with the normal of the segment it lies on.
std::vector<Station> resample(const nav_msgs::msg::Path & path, double spacing)
{
  std::vector<Station> stations;
  double segment_start = 0.0;
  double next = 0.0;
  for (size_t i = 0; i + 1 < path.poses.size(); ++i) {
    const auto & a = path.poses[i].pose.position;
    const auto & b = path.poses[i + 1].pose.position;
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    if (length < 1e-9) {
      continue;
    }
    const double tx = (b.x - a.x) / length;
    const double ty = (b.y - a.y) / length;
    while (next <= segment_start + length + 1e-9) {
      const double u = next - segment_start;
      stations.push_back({a.x + u * tx, a.y + u * ty, -ty, tx, next});
      next += spacing;
    }
    segment_start += length;
  }
  return stations;
}
}  // namespace

ElasticBand::ElasticBand(const ElasticBandConfig & config, const FootprintBox & footprint)
: config_(config)
{
  const double length = footprint.x_max - footprint.x_min;
  const double width = footprint.y_max - footprint.y_min;
  for (int k = 0; k < FOOTPRINT_CIRCLES; ++k) {
    circle_x_.push_back(footprint.x_min + (k + 0.5) * length / FOOTPRINT_CIRCLES);
  }
  circle_y_ = 0.5 * (footprint.y_min + footprint.y_max);
  circle_radius_ = std::hypot(0.5 * length / FOOTPRINT_CIRCLES, 0.5 * width);
}

void ElasticBand::reset()
{
  previous_band_.clear();
}

nav_msgs::msg::Path ElasticBand::update(
  const nav_msgs::msg::Path & path, const nav_msgs::msg::OccupancyGrid & costmap, const Pose2D & costmap_in_path)
{
  const std::vector<Station> stations = resample(path, config_.spacing);
  if (stations.size() < 2) {
    reset();
    return path;
  }
  const size_t n = stations.size();
  const double max_offset = config_.max_lateral_offset;

  // The vehicle is the costmap frame origin: find its station and its sideways offset from the path.
  double ego_s = 0.0;
  double ego_offset = 0.0;
  double closest = std::numeric_limits<double>::max();
  for (const auto & st : stations) {
    const double dist_sq = st.x * st.x + st.y * st.y;
    if (dist_sq < closest) {
      closest = dist_sq;
      ego_s = st.s;
      ego_offset = -(st.x * st.nx + st.y * st.ny);
    }
  }

  // Previous band, moved from the path frame into this costmap frame.
  const double cos_yaw = std::cos(costmap_in_path.yaw);
  const double sin_yaw = std::sin(costmap_in_path.yaw);
  std::vector<std::array<double, 2>> previous;
  previous.reserve(previous_band_.size());
  for (const auto & p : previous_band_) {
    const double dx = p[0] - costmap_in_path.x;
    const double dy = p[1] - costmap_in_path.y;
    previous.push_back({cos_yaw * dx + sin_yaw * dy, -sin_yaw * dx + cos_yaw * dy});
  }

  // Warm start: each station takes the sideways offset of the nearest previous band point.
  // Points far off this path (lane change) are ignored. Stations at or behind the vehicle are pinned to it.
  std::vector<double> offset(n, 0.0);
  for (size_t i = 0; i < n; ++i) {
    const Station & st = stations[i];
    if (st.s <= ego_s) {
      offset[i] = ego_offset;
      continue;
    }
    double best_along = config_.spacing;
    for (const auto & p : previous) {
      const double along = std::fabs((p[0] - st.x) * st.ny - (p[1] - st.y) * st.nx);
      const double lateral = (p[0] - st.x) * st.nx + (p[1] - st.y) * st.ny;
      if (along < best_along && std::fabs(lateral) <= max_offset + 0.5) {
        best_along = along;
        offset[i] = std::clamp(lateral, -max_offset, max_offset);
      }
    }
  }

  const DistanceField field(
    costmap, LETHAL_COST, config_.influence_distance + circle_radius_ + 2.0 * costmap.info.resolution);
  auto point = [&](size_t i, const std::vector<double> & off) {
    return std::array<double, 2>{stations[i].x + off[i] * stations[i].nx, stations[i].y + off[i] * stations[i].ny};
  };

  std::vector<double> next = offset;
  for (int iteration = 0; iteration < config_.iterations; ++iteration) {
    for (size_t i = 1; i < n; ++i) {
      const Station & st = stations[i];
      if (st.s <= ego_s) {
        continue;  // pinned to the vehicle
      }
      const auto b = point(i, offset);
      const auto before = point(i - 1, offset);
      const auto after = i + 1 < n ? point(i + 1, offset) : b;

      // Contraction on the sideways offsets: smooths the swerve, leaves road curves alone.
      const double next_offset = i + 1 < n ? offset[i + 1] : offset[i];
      double force = config_.k_contraction * (offset[i - 1] - 2.0 * offset[i] + next_offset) / config_.spacing;

      // Repulsion k_r (rho0 - rho) grad(rho) at the footprint circle closest to an obstacle.
      const double heading = std::atan2(after[1] - before[1], after[0] - before[0]);
      const double ch = std::cos(heading);
      const double sh = std::sin(heading);
      double clearance = std::numeric_limits<double>::max();
      double gx = 0.0;
      double gy = 0.0;
      for (const double cx : circle_x_) {
        const double px = b[0] + ch * cx - sh * circle_y_;
        const double py = b[1] + sh * cx + ch * circle_y_;
        const double rho = field.distance(px, py) - circle_radius_;
        if (rho < clearance) {
          clearance = rho;
          field.gradient(px, py, gx, gy);
        }
      }
      if (clearance < config_.influence_distance) {
        force += config_.k_repulsion * (config_.influence_distance - clearance) * (gx * st.nx + gy * st.ny);
      }

      // Anchor back onto the lattice path.
      force -= config_.k_anchor * offset[i];

      const double step = std::clamp(config_.step_gain * force, -config_.max_step, config_.max_step);
      next[i] = std::clamp(offset[i] + step, -max_offset, max_offset);
    }
    offset = next;
  }

  nav_msgs::msg::Path band;
  band.header = path.header;
  previous_band_.clear();
  for (size_t i = 0; i < n; ++i) {
    const auto b = point(i, offset);
    const auto before = point(i == 0 ? 0 : i - 1, offset);
    const auto after = point(i + 1 < n ? i + 1 : i, offset);
    const double heading = std::atan2(after[1] - before[1], after[0] - before[0]);
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = b[0];
    pose.pose.position.y = b[1];
    pose.pose.orientation.z = std::sin(0.5 * heading);
    pose.pose.orientation.w = std::cos(0.5 * heading);
    band.poses.push_back(pose);
    previous_band_.push_back(
      {costmap_in_path.x + cos_yaw * b[0] - sin_yaw * b[1], costmap_in_path.y + sin_yaw * b[0] + cos_yaw * b[1]});
  }
  return band;
}

}  // namespace trajectory_planner
