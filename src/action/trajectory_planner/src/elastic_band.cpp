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
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

#include "trajectory_planner/distance_field.hpp"

namespace trajectory_planner
{

namespace
{
constexpr int8_t LETHAL_COST = 100;
// ponytail: 3 circles over-cover a 4 x 2.4 m box by ~0.17 m at the sides; more circles fit tighter.
constexpr int FOOTPRINT_CIRCLES = 3;
// Previous band points farther than this beyond a station's cap belong to another path (lane change).
constexpr double WARM_START_REACH = 0.5;
// Ahead of a vehicle that sits beyond max_lateral_offset, the cap tapers down to it at this rate (m per m),
// so the band leaves the vehicle smoothly instead of jumping to the cap.
constexpr double CAP_TAPER = 0.2;
// Upper bound on band length, so a garbage path cannot stall the costmap callback.
constexpr size_t MAX_STATIONS = 400;
// Only stations swerved more than this off the lattice path decide whether the band is usable, and while the vehicle
// is within this of the lattice path a blocked band falls back to it. An obstacle the band does not swerve around (a
// queue across the lane) is left to the collision check along the band. Grid-snapped gradients slide a band sideways
// by up to about this much at a car stopped across the lane when the costmap is yawed against it.
constexpr double SWERVE_THRESHOLD = 0.5;
// Hysteresis on footprint-circle clearance (m): usable from >= 0, stays usable down to -this, so a marginal pass
// doesn't flicker between band and lattice path. The exact footprint check along the band has the last word.
constexpr double USABLE_HYSTERESIS = 0.15;

// After a blocked update, the band must stay clear this many updates (1/3 s at 30 Hz) before it is used again, so a
// band that keeps hitting a newly seen obstacle beside a swerve doesn't flip the plan between band and lattice path.
constexpr int REENTRY_UPDATES = 10;

struct Station
{
  double x;  // point on the lattice path (costmap frame)
  double y;
  double z;  // height of the lattice path here (kept so the caller's 3-D transform round-trips)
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
  for (size_t i = 0; i + 1 < path.poses.size() && stations.size() < MAX_STATIONS; ++i) {
    const auto & a = path.poses[i].pose.position;
    const auto & b = path.poses[i + 1].pose.position;
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    if (!std::isfinite(length) || length < 1e-9) {
      continue;
    }
    const double tx = (b.x - a.x) / length;
    const double ty = (b.y - a.y) / length;
    while (next <= segment_start + length + 1e-9 && stations.size() < MAX_STATIONS) {
      const double u = next - segment_start;
      stations.push_back({a.x + u * tx, a.y + u * ty, a.z + (u / length) * (b.z - a.z), -ty, tx, next});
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
  const bool non_negative = config.step_gain >= 0.0 && config.max_step >= 0.0 && config.max_lateral_offset >= 0.0 &&
                            config.influence_distance >= 0.0 && config.k_contraction >= 0.0 &&
                            config.k_repulsion >= 0.0 && config.k_anchor >= 0.0;
  if (!(config.spacing > 0.0) || config.iterations < 0 || config.iterations > 1000 || !non_negative) {
    throw std::invalid_argument(
      "ElasticBandConfig: spacing must be > 0, iterations in [0, 1000], and step_gain, max_step, max_lateral_offset, "
      "influence_distance and the k_ gains >= 0");
  }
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
  usable_ = false;
  reentry_wait_ = 0;
}

std::optional<nav_msgs::msg::Path> ElasticBand::update(
  const nav_msgs::msg::Path & path, const nav_msgs::msg::OccupancyGrid & costmap, const Pose2D & costmap_in_path)
{
  const std::vector<Station> stations = resample(path, config_.spacing);
  if (stations.size() < 2) {
    reset();
    return std::nullopt;
  }
  const size_t n = stations.size();

  // The vehicle is the costmap frame origin: its station is the closest one, pinned to its sideways offset.
  size_t ego = 0;
  double closest = std::numeric_limits<double>::max();
  for (size_t i = 0; i < n; ++i) {
    const double dist_sq = stations[i].x * stations[i].x + stations[i].y * stations[i].y;
    if (dist_sq < closest) {
      closest = dist_sq;
      ego = i;
    }
  }
  const double ego_offset = -(stations[ego].x * stations[ego].nx + stations[ego].y * stations[ego].ny);

  // Sideways cap per station: max_lateral_offset, but never below the vehicle's own offset near it.
  std::vector<double> limit(n);
  for (size_t i = 0; i < n; ++i) {
    const double ahead = i > ego ? stations[i].s - stations[ego].s : 0.0;
    limit[i] = std::max(config_.max_lateral_offset, std::fabs(ego_offset) - CAP_TAPER * ahead);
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

  // Warm start: each station takes the sideways offset of the nearest previous band point. Ahead of the vehicle
  // that carries a swerve forward; behind it, it keeps where the vehicle actually drove, so the trajectory's tail
  // never puts a footprint where the vehicle was not. Without history, stations behind the vehicle sit at its
  // offset and stations ahead on the path.
  std::vector<double> offset(n, 0.0);
  for (size_t i = 0; i < n; ++i) {
    const Station & st = stations[i];
    offset[i] = i <= ego ? ego_offset : 0.0;
    if (i == ego) {
      continue;  // pinned to the vehicle
    }
    double best_along = config_.spacing;
    for (const auto & p : previous) {
      const double along = std::fabs((p[0] - st.x) * st.ny - (p[1] - st.y) * st.nx);
      const double lateral = (p[0] - st.x) * st.nx + (p[1] - st.y) * st.ny;
      if (along < best_along && std::fabs(lateral) <= limit[i] + WARM_START_REACH) {
        best_along = along;
        offset[i] = std::clamp(lateral, -limit[i], limit[i]);
      }
    }
  }

  const DistanceField field(
    costmap, LETHAL_COST, config_.influence_distance + circle_radius_ + 2.0 * costmap.info.resolution);
  auto point = [&](size_t i) {
    return std::array<double, 2>{
      stations[i].x + offset[i] * stations[i].nx, stations[i].y + offset[i] * stations[i].ny};
  };
  // Clearance at station i (i >= 1): distance field minus circle radius for the worst footprint circle, with the
  // circles turned to the band's heading, plus the field gradient at that circle.
  auto clearance = [&](size_t i, double & gx, double & gy) {
    const auto b = point(i);
    const auto before = point(i - 1);
    const auto after = i + 1 < n ? point(i + 1) : b;
    const double heading = std::atan2(after[1] - before[1], after[0] - before[0]);
    const double ch = std::cos(heading);
    const double sh = std::sin(heading);
    double worst = std::numeric_limits<double>::max();
    for (const double cx : circle_x_) {
      const double px = b[0] + ch * cx - sh * circle_y_;
      const double py = b[1] + sh * cx + ch * circle_y_;
      const double rho = field.distance(px, py) - circle_radius_;
      if (rho < worst) {
        worst = rho;
        field.gradient(px, py, gx, gy);
      }
    }
    return worst;
  };

  // Jacobi iterations: stations ahead of the vehicle move (reading `offset`, writing `next`); the vehicle's
  // station and the history behind it stay put.
  std::vector<double> next = offset;
  for (int iteration = 0; iteration < config_.iterations; ++iteration) {
    for (size_t i = ego + 1; i < n; ++i) {
      const Station & st = stations[i];

      // Contraction on the sideways offsets: smooths the swerve, leaves road curves alone.
      const double next_offset = i + 1 < n ? offset[i + 1] : offset[i];
      double force = config_.k_contraction * (offset[i - 1] - 2.0 * offset[i] + next_offset) / config_.spacing;

      // Repulsion k_r (rho0 - rho) grad(rho) from the footprint circle closest to an obstacle.
      double gx = 0.0;
      double gy = 0.0;
      const double rho = clearance(i, gx, gy);
      if (rho < config_.influence_distance) {
        force += config_.k_repulsion * (config_.influence_distance - rho) * (gx * st.nx + gy * st.ny);
      }

      // Anchor back onto the lattice path.
      force -= config_.k_anchor * offset[i];

      const double step = std::clamp(config_.step_gain * force, -config_.max_step, config_.max_step);
      next[i] = std::clamp(offset[i] + step, -limit[i], limit[i]);
    }
    offset = next;
  }

  // Usable only if the swerving part of the band is clear: every footprint circle at stations more than
  // SWERVE_THRESHOLD off the lattice path has clearance >= 0 (>= -USABLE_HYSTERESIS once usable), i.e. the paper's
  // bubbles have positive radius where the band actually bends. Otherwise the caller brakes on the lattice path.
  const double min_clearance = usable_ ? -USABLE_HYSTERESIS : 0.0;
  bool clear = true;
  for (size_t i = ego + 1; i < n && clear; ++i) {
    if (std::fabs(offset[i]) > SWERVE_THRESHOLD) {
      double gx = 0.0;
      double gy = 0.0;
      clear = clearance(i, gx, gy) >= min_clearance;
    }
  }

  nav_msgs::msg::Path band;
  band.header = path.header;
  previous_band_.clear();
  for (size_t i = 0; i < n; ++i) {
    const auto b = point(i);
    const auto before = point(i == 0 ? 0 : i - 1);
    const auto after = point(i + 1 < n ? i + 1 : i);
    const double heading = std::atan2(after[1] - before[1], after[0] - before[0]);
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = b[0];
    pose.pose.position.y = b[1];
    pose.pose.position.z = stations[i].z;
    pose.pose.orientation.z = std::sin(0.5 * heading);
    pose.pose.orientation.w = std::cos(0.5 * heading);
    band.poses.push_back(pose);
    previous_band_.push_back(
      {costmap_in_path.x + cos_yaw * b[0] - sin_yaw * b[1], costmap_in_path.y + sin_yaw * b[0] + cos_yaw * b[1]});
  }
  // What the caller plans on. While the vehicle is still near the lattice path, a blocked band falls back to it (brake
  // in lane) and arms the debounce: the band must then stay clear for REENTRY_UPDATES before it is used again. Once
  // the vehicle is swerved, a blocked band is still returned so the collision check brakes along it (the lattice path
  // beside an obstacle being passed runs through it), and the debounce is not armed: it only counts down near the
  // lattice path, so an armed one would later drop the band right after the pass.
  const bool near_lattice = std::fabs(ego_offset) <= SWERVE_THRESHOLD;
  if (!clear) {
    usable_ = false;
    if (near_lattice) {
      reentry_wait_ = REENTRY_UPDATES;
      return std::nullopt;
    }
    return band;
  }
  if (reentry_wait_ > 0 && near_lattice) {
    --reentry_wait_;
    return std::nullopt;
  }
  usable_ = true;
  reentry_wait_ = 0;
  return band;
}

}  // namespace trajectory_planner
