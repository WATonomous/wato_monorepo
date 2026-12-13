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

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <Eigen/Core>
#include <limits>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

#include "eidos/utils/voxel_pyramid.hpp"

namespace eidos::reloc
{

constexpr double kBnbPi = 3.14159265358979323846;  // M_PI isn't guaranteed under -std=c++17 -Wpedantic

// A scored 4-DOF pose hypothesis.
struct Hypothesis
{
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
  double yaw = 0.0;
  int score = 0;  // Ternary [0, hit_weight*n] under Occupancy, cell-value sum
    // [0, 255*n] under DistanceField. See scorePoseAtLevel().
  double normalized = 0.0;  // score / max_possible, in [0, 1], valid in both modes.
  int hits = 0;  // Occupied-hit count (Occupancy) or non-zero-cell count (DistanceField).
  double hit_fraction = 0.0;  // hits / query point count.
};

// Tuning parameters for branchAndBound().
struct SearchConfig
{
  int hit_weight = 3;  // Occupied-hit weight under ScoreMode::Occupancy (raw score in [0, W*n]).
  ScoreMode score_mode = ScoreMode::DistanceField;
  // Prune children whose bound doesn't exceed best_score * prune_slack. Slack < 1.0 (vs.
  // textbook BnB pruning at best_score) so spatially distinct runner-ups survive for the
  // caller's NMS/uniqueness gate to compare against.
  double prune_slack = 0.8;
  double nms_radius = 5.0;  // Minimum separation (m) between distinct reported solutions.
  int max_solutions = 8;
  std::size_t max_nodes = 50000000;  // Safety cap on nodes expanded.
  // Heading gate: only coarse yaw bins whose interval overlaps this window around the root's heading are
  // searched (yawBinAdmitted()). 0 = only the bin that contains the heading. Negative disables the gate and
  // recovers today's full-circle seeding -- the default, so this struct is inert unless a caller
  // opts in.
  double heading_tolerance_rad = -1.0;
  bool allow_reverse_heading = true;  // Also accept bins within tolerance of heading+pi.
  // Polled during the search; once true the search stops and returns what it has.
  const std::atomic<bool> * stop_flag = nullptr;
};

// Counters describing one branchAndBound() run.
struct SearchStats
{
  std::size_t nodes_expanded = 0;
  std::size_t nodes_pruned = 0;
  bool hit_node_cap = false;
  std::size_t greedy_evaluations = 0;  // Scoring calls made by the pre-loop greedy dive.
  std::size_t point_tests = 0;  // Query-point tests actually performed (post early-exit).
  std::size_t leaves_scored = 0;
  bool stopped = false;  // by SearchConfig::stop_flag
};

// One coarsest-level starting cell for the search frontier. Caller builds the root set (e.g. a
// trajectory corridor); this header only consumes it.
struct RootCell
{
  int64_t ix = 0;
  int64_t iy = 0;
  int64_t iz = 0;
};

// Shared yaw-discretisation math, used identically by branchAndBound() and both brute-force
// oracles so the three can't drift apart. Yaw step at a level is sized so a full bin's rotation
// displaces a point at max_range by about one voxel at that level's resolution; bin counts
// double per level going finer, matching how translation cells double, so the branching factor
// (8 translation children x 2 yaw children = 16) is exact.
struct YawDiscretization
{
  double max_range = 0.0;
  int coarsest_level = 0;
  int64_t coarse_bins = 1;

  // max_range == 0.0 signals a degenerate query (all points on the vertical axis) or an empty
  // pyramid -- callers must check and return no results rather than divide by zero.
  static YawDiscretization compute(const std::vector<Eigen::Vector3d> & query, const VoxelPyramid & pyramid)
  {
    YawDiscretization disc;
    double max_r = 0.0;
    for (const auto & q : query) {
      const double r = std::hypot(q.x(), q.y());
      if (r > max_r) max_r = r;
    }
    disc.max_range = max_r;
    if (pyramid.numLevels() <= 0 || max_r <= 0.0) return disc;

    disc.coarsest_level = pyramid.numLevels() - 1;
    const double resolution = pyramid.level(disc.coarsest_level).resolution;
    const double dtheta_coarsest = resolution / max_r;
    disc.coarse_bins = std::max<int64_t>(1, static_cast<int64_t>(std::ceil((2.0 * kBnbPi) / dtheta_coarsest)));
    return disc;
  }

  int64_t numBins(int level) const
  {
    return coarse_bins << (coarsest_level - level);
  }

  // Bin centres, not corners: (k + 0.5) * 2pi / n_l.
  double binCentre(int level, int64_t bin) const
  {
    const int64_t n = numBins(level);
    return (static_cast<double>(bin) + 0.5) * (2.0 * kBnbPi) / static_cast<double>(n);
  }
};

/// @brief True if the yaw bin [centre - half_width, centre + half_width] overlaps the window
/// [heading - tol, heading + tol], or with allow_reverse the window around heading + pi.
///
/// Testing the interval, not only its centre, lets the admitted bins cover the whole window even if the
/// window is narrower than a bin.
inline bool yawBinAdmitted(double centre, double half_width, double heading, double tol, bool allow_reverse)
{
  const double reach = tol + half_width;
  // Shortest difference, with wraparound.
  if (std::abs(std::remainder(centre - heading, 2.0 * kBnbPi)) <= reach) return true;
  return allow_reverse && std::abs(std::remainder(centre - (heading + kBnbPi), 2.0 * kBnbPi)) <= reach;
}

/// @brief Reduces `yaws` to representatives such that every yaw lies within tol / 2 of one of them, or of
/// its reverse with merge_reverse. Greedy, in input order.
inline std::vector<float> clusterHeadings(const std::vector<float> & yaws, double tol, bool merge_reverse)
{
  std::vector<float> reps;
  const double merge = 0.5 * std::max(tol, 0.0);
  for (float y : yaws) {
    bool covered = false;
    for (float r : reps) {
      const double d = std::abs(std::remainder(static_cast<double>(y) - r, 2.0 * kBnbPi));
      if (d <= merge || (merge_reverse && kBnbPi - d <= merge)) {
        covered = true;
        break;
      }
    }
    if (!covered) reps.push_back(y);
  }
  return reps;
}

/// @brief Heading labels per root cell: the clustered yaws of the trajectory entries within `radius` of the
/// cell's xy box. Empty if no entry is that close; such a cell is searched at every yaw.
inline std::vector<std::vector<float>> labelRootHeadings(
  const std::vector<RootCell> & roots,
  double res,
  const std::vector<Eigen::Vector3d> & positions,
  const std::vector<double> & yaws,
  double radius,
  double tol,
  bool merge_reverse)
{
  std::vector<std::vector<float>> labels(roots.size());
  if (positions.empty() || res <= 0.0) return labels;
  // Bucket the entries by coarse xy cell, so that each root looks only at nearby ones.
  const double inv = 1.0 / res;
  std::unordered_map<int64_t, std::vector<std::size_t>> buckets;
  for (std::size_t i = 0; i < positions.size(); ++i) {
    buckets[packVoxel(voxelIndex(positions[i].x(), inv), voxelIndex(positions[i].y(), inv), 0)].push_back(i);
  }
  const int64_t reach = static_cast<int64_t>(std::ceil(std::max(radius, 0.0) * inv)) + 1;
  std::vector<float> near;
  for (std::size_t r = 0; r < roots.size(); ++r) {
    const double lo_x = static_cast<double>(roots[r].ix) * res;
    const double lo_y = static_cast<double>(roots[r].iy) * res;
    near.clear();
    for (int64_t dx = -reach; dx <= reach; ++dx) {
      for (int64_t dy = -reach; dy <= reach; ++dy) {
        const auto it = buckets.find(packVoxel(roots[r].ix + dx, roots[r].iy + dy, 0));
        if (it == buckets.end()) continue;
        for (std::size_t i : it->second) {
          const double nx = std::clamp(positions[i].x(), lo_x, lo_x + res);
          const double ny = std::clamp(positions[i].y(), lo_y, lo_y + res);
          if (std::hypot(nx - positions[i].x(), ny - positions[i].y()) <= radius) {
            near.push_back(static_cast<float>(yaws[i]));
          }
        }
      }
    }
    labels[r] = clusterHeadings(near, tol, merge_reverse);
  }
  return labels;
}

/// @brief UTM grid convergence (rad) at a grid position: the angle from true north to grid north.
///
/// atan(tan(lon - lon0) * sin(lat)), with latitude and longitude from the inverse transverse Mercator series
/// on WGS84 (Snyder, "Map Projections: A Working Manual", 1987, section 8). True heading + convergence =
/// grid heading. The error is below 1e-6 rad across a zone. `is_north` is false if `northing` contains the
/// southern false northing of 10000 km.
inline double utmGridConvergenceAt(double easting, double northing, bool is_north)
{
  constexpr double a = 6378137.0;
  constexpr double f = 1.0 / 298.257223563;
  constexpr double k0 = 0.9996;
  const double e2 = f * (2.0 - f);
  const double ep2 = e2 / (1.0 - e2);
  const double x = easting - 500000.0;
  const double y = is_north ? northing : northing - 10000000.0;
  const double mu = y / k0 / (a * (1.0 - e2 / 4.0 - 3.0 * e2 * e2 / 64.0 - 5.0 * e2 * e2 * e2 / 256.0));
  const double se = std::sqrt(1.0 - e2);
  const double e1 = (1.0 - se) / (1.0 + se);
  const double phi1 = mu + (1.5 * e1 - 27.0 * std::pow(e1, 3) / 32.0) * std::sin(2.0 * mu) +
                      (21.0 * e1 * e1 / 16.0 - 55.0 * std::pow(e1, 4) / 32.0) * std::sin(4.0 * mu) +
                      (151.0 * std::pow(e1, 3) / 96.0) * std::sin(6.0 * mu) +
                      (1097.0 * std::pow(e1, 4) / 512.0) * std::sin(8.0 * mu);
  const double s1 = std::sin(phi1);
  const double c1 = std::cos(phi1);
  const double t1 = std::tan(phi1) * std::tan(phi1);
  const double cc1 = ep2 * c1 * c1;
  const double n1 = a / std::sqrt(1.0 - e2 * s1 * s1);
  const double r1 = a * (1.0 - e2) / std::pow(1.0 - e2 * s1 * s1, 1.5);
  const double d = x / (n1 * k0);
  const double lat =
    phi1 -
    (n1 * std::tan(phi1) / r1) *
      (d * d / 2.0 - (5.0 + 3.0 * t1 + 10.0 * cc1 - 4.0 * cc1 * cc1 - 9.0 * ep2) * std::pow(d, 4) / 24.0 +
       (61.0 + 90.0 * t1 + 298.0 * cc1 + 45.0 * t1 * t1 - 252.0 * ep2 - 3.0 * cc1 * cc1) * std::pow(d, 6) / 720.0);
  const double dlon =
    (d - (1.0 + 2.0 * t1 + cc1) * std::pow(d, 3) / 6.0 +
     (5.0 - 2.0 * cc1 + 28.0 * t1 - 3.0 * cc1 * cc1 + 8.0 * ep2 + 24.0 * t1 * t1) * std::pow(d, 5) / 120.0) /
    c1;
  return std::atan(std::tan(dlon) * std::sin(lat));
}

/// @brief Ground heights per xy column of `roots`, with key packVoxel(ix, iy, 0).
///
/// The heights of the trajectory entries within `radius` of the column's xy box, or else of the nearest entry
/// within `max_radius`, clustered so that each lies within `merge` of a representative. A vehicle on a mapped
/// road stands at about these heights, while a root cell spans `res` (8 m) vertically.
inline std::unordered_map<int64_t, std::vector<float>> columnGroundHeights(
  const std::vector<RootCell> & roots,
  double res,
  const std::vector<Eigen::Vector3d> & positions,
  double radius,
  double max_radius,
  double merge)
{
  std::unordered_map<int64_t, std::vector<float>> out;
  if (positions.empty() || res <= 0.0) return out;
  const double inv = 1.0 / res;
  std::unordered_map<int64_t, std::vector<std::size_t>> buckets;
  for (std::size_t i = 0; i < positions.size(); ++i) {
    buckets[packVoxel(voxelIndex(positions[i].x(), inv), voxelIndex(positions[i].y(), inv), 0)].push_back(i);
  }
  const int64_t reach = static_cast<int64_t>(std::ceil(std::max(max_radius, radius) * inv)) + 1;
  std::vector<double> near;
  for (const auto & root : roots) {
    const int64_t key = packVoxel(root.ix, root.iy, 0);
    if (out.count(key) > 0) continue;
    const double lo_x = static_cast<double>(root.ix) * res;
    const double lo_y = static_cast<double>(root.iy) * res;
    near.clear();
    double nearest_d = std::numeric_limits<double>::infinity();
    double nearest_z = 0.0;
    for (int64_t dx = -reach; dx <= reach; ++dx) {
      for (int64_t dy = -reach; dy <= reach; ++dy) {
        const auto it = buckets.find(packVoxel(root.ix + dx, root.iy + dy, 0));
        if (it == buckets.end()) continue;
        for (std::size_t i : it->second) {
          const double nx = std::clamp(positions[i].x(), lo_x, lo_x + res);
          const double ny = std::clamp(positions[i].y(), lo_y, lo_y + res);
          const double d = std::hypot(nx - positions[i].x(), ny - positions[i].y());
          if (d <= radius) near.push_back(positions[i].z());
          if (d < nearest_d) {
            nearest_d = d;
            nearest_z = positions[i].z();
          }
        }
      }
    }
    if (near.empty() && nearest_d <= max_radius) near.push_back(nearest_z);
    std::sort(near.begin(), near.end());
    std::vector<float> reps;
    for (std::size_t a = 0; a < near.size();) {
      std::size_t b = a + 1;
      while (b < near.size() && near[b] - near[a] <= 2.0 * merge) ++b;
      reps.push_back(static_cast<float>(0.5 * (near[a] + near[b - 1])));
      a = b;
    }
    out.emplace(key, std::move(reps));
  }
  return out;
}

/// @brief Heights at which the prefilter samples the root cell [lo_z, lo_z + res): the column's ground heights
/// clamped into the cell, without repeats closer than `merge`. Empty if the column has none.
inline std::vector<double> rootZSamples(const std::vector<float> & heights, double lo_z, double res, double merge)
{
  std::vector<double> zs;
  const double inset = 0.01 * res;
  for (float h : heights) {
    const double z = std::clamp(static_cast<double>(h), lo_z + inset, lo_z + res - inset);
    bool repeat = false;
    for (double q : zs) repeat = repeat || std::abs(q - z) < merge;
    if (!repeat) zs.push_back(z);
  }
  return zs;
}

// Cell-centre translation for an integer voxel index. Node poses are represented at the cell
// centre, never the corner: that bounds a child's displacement from its parent to at most r_l
// per axis (half a cell of translation + half a bin of yaw), which is exactly the neighbourhood
// hitBound()'s 26-neighbourhood dilation covers. A corner-based representative would exceed that
// bound and let branch-and-bound prune away the true pose.
inline Eigen::Vector3d bnbCellCentre(int64_t ix, int64_t iy, int64_t iz, double resolution)
{
  return Eigen::Vector3d(
    (static_cast<double>(ix) + 0.5) * resolution,
    (static_cast<double>(iy) + 0.5) * resolution,
    (static_cast<double>(iz) + 0.5) * resolution);
}

// Scores a candidate pose against one pyramid level -- the single routine shared by the
// branch-and-bound bound computation, its leaf scoring, and both brute-force oracles, so they
// can't drift apart. Occupancy mode classifies each point occupied/free/unknown via
// hitBound()/isFreeBound() (level 0 uses the exact hit()/isFree()) and sums hit_weight/0/1;
// DistanceField mode sums each point's stored falloff cell value instead. Score is always
// non-negative, which is what keeps prune_slack * best_score a valid relaxed threshold.
//
// `min_required`: once the remaining unscored points can't possibly reach it, scoring stops
// early and returns a truncated partial count. Soundness invariant: any returned value >
// min_required - 1 was therefore always scored to completion (exact); only a truncated return is
// < min_required. Default 0 makes early exit impossible, which is what keeps the brute-force
// oracles (which don't pass this) exhaustive.
inline int scorePoseAtLevel(
  const VoxelPyramid & pyramid,
  const std::vector<Eigen::Vector3d> & query,
  const Eigen::Vector3d & translation,
  double yaw,
  int level,
  int hit_weight = 3,
  int min_required = 0,
  std::size_t * point_tests_out = nullptr,
  ScoreMode score_mode = ScoreMode::DistanceField)
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const VoxelLevel & lvl = pyramid.level(level);
  const bool leaf = (level == 0);

  const int n = static_cast<int>(query.size());
  const int per_point_max = (score_mode == ScoreMode::DistanceField) ? 255 : hit_weight;

  int score = 0;

  const auto mapPoint = [&](int i) {
    const auto & q = query[static_cast<std::size_t>(i)];
    return Eigen::Vector3d(
      c * q.x() - s * q.y() + translation.x(), s * q.x() + c * q.y() + translation.y(), q.z() + translation.z());
  };

  if (score_mode == ScoreMode::DistanceField) {
    // A hash probe per point into a table far larger than cache (hundreds of MB at level 0 on a
    // km-scale map) is memory-latency bound, so this software-pipelines: prefetch kPrefetch
    // points ahead, score the current one against a line that's had time to arrive. Bit-identical
    // to the unpipelined form -- prefetch is advisory only.
    constexpr int kPrefetch = 8;  // power of two, so the ring index below is a mask
    int64_t pending[kPrefetch];
    const int primed = n < kPrefetch ? n : kPrefetch;
    for (int j = 0; j < primed; ++j) {
      pending[j] = lvl.scoreKey(mapPoint(j));
      lvl.scores.prefetch(pending[j]);
    }

    for (int i = 0; i < n; ++i) {
      const int slot = i & (kPrefetch - 1);
      const int64_t key = pending[slot];

      const int ahead = i + kPrefetch;
      if (ahead < n) {
        pending[slot] = lvl.scoreKey(mapPoint(ahead));
        lvl.scores.prefetch(pending[slot]);
      }

      score += lvl.scoreAtKey(key);
      if (point_tests_out != nullptr) ++(*point_tests_out);

      const int remaining = n - i - 1;
      if (score + remaining * per_point_max < min_required) return score;
    }
    return score;
  }

  for (int i = 0; i < n; ++i) {
    const Eigen::Vector3d p = mapPoint(i);
    if (leaf ? lvl.hit(p) : lvl.hitBound(p)) {
      score += hit_weight;
    } else if (!(leaf ? lvl.isFree(p) : lvl.isFreeBound(p))) {
      score += 1;  // unknown
    }
    if (point_tests_out != nullptr) ++(*point_tests_out);

    const int remaining = n - i - 1;
    if (score + remaining * per_point_max < min_required) return score;
  }
  return score;
}

// Per-point breakdown of a score, for diagnostics only.
struct ScoreBreakdown
{
  int hits = 0;  // Occupied points (Occupancy) or non-zero-cell points (DistanceField).
  int unknown = 0;  // Neither occupied nor free (Occupancy) or zero-cell (DistanceField).
  int free = 0;  // Known-free points. Always 0 under DistanceField.
  int raw = 0;  // Same value scorePoseAtLevel() would return for identical arguments.
  int max_possible = 0;  // hit_weight*n (Occupancy) or 255*n (DistanceField).
  double mean_cell_score = 0.0;  // raw / n.
};

// Exhaustive per-point breakdown (no min_required early exit), so callers can log a score's
// composition without perturbing search performance. Same classification as scorePoseAtLevel(),
// so breakdown.raw always matches what that function returns for identical arguments.
inline ScoreBreakdown scoreBreakdownAtLevel(
  const VoxelPyramid & pyramid,
  const std::vector<Eigen::Vector3d> & query,
  const Eigen::Vector3d & translation,
  double yaw,
  int level,
  int hit_weight = 3,
  ScoreMode score_mode = ScoreMode::DistanceField)
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const VoxelLevel & lvl = pyramid.level(level);
  const bool leaf = (level == 0);
  const int n = static_cast<int>(query.size());

  ScoreBreakdown out;
  for (const auto & q : query) {
    const Eigen::Vector3d p(
      c * q.x() - s * q.y() + translation.x(), s * q.x() + c * q.y() + translation.y(), q.z() + translation.z());
    if (score_mode == ScoreMode::DistanceField) {
      const uint8_t cell = leaf ? lvl.scoreAt(p) : lvl.scoreBound(p);
      out.raw += cell;
      if (cell > 0) {
        ++out.hits;
      } else {
        ++out.unknown;
      }
    } else if (leaf ? lvl.hit(p) : lvl.hitBound(p)) {
      ++out.hits;
    } else if (leaf ? lvl.isFree(p) : lvl.isFreeBound(p)) {
      ++out.free;
    } else {
      ++out.unknown;
    }
  }
  if (score_mode == ScoreMode::DistanceField) {
    out.max_possible = 255 * n;
  } else {
    out.raw = hit_weight * out.hits + out.unknown;
    out.max_possible = hit_weight * n;
  }
  out.mean_cell_score = n > 0 ? static_cast<double>(out.raw) / static_cast<double>(n) : 0.0;
  return out;
}

/// @brief Local level-0 refinement: a pattern search over x, y, z and yaw.
///
/// Tries one step in both directions on each axis, takes the best improvement and halves the steps if there is
/// none, until they fall below the minimums or max_evals scores are computed. Never lowers the score.
inline Hypothesis refineHypothesis(
  const VoxelPyramid & pyramid,
  const std::vector<Eigen::Vector3d> & query,
  const Hypothesis & start,
  double step_xy,
  double step_z,
  double step_yaw,
  double min_step_xy,
  double min_step_yaw,
  int hit_weight = 3,
  ScoreMode score_mode = ScoreMode::DistanceField,
  int max_evals = 400)
{
  if (query.empty() || pyramid.empty()) return start;
  Eigen::Vector3d t = start.translation;
  double yaw = start.yaw;
  int best = scorePoseAtLevel(pyramid, query, t, yaw, 0, hit_weight, 0, nullptr, score_mode);
  int evals = 1;
  while (evals < max_evals && (step_xy >= min_step_xy || step_yaw >= min_step_yaw)) {
    int move_score = best;
    Eigen::Vector3d move_t = t;
    double move_yaw = yaw;
    const auto tryPose = [&](const Eigen::Vector3d & ct, double cyaw) {
      const int sc = scorePoseAtLevel(pyramid, query, ct, cyaw, 0, hit_weight, move_score + 1, nullptr, score_mode);
      ++evals;
      if (sc > move_score) {
        move_score = sc;
        move_t = ct;
        move_yaw = cyaw;
      }
    };
    for (int sign = -1; sign <= 1; sign += 2) {
      if (step_xy >= min_step_xy) {
        tryPose(t + Eigen::Vector3d(sign * step_xy, 0.0, 0.0), yaw);
        tryPose(t + Eigen::Vector3d(0.0, sign * step_xy, 0.0), yaw);
        tryPose(t + Eigen::Vector3d(0.0, 0.0, sign * step_z), yaw);
      }
      if (step_yaw >= min_step_yaw) tryPose(t, yaw + sign * step_yaw);
    }
    if (move_score > best) {
      best = move_score;
      t = move_t;
      yaw = move_yaw;
    } else {
      step_xy *= 0.5;
      step_z *= 0.5;
      step_yaw *= 0.5;
    }
  }
  if (best <= start.score) return start;
  const ScoreBreakdown bd = scoreBreakdownAtLevel(pyramid, query, t, yaw, 0, hit_weight, score_mode);
  Hypothesis h;
  h.translation = t;
  h.yaw = std::remainder(yaw, 2.0 * kBnbPi);
  h.score = bd.raw;
  h.hits = bd.hits;
  h.hit_fraction = static_cast<double>(bd.hits) / static_cast<double>(query.size());
  h.normalized = bd.max_possible > 0 ? static_cast<double>(bd.raw) / static_cast<double>(bd.max_possible) : 0.0;
  return h;
}

/// @brief Best normalized level-0 score at `t` over the yaws, sampled every `step` rad, that are admissible and
/// at least `min_separation` from `yaw`; -1 if there is none.
///
/// The search suppresses neighbours by position only, so it never reports a second heading at one place.
template <typename Admissible>
double bestHeadingRival(
  const VoxelPyramid & pyramid,
  const std::vector<Eigen::Vector3d> & query,
  const Eigen::Vector3d & t,
  double yaw,
  double min_separation,
  double step,
  Admissible admissible,
  int hit_weight = 3,
  ScoreMode score_mode = ScoreMode::DistanceField)
{
  double best = -1.0;
  if (query.empty() || pyramid.empty() || step <= 0.0) return best;
  const int n = std::max(1, static_cast<int>(std::ceil(2.0 * kBnbPi / step)));
  for (int i = 0; i < n; ++i) {
    const double y = yaw + 2.0 * kBnbPi * static_cast<double>(i) / static_cast<double>(n);
    if (std::abs(std::remainder(y - yaw, 2.0 * kBnbPi)) < min_separation || !admissible(y)) continue;
    const ScoreBreakdown bd = scoreBreakdownAtLevel(pyramid, query, t, y, 0, hit_weight, score_mode);
    if (bd.max_possible > 0) best = std::max(best, static_cast<double>(bd.raw) / static_cast<double>(bd.max_possible));
  }
  return best;
}

// One frontier node. `bound` is scorePoseAtLevel()'s value at `level`: an upper bound for
// level > 0, the exact leaf score at level 0.
struct BnbNode
{
  int level = 0;
  int64_t ix = 0;
  int64_t iy = 0;
  int64_t iz = 0;
  int64_t yaw_bin = 0;
  int bound = 0;
};

// Max-heap by bound; ties broken by popping the DEEPER (smaller-level) node first, which pushes
// the search depth-first through tied regions and raises the incumbent sooner. Still exact
// best-first search -- only the tie-break order changes, never which nodes are admissible.
struct BnbNodeGreaterByBound
{
  bool operator()(const BnbNode & a, const BnbNode & b) const
  {
    if (a.bound != b.bound) return a.bound < b.bound;
    return a.level > b.level;
  }
};

// Best-first branch-and-bound search for the 4-DOF pose maximizing hits. Seeds the frontier with
// every root cell at every admitted coarsest yaw bin, then expands the node with the highest bound into 16
// children (8 translation x 2 yaw) and prunes those whose bound is not above the threshold. A level-0 bound
// is an exact score, so leaves are recorded as soon as they are generated: a search cut off by max_nodes
// returns the best leaves found so far.
inline std::vector<Hypothesis> branchAndBound(
  const VoxelPyramid & pyramid,
  const std::vector<Eigen::Vector3d> & query,
  const std::vector<RootCell> & roots,
  const SearchConfig & cfg,
  SearchStats & stats,
  const std::vector<float> * root_headings = nullptr)
{
  stats = SearchStats{};
  std::vector<Hypothesis> accepted;
  if (query.empty() || roots.empty() || pyramid.empty() || pyramid.numLevels() <= 0) return accepted;

  const YawDiscretization yaw_disc = YawDiscretization::compute(query, pyramid);
  if (yaw_disc.max_range <= 0.0) return accepted;

  const int coarsest = pyramid.numLevels() - 1;

  auto boundOf = [&](int level, int64_t ix, int64_t iy, int64_t iz, int64_t yaw_bin, int min_required) -> int {
    const double resolution = pyramid.level(level).resolution;
    const Eigen::Vector3d translation = bnbCellCentre(ix, iy, iz, resolution);
    const double yaw = yaw_disc.binCentre(level, yaw_bin);
    return scorePoseAtLevel(
      pyramid, query, translation, yaw, level, cfg.hit_weight, min_required, &stats.point_tests, cfg.score_mode);
  };

  auto leafHypothesis = [&](int64_t ix, int64_t iy, int64_t iz, int64_t yaw_bin) -> Hypothesis {
    const Eigen::Vector3d translation = bnbCellCentre(ix, iy, iz, pyramid.level(0).resolution);
    const double yaw = yaw_disc.binCentre(0, yaw_bin);
    const ScoreBreakdown breakdown =
      scoreBreakdownAtLevel(pyramid, query, translation, yaw, 0, cfg.hit_weight, cfg.score_mode);
    Hypothesis h;
    h.translation = translation;
    h.yaw = yaw;
    h.score = breakdown.raw;
    h.hits = breakdown.hits;
    h.hit_fraction = static_cast<double>(breakdown.hits) / static_cast<double>(query.size());
    h.normalized = breakdown.max_possible > 0
                     ? static_cast<double>(breakdown.raw) / static_cast<double>(breakdown.max_possible)
                     : 0.0;
    return h;
  };

  std::priority_queue<BnbNode, std::vector<BnbNode>, BnbNodeGreaterByBound> frontier;

  int best_score = 0;
  // -1, not 0: makes every non-negative bound admissible before any solution exists, and makes
  // prune_threshold + 1 == 0, under which scorePoseAtLevel()'s early exit can never fire.
  int prune_threshold = -1;

  // Exact leaves found so far. Full hypotheses are built only for the survivors at the end. When the list
  // grows large, leaves at or below the current threshold are dropped.
  struct LeafRecord
  {
    int64_t ix, iy, iz, yaw_bin;
    int score;
  };

  std::vector<LeafRecord> leaves;
  std::size_t compact_at = std::size_t{1} << 16;
  auto recordLeaf = [&](int64_t ix, int64_t iy, int64_t iz, int64_t yaw_bin, int score) {
    leaves.push_back(LeafRecord{ix, iy, iz, yaw_bin, score});
    ++stats.leaves_scored;
    if (prune_threshold < 0 || score > best_score) {
      best_score = score;
      prune_threshold = static_cast<int>(std::floor(static_cast<double>(best_score) * cfg.prune_slack));
    }
    if (leaves.size() >= compact_at) {
      leaves.erase(
        std::remove_if(leaves.begin(), leaves.end(), [&](const LeafRecord & r) { return r.score <= prune_threshold; }),
        leaves.end());
      compact_at = std::max(compact_at, 2 * leaves.size());
    }
  };
  // A level-0 child is a solution; anything coarser joins the frontier.
  auto admit = [&](int level, int64_t ix, int64_t iy, int64_t iz, int64_t yaw_bin, int bound) {
    if (level == 0) {
      recordLeaf(ix, iy, iz, yaw_bin, bound);
    } else {
      frontier.push(BnbNode{level, ix, iy, iz, yaw_bin, bound});
    }
  };

  const int64_t n_coarse = yaw_disc.numBins(coarsest);
  const double coarse_half_bin = kBnbPi / static_cast<double>(n_coarse);
  const bool have_heading_gate =
    root_headings != nullptr && root_headings->size() == roots.size() && cfg.heading_tolerance_rad >= 0.0;
  for (std::size_t ri = 0; ri < roots.size(); ++ri) {
    const RootCell & root = roots[ri];
    const double heading = have_heading_gate ? static_cast<double>((*root_headings)[ri]) : 0.0;
    const bool gated = have_heading_gate && !std::isnan(heading);
    for (int64_t k = 0; k < n_coarse; ++k) {
      if (
        gated && !yawBinAdmitted(
                   yaw_disc.binCentre(coarsest, k),
                   coarse_half_bin,
                   heading,
                   cfg.heading_tolerance_rad,
                   cfg.allow_reverse_heading))
      {
        continue;
      }
      const int bound = boundOf(coarsest, root.ix, root.iy, root.iz, k, prune_threshold + 1);
      if (bound > prune_threshold) {
        admit(coarsest, root.ix, root.iy, root.iz, k, bound);
      } else {
        ++stats.nodes_pruned;
      }
    }
  }

  // Greedy dive: establish a real incumbent before the main loop, so the min_required early exit
  // has something to bite on from the first pop instead of after tens of thousands of blind
  // expansions. Follows only the best-scoring child down to a leaf; exact (min_required=0
  // throughout), and doesn't count toward nodes_expanded/nodes_pruned. All 16 leaves of its last step are
  // recorded.
  if (!frontier.empty()) {
    BnbNode cur = frontier.top();
    while (cur.level > 0) {
      const int child_level = cur.level - 1;
      BnbNode best_child;
      bool have_child = false;
      for (int dx = 0; dx <= 1; ++dx) {
        for (int dy = 0; dy <= 1; ++dy) {
          for (int dz = 0; dz <= 1; ++dz) {
            for (int dk = 0; dk <= 1; ++dk) {
              const int64_t cix = cur.ix * 2 + dx;
              const int64_t ciy = cur.iy * 2 + dy;
              const int64_t ciz = cur.iz * 2 + dz;
              const int64_t ck = cur.yaw_bin * 2 + dk;
              const int child_bound = boundOf(child_level, cix, ciy, ciz, ck, 0);
              ++stats.greedy_evaluations;
              if (child_level == 0) recordLeaf(cix, ciy, ciz, ck, child_bound);
              if (!have_child || child_bound > best_child.bound) {
                best_child = BnbNode{child_level, cix, ciy, ciz, ck, child_bound};
                have_child = true;
              }
            }
          }
        }
      }
      cur = best_child;
    }
  }

  while (!frontier.empty()) {
    if (stats.nodes_expanded >= cfg.max_nodes) {
      stats.hit_node_cap = true;
      break;
    }
    if (cfg.stop_flag != nullptr && (stats.nodes_expanded & 255) == 0 && cfg.stop_flag->load()) {
      stats.stopped = true;
      break;
    }

    const BnbNode node = frontier.top();
    frontier.pop();
    ++stats.nodes_expanded;

    // Frontier is ordered by bound descending: once the best remaining node can't beat the
    // threshold, nothing behind it can either.
    if (node.bound <= prune_threshold) break;

    const int child_level = node.level - 1;
    for (int dx = 0; dx <= 1; ++dx) {
      for (int dy = 0; dy <= 1; ++dy) {
        for (int dz = 0; dz <= 1; ++dz) {
          for (int dk = 0; dk <= 1; ++dk) {
            const int64_t cix = node.ix * 2 + dx;
            const int64_t ciy = node.iy * 2 + dy;
            const int64_t ciz = node.iz * 2 + dz;
            const int64_t ck = node.yaw_bin * 2 + dk;
            const int child_bound = boundOf(child_level, cix, ciy, ciz, ck, prune_threshold + 1);
            if (child_bound > prune_threshold) {
              admit(child_level, cix, ciy, ciz, ck, child_bound);
            } else {
              ++stats.nodes_pruned;
            }
          }
        }
      }
    }
  }

  // Stable: equal scores keep their order, so the result is deterministic.
  std::stable_sort(
    leaves.begin(), leaves.end(), [](const LeafRecord & a, const LeafRecord & b) { return a.score > b.score; });

  const double res0 = pyramid.level(0).resolution;
  for (const auto & r : leaves) {
    if (static_cast<int>(accepted.size()) >= cfg.max_solutions) break;
    const Eigen::Vector3d translation = bnbCellCentre(r.ix, r.iy, r.iz, res0);
    bool far_enough = true;
    for (const auto & kept : accepted) {
      if ((translation - kept.translation).norm() <= cfg.nms_radius) {
        far_enough = false;
        break;
      }
    }
    if (far_enough) accepted.push_back(leafHypothesis(r.ix, r.iy, r.iz, r.yaw_bin));
  }
  return accepted;
}

// Exhaustively scores every root x every coarsest-level yaw bin (no pruning), via the same
// scorePoseAtLevel() call that seeds branchAndBound()'s frontier -- validates the scoring
// function independently of the bound-and-prune logic. `score_mode` must match what the pyramid
// was actually built with, or this reads an empty/wrong score channel.
inline std::vector<Hypothesis> bruteForceCoarse(
  const VoxelPyramid & pyramid,
  const std::vector<Eigen::Vector3d> & query,
  const std::vector<RootCell> & roots,
  int max_results,
  ScoreMode score_mode = ScoreMode::DistanceField)
{
  std::vector<Hypothesis> results;
  if (query.empty() || roots.empty() || pyramid.empty() || pyramid.numLevels() <= 0) return results;

  const YawDiscretization yaw_disc = YawDiscretization::compute(query, pyramid);
  if (yaw_disc.max_range <= 0.0) return results;

  const int coarsest = pyramid.numLevels() - 1;
  const double resolution = pyramid.level(coarsest).resolution;
  const int64_t n_coarse = yaw_disc.numBins(coarsest);
  constexpr int kHitWeight = 3;  // matches SearchConfig::hit_weight's default

  for (const auto & root : roots) {
    const Eigen::Vector3d translation = bnbCellCentre(root.ix, root.iy, root.iz, resolution);
    for (int64_t k = 0; k < n_coarse; ++k) {
      const double yaw = yaw_disc.binCentre(coarsest, k);
      const ScoreBreakdown breakdown =
        scoreBreakdownAtLevel(pyramid, query, translation, yaw, coarsest, kHitWeight, score_mode);
      Hypothesis h;
      h.translation = translation;
      h.yaw = yaw;
      h.score = breakdown.raw;
      h.hits = breakdown.hits;
      h.hit_fraction = static_cast<double>(breakdown.hits) / static_cast<double>(query.size());
      h.normalized =
        breakdown.max_possible > 0 ? static_cast<double>(h.score) / static_cast<double>(breakdown.max_possible) : 0.0;
      results.push_back(h);
    }
  }

  std::sort(
    results.begin(), results.end(), [](const Hypothesis & a, const Hypothesis & b) { return a.score > b.score; });
  if (max_results >= 0 && static_cast<int>(results.size()) > max_results) {
    results.resize(static_cast<std::size_t>(max_results));
  }
  return results;
}

// Exhaustively scores every level-0 cell in a box x every level-0 yaw bin. Reference oracle for
// branch-and-bound equivalence testing; intentionally slow (cubic in box size x query size x yaw
// bins) -- only suitable for small boxes in tests.
inline std::vector<Hypothesis> bruteForceLeaf(
  const VoxelPyramid & pyramid,
  const std::vector<Eigen::Vector3d> & query,
  const Eigen::Vector3d & box_min,
  const Eigen::Vector3d & box_max,
  int max_results,
  ScoreMode score_mode = ScoreMode::DistanceField)
{
  std::vector<Hypothesis> results;
  if (query.empty() || pyramid.empty() || pyramid.numLevels() <= 0) return results;

  const YawDiscretization yaw_disc = YawDiscretization::compute(query, pyramid);
  if (yaw_disc.max_range <= 0.0) return results;

  const VoxelLevel & leaf_level = pyramid.level(0);
  const double resolution = leaf_level.resolution;
  const double inv_resolution = leaf_level.inv_resolution;
  const int64_t ix_min = voxelIndex(box_min.x(), inv_resolution);
  const int64_t iy_min = voxelIndex(box_min.y(), inv_resolution);
  const int64_t iz_min = voxelIndex(box_min.z(), inv_resolution);
  const int64_t ix_max = voxelIndex(box_max.x(), inv_resolution);
  const int64_t iy_max = voxelIndex(box_max.y(), inv_resolution);
  const int64_t iz_max = voxelIndex(box_max.z(), inv_resolution);
  const int64_t n0 = yaw_disc.numBins(0);
  constexpr int kHitWeight = 3;

  for (int64_t ix = ix_min; ix <= ix_max; ++ix) {
    for (int64_t iy = iy_min; iy <= iy_max; ++iy) {
      for (int64_t iz = iz_min; iz <= iz_max; ++iz) {
        const Eigen::Vector3d translation = bnbCellCentre(ix, iy, iz, resolution);
        for (int64_t k = 0; k < n0; ++k) {
          const double yaw = yaw_disc.binCentre(0, k);
          const ScoreBreakdown breakdown =
            scoreBreakdownAtLevel(pyramid, query, translation, yaw, 0, kHitWeight, score_mode);
          Hypothesis h;
          h.translation = translation;
          h.yaw = yaw;
          h.score = breakdown.raw;
          h.hits = breakdown.hits;
          h.hit_fraction = static_cast<double>(breakdown.hits) / static_cast<double>(query.size());
          h.normalized = breakdown.max_possible > 0
                           ? static_cast<double>(h.score) / static_cast<double>(breakdown.max_possible)
                           : 0.0;
          results.push_back(h);
        }
      }
    }
  }

  std::sort(
    results.begin(), results.end(), [](const Hypothesis & a, const Hypothesis & b) { return a.score > b.score; });
  if (max_results >= 0 && static_cast<int>(results.size()) > max_results) {
    results.resize(static_cast<std::size_t>(max_results));
  }
  return results;
}

/// @brief Is the best score unique enough against the runner-up?
///
/// Passes if there is no runner-up, if it is not above the chance floor, or if the winner's excess over the floor
/// is at least `min_ratio` times the runner-up's and the scores differ by at least `min_margin`. The margin is
/// needed because the ratio grows without limit as the floor approaches the runner-up. The floor is limited to
/// 0.99 * best.
struct UniquenessGate
{
  bool ok = true;
  double floor = 0.0;
  double best_excess = 0.0;
  double runner_up_excess = 0.0;
  double margin = 0.0;  // best - runner_up (0 without a runner-up)
  bool ratio_ok = true;
  bool margin_ok = true;
};

inline UniquenessGate uniquenessGate(
  double best, double runner_up, bool has_runner_up, double floor, double min_ratio, double min_margin)
{
  UniquenessGate g;
  g.floor = std::clamp(floor, 0.0, 0.99 * best);
  g.best_excess = best - g.floor;
  g.runner_up_excess = has_runner_up ? std::max(0.0, runner_up - g.floor) : 0.0;
  if (!has_runner_up || g.runner_up_excess <= 0.0) return g;
  g.margin = best - runner_up;
  g.ratio_ok = g.best_excess >= min_ratio * g.runner_up_excess;
  g.margin_ok = g.margin >= min_margin;
  g.ok = g.ratio_ok && g.margin_ok;
  return g;
}

/// @brief Best score among the hypotheses farther than nms_radius from `t`; `found` = there is one.
///
/// `normalized` is the search score until GICP has polished a hypothesis, then the score of the polished pose.
inline double bestOtherPlaceScore(
  const std::vector<Hypothesis> & hyps, const Eigen::Vector3d & t, double nms_radius, bool & found)
{
  double best = 0.0;
  found = false;
  for (const auto & h : hyps) {
    if ((h.translation - t).norm() <= nms_radius) continue;
    best = std::max(best, h.normalized);
    found = true;
  }
  return best;
}

/// @brief Start poses for the GICP runs of one candidate: the hypothesis, then `step` ahead, behind and to either
/// side of it. `step` <= 0 gives the hypothesis alone.
///
/// The level-0 score resolves poses only to about a cell, so GICP from the hypothesis alone can settle in a
/// neighbouring minimum.
struct GicpSeed
{
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
  double yaw = 0.0;
};

inline std::vector<GicpSeed> gicpSeeds(const Eigen::Vector3d & t, double yaw, double step)
{
  std::vector<GicpSeed> seeds{{t, yaw}};
  if (!(step > 0.0)) return seeds;
  const Eigen::Vector3d along(std::cos(yaw), std::sin(yaw), 0.0);
  const Eigen::Vector3d across(-std::sin(yaw), std::cos(yaw), 0.0);
  seeds.push_back({t + step * along, yaw});
  seeds.push_back({t - step * along, yaw});
  seeds.push_back({t + step * across, yaw});
  seeds.push_back({t - step * across, yaw});
  return seeds;
}

/// @brief Index of the GICP run to keep, or -1 if none converged. trials[0] is the run from the hypothesis.
///
/// Only converged runs whose inlier count is within the fraction `inlier_slack` of the highest one compete, since
/// the error is a sum over inliers. The lowest error wins, but trials[0] stays unless the winner's error is lower
/// by more than the fraction `min_gain`: a small difference does not tell two minima apart.
struct GicpTrial
{
  bool converged = false;
  std::size_t num_inliers = 0;
  double error = 0.0;
};

inline int pickGicpTrial(const std::vector<GicpTrial> & trials, double inlier_slack, double min_gain)
{
  std::size_t most = 0;
  for (const auto & t : trials) {
    if (t.converged) most = std::max(most, t.num_inliers);
  }
  const auto eligible = [&](const GicpTrial & t) {
    return t.converged && static_cast<double>(t.num_inliers) >= (1.0 - inlier_slack) * static_cast<double>(most);
  };
  int best = -1;
  for (std::size_t i = 0; i < trials.size(); ++i) {
    const auto & t = trials[i];
    if (!eligible(t)) continue;
    if (best < 0 || t.error < trials[static_cast<std::size_t>(best)].error) best = static_cast<int>(i);
  }
  if (
    best > 0 && eligible(trials[0]) &&
    !(trials[static_cast<std::size_t>(best)].error < (1.0 - min_gain) * trials[0].error))
  {
    return 0;
  }
  return best;
}

/// @brief Can any GICP result for the hypothesis at `t` still pass the uniqueness gate?
///
/// Tests a perfect score, 1.0, against the best hypothesis farther than nms_radius + max_shift from `t`, which is
/// a rival of every acceptable pose. If that fails, the extra GICP seeds are not worth running. `rival` returns
/// that hypothesis's score, 0 if there is none.
inline bool polishCanBeAccepted(
  const std::vector<Hypothesis> & hyps,
  const Eigen::Vector3d & t,
  double nms_radius,
  double max_shift,
  double floor,
  double min_ratio,
  double min_margin,
  double & rival)
{
  bool found = false;
  rival = bestOtherPlaceScore(hyps, t, nms_radius + std::max(0.0, max_shift), found);
  return uniquenessGate(1.0, rival, found, floor, min_ratio, min_margin).ok;
}

/// @brief Polishes the candidates in rank order and returns the index of the first accepted one, or -1.
///
/// Once GICP has run on a candidate, converged or not, its place counts with the score of the pose GICP reached. An
/// unconfirmed search score would otherwise block every later candidate.
/// polish(c) returns a CandidatePolish. accept(c, other, has_other) runs the remaining checks on a converged
/// candidate, with `other` the best score at another place.
struct CandidatePolish
{
  bool abort = false;
  bool attempted = false;
  bool converged = false;
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();  // the pose GICP reached
  double post_normalized = 0.0;  // that pose's own level-0 score
};

template <typename Polish, typename Accept>
int polishCandidates(
  std::vector<Hypothesis> & hyps, int num_candidates, double nms_radius, Polish && polish, Accept && accept)
{
  const int n = std::min(num_candidates, static_cast<int>(hyps.size()));
  for (int c = 0; c < n; ++c) {
    const CandidatePolish p = polish(c);
    if (p.abort) return -1;
    if (!p.attempted) continue;
    bool has_other = false;
    const double other = bestOtherPlaceScore(hyps, p.translation, nms_radius, has_other);
    hyps[static_cast<std::size_t>(c)].normalized = p.post_normalized;
    if (p.converged && accept(c, other, has_other)) return c;
  }
  return -1;
}

/// @brief Does GICP of the newest scan, started at the lock, stand in for the lock?
///
/// Yes if it moved at most max(reach, min_reach) and the newest scan scores there about as well as the searched scan
/// did at the lock. The second test is the uniqueness gate with the lock's score as winner, which must not pass:
/// on a repetitive road a scan taken far ahead can align near the lock, but scores clearly lower.
struct LockFirstCheck
{
  bool ok = false;
  const char * why = "";
  double reach = 0.0;  // the bound the shift was held to
};

inline LockFirstCheck lockFirstCheck(
  double shift,
  double reach,
  double min_reach,
  double lock_score,
  double fresh_score,
  double floor,
  double min_ratio,
  double min_margin)
{
  LockFirstCheck c;
  c.reach = std::max(reach, min_reach);
  if (shift > c.reach) {
    c.why = "moved farther from the lock than the vehicle can have driven since the searched scan";
  } else if (uniquenessGate(lock_score, fresh_score, true, floor, min_ratio, min_margin).ok) {
    c.why = "the fresh scan scores markedly below the lock's own score there";
  } else {
    c.ok = true;
  }
  return c;
}

/// @brief Index of the next scan for the re-anchor catch-up, or -1 if none is newer than `after`.
///
/// The newest scan at most `max_hop` after `from`, else the earliest later one. `from` is the stamp of the current
/// pose, `after` the newest stamp already tried.
inline int pickCatchupScan(const std::vector<double> & stamps, double from, double after, double max_hop)
{
  int best = -1;
  bool best_in_hop = false;
  for (std::size_t i = 0; i < stamps.size(); ++i) {
    const double s = stamps[i];
    if (!(s > after + 1e-6)) continue;
    const bool in_hop = s <= from + max_hop;
    const double b = best >= 0 ? stamps[static_cast<std::size_t>(best)] : 0.0;
    if (best < 0 || (in_hop && (!best_in_hop || s > b)) || (!in_hop && !best_in_hop && s < b)) {
      best = static_cast<int>(i);
      best_in_hop = in_hop;
    }
  }
  return best;
}

/// @brief Largest accepted distance between a catch-up guess and its GICP result for a hop of `dt` s.
///
/// The guess uses the mean velocity of the previous hop, so under constant acceleration it is off by accel * dt^2.
inline double catchupBound(double base, double accel, double dt)
{
  return base + accel * dt * dt;
}

}  // namespace eidos::reloc
