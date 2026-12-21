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

#include <gtsam/geometry/Pose2.h>

#include <cstdint>
#include <Eigen/Core>
#include <vector>

namespace eidos::scan2d
{

/// 2D points. Scans hold them in their planar sensor frame, the matcher draws them in the map frame.
using Points2 = std::vector<Eigen::Vector2d>;

/// Tolerance used by every threshold test of the matcher and the scan graph (no unit).
constexpr double kTolerance = 1e-6;
/// Variance reported for an axis the match could not determine.
constexpr double kMaximumVariance = 500.0;

/**
 * @brief Settings of one correlative matcher.
 *
 * The defaults are those of the sequential matcher. distance_variance_penalty and angle_variance_penalty are stored as
 * variances (the plugin squares its parameters, see setSlamToolboxVariances()).
 */
struct MatcherConfig
{
  double search_space_dimension = 0.5;  ///< side of the square position window (m)
  double search_space_resolution = 0.01;  ///< grid cell size (m)
  double smear_deviation = 0.1;  ///< sigma of the blur drawn around every hit (m)
  double range_threshold = 20.0;  ///< longest reading the grid must hold around the window (m)
  double coarse_search_angle_offset = 0.349;  ///< half-width of the coarse heading search (rad)
  double coarse_angle_resolution = 0.0349;  ///< coarse heading step (rad)
  double fine_search_angle_offset = 0.00349;  ///< fine heading step (rad)
  double distance_variance_penalty = 0.25;  ///< m^2
  double angle_variance_penalty = 1.0;  ///< rad^2
  double minimum_distance_penalty = 0.5;
  double minimum_angle_penalty = 0.9;
  bool use_response_expansion = true;  ///< widen the heading search when nothing matched
  /// Anti-aliasing: score against the grid max-filtered over half a coarse position step, so that the score does
  /// not depend on where the true pose falls between two coarse positions. A refined match on this grid takes its
  /// position covariance from one more coarse pass around the guess, with the headings centred on the refined one.
  bool max_pool_grid = false;
};

/// Throws std::invalid_argument when the matcher cannot be built with these settings.
void validateMatcherConfig(const MatcherConfig & cfg, const char * name);

/// A reference scan: its sensor pose in the map and its points in its sensor frame. A null `points` is skipped.
struct BaseScan
{
  gtsam::Pose2 pose;
  const Points2 * points = nullptr;
};

struct MatchResult
{
  gtsam::Pose2 sensor_pose;  ///< best sensor pose in the map; heading in [-pi, pi]
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity();  ///< (x, y, theta) in map axes
  double response = 0.0;  ///< in [0, 1]
  bool border_x = false;  ///< the coarse optimum lies on the outer ring of the position window along x
  bool border_y = false;  ///< ... along y
};

/// Score factor for a candidate `squared_distance` (m^2) from the penalty centre.
double distancePenalty(double squared_distance, const MatcherConfig & cfg);
/// Score factor for a candidate `angle` (rad) from the penalty centre.
double anglePenalty(double angle, const MatcherConfig & cfg);

/// Number of search steps from -half_extent to +half_extent with `step`: round(2 * half_extent / step) + 1.
int searchSteps(double half_extent, double step);

/// Rounds half away from zero, as every metre-to-cell conversion of the matcher does.
double roundHalfAway(double v);

/**
 * @brief Points of a reference scan that face the view point.
 *
 * The scan is walked in reading order (counter-clockwise) and cut at checkpoints more than 10 cm from the previous
 * checkpoint. A piece is kept when it turns counter-clockwise or runs straight as seen from the view point. The last
 * piece is never kept.
 */
Points2 findValidPoints(const Points2 & points, const Eigen::Vector2d & view_point);

/**
 * @brief Correlative scan matcher on a blurred occupancy grid.
 *
 * Reference scans are drawn into a grid around the guess. All poses of a coarse lattice (every second cell, coarse
 * heading steps) are scored, the best are averaged, and the heading is refined around the result. The covariance comes
 * from the spread of the near-best scores. Not thread-safe; one instance per thread.
 */
class ScanMatcher2D
{
public:
  /// Sizes of the grid, in cells.
  struct Geometry
  {
    int window = 0;  ///< S: side of the search window
    int margin = 0;  ///< M: cells added on each side so that points of a scan at the window edge stay inside
    int active = 0;  ///< G = S + 2M: side of the area points are drawn in
    int kernel_half_width = 0;  ///< h: the blur kernel is (2h+1)^2
    int border = 0;  ///< B = h + 1: cells around the active area that take the blur only
    int side = 0;  ///< G + 2B: side of the stored grid
  };

  /// @throws std::invalid_argument for an invalid configuration (see validateMatcherConfig()).
  explicit ScanMatcher2D(const MatcherConfig & cfg);

  /**
   * @brief Match a scan against reference scans.
   * @param scan Points of the scan in its sensor frame.
   * @param guess Sensor pose the window is centred on.
   * @param base Reference scans, drawn in this order.
   * @param penalize Multiply scores by the distance and angle penalties.
   * @param refine Run the fine heading pass after the coarse one.
   * @param penalty_centre Measure the penalties from this pose instead of from the centre of each pass.
   */
  MatchResult match(
    const Points2 & scan,
    const gtsam::Pose2 & guess,
    const std::vector<BaseScan> & base,
    bool penalize,
    bool refine,
    const gtsam::Pose2 * penalty_centre = nullptr);

  const MatcherConfig & config() const
  {
    return cfg_;
  }

  const Geometry & geometry() const
  {
    return geo_;
  }

  /// Blur value at cell offset (di, dj), each in [-h, h].
  int kernelValue(int di, int dj) const;

private:
  struct Pass;

  void placeAndDraw(const gtsam::Pose2 & centre, const std::vector<BaseScan> & base);
  void clearDirty();
  void drawPoint(const Eigen::Vector2d & p);
  void buildPooledGrid();
  /// Active-area cell of a map coordinate along one axis; false if it is not finite or far outside.
  bool cellOf(double v, double low, std::int64_t & cell) const;
  void runPass(const Points2 & scan, Pass & pass) const;

  MatcherConfig cfg_;
  Geometry geo_;
  double kappa_ = 0.0;  ///< cells per metre
  double cell_ = 0.0;  ///< 1 / kappa_
  std::vector<std::uint8_t> kernel_;
  std::vector<std::uint8_t> grid_;  ///< side x side cells, row-major (row = y)
  std::vector<std::uint8_t> pooled_;  ///< max_pool_grid: grid_ max-filtered
  const std::vector<std::uint8_t> * scored_ = &grid_;  ///< the grid candidates are scored on
  double x_low_ = 0.0;  ///< map x of the centre of active cell 0
  double y_low_ = 0.0;
  // Stored cells written since the last clear (inclusive); empty when lo > hi.
  int dirty_lo_x_ = 1, dirty_hi_x_ = 0, dirty_lo_y_ = 1, dirty_hi_y_ = 0;
};

}  // namespace eidos::scan2d
