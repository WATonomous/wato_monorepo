// Copyright 2010 SRI International
// Copyright (c) 2025-present WATonomous. All rights reserved.
//
// Modified work: follows ScanMatcher of Karto's Mapper.cpp, as shipped in slam_toolbox
// (https://github.com/SteveMacenski/slam_toolbox). Rewritten for Eidos by WATonomous in 2026.
//
// This file is part of eidos_scan2d.
//
// eidos_scan2d is free software: you can redistribute it and/or modify it under the terms of the GNU Lesser General
// Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option)
// any later version.
//
// eidos_scan2d is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied
// warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License for more
// details.
//
// You should have received a copy of the GNU Lesser General Public License along with eidos_scan2d (COPYING.LESSER).
// If not, see <https://www.gnu.org/licenses/>.

#pragma once

#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>

#include <cstddef>
#include <cstdint>
#include <Eigen/Core>
#include <vector>

namespace eidos::scan2d
{

using Points2 = std::vector<Eigen::Vector2d>;

/// A scan the correlation grid is built from: its points (sensor frame) and the sensor pose in the map.
struct BaseScan
{
  gtsam::Pose2 sensor_pose;
  const Points2 * points = nullptr;
};

/// Correlative scan matcher settings (names follow the equivalent slam_toolbox parameters).
struct MatcherConfig
{
  double search_space_dimension = 0.5;  ///< side of the square translation search window (m)
  double search_space_resolution = 0.01;  ///< grid cell size (m)
  double smear_deviation = 0.1;  ///< std-dev of the Gaussian each grid hit is blurred with (m)
  double range_threshold = 20.0;  ///< longest reading used (m); sizes the grid margin
  double distance_variance_penalty = 0.25;  ///< m^2 (slam_toolbox's YAML 0.5, squared by its setter)
  double angle_variance_penalty = 1.0;  ///< rad^2 (slam_toolbox's YAML 1.0, squared by its setter)
  double minimum_distance_penalty = 0.5;
  double minimum_angle_penalty = 0.9;
  double coarse_search_angle_offset = 0.349;  ///< half-width of the coarse rotation search (rad)
  double coarse_angle_resolution = 0.0349;  ///< coarse rotation step (rad)
  double fine_search_angle_offset = 0.00349;  ///< fine rotation step (rad)
  bool use_response_expansion = true;  ///< widen the rotation search if nothing at all matched
  /// Anti-aliased matching (not in slam_toolbox). Every grid cell is replaced by the max of its 3x3
  /// neighbourhood: the coarse pass steps two cells, and with a smear narrower than that the score would depend on
  /// where the true pose falls between two steps. With refine, the positional covariance then comes from a second
  /// coarse pass whose heading steps run through the refined heading, for the same reason.
  bool max_pool_grid = false;
};

struct MatchResult
{
  gtsam::Pose2 sensor_pose;  ///< best sensor pose in the map
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity();  ///< (x, y, theta), map axes
  double response = 0.0;  ///< normalised correlation score in [0, 1]
  bool at_border_xy = false;  ///< coarse optimum on the outermost x or y of the search window
  bool at_border_theta = false;  ///< coarse optimum on the outermost heading of the search window
};

/**
 * @brief Brute-force correlative 2D scan matcher (the Karto / slam_toolbox algorithm).
 *
 * The base scans are rasterised into a fine grid around the guess, every hit blurred with a
 * Gaussian (max-combined), back-facing surfaces culled with respect to the new scan's viewpoint.
 * The new scan is then scored at every (x, y, theta) of a coarse window centred on the guess,
 * optionally multiplied by a penalty for moving away from the guess, and refined in a 3x3 /
 * +-half-coarse-step window. The covariance comes from the shape of the response surface.
 */
class ScanMatcher2D
{
public:
  explicit ScanMatcher2D(const MatcherConfig & config);

  /**
   * @param scan_points New scan's points in its sensor frame (range-filtered, in angular order).
   * @param guess Initial sensor pose in the map: the search centre, and the penalty centre unless penalty_center
   *        is given.
   * @param base Scans to match against.
   * @param penalize Multiply responses by the distance/angle penalty around the penalty centre.
   * @param refine Run the fine pass (heading refinement + angular covariance).
   * @param penalty_center If set, the coarse pass penalises the distance and heading from this pose instead of
   *        from the guess, so that a window moved away from the odometry prediction keeps its penalty.
   */
  MatchResult match(
    const Points2 & scan_points,
    const gtsam::Pose2 & guess,
    const std::vector<BaseScan> & base,
    bool penalize,
    bool refine,
    const gtsam::Pose2 * penalty_center = nullptr);

  const MatcherConfig & config() const
  {
    return cfg_;
  }

private:
  struct Search
  {
    double best = 0.0;
    gtsam::Pose2 mean;
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  };

  void resetGrid(const Eigen::Vector2d & center);
  void addScans(const std::vector<BaseScan> & base, const Eigen::Vector2d & viewpoint);
  void addPoint(const Eigen::Vector2d & world);
  void maxPoolGrid();
  int cellX(double x) const;
  int cellY(double y) const;
  /// Linear grid offsets of every scan point rotated by each absolute angle.
  void computeOffsets(const Points2 & pts, const std::vector<double> & angles);
  double responseAt(int cell, std::size_t angle_index) const;

  Search correlate(
    const Points2 & pts,
    const gtsam::Pose2 & center,
    double pos_offset,
    double pos_step,
    double angle_offset,
    double angle_step,
    bool penalize,
    bool fine,
    const gtsam::Pose2 & penalty_center);

  MatcherConfig cfg_;
  double res_;
  int side_ = 0;  ///< search window cells
  int roi_ = 0;  ///< side + 2 * margin
  int border_ = 0;  ///< smear kernel border
  int width_ = 0;  ///< full grid width (= height)
  Eigen::Vector2d offset_ = Eigen::Vector2d::Zero();  ///< map coordinate of ROI cell (0, 0)
  std::vector<std::uint8_t> grid_;
  std::vector<std::uint8_t> pool_rows_;  ///< max_pool_grid scratch
  int kernel_half_ = 0;
  std::vector<std::uint8_t> kernel_;
  std::vector<std::vector<int>> offsets_;  ///< [angle][point] linear cell offsets
  std::size_t n_points_ = 0;
  std::vector<double> search_probs_;  ///< coarse pass: best response per (x, y) cell
};

/// Karto's search penalty for a pose squared_distance (m^2) away from the guess:
/// max(1 - 0.2 squared_distance / distance_variance_penalty, minimum_distance_penalty).
double distancePenalty(double squared_distance, const MatcherConfig & cfg);

/// Karto's search penalty for a heading angle_difference (rad) away from the guess:
/// max(1 - 0.2 angle_difference^2 / angle_variance_penalty, minimum_angle_penalty).
double anglePenalty(double angle_difference, const MatcherConfig & cfg);

/// A match's response times the penalty of its pose relative to center, to compare matches searched around
/// different centres.
double penalizedResponse(const MatchResult & result, const gtsam::Pose2 & center, const MatcherConfig & cfg);

/// Keep the points of surfaces that face the viewpoint (map frame; a port of Karto's FindValidPoints).
Points2 findValidPoints(const Points2 & world_points, const Eigen::Vector2d & viewpoint);

/**
 * @brief LaserScan readings -> points in the planar sensor frame, in counter-clockwise order (the order
 * findValidPoints relies on).
 *
 * Reading i lies at angle_min + i * angle_increment in the laser frame. The readings run clockwise as seen from
 * above the base when angle_increment is negative or the laser is mounted upside down (its z axis points down),
 * but not both; the order is then reversed. Readings that are not finite, <= 0, < range_min or > range_max are
 * skipped.
 * @param laser_in_base Laser pose in the base frame.
 * @param base_to_sensor Planar sensor pose in the base frame (position and heading of the laser x axis).
 * @param used If set, receives the index of the reading behind each returned point.
 */
Points2 scanToPoints(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max,
  const gtsam::Pose3 & laser_in_base,
  const gtsam::Pose2 & base_to_sensor,
  std::vector<std::size_t> * used = nullptr);

}  // namespace eidos::scan2d
