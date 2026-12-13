// Copyright 2010 SRI International
// Copyright (c) 2025-present WATonomous. All rights reserved.
//
// Modified work: follows Mapper and MapperGraph of Karto's Mapper.cpp, as shipped in slam_toolbox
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

#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "eidos_scan2d/scan_matcher_2d.hpp"

namespace eidos::scan2d
{

/// One processed (keyframe) scan.
struct Scan
{
  int id = -1;  ///< sequential index of processed scans
  double time = 0.0;
  Points2 points;  ///< range-filtered readings in the sensor frame, in angular (CCW) order
  Eigen::Vector2d barycenter_local = Eigen::Vector2d::Zero();  ///< mean of points, sensor frame
  gtsam::Pose2 odom_pose;  ///< robot pose from odometry at scan time
  gtsam::Pose2 pose;  ///< corrected robot pose in the map
};

/// Mapper settings (names follow the equivalent slam_toolbox parameters).
struct GraphConfig
{
  double minimum_time_interval = 0.5;
  double minimum_travel_distance = 0.5;
  double minimum_travel_heading = 0.5;
  int scan_buffer_size = 10;
  double scan_buffer_maximum_scan_distance = 10.0;
  double link_match_minimum_response_fine = 0.1;
  double link_scan_maximum_distance = 1.5;
  bool do_loop_closing = true;
  double loop_search_maximum_distance = 3.0;
  int loop_match_minimum_chain_size = 10;
  double loop_match_maximum_variance_coarse = 3.0;
  double loop_match_minimum_response_coarse = 0.35;
  double loop_match_minimum_response_fine = 0.45;
  bool use_scan_barycenter = true;
  /// Measure loop-closure distances (candidate search and link gate) between sensor positions instead of
  /// scan barycentres. Karto uses barycentres; a scan's points lie mostly ahead of the robot, so two scans
  /// taken at the same spot facing opposite ways have barycentres metres apart and revisits driven in the
  /// opposite direction are rarely tried or linked.
  bool loop_by_sensor_position = false;
  MatcherConfig sequential;  ///< scan-to-running-buffer and fine matcher
  MatcherConfig loop;  ///< coarse loop-closure matcher (wide window, coarse grid)
};

/// A relative-pose constraint between two scans.
struct Edge
{
  enum class Type
  {
    kSequential,
    kRunning,
    kNearChain,
    kLoop
  };
  int from = -1;
  int to = -1;
  gtsam::Pose2 measurement;  ///< from.pose^-1 * to.pose
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity();  ///< (x, y, theta) in the `from` frame
  Type type = Type::kSequential;
  double response = 0.0;
};

/// Result of processing one scan.
struct ProcessResult
{
  int id = -1;
  std::vector<Edge> edges;
  int loop_closures = 0;
  int near_chain_links = 0;
  int unlinked_loop_matches = 0;  ///< loop matches accepted but not linked (no chain scan close enough)
  double response = 0.0;  ///< sequential match response
};

/**
 * @brief The Karto / slam_toolbox mapping front end without the solver.
 *
 * Gating on odometric travel, odometry-predicted scan matching against a running buffer of
 * recent scans, links to the previous scan, to the running buffer and to nearby earlier passes
 * ("near chains"), and loop closure by a wide coarse search against chains of earlier scans that
 * are close in space but not connected in the graph. The resulting edges are handed to the
 * caller's pose graph; corrected poses come back through applyPoses().
 */
class ScanGraph2D
{
public:
  ScanGraph2D(const GraphConfig & config, const gtsam::Pose2 & base_to_sensor);

  /**
   * @brief Process one scan. scan->points, scan->time and scan->odom_pose must be set.
   * @param initial_pose Pose of the first scan (ignored afterwards).
   * @return The scan's id and its new edges, or nullopt if the scan was not used (not moved enough).
   */
  std::optional<ProcessResult> process(const std::shared_ptr<Scan> & scan, const gtsam::Pose2 & initial_pose);

  /// Pose the next scan would be predicted at, for odometry `odom` (map frame, robot).
  std::optional<gtsam::Pose2> predict(const gtsam::Pose2 & odom) const;

  /**
   * @brief Overwrite corrected poses with optimised ones. Scans newer than the newest updated one
   * (not yet in the optimiser) are moved rigidly with it.
   */
  void applyPoses(const std::unordered_map<int, gtsam::Pose2> & poses);

  const std::vector<std::shared_ptr<Scan>> & scans() const
  {
    return scans_;
  }

  gtsam::Pose2 sensorPose(const Scan & s) const
  {
    return s.pose.compose(base_to_sensor_);
  }

  void reset();

private:
  Eigen::Vector2d referencePosition(const Scan & s) const;

  gtsam::Pose2 robotPoseFromSensor(const gtsam::Pose2 & sensor) const
  {
    return sensor.compose(base_to_sensor_.inverse());
  }

  bool shouldProcess(const Scan & scan);
  bool hasMovedEnough(const Scan & scan) const;
  std::vector<BaseScan> asBase(const std::vector<int> & ids) const;

  void addEdges(Scan & scan, const Eigen::Matrix3d & cov, ProcessResult & out);
  void linkScans(
    int from,
    Scan & to,
    const gtsam::Pose2 & sensor_mean,
    const Eigen::Matrix3d & cov,
    Edge::Type type,
    double response,
    ProcessResult & out);
  void linkChainToScan(
    const std::vector<int> & chain,
    Scan & scan,
    const gtsam::Pose2 & sensor_mean,
    const Eigen::Matrix3d & cov,
    Edge::Type type,
    double response,
    ProcessResult & out,
    bool by_sensor_position = false);
  std::unordered_set<int> findNearLinkedScans(const Scan & scan, double max_distance, bool by_sensor = false) const;
  Eigen::Vector2d position(const Scan & s, bool by_sensor) const;
  std::vector<std::vector<int>> findNearChains(const Scan & scan) const;
  std::vector<int> findPossibleLoopClosure(const Scan & scan, std::size_t & start) const;
  void tryCloseLoop(Scan & scan, ProcessResult & out);
  void addRunningScan(int id);

  GraphConfig cfg_;
  gtsam::Pose2 base_to_sensor_;
  ScanMatcher2D sequential_;
  ScanMatcher2D loop_;

  std::vector<std::shared_ptr<Scan>> scans_;
  std::deque<int> running_;
  std::unordered_map<int, std::vector<int>> adjacency_;
  std::set<std::pair<int, int>> edge_set_;

  // Front-end gate state (slam_toolbox's node-level check)
  std::optional<gtsam::Pose2> gate_last_odom_;
  double gate_last_time_ = -1.0;
};

/// Inverse-covariance weighted mean of sensor poses (position), circular mean of headings.
gtsam::Pose2 weightedMean(const std::vector<gtsam::Pose2> & means, const std::vector<Eigen::Matrix3d> & covs);

}  // namespace eidos::scan2d
