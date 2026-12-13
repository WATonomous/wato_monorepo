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

/// Which scans become keyframes (GraphConfig::keyframe_gate).
enum class KeyframeGate
{
  /// Every scan that passes the node-level check (>= minimum_time_interval and >= sqrt(0.8) x
  /// minimum_travel_distance of odometry since the previous scan that passed it) becomes a keyframe, as in
  /// slam_toolbox. Spacing: max(0.89 x minimum_travel_distance, speed x minimum_time_interval).
  kSlamToolbox,
  /// The same node-level check, then the scan also needs >= minimum_travel_distance (or minimum_travel_heading)
  /// of odometry since the previous keyframe. A rejected scan still moves the node-level reference, so below
  /// minimum_travel_distance / minimum_time_interval keyframes are two node-level steps apart (0.9-1 m at the
  /// defaults); above it the spacing is that of kSlamToolbox.
  kTwoStage,
};

/// Mapper settings (names follow the equivalent slam_toolbox parameters).
struct GraphConfig
{
  double minimum_time_interval = 0.5;
  double minimum_travel_distance = 0.5;
  double minimum_travel_heading = 0.5;
  KeyframeGate keyframe_gate = KeyframeGate::kSlamToolbox;
  int scan_buffer_size = 10;
  double scan_buffer_maximum_scan_distance = 10.0;
  double link_match_minimum_response_fine = 0.1;
  /// Below this sequential match response, or with fewer scan points than sequential_match_minimum_points, the
  /// match is not trusted: the keyframe keeps the odometry prediction and its sequential and running links get
  /// a window-sized covariance (search_space_dimension^2, coarse_search_angle_offset^2). 0 disables (Karto).
  double sequential_match_minimum_response = 0.3;
  int sequential_match_minimum_points = 20;
  /// If the sequential optimum lies on the border of the search window and its response is below this, the true
  /// pose may lie outside the window (odometry slip or jump): search once more around it. A border optimum that
  /// matches better is most often a ridge along a corridor, which a second search would only follow further away
  /// from the odometry. 0 = never, > 1 = always. Not in Karto.
  double sequential_research_maximum_response = 0.9;
  double link_scan_maximum_distance = 1.5;
  bool do_loop_closing = true;
  double loop_search_maximum_distance = 3.0;
  int loop_match_minimum_chain_size = 10;
  double loop_match_maximum_variance_coarse = 9.0;  ///< m^2 (slam_toolbox's YAML 3.0, squared by its setter)
  double loop_match_minimum_response_coarse = 0.35;
  double loop_match_minimum_response_fine = 0.45;
  bool use_scan_barycenter = true;
  /// Measure loop-closure distances (candidate search and link gate) between sensor positions instead of
  /// scan barycentres (Karto). A scan's points lie mostly ahead of the robot, so with barycentres revisits
  /// driven in the opposite direction are rarely tried or linked.
  bool loop_by_sensor_position = false;
  /// Make the loop-closure gate independent of where the drift falls between two steps of the coarse search: the
  /// loop grid is max-pooled (MatcherConfig::max_pool_grid) and the match is refined in heading before its
  /// response is gated. The pooled response saturates near 1, so only the variance gate still rejects: do not
  /// combine with the fine covariance and a 9 m^2 gate, or featureless corridors pass with a small along-track
  /// sigma. false = slam_toolbox behaviour.
  bool loop_match_anti_aliasing = false;
  /// Give loop edges loopEdgeCovariance(fine, coarse) instead of the fine re-match's covariance alone. In
  /// corridors closures then constrain mostly the cross-track position and the heading. false = slam_toolbox
  /// behaviour.
  bool loop_edge_coarse_covariance = false;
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

/// One loop-closure match tried for a new scan (for logs and tests).
struct LoopAttempt
{
  enum class Outcome
  {
    kCoarseRejected,
    kFineRejected,
    kUnlinked,
    kLinked
  };
  int chain_front = -1;  ///< oldest scan id of the candidate chain
  int chain_back = -1;  ///< newest scan id of the candidate chain
  double coarse_response = 0.0;
  Eigen::Matrix3d coarse_covariance = Eigen::Matrix3d::Zero();  ///< (x, y, theta), map axes
  double fine_response = 0.0;  ///< 0 if the coarse gate rejected the match
  Eigen::Matrix3d fine_covariance = Eigen::Matrix3d::Zero();  ///< (x, y, theta), map axes; 0 if not run
  Outcome outcome = Outcome::kCoarseRejected;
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
  bool sequential_fallback = false;  ///< sequential match not trusted: odometry prediction, window covariance
  bool sequential_research = false;  ///< sequential optimum was on the window border: searched again around it
  std::vector<LoopAttempt> loop_attempts;  ///< every loop-closure match tried for this scan, in order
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

private:
  Eigen::Vector2d referencePosition(const Scan & s) const;

  gtsam::Pose2 robotPoseFromSensor(const gtsam::Pose2 & sensor) const
  {
    return sensor.compose(base_to_sensor_.inverse());
  }

  bool shouldProcess(const Scan & scan);
  bool hasMovedEnough(const Scan & scan) const;
  std::vector<BaseScan> asBase(const std::vector<int> & ids) const;
  /// Sequential match of a new scan against the running buffer, with the border / response / point checks.
  Eigen::Matrix3d matchSequential(Scan & scan, ProcessResult & out);

  void addEdges(Scan & scan, const Eigen::Matrix3d & cov, ProcessResult & out, bool link_near_chains);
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

/**
 * @brief Store slam_toolbox's three "variance" parameters the way its setters do: squared.
 *
 * slam_toolbox's Mapper setters square distance_variance_penalty, angle_variance_penalty and
 * loop_match_maximum_variance_coarse, so its YAML values act as standard deviations (m, rad, m). Sets the
 * penalties of both matchers and the coarse loop gate.
 */
void setSlamToolboxVariances(
  GraphConfig & cfg,
  double distance_variance_penalty,
  double angle_variance_penalty,
  double loop_match_maximum_variance_coarse);

/**
 * @brief Loop-closure edge covariance (map axes): the fine re-match's covariance, inflated along each principal
 * axis of the coarse loop match's positional covariance up to the coarse variance on that axis.
 *
 * The fine re-match only sees a window of +-half correlation_search_space_dimension, so along a corridor its
 * variance saturates near that window whatever the real ambiguity; the wide coarse search measured it. Heading
 * terms are the fine ones. Not in slam_toolbox, which uses the fine covariance alone.
 */
Eigen::Matrix3d loopEdgeCovariance(const Eigen::Matrix3d & fine, const Eigen::Matrix3d & coarse);

/**
 * @brief Speed ranges [lo, hi] (m/s) at which cfg's keyframe gate spaces keyframes at most `spacing` apart.
 *
 * Steady speed on a straight path; turns and the scan period are ignored (the scan period adds up to one scan's
 * travel to every node-level step). kSlamToolbox: max(sqrt(0.8) x minimum_travel_distance, speed x
 * minimum_time_interval). kTwoStage: the same at or above minimum_travel_distance / minimum_time_interval, and twice
 * the node-level step below it (1.79-2 x minimum_travel_distance), so slow driving may fall outside the ranges.
 * At most two ranges, in increasing order; hi is infinity when minimum_time_interval is 0. Empty if no speed fits.
 */
std::vector<std::pair<double, double>> keyframeSpacingSpeedRanges(const GraphConfig & cfg, double spacing);

/**
 * @brief Running keyframe spacing and the speed it was driven at, for the plugin's loop-chain spacing WARN.
 *
 * Both are running means (weight 0.1 per keyframe). Only the time the vehicle moved faster than 0.05 m/s
 * counts for the speed; a stop between two keyframes would otherwise pull it down.
 */
class KeyframeSpacingMeter
{
public:
  /// Odometry of every scan, in time order, keyframe or not.
  void addScan(double time, const gtsam::Pose2 & odom);
  /// The scan added last became a keyframe. True from the second keyframe on (a spacing is known).
  bool keyframe();

  /// Mean keyframe spacing (m); negative before the second keyframe.
  double spacing() const
  {
    return spacing_;
  }

  /// Mean spacing over mean moving time between keyframes (m/s); 0 before any movement.
  double speed() const
  {
    return interval_ > 0.0 ? spacing_ / interval_ : 0.0;
  }

  void reset();

private:
  static constexpr double kStandstillSpeed = 0.05;  // m/s

  std::optional<gtsam::Pose2> last_odom_;
  std::optional<gtsam::Pose2> keyframe_odom_;
  double last_time_ = 0.0;
  double moving_ = 0.0;  // time moving since the previous keyframe (s)
  double spacing_ = -1.0;
  double interval_ = -1.0;
};

}  // namespace eidos::scan2d
