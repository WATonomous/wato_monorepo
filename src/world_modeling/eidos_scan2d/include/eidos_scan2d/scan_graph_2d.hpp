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
#include <gtsam/geometry/Pose3.h>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <Eigen/Core>
#include <memory>
#include <optional>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

#include "eidos_scan2d/scan_matcher_2d.hpp"

namespace eidos::scan2d
{

/// Which scans become keyframes (see docs/scan2d_factor.md, step 1).
enum class KeyframeGate
{
  kSlamToolbox,  ///< every scan that passes the travel and time gate
  kTwoStage  ///< ... that has also moved minimum_travel_distance or minimum_travel_heading since the last keyframe
};

/// Matcher and mapper settings. Defaults are the plugin's parameter defaults (variances already squared).
struct GraphConfig
{
  double minimum_time_interval = 0.5;  ///< s
  double minimum_travel_distance = 0.5;  ///< m
  double minimum_travel_heading = 0.5;  ///< rad; two_stage gate only
  KeyframeGate keyframe_gate = KeyframeGate::kSlamToolbox;
  int scan_buffer_size = 10;
  double scan_buffer_maximum_scan_distance = 10.0;  ///< m
  double link_match_minimum_response_fine = 0.1;
  /// Below this sequential response the keyframe keeps the odometry prediction; 0 disables.
  double sequential_match_minimum_response = 0.3;
  /// Scans with fewer points keep the prediction and get no near-chain or loop link.
  int sequential_match_minimum_points = 20;
  /// A sequential match on the window border is searched again around it below this response.
  double sequential_research_maximum_response = 0.9;
  double link_scan_maximum_distance = 1.5;  ///< m
  bool do_loop_closing = true;
  double loop_search_maximum_distance = 3.0;  ///< m
  int loop_match_minimum_chain_size = 10;
  double loop_match_maximum_variance_coarse = 9.0;  ///< m^2 (the plugin parameter is its square root)
  double loop_match_minimum_response_coarse = 0.35;
  double loop_match_minimum_response_fine = 0.45;
  bool use_scan_barycenter = true;  ///< measure distances between scan barycentres instead of sensor positions
  bool loop_by_sensor_position = false;  ///< loop closure measures between sensor positions
  bool loop_match_anti_aliasing = false;  ///< coarse loop match on a max-pooled grid, with the fine pass
  bool loop_edge_coarse_covariance = false;  ///< widen the loop edge covariance to the coarse match's spread
  MatcherConfig sequential;
  MatcherConfig loop = defaultLoopMatcher();

  static MatcherConfig defaultLoopMatcher()
  {
    MatcherConfig m;
    m.search_space_dimension = 8.0;
    m.search_space_resolution = 0.05;
    m.smear_deviation = 0.03;
    return m;
  }
};

/// Set the three variance settings from the plugin's parameters, which are given as square roots.
void setSlamToolboxVariances(GraphConfig & cfg, double distance_penalty, double angle_penalty, double loop_coarse);

/// Throws std::invalid_argument if a matcher or the mapper cannot run with these settings.
void validateGraphConfig(const GraphConfig & cfg);

/**
 * @brief Steady speeds (m/s) at which keyframes are at most `max_spacing` apart, as [low, high] ranges.
 *
 * High is infinite when no time gate limits the spacing.
 */
std::vector<std::pair<double, double>> keyframeSpacingSpeedRanges(const GraphConfig & cfg, double max_spacing);

/**
 * @brief Covariance of a loop edge widened by the ambiguity of the coarse loop match.
 *
 * Along each principal axis of the coarse position covariance, the fine position variance is raised to the coarse
 * one if that is larger. The heading row and column stay those of `fine`.
 */
Eigen::Matrix3d loopEdgeCovariance(const Eigen::Matrix3d & fine, const Eigen::Matrix3d & coarse);

/**
 * @brief Longest reading used, and the range the matcher grids are sized for.
 *
 * `max_laser_range`, or `range_max` if that is not positive or shorter, clipped into [range_min, range_max].
 */
double rangeThreshold(double max_laser_range, double range_min, double range_max);

/// Smallest variance (m^2, rad^2) along any direction of an edge covariance handed to the solver.
constexpr double kMinimumEdgeVariance = 1e-8;

/**
 * @brief An edge covariance the solver can invert: symmetric, with every eigenvalue at least `minimum_variance`.
 *
 * A covariance with a non-finite entry carries no information and becomes kMaximumVariance on every axis.
 */
Eigen::Matrix3d conditionedCovariance(
  const Eigen::Matrix3d & covariance, double minimum_variance = kMinimumEdgeVariance);

/**
 * @brief LaserScan readings to points in the planar sensor frame, in counter-clockwise order.
 *
 * A reading is used when it is finite, positive and within [range_min, range_max]. Each point is placed in the base
 * frame with `base_T_laser`, projected on the ground plane and expressed in the frame `base_to_sensor`. Readings of a
 * laser that sweeps clockwise in the base frame (upside down, or a negative increment) are reversed.
 * @param used If set, gets the reading index of every point.
 */
Points2 scanToPoints(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max,
  const gtsam::Pose3 & base_T_laser,
  const gtsam::Pose2 & base_to_sensor,
  std::vector<std::size_t> * used = nullptr);

/// One scan of the graph.
struct Scan
{
  double time = 0.0;  ///< s
  /// Message stamp in integer nanoseconds, which the keyframe gate compares. Unset: taken from `time`, which near
  /// today's epoch resolves only about 240 ns.
  std::optional<std::int64_t> stamp_ns;
  gtsam::Pose2 odom_pose;  ///< robot pose in the odometry frame
  Points2 points;  ///< in the sensor frame
  gtsam::Pose2 pose;  ///< corrected robot pose in the map; set by ScanGraph2D::process()
  int id = -1;  ///< index in ScanGraph2D::scans() once accepted
};

/// A relative-pose constraint between two keyframes.
struct Edge
{
  enum class Type
  {
    kSequential,  ///< to the previous keyframe
    kRunningBuffer,  ///< to the closest keyframe of the running buffer
    kNearChain,  ///< to a nearby earlier pass reachable through the graph
    kLoop  ///< loop closure
  };

  int from = -1;
  int to = -1;
  Type type = Type::kSequential;
  gtsam::Pose2 measurement;  ///< robot pose of `to` seen from the robot pose of `from`
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Identity();  ///< (x, y, theta) in the frame of `from`
  double response = 0.0;  ///< response of the match behind the edge
};

/// One loop-closure candidate chain that was matched.
struct LoopAttempt
{
  enum class Outcome
  {
    kCoarseRejected,
    kFineRejected,
    kUnlinked,  ///< accepted, but no chain keyframe close enough for an edge: the pose was restored
    kLinked
  };

  int chain_front = -1;
  int chain_back = -1;
  double coarse_response = 0.0;
  Eigen::Matrix3d coarse_covariance = Eigen::Matrix3d::Zero();  ///< map axes
  double fine_response = 0.0;
  Eigen::Matrix3d fine_covariance = Eigen::Matrix3d::Zero();  ///< map axes; zero if the fine match did not run
  Outcome outcome = Outcome::kCoarseRejected;
};

/// What process() did with an accepted scan.
struct ProcessResult
{
  int id = -1;
  std::vector<Edge> edges;  ///< all end at `id`
  int loop_closures = 0;
  int near_chain_links = 0;
  int unlinked_loop_matches = 0;
  bool sequential_fallback = false;  ///< kept the prediction (too few points or a too weak match)
  bool sequential_research = false;  ///< matched a second time around a window-border optimum
  double response = 0.0;  ///< of the sequential match
  std::vector<LoopAttempt> loop_attempts;
};

/**
 * @brief Mean keyframe spacing and driving speed, for the plugin's loop-chain WARN.
 *
 * Fed with the odometry of every scan. The speed counts only time spent moving.
 */
class KeyframeSpacingMeter
{
public:
  void addScan(double t, const gtsam::Pose2 & odom);
  /// A keyframe was made at the last scan. @return True if this gave a new spacing (not for the first keyframe).
  bool keyframe();
  /// Mean distance driven between the recent keyframes (m); negative until known.
  double spacing() const;
  /// Mean speed over the recent keyframe intervals while moving (m/s); 0 until known.
  double speed() const;
  void reset();

private:
  static constexpr std::size_t kWindow = 10;  // keyframe intervals averaged
  static constexpr double kStillSpeed = 0.02;  // m/s; slower steps count as standing

  std::optional<std::pair<double, gtsam::Pose2>> last_;
  bool have_keyframe_ = false;
  double distance_ = 0.0;  // since the last keyframe
  double moving_time_ = 0.0;
  std::deque<std::pair<double, double>> intervals_;  // (distance, moving time)
};

/**
 * @brief Keyframe gate, sequential matching, linking and loop closure of the 2D scan SLAM front end.
 *
 * Every accepted scan becomes a keyframe with edges to earlier ones; the caller solves the graph and feeds the
 * optimised poses back with applyPoses(). Single-threaded.
 */
class ScanGraph2D
{
public:
  /// @throws std::invalid_argument for an invalid configuration.
  ScanGraph2D(const GraphConfig & cfg, const gtsam::Pose2 & base_to_sensor);

  /**
   * @brief Gate, match and link one scan.
   * @param scan Its time, odom_pose and points must be set; pose and id are set here if it is accepted.
   * @param initial_pose Robot pose in the map of the first keyframe.
   * @return std::nullopt if the scan does not become a keyframe.
   */
  std::optional<ProcessResult> process(const std::shared_ptr<Scan> & scan, const gtsam::Pose2 & initial_pose);

  /// Map pose for odometry `odom`: the last keyframe's pose plus the odometry motion since. None before a keyframe.
  std::optional<gtsam::Pose2> predict(const gtsam::Pose2 & odom) const;

  /// Replace keyframe poses (robot, map) by optimised ones; unknown ids are ignored.
  void applyPoses(const std::unordered_map<int, gtsam::Pose2> & poses);

  const std::vector<std::shared_ptr<Scan>> & scans() const
  {
    return scans_;
  }

  const GraphConfig & config() const
  {
    return cfg_;
  }

private:
  using ScanPtr = std::shared_ptr<Scan>;

  struct Fusion
  {
    std::vector<gtsam::Pose2> poses;  ///< sensor poses
    std::vector<Eigen::Matrix3d> covariances;
  };

  bool passesGate(const Scan & scan);
  gtsam::Pose2 sensorPose(const Scan & scan) const;
  gtsam::Pose2 robotPose(const gtsam::Pose2 & sensor) const;
  /// Barycentre of the scan's points in the map, or the sensor position if not used (or no points).
  Eigen::Vector2d referencePosition(const Scan & scan, bool by_sensor) const;
  std::vector<BaseScan> baseScans(const std::vector<ScanPtr> & scans) const;

  /// Sequential match against the running buffer; sets the scan's pose. @return Its covariance.
  Eigen::Matrix3d matchSequential(Scan & scan, ProcessResult & result);
  /// Edge from -> to with `to` at sensor pose `mu`. @return False if that edge exists already.
  bool addEdge(
    const Scan & from,
    const Scan & to,
    const gtsam::Pose2 & mu,
    const Eigen::Matrix3d & cov,
    Edge::Type type,
    double response,
    ProcessResult & result);
  /// Edge to the scan of `candidates` closest to `scan`, if within link_scan_maximum_distance.
  bool linkClosest(
    const std::vector<ScanPtr> & candidates,
    const Scan & scan,
    const gtsam::Pose2 & mu,
    const Eigen::Matrix3d & cov,
    Edge::Type type,
    double response,
    bool by_sensor,
    ProcessResult & result);
  /// Scans reachable from `scan` through edges whose reference positions stay within `radius`.
  std::vector<ScanPtr> nearLinkedScans(const Scan & scan, double radius, bool by_sensor) const;
  std::vector<std::vector<ScanPtr>> nearChains(const Scan & scan) const;
  void linkNearChains(Scan & scan, Fusion & fusion, ProcessResult & result);
  /// Next loop-closure candidate chain from `cursor` on; empty if none.
  std::vector<ScanPtr> nextLoopCandidate(const Scan & scan, std::size_t & cursor) const;
  void closeLoops(Scan & scan, ProcessResult & result);
  void addToRunningBuffer(const ScanPtr & scan);

  GraphConfig cfg_;
  gtsam::Pose2 base_to_sensor_;
  ScanMatcher2D sequential_;
  ScanMatcher2D loop_;

  std::vector<ScanPtr> scans_;
  std::deque<ScanPtr> buffer_;  ///< running buffer, oldest first
  std::vector<std::vector<int>> neighbours_;  ///< per scan id, the other end of each edge, oldest edge first
  std::set<std::pair<int, int>> edge_set_;  ///< (from, to) of every edge
  std::vector<Eigen::Vector2d> mean_point_;  ///< per scan id: mean of its points in the sensor frame

  // Gate state
  bool gate_first_ = true;
  std::int64_t gate_stamp_ns_ = 0;
  gtsam::Pose2 gate_pose_;  ///< odometry pose of the last scan that passed the travel and time gate
};

}  // namespace eidos::scan2d
