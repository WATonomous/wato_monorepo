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

#include <gtsam/inference/Key.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <functional>
#include <iterator>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/registration/registration_helper.hpp>

/// Pure helpers of EuclideanDistanceLoopClosureFactor (no ROS, no MapManager).
namespace eidos::loop_closure
{

/// One keyframe of the current tracking session, in creation order.
struct KeyframeEntry
{
  gtsam::Key key = 0;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();  ///< optimised position
  double yaw = 0.0;  ///< optimised heading about the vertical (rad, any branch)
  double time = 0.0;  ///< sensor time of the keyframe (s)
  double path = 0.0;  ///< distance travelled since the first entry (m), see accumulatePath()
  double heading = 0.0;  ///< yaw unwrapped along the entries (rad), see accumulatePath()
};

/// Fill KeyframeEntry::path with the cumulative distance between consecutive entries and
/// KeyframeEntry::heading with the yaw unwrapped along them (each step taken as the shortest turn).
inline void accumulatePath(std::vector<KeyframeEntry> & entries)
{
  double path = 0.0;
  double heading = entries.empty() ? 0.0 : entries.front().yaw;
  for (size_t i = 0; i < entries.size(); ++i) {
    if (i > 0) {
      path += (entries[i].position - entries[i - 1].position).norm();
      heading += std::remainder(entries[i].yaw - entries[i - 1].yaw, 2.0 * M_PI);
    }
    entries[i].path = path;
    entries[i].heading = heading;
  }
}

/// Gates of the loop-closure candidate search.
struct CandidateGates
{
  double search_radius = 15.0;  ///< max Euclidean distance source-candidate (m)
  double search_time_diff = 30.0;  ///< min |t_source - t_candidate| (s)
  double search_path_diff = 30.0;  ///< min |path_source - path_candidate| (m)
  double min_heading_span_deg = 90.0;  ///< min range of headings between candidate and source (deg); 0 = off
};

/// Why keyframes were not taken as the candidate, in the gate order of selectCandidate().
struct CandidateStats
{
  size_t in_radius = 0;  ///< keyframes within search_radius
  size_t time_ok = 0;  ///< ... and outside search_time_diff
  size_t path_ok = 0;  ///< ... and outside search_path_diff
  size_t heading_rejected = 0;  ///< ... but with a heading span below min_heading_span_deg
  double max_rejected_span_deg = 0.0;  ///< largest heading span among those (deg)
};

/**
 * @brief Nearest keyframe to entries[source] that passes the candidate gates.
 *
 * The heading gate: to come back to a place after travelling search_path_diff or more, a vehicle
 * that drives forward has to turn. If its headings stayed within an arc of width w, the
 * displacement is at least path x cos(w / 2), so a return to within search_radius after
 * 2 x search_radius of travel needs w >= 120 deg (180 deg for long loops). A "return" whose
 * headings span less than min_heading_span_deg is the odometry sliding back along a corridor while
 * the vehicle drove straight on, and GICP would confirm it because the corridor looks the same.
 * Platforms that come back by reversing or moving sideways set it to 0.
 * @param stats Optional: counts per gate (for the log).
 * @return Index into entries, or -1 if no keyframe qualifies. Ties go to the lower index.
 */
inline int selectCandidate(
  const std::vector<KeyframeEntry> & entries,
  size_t source,
  const CandidateGates & gates,
  CandidateStats * stats = nullptr)
{
  if (source >= entries.size()) return -1;
  const KeyframeEntry & src = entries[source];
  const size_t n = entries.size();

  // Heading range over the entries between each index and the source (both included).
  const bool heading_gate = gates.min_heading_span_deg > 0.0;
  std::vector<double> lo, hi;
  if (heading_gate) {
    lo.assign(n, src.heading);
    hi.assign(n, src.heading);
    for (size_t i = source; i-- > 0;) {
      lo[i] = std::min(lo[i + 1], entries[i].heading);
      hi[i] = std::max(hi[i + 1], entries[i].heading);
    }
    for (size_t i = source + 1; i < n; ++i) {
      lo[i] = std::min(lo[i - 1], entries[i].heading);
      hi[i] = std::max(hi[i - 1], entries[i].heading);
    }
  }
  const double min_span = gates.min_heading_span_deg * M_PI / 180.0;

  int best = -1;
  double best_dist = std::numeric_limits<double>::max();
  for (size_t i = 0; i < n; ++i) {
    if (i == source) continue;
    const double dist = (entries[i].position - src.position).norm();
    if (dist > gates.search_radius) continue;
    if (stats) ++stats->in_radius;
    if (std::abs(src.time - entries[i].time) < gates.search_time_diff) continue;
    if (stats) ++stats->time_ok;
    if (std::abs(src.path - entries[i].path) < gates.search_path_diff) continue;
    if (stats) ++stats->path_ok;
    if (heading_gate && hi[i] - lo[i] < min_span) {
      if (stats) {
        ++stats->heading_rejected;
        stats->max_rejected_span_deg = std::max(stats->max_rejected_span_deg, (hi[i] - lo[i]) * 180.0 / M_PI);
      }
      continue;
    }
    if (dist < best_dist) {
      best_dist = dist;
      best = static_cast<int>(i);
    }
  }
  return best;
}

/**
 * @brief Rate limit of accepted loop closures along the travelled path.
 *
 * Consecutive keyframes of a revisit see almost the same scene and are matched against almost the
 * same candidate submap, so their closures are strongly correlated; adding one per keyframe
 * over-counts the lap-to-lap information and lets a consistent misalignment pile up. A source
 * closer than min_spacing (path) to the source of the last accepted closure is not registered.
 */
class ClosureSpacing
{
public:
  explicit ClosureSpacing(double min_spacing = 0.0)
  : min_spacing_(min_spacing)
  {}

  /// Whether a source at travelled path `path` may be registered. Always true if min_spacing <= 0.
  bool allows(double path) const
  {
    return min_spacing_ <= 0.0 || !last_ || std::abs(path - *last_) >= min_spacing_;
  }

  /// Record an accepted closure whose source is at `path`.
  void accept(double path)
  {
    last_ = path;
  }

  void reset()
  {
    last_.reset();
  }

private:
  double min_spacing_;
  std::optional<double> last_;
};

/**
 * @brief Correlation of two closures' errors, estimated from the keyframes their targets share.
 *
 * If every target keyframe adds an independent error to a registration, the errors of two
 * closures correlate as |A n B| / sqrt(|A| |B|). The source scans of nearby keyframes overlap as
 * well, so this is a lower estimate.
 */
inline double targetCorrelation(std::vector<gtsam::Key> a, std::vector<gtsam::Key> b)
{
  std::sort(a.begin(), a.end());
  a.erase(std::unique(a.begin(), a.end()), a.end());
  std::sort(b.begin(), b.end());
  b.erase(std::unique(b.begin(), b.end()), b.end());
  if (a.empty() || b.empty()) return 0.0;
  std::vector<gtsam::Key> common;
  std::set_intersection(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(common));
  return static_cast<double>(common.size()) / std::sqrt(static_cast<double>(a.size()) * b.size());
}

/**
 * @brief Variance factor of a closure whose error correlates rho with the previous accepted one.
 *
 * (1 + rho) / (1 - rho): n samples of an AR(1) sequence carry the information of
 * n (1 - rho) / (1 + rho) independent ones, so each closure of a correlated run counts for that
 * share. rho is clamped to [0, 0.9], which limits the factor to 19.
 */
inline double correlatedVarianceScale(double rho)
{
  rho = std::clamp(rho, 0.0, 0.9);
  return (1.0 + rho) / (1.0 - rho);
}

/**
 * @brief Correlation of each accepted closure with the one accepted before it (worker side, FIFO order).
 *
 * Only closures of the same pass correlate: two passes over the same target (a crossing, a later
 * lap) register independent source scans with independent drift, so a closure whose source is more
 * than max_path_gap (travelled path) from the previous accepted one starts a new chain (rho = 0).
 */
class ClosureCorrelation
{
public:
  explicit ClosureCorrelation(double max_path_gap = std::numeric_limits<double>::infinity())
  : max_path_gap_(max_path_gap)
  {}

  /// targetCorrelation() of an accepted closure's target with the previous one's if their sources
  /// are within max_path_gap, else 0; remembers `keys` and `path`.
  double accept(const std::vector<gtsam::Key> & keys, double path)
  {
    const bool same_pass = last_path_ && std::abs(path - *last_path_) <= max_path_gap_;
    const double rho = same_pass ? targetCorrelation(last_, keys) : 0.0;
    last_ = keys;
    last_path_ = path;
    return rho;
  }

  void reset()
  {
    last_.clear();
    last_path_.reset();
  }

private:
  double max_path_gap_;
  std::vector<gtsam::Key> last_;
  std::optional<double> last_path_;
};

/// Gates of the candidate submap (target of the registration).
struct TargetGates
{
  double submap_radius = 25.0;  ///< max distance of a member from the candidate (m)
  int max_states = 25;  ///< max number of members (search_num)
  double search_time_diff = 30.0;  ///< min |t_source - t_member| (s)
  double search_path_diff = 30.0;  ///< min |path_source - path_member| (m)
};

/**
 * @brief Members of the candidate submap: a contiguous run of the trajectory around the candidate.
 *
 * Walks outward from the candidate in creation order, alternating forward and backward, and ends
 * a direction at the first keyframe that is further than submap_radius from the candidate, or
 * within search_time_diff or search_path_diff of the source, or is the source. A walk over the
 * graph's edges could cross an earlier loop closure into the source's own lap; the target would then
 * contain keyframes placed by the drifted estimate that the closure is meant to correct.
 * @return Indices into entries, candidate first; empty if the candidate itself fails the gates.
 */
inline std::vector<size_t> collectTarget(
  const std::vector<KeyframeEntry> & entries, size_t source, size_t candidate, const TargetGates & gates)
{
  std::vector<size_t> members;
  if (source >= entries.size() || candidate >= entries.size() || gates.max_states <= 0) return members;
  const KeyframeEntry & src = entries[source];
  const Eigen::Vector3d & center = entries[candidate].position;
  auto usable = [&](size_t i) {
    const KeyframeEntry & e = entries[i];
    return i != source && (e.position - center).norm() <= gates.submap_radius &&
           std::abs(e.time - src.time) >= gates.search_time_diff &&
           std::abs(e.path - src.path) >= gates.search_path_diff;
  };
  if (!usable(candidate)) return members;
  members.push_back(candidate);
  const size_t max_states = static_cast<size_t>(gates.max_states);
  bool forward = true, backward = true;
  for (size_t step = 1; (forward || backward) && members.size() < max_states; ++step) {
    if (forward) {
      const size_t i = candidate + step;
      if (i < entries.size() && usable(i)) {
        members.push_back(i);
      } else {
        forward = false;
      }
    }
    if (backward && members.size() < max_states) {
      if (step <= candidate && usable(candidate - step)) {
        members.push_back(candidate - step);
      } else {
        backward = false;
      }
    }
  }
  return members;
}

/// Correspondences of the source scan at the registered pose.
struct AlignmentFitness
{
  size_t source_size = 0;
  size_t loose_matches = 0;  ///< target neighbour within the GICP correspondence distance
  size_t tight_matches = 0;  ///< target neighbour within the verification distance
  double tight_rms = 0.0;  ///< RMS distance of the tight matches (m)
};

/**
 * @brief Re-associate every source point with its nearest target point at T_target_source.
 *
 * small_gicp's num_inliers is counted at the last linearisation point, not at the returned pose,
 * and with the wide GICP correspondence distance; this evaluates the returned pose itself.
 */
inline AlignmentFitness evaluateFitness(
  const small_gicp::PointCloud & source,
  const small_gicp::KdTree<small_gicp::PointCloud> & target_tree,
  const Eigen::Isometry3d & T_target_source,
  double loose_distance,
  double tight_distance)
{
  AlignmentFitness fitness;
  fitness.source_size = source.size();
  const double loose_sq = loose_distance * loose_distance;
  const double tight_sq = tight_distance * tight_distance;
  double sum_sq = 0.0;
  for (size_t i = 0; i < source.size(); ++i) {
    const Eigen::Vector4d p = T_target_source * source.point(i);
    size_t index = 0;
    double sq_dist = 0.0;
    if (small_gicp::traits::nearest_neighbor_search(target_tree, p, &index, &sq_dist) == 0) continue;
    if (sq_dist <= loose_sq) ++fitness.loose_matches;
    if (sq_dist <= tight_sq) {
      ++fitness.tight_matches;
      sum_sq += sq_dist;
    }
  }
  if (fitness.tight_matches > 0) fitness.tight_rms = std::sqrt(sum_sq / static_cast<double>(fitness.tight_matches));
  return fitness;
}

/**
 * @brief Information that one point adds across its surface (or line) with small_gicp's point
 *        covariances: 1e-3 in the source and in the target point, 1 / (2 x 1e-3).
 */
constexpr double kFacingPointInformation = 500.0;

/**
 * @brief Translational GICP information, marginalised over the rotation.
 *
 * H is small_gicp's GICP Hessian in [rot, trans] order (right perturbation of T_target_source, so
 * in the source frame); its translational block is reduced by the Schur complement of the rotation
 * block, so a translation the rotation can absorb does not count.
 */
inline Eigen::Matrix3d translationInformation(const Eigen::Matrix<double, 6, 6> & H)
{
  const Eigen::Matrix3d H_rr = H.topLeftCorner<3, 3>();
  const Eigen::Matrix3d H_rt = H.topRightCorner<3, 3>();
  const Eigen::Matrix3d H_tt = H.bottomRightCorner<3, 3>();
  const double eps = 1e-9 * (H_rr.trace() + 1.0);
  Eigen::Matrix3d schur = H_tt - H_rt.transpose() * (H_rr + eps * Eigen::Matrix3d::Identity()).ldlt().solve(H_rt);
  return 0.5 * (schur + schur.transpose());
}

/// Smallest eigenvalue of translationInformation().
inline double weakestTranslationEigenvalue(const Eigen::Matrix<double, 6, 6> & H)
{
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(translationInformation(H), Eigen::EigenvaluesOnly);
  return std::max(0.0, es.eigenvalues()(0));
}

/**
 * @brief Information of the weakest translation direction, per inlier.
 *
 * weakestTranslationEigenvalue() divided by the inlier count. With small_gicp's normalised
 * covariances (1e-3 across a surface or line, 1.0 along it) each point adds about
 * 0.5 + 500 * cos^2(angle between its surface normal and the direction), so the value is roughly
 * 0.5 + 500 * (share of points whose surface faces that direction). A featureless corridor gives
 * about 0.5 along its axis.
 */
inline double weakestTranslationInformation(const Eigen::Matrix<double, 6, 6> & H, size_t num_inliers)
{
  if (num_inliers == 0) return 0.0;
  return weakestTranslationEigenvalue(H) / static_cast<double>(num_inliers);
}

/**
 * @brief Information of the weakest translation direction in fully facing points.
 *
 * weakestTranslationEigenvalue() / kFacingPointInformation: how many points whose surface faces
 * the weakest direction head-on would give the same information. Unlike the per-inlier value it
 * does not shrink the requirement on sparse scans, where one stray point facing a corridor's axis
 * (a door edge, a leg) lifts the per-inlier value above any useful threshold.
 */
inline double constrainingPoints(const Eigen::Matrix<double, 6, 6> & H)
{
  return weakestTranslationEigenvalue(H) / kFacingPointInformation;
}

/// Quality measures of one registration, all at the registered pose.
struct AcceptanceMetrics
{
  double inlier_ratio = 0.0;  ///< loose matches / source points
  size_t tight_matches = 0;
  double overlap = 0.0;  ///< tight matches / source points
  double rms = 0.0;  ///< RMS distance of the tight matches (m)
  double information = 0.0;  ///< weakestTranslationInformation()
  double constraining_points = 0.0;  ///< constrainingPoints()
  double correction_m = 0.0;  ///< translation between initial guess and result (m)
  double correction_deg = 0.0;  ///< rotation between initial guess and result (deg)
};

/// Acceptance thresholds; a value <= 0 disables min_information, min_constraining_points and the
/// correction caps.
struct AcceptanceGates
{
  double min_inlier_ratio = 0.3;
  size_t min_inliers = 50;
  double min_overlap_ratio = 0.25;
  double max_rms = 0.4;
  double min_information = 2.0;
  double min_constraining_points = 10.0;
  double max_correction_m = 0.0;
  double max_correction_deg = 0.0;
};

/// @return nullptr if the registration passes every gate, else the name of the first failed gate.
inline const char * rejectReason(const AcceptanceMetrics & m, const AcceptanceGates & g)
{
  if (m.inlier_ratio < g.min_inlier_ratio) return "inlier_ratio";
  if (m.tight_matches < g.min_inliers) return "min_inliers";
  if (m.overlap < g.min_overlap_ratio) return "overlap";
  if (m.rms > g.max_rms) return "rms";
  if (g.min_information > 0.0 && m.information < g.min_information) return "degenerate";
  if (g.min_constraining_points > 0.0 && m.constraining_points < g.min_constraining_points) {
    return "constraining_points";
  }
  if (g.max_correction_m > 0.0 && m.correction_m > g.max_correction_m) return "correction";
  if (g.max_correction_deg > 0.0 && m.correction_deg > g.max_correction_deg) return "correction";
  return nullptr;
}

// ---------------------------------------------------------------------------
// Scan-pair verification (flat 2D-scan clouds)
//
// Against a submap of many keyframes, almost every source point finds a neighbour anywhere along a
// corridor, so GICP confirms a guess that is metres off. One scan overlaps one other scan tightly only
// when both were taken from nearly the same pose. So the source is registered against every target
// keyframe alone, from the odometry guess and from "the source is at this keyframe". The closure goes
// to the keyframe with the highest tight overlap, unless a keyframe far from it matches about as well.
// ---------------------------------------------------------------------------

/// Settings of one scan-pair registration.
struct ScanPairSettings
{
  double max_correspondence_distance = 0.5;  ///< GICP correspondence distance (m)
  int max_iterations = 100;
  double max_distance = 1.5;  ///< keep a result only if the source is this close to the keyframe (m, horizontal)
  double overlap_distance = 0.1;  ///< neighbour distance of scan_overlap (m)
  double start_offset = 0.5;  ///< "here" starts at -offset / 0 / +offset along the keyframe's x axis (m)
  double start_yaw_deg = 10.0;  ///< "here" starts at the guessed yaw -step / 0 / +step (deg)
};

/**
 * @brief Start poses of a scan-pair registration, in the target keyframe's body frame.
 *
 * The odometry guess first, then "the source is at this keyframe": x = -offset / 0 / +offset along
 * the keyframe's heading, y = 0, the guess's height, its rotation turned about z by
 * -yaw_step / 0 / +yaw_step. A step <= 0 collapses its three values into one.
 */
inline std::vector<Eigen::Isometry3d> scanPairStarts(
  const Eigen::Isometry3d & guess, double offset, double yaw_step_deg)
{
  std::vector<Eigen::Isometry3d> starts{guess};
  const std::vector<double> xs = offset > 0.0 ? std::vector<double>{-offset, 0.0, offset} : std::vector<double>{0.0};
  const double a = yaw_step_deg * M_PI / 180.0;
  const std::vector<double> yaws = a > 0.0 ? std::vector<double>{-a, 0.0, a} : std::vector<double>{0.0};
  for (double x : xs) {
    for (double yaw : yaws) {
      Eigen::Isometry3d start = Eigen::Isometry3d::Identity();
      start.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * guess.linear();
      start.translation() = Eigen::Vector3d(x, 0.0, guess.translation().z());
      starts.push_back(start);
    }
  }
  return starts;
}

/// The best registration of the source against one target keyframe.
struct ScanPairMatch
{
  bool valid = false;  ///< some start converged with the source within max_distance of the keyframe
  double scan_overlap = 0.0;  ///< source points with a keyframe point within overlap_distance / source points
  int start = -1;  ///< the start it came from: 0 = odometry guess, >= 1 = a "here" start
  size_t converged = 0;  ///< starts that converged (within max_distance or not)
  small_gicp::RegistrationResult result;  ///< GICP result of that start (T_target_source, H)
};

/**
 * @brief Register `source` against one keyframe scan from every scanPairStarts(guess) start.
 *
 * Keeps converged results that put the source within max_distance (horizontal) of the keyframe and
 * returns the one with the highest scan_overlap (the first wins ties). Single-threaded, so the
 * caller may run keyframes in parallel. Both clouds are preprocessed (covariances, target tree).
 */
inline ScanPairMatch matchScanPair(
  const small_gicp::PointCloud & target,
  const small_gicp::KdTree<small_gicp::PointCloud> & target_tree,
  const small_gicp::PointCloud & source,
  const Eigen::Isometry3d & guess,
  const ScanPairSettings & settings)
{
  ScanPairMatch best;
  if (source.empty() || target.empty()) return best;
  small_gicp::RegistrationSetting setting;
  setting.type = small_gicp::RegistrationSetting::GICP;
  setting.max_correspondence_distance = settings.max_correspondence_distance;
  setting.max_iterations = settings.max_iterations;
  setting.num_threads = 1;
  const auto starts = scanPairStarts(guess, settings.start_offset, settings.start_yaw_deg);
  for (size_t i = 0; i < starts.size(); ++i) {
    auto result = small_gicp::align(target, source, target_tree, starts[i], setting);
    if (!result.converged) continue;
    ++best.converged;
    if (result.T_target_source.translation().head<2>().norm() > settings.max_distance) continue;
    const AlignmentFitness fit = evaluateFitness(
      source, target_tree, result.T_target_source, settings.overlap_distance, settings.overlap_distance);
    const double overlap = static_cast<double>(fit.tight_matches) / static_cast<double>(fit.source_size);
    if (best.valid && overlap <= best.scan_overlap) continue;
    best.valid = true;
    best.scan_overlap = overlap;
    best.start = static_cast<int>(i);
    best.result = result;
  }
  return best;
}

/// The chosen keyframe of a scan-pair registration and its strongest rival.
struct ScanPairSelection
{
  int best = -1;  ///< index of the valid match with the highest scan_overlap (first wins ties), -1 if none
  int rival = -1;  ///< best valid match of a keyframe >= min_gap places from `best`, -1 if none
  double rival_ratio = 0.0;  ///< rival scan_overlap / best scan_overlap
};

/**
 * @brief Pick the best match and its rival.
 * @param places Position of each match's keyframe along the trajectory (keyframe index).
 */
inline ScanPairSelection selectScanPair(
  const std::vector<ScanPairMatch> & matches, const std::vector<size_t> & places, int min_gap)
{
  ScanPairSelection sel;
  for (size_t i = 0; i < matches.size(); ++i) {
    if (!matches[i].valid) continue;
    if (sel.best < 0 || matches[i].scan_overlap > matches[sel.best].scan_overlap) sel.best = static_cast<int>(i);
  }
  if (sel.best < 0) return sel;
  const size_t at = places[sel.best];
  const size_t gap = static_cast<size_t>(std::max(0, min_gap));
  for (size_t i = 0; i < matches.size(); ++i) {
    if (!matches[i].valid) continue;
    const size_t d = places[i] > at ? places[i] - at : at - places[i];
    if (d < gap) continue;
    if (sel.rival < 0 || matches[i].scan_overlap > matches[sel.rival].scan_overlap) sel.rival = static_cast<int>(i);
  }
  if (sel.rival >= 0 && matches[sel.best].scan_overlap > 0.0) {
    sel.rival_ratio = matches[sel.rival].scan_overlap / matches[sel.best].scan_overlap;
  }
  return sel;
}

/// Gates of a scan-pair closure, after the usual acceptance gates.
struct ScanPairGates
{
  double min_scan_overlap = 0.85;
  double rival_overlap_ratio = 0.9;  ///< ambiguous if a far keyframe reaches this share of the best; <= 0: off
};

/// @return nullptr if the selection passes, else "no_match", "scan_overlap" or "ambiguous".
inline const char * scanPairRejectReason(
  const std::vector<ScanPairMatch> & matches, const ScanPairSelection & sel, const ScanPairGates & g)
{
  if (sel.best < 0) return "no_match";
  if (matches[sel.best].scan_overlap < g.min_scan_overlap) return "scan_overlap";
  if (g.rival_overlap_ratio > 0.0 && sel.rival >= 0 && sel.rival_ratio >= g.rival_overlap_ratio) return "ambiguous";
  return nullptr;
}

/**
 * @brief Translation covariance of a closure, inflated along directions few points constrain.
 *
 * The eigen-directions of translationInformation(H) (source frame) with f facing points
 * (eigenvalue / kFacingPointInformation) get variance x min(max_scale, max(1, reference_points / f)):
 * sigma grows by sqrt(reference_points / f) where the scans constrain the closure weakly (along a
 * corridor) instead of the closure being dropped. Returned in the factor's frame, the target keyframe
 * (directions turned by R_target_source; a translation-only perturbation of T_target_source maps to the
 * BetweenFactor error without rotation coupling). Equals diag(base_variances) when every direction has
 * reference_points or more, or reference_points <= 0.
 * @param base_variances Configured translation variances (x, y, z) in the factor frame.
 * @param scales Optional: the variance factor of each eigen-direction, weakest first.
 */
inline Eigen::Matrix3d directionalTranslationCovariance(
  const Eigen::Matrix<double, 6, 6> & H,
  const Eigen::Matrix3d & R_target_source,
  const Eigen::Vector3d & base_variances,
  double reference_points,
  double max_scale = 100.0,
  Eigen::Vector3d * scales = nullptr)
{
  const Eigen::Matrix3d base = base_variances.asDiagonal();
  Eigen::Matrix3d cov = base;
  if (scales) scales->setOnes();
  if (reference_points <= 0.0) return cov;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(translationInformation(H));
  for (int i = 0; i < 3; ++i) {
    const double facing = std::max(0.0, es.eigenvalues()(i)) / kFacingPointInformation;
    const double scale =
      facing > 0.0 ? std::clamp(reference_points / facing, 1.0, std::max(1.0, max_scale)) : std::max(1.0, max_scale);
    if (scales) (*scales)(i) = scale;
    if (scale <= 1.0) continue;
    const Eigen::Vector3d u = R_target_source * es.eigenvectors().col(i);
    cov += (scale - 1.0) * u.dot(base * u) * u * u.transpose();
  }
  return 0.5 * (cov + cov.transpose());
}

/// A scan-pair closure as remembered for pair confirmation.
struct PairRecord
{
  uint64_t epoch = 0;  ///< session/map generation the indices belong to; records of other epochs never pair
  gtsam::Key source_key = 0;
  gtsam::Key member_key = 0;  ///< target keyframe of the closure
  size_t source_index = 0;  ///< position of the source in the session's keyframe order
  Eigen::Isometry3d T_member_source = Eigen::Isometry3d::Identity();  ///< the registration
};

/// Pose of a keyframe in the graph, from the values of the job being processed.
using PoseLookup = std::function<std::optional<Eigen::Isometry3d>(gtsam::Key)>;

/**
 * @brief Whether two closures agree, with both carried into one graph snapshot.
 *
 * Closure a puts its source at T_w_ma * T_ma_sa; carried with the graph's odometry between the two
 * sources (T_w_sa^-1 T_w_sb) it predicts source b, which closure b puts at T_w_mb * T_mb_sb. They
 * agree if the two differ by at most max_translation (m) and max_rotation_deg.
 * @return nullopt if `graph` lacks one of the four keyframes.
 */
inline std::optional<bool> closuresAgree(
  const PairRecord & a, const PairRecord & b, const PoseLookup & graph, double max_translation, double max_rotation_deg)
{
  const auto w_ma = graph(a.member_key), w_sa = graph(a.source_key);
  const auto w_mb = graph(b.member_key), w_sb = graph(b.source_key);
  if (!w_ma || !w_sa || !w_mb || !w_sb) return std::nullopt;
  const Eigen::Isometry3d predicted = *w_ma * a.T_member_source * (w_sa->inverse() * *w_sb);
  const Eigen::Isometry3d measured = *w_mb * b.T_member_source;
  const Eigen::Isometry3d error = predicted.inverse() * measured;
  const double angle_deg = Eigen::AngleAxisd(Eigen::Matrix3d(error.linear())).angle() * 180.0 / M_PI;
  return error.translation().norm() <= max_translation && angle_deg <= max_rotation_deg;
}

/**
 * @brief Pair confirmation of scan-pair closures (worker side, FIFO order).
 *
 * A closure whose scan_overlap is below confirmed_scan_overlap is not trusted alone: it is held
 * until a closure of a source at most `window` keyframes away agrees with it (closuresAgree()),
 * then both are delivered. A closure above it is delivered at once and also confirms held
 * neighbours that agree with it. A held closure no later source can confirm any more is dropped.
 */
template <typename Payload>
class PairConfirmation
{
public:
  explicit PairConfirmation(size_t window = 3, double max_translation = 0.3, double max_rotation_deg = 3.0)
  : window_(window)
  , max_translation_(max_translation)
  , max_rotation_deg_(max_rotation_deg)
  {}

  /// Result of offer(): what to deliver now, in source order, and what was learned.
  struct Outcome
  {
    std::vector<Payload> deliver;
    std::vector<gtsam::Key>
      partners;  ///< sources of the remembered closures (held or delivered) that agree with this one
    bool held = false;  ///< this closure waits for a neighbour
    size_t expired = 0;  ///< held closures dropped unconfirmed by this call
  };

  /**
   * @brief Offer a closure that passed every other gate.
   * @param alone Deliver without a partner (scan_overlap >= confirmed_scan_overlap).
   * @param graph Graph poses at the dispatch of `record`'s job.
   */
  Outcome offer(const PairRecord & record, Payload payload, bool alone, const PoseLookup & graph)
  {
    Outcome out;
    // Records that cannot pair with this source or any later one.
    while (!recent_.empty() && (recent_.front().record.epoch != record.epoch ||
                                recent_.front().record.source_index + window_ < record.source_index))
    {
      out.expired += recent_.front().payload.has_value();
      recent_.pop_front();
    }
    std::vector<Entry *> agreeing;
    for (auto & e : recent_) {
      if (e.record.source_index == record.source_index) continue;
      const auto agree = closuresAgree(e.record, record, graph, max_translation_, max_rotation_deg_);
      if (agree && *agree) agreeing.push_back(&e);
    }
    if (!alone && agreeing.empty()) {
      out.held = true;
      recent_.push_back({record, std::move(payload)});
      return out;
    }
    for (Entry * e : agreeing) {
      out.partners.push_back(e->record.source_key);
      if (e->payload) {
        out.deliver.push_back(std::move(*e->payload));
        e->payload.reset();
      }
    }
    out.deliver.push_back(std::move(payload));
    recent_.push_back({record, std::nullopt});
    return out;
  }

  /// Number of closures waiting for a partner.
  size_t held() const
  {
    size_t n = 0;
    for (const auto & e : recent_) n += e.payload.has_value();
    return n;
  }

  void reset()
  {
    recent_.clear();
  }

private:
  struct Entry
  {
    PairRecord record;
    std::optional<Payload> payload;  ///< set while held
  };

  size_t window_;
  double max_translation_;
  double max_rotation_deg_;
  std::deque<Entry> recent_;  ///< closures that passed, oldest first
};

}  // namespace eidos::loop_closure
