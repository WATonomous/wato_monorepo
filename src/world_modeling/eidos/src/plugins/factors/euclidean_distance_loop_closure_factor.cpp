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

#include "eidos/plugins/factors/euclidean_distance_loop_closure_factor.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <small_gicp/registration/registration_helper.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/utils/motion_factor_utils.hpp"
#include "eidos/utils/small_gicp_ros.hpp"

namespace eidos
{

namespace
{
/// Jobs waiting for the worker; beyond this the oldest is dropped (logged).
constexpr size_t kMaxQueuedJobs = 16;
/// covariance_model "auto": a source scan flatter than this (RMS from its plane, m) is a 2D scan.
/// A 2D scan is flat to float precision, a 3D sensor is centimetres or more off any plane.
constexpr double kPlanarRmsTolerance = 0.005;
/// loop_closure_cov entries below these are tighter than a GICP closure is accurate (warning only).
constexpr double kMinTranslationVariance = 1e-4;  // (1 cm)^2
constexpr double kMinRotationVariance = 1e-6;  // (0.06 deg)^2
/// Scan-pair: a target keyframe with fewer points after downsampling is not matched.
constexpr size_t kMinScanPairPoints = 10;
/// Scan-pair: largest variance factor of a weakly constrained direction (sigma x 10).
constexpr double kMaxDirectionalVarianceScale = 100.0;

/// Session and map generation in one value (scan-pair cache and pair confirmation).
uint64_t epochOf(uint64_t generation, uint64_t map_generation)
{
  return (generation << 32) ^ map_generation;
}

std::string keyName(gtsam::Key key)
{
  const gtsam::Symbol sym(key);
  return "(" + std::string(1, sym.chr()) + "," + std::to_string(sym.index()) + ")";
}

/// t=(x,y,z) rpy=(r,p,y) of a pose, metres and degrees.
std::string poseText(const gtsam::Pose3 & pose)
{
  const auto t = pose.translation();
  const gtsam::Vector3 rpy = pose.rotation().rpy() * 180.0 / M_PI;  // not auto: an expression of a temporary
  char buf[128];
  std::snprintf(
    buf, sizeof(buf), "t=(%.2f,%.2f,%.2f) rpy=(%.1f,%.1f,%.1f)", t.x(), t.y(), t.z(), rpy(0), rpy(1), rpy(2));
  return buf;
}

gtsam::Pose3 toPose(const Eigen::Isometry3d & T)
{
  return gtsam::Pose3(gtsam::Rot3(T.rotation()), gtsam::Point3(T.translation()));
}

/// Quality of a registration. `correction` is the motion from the initial guess to the result.
loop_closure::AcceptanceMetrics acceptanceMetrics(
  const loop_closure::AlignmentFitness & fitness,
  const small_gicp::RegistrationResult & result,
  const gtsam::Pose3 & correction)
{
  loop_closure::AcceptanceMetrics metrics;
  metrics.inlier_ratio = static_cast<double>(fitness.loose_matches) / fitness.source_size;
  metrics.tight_matches = fitness.tight_matches;
  metrics.overlap = static_cast<double>(fitness.tight_matches) / fitness.source_size;
  metrics.rms = fitness.tight_rms;
  metrics.information = loop_closure::weakestTranslationInformation(result.H, result.num_inliers);
  metrics.constraining_points = loop_closure::constrainingPoints(result.H);
  metrics.correction_m = correction.translation().norm();
  metrics.correction_deg = gtsam::Rot3::Logmap(correction.rotation()).norm() * 180.0 / M_PI;
  return metrics;
}

/// Fit of a registration, for the log.
std::string qualityText(const loop_closure::AlignmentFitness & fitness, const loop_closure::AcceptanceMetrics & metrics)
{
  char buf[192];
  std::snprintf(
    buf,
    sizeof(buf),
    "inliers=%zu/%zu (%.1f%%) overlap=%.1f%% rms=%.3fm info=%.1f/%.0fpts",
    fitness.loose_matches,
    fitness.source_size,
    metrics.inlier_ratio * 100.0,
    metrics.overlap * 100.0,
    metrics.rms,
    metrics.information,
    metrics.constraining_points);
  return buf;
}

/// Motion from the initial guess to the result, for the log.
std::string correctionText(const loop_closure::AcceptanceMetrics & metrics)
{
  char buf[96];
  std::snprintf(
    buf, sizeof(buf), "gicp_correction: d_pos=%.3fm d_rot=%.2f°", metrics.correction_m, metrics.correction_deg);
  return buf;
}
}  // namespace

// ---------------------------------------------------------------------------
// Destructor
// ---------------------------------------------------------------------------
EuclideanDistanceLoopClosureFactor::~EuclideanDistanceLoopClosureFactor()
{
  stopWorker();
}

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------
void EuclideanDistanceLoopClosureFactor::onInitialize()
{
  const std::string prefix = name_;

  // declareParameterOnce: a lifecycle cleanup -> configure re-creates the plugin on the same node.
  search_radius_ = declareParameterOnce(node_, prefix + ".search_radius", search_radius_);
  search_time_diff_ = declareParameterOnce(node_, prefix + ".search_time_diff", search_time_diff_);
  search_path_diff_ = declareParameterOnce(node_, prefix + ".search_path_diff", search_path_diff_);
  if (search_path_diff_ < 0.0) search_path_diff_ = 2.0 * search_radius_;
  min_heading_span_ = declareParameterOnce(node_, prefix + ".min_heading_span", min_heading_span_);
  min_closure_spacing_ = declareParameterOnce(node_, prefix + ".min_closure_spacing", min_closure_spacing_);
  if (min_closure_spacing_ < 0.0) min_closure_spacing_ = search_radius_;
  spacing_ = loop_closure::ClosureSpacing(min_closure_spacing_);
  // A source search_path_diff or more past the last accepted one belongs to a new pass, whose errors are
  // independent of the last one's.
  correlation_ = loop_closure::ClosureCorrelation(search_path_diff_);
  correlated_noise_inflation_ =
    declareParameterOnce(node_, prefix + ".correlated_noise_inflation", correlated_noise_inflation_);
  significant_correction_translation_ =
    declareParameterOnce(node_, prefix + ".significant_correction_translation", significant_correction_translation_);
  significant_correction_rotation_ =
    declareParameterOnce(node_, prefix + ".significant_correction_rotation", significant_correction_rotation_);
  search_num_ = declareParameterOnce(node_, prefix + ".search_num", search_num_);
  min_inlier_ratio_ = declareParameterOnce(node_, prefix + ".min_inlier_ratio", min_inlier_ratio_);
  verify_max_distance_ = declareParameterOnce(node_, prefix + ".verify_max_distance", verify_max_distance_);
  min_overlap_ratio_ = declareParameterOnce(node_, prefix + ".min_overlap_ratio", min_overlap_ratio_);
  max_fitness_rms_ = declareParameterOnce(node_, prefix + ".max_fitness_rms", max_fitness_rms_);
  min_inliers_ = declareParameterOnce(node_, prefix + ".min_inliers", min_inliers_);
  degeneracy_threshold_ = declareParameterOnce(node_, prefix + ".degeneracy_threshold", degeneracy_threshold_);
  min_constraining_points_ = declareParameterOnce(node_, prefix + ".min_constraining_points", min_constraining_points_);
  max_correction_translation_ =
    declareParameterOnce(node_, prefix + ".max_correction_translation", max_correction_translation_);
  max_correction_rotation_ = declareParameterOnce(node_, prefix + ".max_correction_rotation", max_correction_rotation_);
  submap_leaf_size_ = declareParameterOnce(node_, prefix + ".submap_leaf_size", submap_leaf_size_);
  submap_radius_ = declareParameterOnce(node_, prefix + ".submap_radius", submap_radius_);
  max_correspondence_distance_ =
    declareParameterOnce(node_, prefix + ".max_correspondence_distance", max_correspondence_distance_);
  max_iterations_ = declareParameterOnce(node_, prefix + ".max_iterations", max_iterations_);
  num_threads_ = declareParameterOnce(node_, prefix + ".num_threads", num_threads_);
  num_neighbors_ = declareParameterOnce(node_, prefix + ".num_neighbors", num_neighbors_);
  // Throws (configure fails) unless 6 finite values > 0.
  loop_closure_cov_ = declareNoiseParameter(
    node_, prefix + ".loop_closure_cov", loop_closure_cov_, "[x, y, z, roll, pitch, yaw] variances in m^2 and rad^2");
  robust_kernel_ = declareParameterOnce(node_, prefix + ".robust_kernel", robust_kernel_);
  robust_k_ = declareParameterOnce(node_, prefix + ".robust_k", robust_k_);
  deterministic_ = declareParameterOnce(node_, prefix + ".deterministic", deterministic_);
  flush_timeout_ = declareParameterOnce(node_, prefix + ".flush_timeout", flush_timeout_);
  covariance_model_ = declareParameterOnce(node_, prefix + ".covariance_model", covariance_model_);
  scan_pair_verification_ = declareParameterOnce(node_, prefix + ".scan_pair_verification", scan_pair_verification_);
  min_scan_overlap_ = declareParameterOnce(node_, prefix + ".min_scan_overlap", min_scan_overlap_);
  confirmed_scan_overlap_ = declareParameterOnce(node_, prefix + ".confirmed_scan_overlap", confirmed_scan_overlap_);
  pair_window_ = declareParameterOnce(node_, prefix + ".pair_window", pair_window_);
  pair_max_translation_ = declareParameterOnce(node_, prefix + ".pair_max_translation", pair_max_translation_);
  pair_max_rotation_ = declareParameterOnce(node_, prefix + ".pair_max_rotation", pair_max_rotation_);
  scan_pair_max_distance_ = declareParameterOnce(node_, prefix + ".scan_pair_max_distance", scan_pair_max_distance_);
  rival_overlap_ratio_ = declareParameterOnce(node_, prefix + ".rival_overlap_ratio", rival_overlap_ratio_);
  rival_min_keyframe_gap_ = declareParameterOnce(node_, prefix + ".rival_min_keyframe_gap", rival_min_keyframe_gap_);
  scan_pair_start_offset_ = declareParameterOnce(node_, prefix + ".scan_pair_start_offset", scan_pair_start_offset_);
  scan_pair_start_yaw_ = declareParameterOnce(node_, prefix + ".scan_pair_start_yaw", scan_pair_start_yaw_);
  pairs_ = loop_closure::PairConfirmation<LoopConstraint>(
    static_cast<size_t>(std::max(0, pair_window_)), pair_max_translation_, pair_max_rotation_);
  pointcloud_from_ = declareParameterOnce(node_, prefix + ".pointcloud_from", pointcloud_from_);
  gicp_pointcloud_from_ = declareParameterOnce(node_, prefix + ".gicp_pointcloud_from", gicp_pointcloud_from_);

  validateParameters();
  loop_noise_ = makeNoise(1.0);

  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] initialized (pointcloud_from=%s, gicp=%s, robust_kernel=%s k=%.3f, deterministic=%d, "
    "min_heading_span=%.0f, min_closure_spacing=%.1f, correlated_noise_inflation=%d, scan_pair_verification=%s "
    "min_scan_overlap=%.2f confirmed_scan_overlap=%.2f rival=%.2f/%d)",
    name_.c_str(),
    pointcloud_from_.c_str(),
    gicp_pointcloud_from_.c_str(),
    robust_kernel_.c_str(),
    robust_k_,
    deterministic_,
    min_heading_span_,
    min_closure_spacing_,
    correlated_noise_inflation_,
    scan_pair_verification_.c_str(),
    min_scan_overlap_,
    confirmed_scan_overlap_,
    rival_overlap_ratio_,
    rival_min_keyframe_gap_);
}

void EuclideanDistanceLoopClosureFactor::validateParameters()
{
  for (size_t i = 0; i < 6; ++i) {
    const double floor = i < 3 ? kMinTranslationVariance : kMinRotationVariance;
    if (loop_closure_cov_[i] >= floor) continue;
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] loop_closure_cov[%zu] = %g is below %g: tighter than a GICP loop closure is accurate, so right closures "
      "may be weighted down as outliers",
      name_.c_str(),
      i,
      loop_closure_cov_[i],
      floor);
  }
  if (covariance_model_ != "auto" && covariance_model_ != "3d" && covariance_model_ != "planar") {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] unknown covariance_model '%s' (auto|3d|planar); using auto",
      name_.c_str(),
      covariance_model_.c_str());
    covariance_model_ = "auto";
  }
  if (scan_pair_verification_ != "auto" && scan_pair_verification_ != "on" && scan_pair_verification_ != "off") {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] unknown scan_pair_verification '%s' (auto|on|off); using auto",
      name_.c_str(),
      scan_pair_verification_.c_str());
    scan_pair_verification_ = "auto";
  }
  if (robust_kernel_ != "none" && robust_kernel_ != "huber" && robust_kernel_ != "cauchy") {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] unknown robust_kernel '%s' (none|huber|cauchy); using huber",
      name_.c_str(),
      robust_kernel_.c_str());
    robust_kernel_ = "huber";
  }
}

gtsam::SharedNoiseModel EuclideanDistanceLoopClosureFactor::makeNoise(
  double variance_scale, const std::optional<Eigen::Matrix3d> & translation_cov) const
{
  // GTSAM Pose3 tangent order: [rot, trans]
  gtsam::SharedNoiseModel diagonal;
  if (translation_cov) {
    gtsam::Matrix6 cov = gtsam::Matrix6::Zero();
    cov(0, 0) = loop_closure_cov_[3];
    cov(1, 1) = loop_closure_cov_[4];
    cov(2, 2) = loop_closure_cov_[5];
    cov.bottomRightCorner<3, 3>() = *translation_cov;
    diagonal = gtsam::noiseModel::Gaussian::Covariance(variance_scale * cov);
  } else {
    diagonal = gtsam::noiseModel::Diagonal::Variances(
      variance_scale * (gtsam::Vector(6) << loop_closure_cov_[3],
                        loop_closure_cov_[4],
                        loop_closure_cov_[5],
                        loop_closure_cov_[0],
                        loop_closure_cov_[1],
                        loop_closure_cov_[2])
                         .finished());
  }
  return makeRobust(diagonal, robust_kernel_, robust_k_);
}

void EuclideanDistanceLoopClosureFactor::activate()
{
  active_ = true;
  startWorker();
  RCLCPP_INFO(node_->get_logger(), "[%s] activated", name_.c_str());
}

void EuclideanDistanceLoopClosureFactor::deactivate()
{
  active_ = false;
  stopWorker();
  dropSession();
  RCLCPP_INFO(node_->get_logger(), "[%s] deactivated", name_.c_str());
}

void EuclideanDistanceLoopClosureFactor::onCleanup()
{
  active_ = false;
  stopWorker();
  dropSession();
}

void EuclideanDistanceLoopClosureFactor::flush()
{
  if (deterministic_ || flush_timeout_ <= 0.0 || !worker_.joinable()) return;
  std::unique_lock<std::mutex> lock(job_mtx_);
  const bool idle = idle_cv_.wait_for(
    lock, std::chrono::duration<double>(flush_timeout_), [this] { return stop_worker_ || (jobs_.empty() && !busy_); });
  if (!idle) {
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] flush: %zu registration(s) still queued or running after flush_timeout %.1f s; they are not in "
      "this save",
      name_.c_str(),
      jobs_.size() + (busy_ ? 1 : 0),
      flush_timeout_);
  }
}

void EuclideanDistanceLoopClosureFactor::startWorker()
{
  if (deterministic_ || worker_.joinable()) return;
  {
    std::lock_guard<std::mutex> lock(job_mtx_);
    stop_worker_ = false;
  }
  worker_ = std::thread(&EuclideanDistanceLoopClosureFactor::workerLoop, this);
}

void EuclideanDistanceLoopClosureFactor::stopWorker()
{
  {
    std::lock_guard<std::mutex> lock(job_mtx_);
    stop_worker_ = true;
  }
  job_cv_.notify_all();
  idle_cv_.notify_all();
  if (worker_.joinable()) worker_.join();
}

void EuclideanDistanceLoopClosureFactor::dropSession()
{
  // A job still running on the worker is dropped through the generation check.
  new_keys_.clear();
  std::lock_guard<std::mutex> lock(job_mtx_);
  jobs_.clear();
  results_.clear();
  spacing_.reset();
  correlation_.reset();
  pairs_.reset();
  generation_.fetch_add(1);
}

void EuclideanDistanceLoopClosureFactor::onTrackingBegin(const gtsam::Pose3 & /*pose*/)
{
  dropSession();
}

// ---------------------------------------------------------------------------
// SLAM thread: delivery, keyframe latch, candidate search
// ---------------------------------------------------------------------------
StampedFactorResult EuclideanDistanceLoopClosureFactor::produceFactor(gtsam::Key /*key*/, double /*timestamp*/)
{
  StampedFactorResult result;
  if (!active_) return result;
  // InitSequencer also calls this while RELOCALIZING and discards the result, which would lose closures.
  if (state_->load(std::memory_order_acquire) != SlamState::TRACKING) return result;

  std::deque<LoopConstraint> ready;
  {
    std::lock_guard<std::mutex> lock(job_mtx_);
    ready.swap(results_);
  }

  // A closure of an ended session, or dispatched before MapManager dropped or re-indexed keyframes
  // (clearSession, loadMap, reset), names keys that are no longer this session's.
  const uint64_t generation = generation_.load();
  const uint64_t map_generation = map_manager_->generation();
  for (const auto & lc : ready) {
    if (lc.generation != generation || lc.map_generation != map_generation) continue;
    result.factors.push_back(
      gtsam::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(lc.from_key, lc.to_key, lc.relative_pose, lc.noise));
    // Only a closure that moves the estimate is worth the extra ISAM2 iterations and LISO resync.
    if (lc.significant) result.loop_closure = true;

    gtsam::Symbol from_sym(lc.from_key), to_sym(lc.to_key);
    auto rel_t = lc.relative_pose.translation();
    auto rel_rpy = lc.relative_pose.rotation().rpy();
    RCLCPP_INFO(
      node_->get_logger(),
      "\033[31m[%s] DELIVERING loop closure: (%c,%lu)->(%c,%lu) "
      "t=(%.2f,%.2f,%.2f) rpy=(%.1f,%.1f,%.1f) corr=%.2f var_scale=%.2f\033[0m",
      name_.c_str(),
      from_sym.chr(),
      from_sym.index(),
      to_sym.chr(),
      to_sym.index(),
      rel_t.x(),
      rel_t.y(),
      rel_t.z(),
      rel_rpy(0) * 180.0 / M_PI,
      rel_rpy(1) * 180.0 / M_PI,
      rel_rpy(2) * 180.0 / M_PI,
      lc.correlation,
      lc.variance_scale);

    map_manager_->store(lc.from_key, name_ + "/loop_target", lc.to_key);
  }
  return result;
}

StampedFactorResult EuclideanDistanceLoopClosureFactor::latchFactor(gtsam::Key key, double /*timestamp*/)
{
  if (active_ && state_->load(std::memory_order_acquire) == SlamState::TRACKING) new_keys_.push_back(key);
  return {};
}

void EuclideanDistanceLoopClosureFactor::onOptimizationComplete(const gtsam::Values & values, bool /*graph_corrected*/)
{
  std::vector<gtsam::Key> sources;
  sources.swap(new_keys_);
  if (!active_ || sources.empty()) return;
  if (state_->load(std::memory_order_acquire) != SlamState::TRACKING) return;

  // Keyframes of the current graph in creation order, from one consistent snapshot of the store.
  // MapManager also holds the keys of a prior map, which are never in the graph: only keys present in
  // `values` are used, and of a re-used key only its last (live) entry.
  const auto snap = map_manager_->getKeyframeSnapshot(false);
  const size_t n = snap.keys.size();

  std::vector<loop_closure::KeyframeEntry> entries;
  entries.reserve(n);
  std::unordered_set<gtsam::Key> seen;
  for (size_t i = n; i-- > 0;) {
    const gtsam::Key k = snap.keys[i];
    if (!seen.insert(k).second || !values.exists(k)) continue;
    loop_closure::KeyframeEntry e;
    e.key = k;
    const gtsam::Pose3 pose = values.at<gtsam::Pose3>(k);
    e.position = pose.translation();
    e.yaw = pose.rotation().yaw();
    e.time = snap.poses_6d->points[i].time;
    entries.push_back(e);
  }
  std::reverse(entries.begin(), entries.end());
  loop_closure::accumulatePath(entries);

  std::unordered_map<gtsam::Key, size_t> index_of;
  for (size_t i = 0; i < entries.size(); ++i) index_of[entries[i].key] = i;

  for (gtsam::Key source_key : sources) {
    auto it = index_of.find(source_key);
    if (it != index_of.end()) dispatch(entries, it->second, values, snap.generation);
  }
}

void EuclideanDistanceLoopClosureFactor::dispatch(
  const std::vector<loop_closure::KeyframeEntry> & entries,
  size_t source,
  const gtsam::Values & values,
  uint64_t map_generation)
{
  loop_closure::CandidateGates gates;
  gates.search_radius = search_radius_;
  gates.search_time_diff = search_time_diff_;
  gates.search_path_diff = search_path_diff_;
  gates.min_heading_span_deg = min_heading_span_;
  loop_closure::CandidateStats stats;
  const int candidate = loop_closure::selectCandidate(entries, source, gates, &stats);
  if (candidate < 0) {
    if (stats.heading_rejected > 0) {
      RCLCPP_INFO(
        node_->get_logger(),
        "[%s] no candidate (heading): %s has %zu keyframe(s) in reach, but the headings in between span at most "
        "%.0f deg (min_heading_span %.0f)",
        name_.c_str(),
        keyName(entries[source].key).c_str(),
        stats.heading_rejected,
        stats.max_rejected_span_deg,
        min_heading_span_);
    }
    return;
  }

  Job job;
  job.generation = generation_.load();
  job.map_generation = map_generation;
  job.source_key = entries[source].key;
  job.candidate_key = entries[candidate].key;
  job.source_path = entries[source].path;
  job.source_index = source;

  const gtsam::Pose3 T_candidate = values.at<gtsam::Pose3>(job.candidate_key);
  job.relative_estimate = T_candidate.between(values.at<gtsam::Pose3>(job.source_key));
  const size_t window = static_cast<size_t>(std::max(0, pair_window_));
  for (size_t i = source - std::min(source, window); i <= source; ++i) {
    job.graph_poses.emplace_back(entries[i].key, Eigen::Isometry3d(values.at<gtsam::Pose3>(entries[i].key).matrix()));
  }

  loop_closure::TargetGates target_gates;
  target_gates.submap_radius = submap_radius_;
  target_gates.max_states = search_num_;
  target_gates.search_time_diff = search_time_diff_;
  target_gates.search_path_diff = search_path_diff_;
  for (size_t m : loop_closure::collectTarget(entries, source, static_cast<size_t>(candidate), target_gates)) {
    const gtsam::Pose3 T_member = values.at<gtsam::Pose3>(entries[m].key);
    const gtsam::Pose3 T_center_member = T_candidate.between(T_member);
    job.target.push_back({entries[m].key, CloudRef{}, Eigen::Isometry3d(T_center_member.matrix()), m});
    job.target_keys.push_back(entries[m].key);
    job.graph_poses.emplace_back(entries[m].key, Eigen::Isometry3d(T_member.matrix()));
  }
  if (job.target.empty()) return;

  gtsam::Symbol src_sym(job.source_key), cand_sym(job.candidate_key);
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] candidate: (%c,%lu)->(%c,%lu) dist=%.1fm path=%.0fm, target=%zu states, dispatching GICP",
    name_.c_str(),
    src_sym.chr(),
    src_sym.index(),
    cand_sym.chr(),
    cand_sym.index(),
    (entries[candidate].position - entries[source].position).norm(),
    entries[source].path - entries[candidate].path,
    job.target.size());

  submit(std::move(job));
}

EuclideanDistanceLoopClosureFactor::CloudRef EuclideanDistanceLoopClosureFactor::retrieveCloud(gtsam::Key key) const
{
  CloudRef ref;
  const auto & map_manager = *map_manager_;
  if (!gicp_pointcloud_from_.empty()) {
    auto opt = map_manager.retrieve<small_gicp::PointCloud::Ptr>(key, gicp_pointcloud_from_);
    if (opt && *opt && !(*opt)->empty()) ref.gicp = *opt;
  }
  if (!ref.gicp && !pointcloud_from_.empty()) {
    auto opt = map_manager.retrieve<pcl::PointCloud<PointType>::Ptr>(key, pointcloud_from_);
    if (opt && *opt && !(*opt)->empty()) ref.pcl = *opt;
  }
  return ref;
}

bool EuclideanDistanceLoopClosureFactor::loadClouds(Job & job) const
{
  // Keys are re-used after clearSession / loadMap / reset: never read clouds of another map.
  if (job.generation != generation_.load() || job.map_generation != map_manager_->generation()) return false;
  job.source = retrieveCloud(job.source_key);
  if (!job.source.valid()) return false;
  std::vector<TargetMember> members;
  std::vector<gtsam::Key> member_keys;
  members.reserve(job.target.size());
  member_keys.reserve(job.target.size());
  for (auto & member : job.target) {
    member.cloud = retrieveCloud(member.key);
    if (!member.cloud.valid()) continue;
    member_keys.push_back(member.key);
    members.push_back(std::move(member));
  }
  job.target = std::move(members);
  job.target_keys = std::move(member_keys);
  // A store change while reading: the clouds may mix two maps (a result would be dropped anyway).
  return !job.target.empty() && job.map_generation == map_manager_->generation();
}

small_gicp::PointCloud::Ptr EuclideanDistanceLoopClosureFactor::toPoints(const CloudRef & ref)
{
  if (ref.gicp) return ref.gicp;
  if (!ref.pcl) return nullptr;
  auto cloud = std::make_shared<small_gicp::PointCloud>();
  cloud->resize(ref.pcl->size());
  for (size_t i = 0; i < ref.pcl->size(); i++) {
    const auto & pt = ref.pcl->points[i];
    cloud->point(i) = Eigen::Vector4d(pt.x, pt.y, pt.z, 1.0);
  }
  return cloud;
}

// ---------------------------------------------------------------------------
// Worker
// ---------------------------------------------------------------------------
void EuclideanDistanceLoopClosureFactor::submit(Job && job)
{
  if (deterministic_) {
    processJob(job);
    return;
  }
  std::lock_guard<std::mutex> lock(job_mtx_);
  if (jobs_.size() >= kMaxQueuedJobs) {
    ++dropped_jobs_;
    RCLCPP_WARN(
      node_->get_logger(),
      "[%s] registration queue full: dropping source %s (%zu dropped so far)",
      name_.c_str(),
      keyName(jobs_.front().source_key).c_str(),
      dropped_jobs_);
    jobs_.pop_front();
  }
  jobs_.push_back(std::move(job));
  job_cv_.notify_one();
}

void EuclideanDistanceLoopClosureFactor::workerLoop()
{
  std::unique_lock<std::mutex> lock(job_mtx_);
  while (true) {
    job_cv_.wait(lock, [this] { return stop_worker_ || !jobs_.empty(); });
    if (stop_worker_) return;
    Job job = std::move(jobs_.front());
    jobs_.pop_front();
    busy_ = true;
    lock.unlock();
    // An exception leaving the thread would terminate the node without an autosave.
    try {
      processJob(job);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "[%s] registration of source %s failed: %s; no closure from it",
        name_.c_str(),
        keyName(job.source_key).c_str(),
        e.what());
    } catch (...) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "[%s] registration of source %s failed with an unknown exception; no closure from it",
        name_.c_str(),
        keyName(job.source_key).c_str());
    }
    lock.lock();
    busy_ = false;
    idle_cv_.notify_all();
  }
}

void EuclideanDistanceLoopClosureFactor::processJob(Job & job)
{
  {
    // Jobs are processed in dispatch order, so this rate limit does not depend on timing.
    std::lock_guard<std::mutex> lock(job_mtx_);
    if (job.generation != generation_.load()) return;
    if (!spacing_.allows(job.source_path)) {
      RCLCPP_INFO(
        node_->get_logger(),
        "[%s] skipped (spacing): %s is within min_closure_spacing %.1f m of the last accepted closure",
        name_.c_str(),
        keyName(job.source_key).c_str(),
        min_closure_spacing_);
      return;
    }
  }
  if (!loadClouds(job)) return;
  auto reg = registerJob(job);
  if (!reg) return;
  std::lock_guard<std::mutex> lock(job_mtx_);
  if (job.generation != generation_.load()) return;

  std::vector<LoopConstraint> accepted;
  std::vector<std::string> notes;
  if (reg->scan_pair) {
    auto graph = [&job](gtsam::Key key) -> std::optional<Eigen::Isometry3d> {
      for (const auto & [k, pose] : job.graph_poses) {
        if (k == key) return pose;
      }
      return std::nullopt;
    };
    const gtsam::Key source_key = reg->lc.from_key, member_key = reg->lc.to_key;
    auto outcome = pairs_.offer(reg->record, std::move(reg->lc), reg->alone, graph);
    if (outcome.expired > 0) {
      RCLCPP_INFO(
        node_->get_logger(),
        "[%s] pair: %zu held closure(s) dropped, no closure within pair_window %d keyframes agreed",
        name_.c_str(),
        outcome.expired,
        pair_window_);
    }
    if (outcome.held) {
      RCLCPP_INFO(
        node_->get_logger(),
        "[%s] held (pair): %s->%s scan_overlap below confirmed_scan_overlap %.2f: waits for an agreeing closure "
        "within %d keyframes (%.2f m / %.1f deg)",
        name_.c_str(),
        keyName(source_key).c_str(),
        keyName(member_key).c_str(),
        confirmed_scan_overlap_,
        pair_window_,
        pair_max_translation_,
        pair_max_rotation_);
      return;
    }
    std::string partners;
    for (gtsam::Key k : outcome.partners) partners += (partners.empty() ? "" : ",") + keyName(k);
    for (auto & lc : outcome.deliver) {
      if (lc.from_key != source_key) {
        notes.push_back(" | pair: confirmed by " + keyName(source_key));
      } else if (!reg->alone) {
        notes.push_back(" | pair: confirmed by " + partners);
      } else {
        notes.push_back(partners.empty() ? " | pair: alone" : " | pair: alone, agrees with " + partners);
      }
      accepted.push_back(std::move(lc));
    }
  } else {
    notes.emplace_back();
    accepted.push_back(std::move(reg->lc));
  }

  for (size_t i = 0; i < accepted.size(); ++i) {
    LoopConstraint & lc = accepted[i];
    if (!lc.accept_log.empty()) {
      RCLCPP_INFO(node_->get_logger(), "\033[31m%s%s\033[0m", lc.accept_log.c_str(), notes[i].c_str());
    }
    spacing_.accept(lc.source_path);
    lc.correlation = correlation_.accept(lc.target_keys, lc.source_path);
    if (correlated_noise_inflation_) lc.variance_scale = loop_closure::correlatedVarianceScale(lc.correlation);
    if (lc.variance_scale > 1.0 || lc.translation_cov) lc.noise = makeNoise(lc.variance_scale, lc.translation_cov);
    results_.push_back(std::move(lc));
  }
}

// ---------------------------------------------------------------------------
// Registration
// ---------------------------------------------------------------------------

double EuclideanDistanceLoopClosureFactor::tightDistance() const
{
  return verify_max_distance_ > 0.0 ? verify_max_distance_ : 2.0 * submap_leaf_size_;
}

loop_closure::AcceptanceGates EuclideanDistanceLoopClosureFactor::acceptanceGates() const
{
  loop_closure::AcceptanceGates gates;
  gates.min_inlier_ratio = min_inlier_ratio_;
  gates.min_inliers = static_cast<size_t>(std::max(0, min_inliers_));
  gates.min_overlap_ratio = min_overlap_ratio_;
  gates.max_rms = max_fitness_rms_ > 0.0 ? max_fitness_rms_ : submap_leaf_size_;
  gates.min_information = degeneracy_threshold_;
  gates.min_constraining_points = min_constraining_points_;
  gates.max_correction_m = max_correction_translation_;
  gates.max_correction_deg = max_correction_rotation_;
  return gates;
}

EuclideanDistanceLoopClosureFactor::LoopConstraint EuclideanDistanceLoopClosureFactor::makeConstraint(
  const Job & job,
  gtsam::Key to_key,
  const gtsam::Pose3 & measured,
  const loop_closure::AcceptanceMetrics & metrics) const
{
  LoopConstraint lc;
  lc.generation = job.generation;
  lc.map_generation = job.map_generation;
  lc.from_key = job.source_key;
  lc.to_key = to_key;
  lc.relative_pose = measured;
  lc.noise = loop_noise_;
  lc.significant = metrics.correction_m >= significant_correction_translation_ ||
                   metrics.correction_deg >= significant_correction_rotation_;
  lc.source_path = job.source_path;
  lc.target_keys = job.target_keys;
  return lc;
}

// The source is the new keyframe's scan alone. Adding its neighbours would build the current ISAM2
// estimate into the source, and GICP would confirm that estimate instead of measuring the drift.
std::optional<EuclideanDistanceLoopClosureFactor::Registration> EuclideanDistanceLoopClosureFactor::registerJob(
  const Job & job)
{
  auto t0 = std::chrono::steady_clock::now();
  auto ms_since = [&t0]() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  };
  // preprocess_points and the GICP reduction are not bit-repeatable with more than one thread.
  const int num_threads = deterministic_ ? 1 : num_threads_;

  auto source_body = toPoints(job.source);
  if (!source_body || source_body->empty()) return std::nullopt;

  // A 2D scan needs in-plane (line) covariances; the 3D model makes GICP point-to-point in the plane.
  const bool planar =
    covariance_model_ == "planar" || (covariance_model_ == "auto" && planeRms(*source_body) < kPlanarRmsTolerance);

  // Preprocess source cloud (normals + covariances + KdTree)
  auto [source_submap, source_tree] =
    preprocessPoints(*source_body, submap_leaf_size_, num_neighbors_, num_threads, planar);
  double t_src = ms_since();

  if (scan_pair_verification_ == "on" || (scan_pair_verification_ == "auto" && planar)) {
    if (!source_submap || source_submap->empty()) return std::nullopt;
    return registerScanPairs(job, *source_submap, planar, num_threads, t_src);
  }

  auto merged = std::make_shared<small_gicp::PointCloud>();
  for (const auto & member : job.target) {
    auto body_cloud = toPoints(member.cloud);
    if (!body_cloud) continue;
    for (size_t i = 0; i < body_cloud->size(); i++) {
      Eigen::Vector3d p = member.T_center_member * body_cloud->point(i).head<3>();
      merged->points.emplace_back(p.x(), p.y(), p.z(), 1.0);
    }
  }
  if (merged->empty()) return std::nullopt;
  auto [candidate_submap, candidate_tree] =
    preprocessPoints(*merged, submap_leaf_size_, num_neighbors_, num_threads, planar);
  double t_cand = ms_since();

  if (!source_submap || source_submap->empty() || !candidate_submap || candidate_submap->empty()) {
    return std::nullopt;
  }

  Eigen::Isometry3d init_guess(job.relative_estimate.matrix());

  // GICP: align source (source body frame) → candidate (candidate body frame)
  small_gicp::RegistrationSetting setting;
  setting.type = small_gicp::RegistrationSetting::GICP;
  setting.max_correspondence_distance = max_correspondence_distance_;
  setting.max_iterations = max_iterations_;
  setting.num_threads = num_threads;

  auto result = small_gicp::align(*candidate_submap, *source_submap, *candidate_tree, init_guess, setting);

  double t_gicp = ms_since();

  gtsam::Symbol src_sym(job.source_key), cand_sym(job.candidate_key);

  if (!result.converged) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] GICP did not converge: (%c,%lu)->(%c,%lu) | "
      "scan=%zu pts, cand=%zu states/%zu pts | "
      "src=%.0fms cand=%.0fms gicp=%.0fms total=%.0fms",
      name_.c_str(),
      src_sym.chr(),
      src_sym.index(),
      cand_sym.chr(),
      cand_sym.index(),
      source_submap->size(),
      job.target.size(),
      candidate_submap->size(),
      t_src,
      t_cand - t_src,
      t_gicp - t_cand,
      t_gicp);
    return std::nullopt;
  }

  // BetweenFactor measurement:
  //   T_target_source maps source_body → candidate_body
  //   source.between(candidate) = T_source^{-1} * T_candidate = T_target_source^{-1}
  gtsam::Pose3 T_ts(
    gtsam::Rot3(result.T_target_source.rotation()), gtsam::Point3(result.T_target_source.translation()));
  gtsam::Pose3 measured = T_ts.inverse();

  gtsam::Pose3 gicp_correction = job.relative_estimate.between(T_ts);

  // GICP's `converged` only means that the last step was small: judge the fit at the returned pose.
  const auto fitness = loop_closure::evaluateFitness(
    *source_submap, *candidate_tree, result.T_target_source, max_correspondence_distance_, tightDistance());
  const auto metrics = acceptanceMetrics(fitness, result, gicp_correction);
  const auto gates = acceptanceGates();

  if (const char * reason = loop_closure::rejectReason(metrics, gates)) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] rejected (%s): (%c,%lu)->(%c,%lu) %s %s | cov=%s",
      name_.c_str(),
      reason,
      src_sym.chr(),
      src_sym.index(),
      cand_sym.chr(),
      cand_sym.index(),
      qualityText(fitness, metrics).c_str(),
      correctionText(metrics).c_str(),
      planar ? "planar" : "3d");
    return std::nullopt;
  }

  auto meas_t = measured.translation();
  auto meas_rpy = measured.rotation().rpy();
  RCLCPP_INFO(
    node_->get_logger(),
    "\033[31m[%s] LOOP CLOSURE: (%c,%lu)->(%c,%lu) %s "
    "measured t=(%.2f,%.2f,%.2f) rpy=(%.1f,%.1f,%.1f) | "
    "gicp_correction: d_pos=%.3fm d_rot=%.2f° | "
    "scan=%zu pts, cand=%zu states/%zu pts, cov=%s | "
    "src=%.0f cand=%.0f gicp=%.0fms total=%.0fms\033[0m",
    name_.c_str(),
    src_sym.chr(),
    src_sym.index(),
    cand_sym.chr(),
    cand_sym.index(),
    qualityText(fitness, metrics).c_str(),
    meas_t.x(),
    meas_t.y(),
    meas_t.z(),
    meas_rpy(0) * 180.0 / M_PI,
    meas_rpy(1) * 180.0 / M_PI,
    meas_rpy(2) * 180.0 / M_PI,
    metrics.correction_m,
    metrics.correction_deg,
    source_submap->size(),
    job.target.size(),
    candidate_submap->size(),
    planar ? "planar" : "3d",
    t_src,
    t_cand - t_src,
    t_gicp - t_cand,
    t_gicp);

  Registration reg;
  reg.lc = makeConstraint(job, job.candidate_key, measured, metrics);
  return reg;
}

std::vector<const EuclideanDistanceLoopClosureFactor::CachedScan *> EuclideanDistanceLoopClosureFactor::cachedScans(
  const Job & job, bool planar, int num_threads)
{
  // Keys are re-used after a session or map change: never serve a scan of an older epoch.
  const uint64_t epoch = epochOf(job.generation, job.map_generation);
  if (epoch != scan_cache_epoch_) {
    scan_cache_.clear();
    scan_cache_epoch_ = epoch;
  }
  const uint64_t now = ++scan_cache_clock_;
  const size_t n = job.target.size();
  std::vector<const CachedScan *> out(n, nullptr);
  std::vector<size_t> missing;
  for (size_t i = 0; i < n; ++i) {
    auto it = scan_cache_.find(job.target[i].key);
    if (it == scan_cache_.end() || it->second.planar != planar) {
      missing.push_back(i);
      continue;
    }
    it->second.last_used = now;
    if (it->second.cloud) out[i] = &it->second;
  }

  std::vector<CachedScan> fresh(missing.size());
#pragma omp parallel for schedule(dynamic) num_threads(num_threads)
  for (int j = 0; j < static_cast<int>(missing.size()); ++j) {
    auto body = toPoints(job.target[missing[j]].cloud);
    fresh[j].planar = planar;
    fresh[j].last_used = now;
    if (!body || body->empty()) continue;
    auto [cloud, tree] = preprocessPoints(*body, submap_leaf_size_, num_neighbors_, 1, planar);
    if (!cloud || cloud->size() < kMinScanPairPoints) continue;
    fresh[j].cloud = cloud;
    fresh[j].tree = tree;
  }
  for (size_t j = 0; j < missing.size(); ++j) {
    CachedScan & entry = scan_cache_[job.target[missing[j]].key];
    entry = std::move(fresh[j]);
    if (entry.cloud) out[missing[j]] = &entry;
  }

  // Consecutive sources share most of their targets: keep a few jobs' worth, drop the oldest.
  const size_t capacity = std::max<size_t>(64, 4 * static_cast<size_t>(std::max(1, search_num_)));
  if (scan_cache_.size() > capacity) {
    std::vector<std::pair<uint64_t, gtsam::Key>> old;
    for (const auto & [key, entry] : scan_cache_) {
      if (entry.last_used < now) old.emplace_back(entry.last_used, key);
    }
    std::sort(old.begin(), old.end());
    for (size_t k = 0; k < old.size() && scan_cache_.size() > capacity; ++k) scan_cache_.erase(old[k].second);
  }
  return out;
}

std::vector<loop_closure::ScanPairMatch> EuclideanDistanceLoopClosureFactor::matchTargets(
  const std::vector<const CachedScan *> & scans,
  const std::vector<Eigen::Isometry3d> & guesses,
  const small_gicp::PointCloud & source,
  int num_threads) const
{
  loop_closure::ScanPairSettings settings;
  settings.max_correspondence_distance = max_correspondence_distance_;
  settings.max_iterations = max_iterations_;
  settings.max_distance = scan_pair_max_distance_;
  settings.overlap_distance = submap_leaf_size_;
  settings.start_offset = scan_pair_start_offset_;
  settings.start_yaw_deg = scan_pair_start_yaw_;
  std::vector<loop_closure::ScanPairMatch> matches(scans.size());
#pragma omp parallel for schedule(dynamic) num_threads(num_threads)
  for (int i = 0; i < static_cast<int>(scans.size()); ++i) {
    if (scans[i])
      matches[i] = loop_closure::matchScanPair(*scans[i]->cloud, *scans[i]->tree, source, guesses[i], settings);
  }
  return matches;
}

std::string EuclideanDistanceLoopClosureFactor::bestMatches(
  const Job & job, const std::vector<loop_closure::ScanPairMatch> & matches)
{
  std::vector<size_t> order;
  for (size_t i = 0; i < matches.size(); ++i) {
    if (matches[i].valid) order.push_back(i);
  }
  std::stable_sort(order.begin(), order.end(), [&matches](size_t a, size_t b) {
    return matches[a].scan_overlap > matches[b].scan_overlap;
  });
  std::string top;
  for (size_t k = 0; k < std::min<size_t>(3, order.size()); ++k) {
    char buf[64];
    std::snprintf(
      buf,
      sizeof(buf),
      "%s%s %.3f",
      k ? ", " : "",
      keyName(job.target[order[k]].key).c_str(),
      matches[order[k]].scan_overlap);
    top += buf;
  }
  return top;
}

std::optional<EuclideanDistanceLoopClosureFactor::Registration> EuclideanDistanceLoopClosureFactor::registerScanPairs(
  const Job & job, const small_gicp::PointCloud & source, bool planar, int num_threads, double t_src_ms)
{
  const auto t0 = std::chrono::steady_clock::now();
  auto ms_since = [&t0]() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  };
  const char * cov_name = planar ? "planar" : "3d";
  const std::vector<const CachedScan *> scans = cachedScans(job, planar, num_threads);
  const double t_cache = ms_since();

  const size_t n = job.target.size();
  const Eigen::Isometry3d relative(job.relative_estimate.matrix());
  std::vector<Eigen::Isometry3d> guesses(n);
  std::vector<size_t> places(n);
  for (size_t i = 0; i < n; ++i) {
    guesses[i] = job.target[i].T_center_member.inverse() * relative;
    places[i] = job.target[i].entry_index;
  }
  const std::vector<loop_closure::ScanPairMatch> matches = matchTargets(scans, guesses, source, num_threads);
  const double t_match = ms_since();

  const auto sel = loop_closure::selectScanPair(matches, places, rival_min_keyframe_gap_);
  size_t usable = 0, valid = 0, converged = 0;
  for (size_t i = 0; i < n; ++i) {
    usable += scans[i] != nullptr;
    valid += matches[i].valid;
    converged += matches[i].converged;
  }
  const std::string src_name = keyName(job.source_key), cand_name = keyName(job.candidate_key);

  if (sel.best < 0) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] scan pair: %s->none cand=%s ovl=0 | keyframes=%zu usable=%zu valid=0 converged=%zu/%zu | "
      "src=%.0f cache=%.0f match=%.0fms -> rejected (no_match)",
      name_.c_str(),
      src_name.c_str(),
      cand_name.c_str(),
      n,
      usable,
      converged,
      usable *
        loop_closure::scanPairStarts(Eigen::Isometry3d::Identity(), scan_pair_start_offset_, scan_pair_start_yaw_)
          .size(),
      t_src_ms,
      t_cache,
      t_match - t_cache);
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] rejected (no_match): %s->%s inliers=0/%zu (0.0%%) overlap=0.0%% rms=0.000m info=0.0/0pts "
      "gicp_correction: d_pos=0.000m d_rot=0.00° | cov=%s | scan_pair: no start converged within "
      "scan_pair_max_distance %.1f m of any of %zu keyframes",
      name_.c_str(),
      src_name.c_str(),
      cand_name.c_str(),
      source.size(),
      cov_name,
      scan_pair_max_distance_,
      n);
    return std::nullopt;
  }

  const size_t b = static_cast<size_t>(sel.best);
  const loop_closure::ScanPairMatch & best = matches[b];
  const CachedScan & target = *scans[b];
  const TargetMember & member = job.target[b];
  const Eigen::Isometry3d & T_ms = best.result.T_target_source;
  const gtsam::Pose3 measured = toPose(T_ms).inverse();  // T_source_member, the BetweenFactor measurement
  const gtsam::Pose3 guess = toPose(guesses[b]);  // T_member_source from the odometry
  const gtsam::Pose3 correction = guess.between(toPose(T_ms));

  const auto fitness =
    loop_closure::evaluateFitness(source, *target.tree, T_ms, max_correspondence_distance_, tightDistance());
  const auto metrics = acceptanceMetrics(fitness, best.result, correction);
  // The degeneracy gates are off here: a direction with few constraining points gets a wider sigma
  // (below) instead of dropping the closure.
  auto gates = acceptanceGates();
  gates.min_information = 0.0;
  gates.min_constraining_points = 0.0;
  loop_closure::ScanPairGates pair_gates;
  pair_gates.min_scan_overlap = min_scan_overlap_;
  pair_gates.rival_overlap_ratio = rival_overlap_ratio_;
  const char * reason = loop_closure::rejectReason(metrics, gates);
  if (!reason) reason = loop_closure::scanPairRejectReason(matches, sel, pair_gates);

  // Per-direction noise: sigma x sqrt(min_constraining_points / facing points), at most x 10.
  const Eigen::Vector3d base(loop_closure_cov_[0], loop_closure_cov_[1], loop_closure_cov_[2]);
  Eigen::Vector3d scales = Eigen::Vector3d::Ones();
  const Eigen::Matrix3d translation_cov = loop_closure::directionalTranslationCovariance(
    best.result.H, T_ms.rotation(), base, min_constraining_points_, kMaxDirectionalVarianceScale, &scales);

  const std::string member_name = keyName(member.key);
  std::string rival_text = "none";
  if (sel.rival >= 0) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%s %.2f", keyName(job.target[sel.rival].key).c_str(), sel.rival_ratio);
    rival_text = buf;
  }
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] scan pair: %s->%s cand=%s ovl=%.3f start=%s%d top=[%s] rival=%s meas %s guess %s "
    "cpts=%.1f noise=x%.1f | keyframes=%zu usable=%zu valid=%zu converged=%zu | src=%.0f cache=%.0f match=%.0fms "
    "-> %s%s%s",
    name_.c_str(),
    src_name.c_str(),
    member_name.c_str(),
    cand_name.c_str(),
    best.scan_overlap,
    best.start == 0 ? "odom" : "here",
    best.start,
    bestMatches(job, matches).c_str(),
    rival_text.c_str(),
    poseText(measured).c_str(),
    poseText(guess.inverse()).c_str(),
    metrics.constraining_points,
    std::sqrt(scales.maxCoeff()),
    n,
    usable,
    valid,
    converged,
    t_src_ms,
    t_cache,
    t_match - t_cache,
    reason ? "rejected (" : "pass",
    reason ? reason : "",
    reason ? ")" : "");

  if (reason) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] rejected (%s): %s->%s %s %s | cov=%s | scan_pair: ovl=%.3f rival=%s cand=%s",
      name_.c_str(),
      reason,
      src_name.c_str(),
      member_name.c_str(),
      qualityText(fitness, metrics).c_str(),
      correctionText(metrics).c_str(),
      cov_name,
      best.scan_overlap,
      rival_text.c_str(),
      cand_name.c_str());
    return std::nullopt;
  }

  Registration reg;
  reg.scan_pair = true;
  reg.alone = confirmed_scan_overlap_ <= min_scan_overlap_ || best.scan_overlap >= confirmed_scan_overlap_;
  reg.record.epoch = epochOf(job.generation, job.map_generation);
  reg.record.source_key = job.source_key;
  reg.record.member_key = member.key;
  reg.record.source_index = job.source_index;
  reg.record.T_member_source = T_ms;

  reg.lc = makeConstraint(job, member.key, measured, metrics);
  if (scales.maxCoeff() > 1.0) reg.lc.translation_cov = translation_cov;

  char buf[768];
  std::snprintf(
    buf,
    sizeof(buf),
    "[%s] LOOP CLOSURE: %s->%s %s measured %s | %s | "
    "scan=%zu pts, cand=%zu states/%zu pts, cov=%s | scan_pair: ovl=%.3f rival=%s cand=%s noise=x%.1f | "
    "src=%.0f match=%.0fms",
    name_.c_str(),
    src_name.c_str(),
    member_name.c_str(),
    qualityText(fitness, metrics).c_str(),
    poseText(measured).c_str(),
    correctionText(metrics).c_str(),
    source.size(),
    n,
    target.cloud->size(),
    cov_name,
    best.scan_overlap,
    rival_text.c_str(),
    cand_name.c_str(),
    std::sqrt(scales.maxCoeff()),
    t_src_ms,
    t_match);
  reg.lc.accept_log = buf;
  return reg;
}

}  // namespace eidos

PLUGINLIB_EXPORT_CLASS(eidos::EuclideanDistanceLoopClosureFactor, eidos::FactorPlugin)
