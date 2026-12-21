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

#include "eidos_scan2d/scan_graph_2d.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <Eigen/Dense>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace eidos::scan2d
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kMapperTimeInterval = 3600.0;  // s; two_stage gate: a scan this much newer always passes
constexpr double kNodeGateDistanceFactor = 0.8;  // the travel gate opens at sqrt(0.8) x minimum_travel_distance

/// Angle in the closed interval [-pi, pi].
double wrapAngle(double a)
{
  if (a >= -kPi && a <= kPi) return a;
  const double turn = 2.0 * kPi;
  if (a < -kPi) {
    if (a < -turn) a += std::floor(std::abs(a) / turn) * turn;
    while (a < -kPi) a += turn;
  } else {
    if (a > turn) a -= std::floor(a / turn) * turn;
    while (a > kPi) a -= turn;
  }
  return a;
}

double squaredDistance(const Eigen::Vector2d & a, const Eigen::Vector2d & b)
{
  const double dx = a.x() - b.x();
  const double dy = a.y() - b.y();
  return dx * dx + dy * dy;
}

double squaredDistance(const gtsam::Pose2 & a, const gtsam::Pose2 & b)
{
  const double dx = a.x() - b.x();
  const double dy = a.y() - b.y();
  return dx * dx + dy * dy;
}

/// Pose `odom` moved by the correction that takes `odom_ref` onto `corrected_ref`.
gtsam::Pose2 carryOver(const gtsam::Pose2 & odom_ref, const gtsam::Pose2 & corrected_ref, const gtsam::Pose2 & odom)
{
  const double delta = corrected_ref.theta() - odom_ref.theta();
  const double c = std::cos(delta);
  const double s = std::sin(delta);
  const double dx = odom.x() - odom_ref.x();
  const double dy = odom.y() - odom_ref.y();
  return gtsam::Pose2(
    corrected_ref.x() + c * dx - s * dy, corrected_ref.y() + s * dx + c * dy, wrapAngle(odom.theta() + delta));
}

/// R3(-theta) * cov * R3(-theta)^T: a map-axes covariance in a frame with heading theta.
Eigen::Matrix3d rotateIntoFrame(const Eigen::Matrix3d & cov, double theta)
{
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  Eigen::Matrix3d r;
  r << c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0;
  return r * cov * r.transpose();
}

/// Information-weighted mean of the positions and circular mean of the headings.
std::optional<gtsam::Pose2> fusePoses(
  const std::vector<gtsam::Pose2> & poses, const std::vector<Eigen::Matrix3d> & covariances)
{
  // The match covariances have no position-heading terms, so the 2x2 position blocks weigh the positions. An entry
  // whose block cannot be inverted is left out (the original would use an unscaled adjugate as its weight).
  Eigen::Matrix2d info_sum = Eigen::Matrix2d::Zero();
  Eigen::Vector2d weighted = Eigen::Vector2d::Zero();
  double sum_sin = 0.0;
  double sum_cos = 0.0;
  bool any = false;
  for (std::size_t k = 0; k < poses.size(); ++k) {
    sum_sin += std::sin(poses[k].theta());
    sum_cos += std::cos(poses[k].theta());
    const Eigen::Matrix2d block = covariances[k].topLeftCorner<2, 2>();
    Eigen::Matrix2d info;
    bool invertible = false;
    double det = 0.0;
    block.computeInverseAndDetWithCheck(info, det, invertible, 1e-14);
    if (!invertible || !info.allFinite()) continue;
    info_sum += info;
    weighted += info * Eigen::Vector2d(poses[k].x(), poses[k].y());
    any = true;
  }
  if (!any) return std::nullopt;
  Eigen::Matrix2d total;
  bool invertible = false;
  double det = 0.0;
  info_sum.computeInverseAndDetWithCheck(total, det, invertible, 1e-30);
  if (!invertible) return std::nullopt;
  const Eigen::Vector2d xy = total * weighted;
  const double n = static_cast<double>(poses.size());
  return gtsam::Pose2(xy.x(), xy.y(), std::atan2(sum_sin / n, sum_cos / n));
}

}  // namespace

// ---------------------------------------------------------------------------------------------------------------------
// Free functions

void setSlamToolboxVariances(GraphConfig & cfg, double distance_penalty, double angle_penalty, double loop_coarse)
{
  // The parameters are given as standard deviations and stored as variances.
  for (MatcherConfig * m : {&cfg.sequential, &cfg.loop}) {
    m->distance_variance_penalty = distance_penalty * distance_penalty;
    m->angle_variance_penalty = angle_penalty * angle_penalty;
  }
  cfg.loop_match_maximum_variance_coarse = loop_coarse * loop_coarse;
}

void validateGraphConfig(const GraphConfig & cfg)
{
  validateMatcherConfig(cfg.sequential, "sequential (correlation_search_space_*)");
  validateMatcherConfig(cfg.loop, "loop (loop_search_space_*)");
  const auto fail = [](const std::string & what) { throw std::invalid_argument(what); };
  if (cfg.scan_buffer_size < 1) fail("scan_buffer_size must be >= 1");
  if (!(cfg.scan_buffer_maximum_scan_distance * cfg.scan_buffer_maximum_scan_distance > 1e-6)) {
    fail("scan_buffer_maximum_scan_distance must be > 0.001 m");
  }
  if (!(cfg.link_scan_maximum_distance * cfg.link_scan_maximum_distance >= 1e-6)) {
    fail("link_scan_maximum_distance must be >= 0.001 m");
  }
  if (!(cfg.loop_search_maximum_distance * cfg.loop_search_maximum_distance >= 1e-6)) {
    fail("loop_search_maximum_distance must be >= 0.001 m");
  }
  if (cfg.loop_match_minimum_chain_size < 1) fail("loop_match_minimum_chain_size must be >= 1");
}

std::vector<std::pair<double, double>> keyframeSpacingSpeedRanges(const GraphConfig & cfg, double max_spacing)
{
  constexpr double kEps = 1e-12;
  const double inf = std::numeric_limits<double>::infinity();
  const double d = cfg.minimum_travel_distance;
  const double t = cfg.minimum_time_interval;
  // The travel gate alone: candidates sqrt(0.8) d apart, or speed x t when that is longer.
  const double gate = std::sqrt(kNodeGateDistanceFactor) * d;
  std::vector<std::pair<double, double>> ranges;
  if (cfg.keyframe_gate == KeyframeGate::kSlamToolbox) {
    if (gate <= max_spacing + kEps) ranges.emplace_back(0.0, t > 0.0 ? max_spacing / t : inf);
    return ranges;
  }
  // two_stage: a candidate closer than d to the last keyframe is dropped, so below d / t every second candidate
  // becomes a keyframe (2 x max(gate, speed x t) apart); from d / t on every candidate does (speed x t apart).
  if (!(t > 0.0)) {
    const double spacing = gate >= d ? gate : 2.0 * gate;
    if (spacing <= max_spacing + kEps) ranges.emplace_back(0.0, inf);
    return ranges;
  }
  const double split = d / t;
  if (2.0 * gate <= max_spacing + kEps) ranges.emplace_back(0.0, std::min(max_spacing / (2.0 * t), split));
  if (max_spacing / t >= split - kEps) {
    const double hi = max_spacing / t;
    if (!ranges.empty() && ranges.back().second >= split - kEps) {
      ranges.back().second = hi;
    } else {
      ranges.emplace_back(split, hi);
    }
  }
  return ranges;
}

Eigen::Matrix3d loopEdgeCovariance(const Eigen::Matrix3d & fine, const Eigen::Matrix3d & coarse)
{
  Eigen::Matrix3d out = fine;
  Eigen::Matrix2d p = fine.topLeftCorner<2, 2>();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(coarse.topLeftCorner<2, 2>());
  if (es.info() != Eigen::Success) return out;
  for (int k = 0; k < 2; ++k) {
    const Eigen::Vector2d v = es.eigenvectors().col(k);
    const double target = es.eigenvalues()(k);
    const double have = v.dot(p * v);
    // Adding along one principal axis leaves the variance along the other (orthogonal) one unchanged.
    if (std::isfinite(target) && target > have) p += (target - have) * v * v.transpose();
  }
  out.topLeftCorner<2, 2>() = 0.5 * (p + p.transpose());
  return out;
}

double rangeThreshold(double max_laser_range, double range_min, double range_max)
{
  double threshold = max_laser_range;
  if (!(threshold > 0.0) || threshold > range_max) threshold = range_max;
  // Into [range_min, range_max]; the upper end wins for a laser that reports range_max < range_min.
  if (threshold < range_min) threshold = range_min;
  if (threshold > range_max) threshold = range_max;
  return threshold;
}

Eigen::Matrix3d conditionedCovariance(const Eigen::Matrix3d & covariance, double minimum_variance)
{
  if (!covariance.allFinite()) return kMaximumVariance * Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d symmetric = 0.5 * (covariance + covariance.transpose());
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(symmetric);
  if (es.info() != Eigen::Success) return kMaximumVariance * Eigen::Matrix3d::Identity();
  if (es.eigenvalues().minCoeff() >= minimum_variance) return symmetric;
  const Eigen::Vector3d floored = es.eigenvalues().cwiseMax(minimum_variance);
  const Eigen::Matrix3d out = es.eigenvectors() * floored.asDiagonal() * es.eigenvectors().transpose();
  return 0.5 * (out + out.transpose());
}

Points2 scanToPoints(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max,
  const gtsam::Pose3 & base_T_laser,
  const gtsam::Pose2 & base_to_sensor,
  std::vector<std::size_t> * used)
{
  Points2 points;
  points.reserve(ranges.size());
  if (used) {
    used->clear();
    used->reserve(ranges.size());
  }
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r <= 0.0 || r < range_min || r > range_max) continue;
    const double a = angle_min + static_cast<double>(i) * angle_increment;
    const gtsam::Point3 pb = base_T_laser.transformFrom(gtsam::Point3(r * std::cos(a), r * std::sin(a), 0.0));
    const gtsam::Point2 ps = base_to_sensor.transformTo(gtsam::Point2(pb.x(), pb.y()));
    points.emplace_back(ps.x(), ps.y());
    if (used) used->push_back(i);
  }
  // The laser sweeps counter-clockwise about the base's z axis when its increment and the z component of its own z
  // axis have the same sign. Culling expects counter-clockwise order.
  const double laser_z_up = base_T_laser.rotation().matrix()(2, 2);
  const bool counter_clockwise = (angle_increment >= 0.0) == (laser_z_up >= 0.0);
  if (!counter_clockwise) {
    std::reverse(points.begin(), points.end());
    if (used) std::reverse(used->begin(), used->end());
  }
  return points;
}

// ---------------------------------------------------------------------------------------------------------------------
// KeyframeSpacingMeter

void KeyframeSpacingMeter::addScan(double t, const gtsam::Pose2 & odom)
{
  if (last_) {
    const double dt = t - last_->first;
    const double step = std::hypot(odom.x() - last_->second.x(), odom.y() - last_->second.y());
    distance_ += step;
    if (dt > 0.0 && step > kStillSpeed * dt) moving_time_ += dt;
  }
  last_ = std::make_pair(t, odom);
}

bool KeyframeSpacingMeter::keyframe()
{
  const bool measured = have_keyframe_;
  if (measured) {
    intervals_.emplace_back(distance_, moving_time_);
    while (intervals_.size() > kWindow) intervals_.pop_front();
  }
  have_keyframe_ = true;
  distance_ = 0.0;
  moving_time_ = 0.0;
  return measured;
}

double KeyframeSpacingMeter::spacing() const
{
  if (intervals_.empty()) return -1.0;
  double sum = 0.0;
  for (const auto & [d, t] : intervals_) sum += d;
  return sum / static_cast<double>(intervals_.size());
}

double KeyframeSpacingMeter::speed() const
{
  double distance = 0.0;
  double time = 0.0;
  for (const auto & [d, t] : intervals_) {
    distance += d;
    time += t;
  }
  return time > 0.0 ? distance / time : 0.0;
}

void KeyframeSpacingMeter::reset()
{
  last_.reset();
  have_keyframe_ = false;
  distance_ = 0.0;
  moving_time_ = 0.0;
  intervals_.clear();
}

// ---------------------------------------------------------------------------------------------------------------------
// ScanGraph2D

namespace
{

GraphConfig checked(GraphConfig cfg)
{
  validateGraphConfig(cfg);
  cfg.loop.max_pool_grid = cfg.loop_match_anti_aliasing;
  return cfg;
}

}  // namespace

ScanGraph2D::ScanGraph2D(const GraphConfig & cfg, const gtsam::Pose2 & base_to_sensor)
: cfg_(checked(cfg))
, base_to_sensor_(base_to_sensor)
, sequential_(cfg_.sequential)
, loop_(cfg_.loop)
{}

gtsam::Pose2 ScanGraph2D::sensorPose(const Scan & scan) const
{
  return scan.pose.compose(base_to_sensor_);
}

gtsam::Pose2 ScanGraph2D::robotPose(const gtsam::Pose2 & sensor) const
{
  return sensor.compose(base_to_sensor_.inverse());
}

Eigen::Vector2d ScanGraph2D::referencePosition(const Scan & scan, bool by_sensor) const
{
  const gtsam::Pose2 s = sensorPose(scan);
  if (by_sensor || !cfg_.use_scan_barycenter || scan.points.empty()) return Eigen::Vector2d(s.x(), s.y());
  // The mean of the points in the map is the sensor pose applied to their mean in the sensor frame.
  Eigen::Vector2d m = Eigen::Vector2d::Zero();
  if (scan.id >= 0 && static_cast<std::size_t>(scan.id) < mean_point_.size()) {
    m = mean_point_[static_cast<std::size_t>(scan.id)];
  }
  const gtsam::Point2 p = s.transformFrom(gtsam::Point2(m.x(), m.y()));
  return Eigen::Vector2d(p.x(), p.y());
}

std::vector<BaseScan> ScanGraph2D::baseScans(const std::vector<ScanPtr> & scans) const
{
  std::vector<BaseScan> out;
  out.reserve(scans.size());
  for (const ScanPtr & s : scans) {
    if (s) out.push_back(BaseScan{sensorPose(*s), &s->points});
  }
  return out;
}

bool ScanGraph2D::passesGate(const Scan & scan)
{
  // Travel and time since the last scan that passed this gate (odometric robot poses). Rotation alone never passes.
  // Stamps are compared as integer nanoseconds: two scans 499 999 772 ns apart are exactly 0.5 s apart as doubles.
  const std::int64_t stamp = scan.stamp_ns ? *scan.stamp_ns : static_cast<std::int64_t>(std::llround(scan.time * 1e9));
  if (gate_first_) {
    gate_first_ = false;
    gate_stamp_ns_ = stamp;
    gate_pose_ = scan.odom_pose;
    return true;
  }
  const auto interval = static_cast<std::int64_t>(std::llround(cfg_.minimum_time_interval * 1e9));
  if (stamp - gate_stamp_ns_ < interval) return false;
  const double dmin2 = cfg_.minimum_travel_distance * cfg_.minimum_travel_distance;
  if (squaredDistance(scan.odom_pose, gate_pose_) < kNodeGateDistanceFactor * dmin2) return false;
  // The reference moves even if the second stage below drops the scan.
  gate_stamp_ns_ = stamp;
  gate_pose_ = scan.odom_pose;
  if (cfg_.keyframe_gate != KeyframeGate::kTwoStage || scans_.empty()) return true;

  // two_stage: the sensor must also have moved since the last keyframe (odometric sensor poses).
  const Scan & last = *scans_.back();
  if (scan.time - last.time >= kMapperTimeInterval) return true;
  const gtsam::Pose2 now = scan.odom_pose.compose(base_to_sensor_);
  const gtsam::Pose2 then = last.odom_pose.compose(base_to_sensor_);
  if (std::abs(wrapAngle(now.theta() - then.theta())) >= cfg_.minimum_travel_heading) return true;
  return squaredDistance(now, then) >= dmin2 - kTolerance;
}

std::optional<gtsam::Pose2> ScanGraph2D::predict(const gtsam::Pose2 & odom) const
{
  if (scans_.empty()) return std::nullopt;
  const Scan & last = *scans_.back();
  return carryOver(last.odom_pose, last.pose, odom);
}

void ScanGraph2D::applyPoses(const std::unordered_map<int, gtsam::Pose2> & poses)
{
  for (const auto & [id, pose] : poses) {
    if (id >= 0 && static_cast<std::size_t>(id) < scans_.size()) scans_[static_cast<std::size_t>(id)]->pose = pose;
  }
}

Eigen::Matrix3d ScanGraph2D::matchSequential(Scan & scan, ProcessResult & result)
{
  const MatcherConfig & m = cfg_.sequential;
  const double window2 = m.search_space_dimension * m.search_space_dimension;
  // Covariance of a keyframe placed by the prediction alone: as wide as the search window.
  Eigen::Matrix3d wide = Eigen::Matrix3d::Zero();
  wide(0, 0) = window2;
  wide(1, 1) = window2;
  wide(2, 2) = m.coarse_search_angle_offset * m.coarse_search_angle_offset;

  const auto minimum_points = static_cast<std::size_t>(std::max(0, cfg_.sequential_match_minimum_points));
  if (scan.points.size() < minimum_points) {
    result.sequential_fallback = true;
    return wide;
  }
  const gtsam::Pose2 predicted = sensorPose(scan);
  const std::vector<ScanPtr> buffer(buffer_.begin(), buffer_.end());
  const std::vector<BaseScan> base = baseScans(buffer);
  MatchResult r = sequential_.match(scan.points, predicted, base, true, true);
  // An optimum on the window border may lie beyond it: search once more around it, still penalised from the
  // prediction. A strong match there is taken as it is.
  if ((r.border_x || r.border_y) && r.response < cfg_.sequential_research_maximum_response) {
    MatchResult again = sequential_.match(scan.points, r.sensor_pose, base, true, true, &predicted);
    result.sequential_research = true;
    if (again.response >= r.response) r = again;
  }
  result.response = r.response;
  if (r.response < cfg_.sequential_match_minimum_response) {
    result.sequential_fallback = true;
    return wide;
  }
  Eigen::Matrix3d cov = r.covariance;
  // Still on the border: the optimum may lie further out, and the scores around a cut-off optimum say little about
  // the other axis either. The position is then no better known than the window, on both axes.
  if (r.border_x || r.border_y) {
    cov(0, 0) = std::max(cov(0, 0), window2);
    cov(1, 1) = std::max(cov(1, 1), window2);
  }
  scan.pose = robotPose(r.sensor_pose);
  return cov;
}

bool ScanGraph2D::addEdge(
  const Scan & from,
  const Scan & to,
  const gtsam::Pose2 & mu,
  const Eigen::Matrix3d & cov,
  Edge::Type type,
  double response,
  ProcessResult & result)
{
  // An edge that exists keeps its values; the opposite direction is not checked.
  if (!edge_set_.emplace(from.id, to.id).second) return false;
  Edge e;
  e.from = from.id;
  e.to = to.id;
  e.type = type;
  // The covariance is the sensor's, in map axes, attached to the robot poses without a lever-arm correction.
  e.measurement = from.pose.between(robotPose(mu));
  e.covariance = rotateIntoFrame(cov, from.pose.theta());
  e.response = response;
  neighbours_[static_cast<std::size_t>(from.id)].push_back(to.id);
  neighbours_[static_cast<std::size_t>(to.id)].push_back(from.id);
  result.edges.push_back(e);
  return true;
}

bool ScanGraph2D::linkClosest(
  const std::vector<ScanPtr> & candidates,
  const Scan & scan,
  const gtsam::Pose2 & mu,
  const Eigen::Matrix3d & cov,
  Edge::Type type,
  double response,
  bool by_sensor,
  ProcessResult & result)
{
  const Eigen::Vector2d ref = referencePosition(scan, by_sensor);
  const Scan * closest = nullptr;
  double closest_d2 = std::numeric_limits<double>::max();
  for (const ScanPtr & c : candidates) {
    const double d2 = squaredDistance(referencePosition(*c, by_sensor), ref);
    if (d2 < closest_d2) {  // the earlier one wins a tie
      closest = c.get();
      closest_d2 = d2;
    }
  }
  const double link2 = cfg_.link_scan_maximum_distance * cfg_.link_scan_maximum_distance;
  if (closest == nullptr || !(closest_d2 < link2 + kTolerance)) return false;
  return addEdge(*closest, scan, mu, cov, type, response, result);
}

std::vector<ScanGraph2D::ScanPtr> ScanGraph2D::nearLinkedScans(const Scan & scan, double radius, bool by_sensor) const
{
  // Breadth-first over the edges (both directions); only scans within the radius are expanded.
  const Eigen::Vector2d ref = referencePosition(scan, by_sensor);
  const double limit = radius * radius - kTolerance;
  std::vector<char> seen(scans_.size(), 0);
  std::deque<int> queue{scan.id};
  seen[static_cast<std::size_t>(scan.id)] = 1;
  std::vector<ScanPtr> near;
  while (!queue.empty()) {
    const int id = queue.front();
    queue.pop_front();
    const ScanPtr & s = scans_[static_cast<std::size_t>(id)];
    if (!(squaredDistance(referencePosition(*s, by_sensor), ref) <= limit)) continue;
    near.push_back(s);
    for (const int other : neighbours_[static_cast<std::size_t>(id)]) {
      if (seen[static_cast<std::size_t>(other)]) continue;
      seen[static_cast<std::size_t>(other)] = 1;
      queue.push_back(other);
    }
  }
  return near;
}

std::vector<std::vector<ScanGraph2D::ScanPtr>> ScanGraph2D::nearChains(const Scan & scan) const
{
  const std::vector<ScanPtr> near = nearLinkedScans(scan, cfg_.link_scan_maximum_distance, false);
  const Eigen::Vector2d ref = referencePosition(scan, false);
  const double limit = cfg_.link_scan_maximum_distance * cfg_.link_scan_maximum_distance + kTolerance;
  const auto within = [&](const Scan & s) { return squaredDistance(referencePosition(s, false), ref) < limit; };
  std::vector<char> used(scans_.size(), 0);
  std::vector<std::vector<ScanPtr>> chains;
  for (const ScanPtr & seed : near) {
    if (seed->id == scan.id || used[static_cast<std::size_t>(seed->id)]) continue;
    used[static_cast<std::size_t>(seed->id)] = 1;
    // Grow over consecutive keyframes near the new scan. Meeting the new scan invalidates the chain, but its
    // keyframes stay used and seed no other chain.
    std::deque<ScanPtr> chain{seed};
    bool valid = true;
    for (int id = seed->id - 1; id >= 0; --id) {
      const ScanPtr & s = scans_[static_cast<std::size_t>(id)];
      if (!within(*s)) break;
      chain.push_front(s);
      used[static_cast<std::size_t>(id)] = 1;
      if (s->id == scan.id) valid = false;
    }
    for (std::size_t id = static_cast<std::size_t>(seed->id) + 1; id < scans_.size(); ++id) {
      const ScanPtr & s = scans_[id];
      if (!within(*s)) break;
      chain.push_back(s);
      used[id] = 1;
      if (s->id == scan.id) valid = false;
    }
    if (valid) chains.emplace_back(chain.begin(), chain.end());
  }
  return chains;
}

void ScanGraph2D::linkNearChains(Scan & scan, Fusion & fusion, ProcessResult & result)
{
  // All chains are found first and matched from the same pose.
  const auto chains = nearChains(scan);
  const gtsam::Pose2 start = sensorPose(scan);
  for (const auto & chain : chains) {
    if (chain.size() < static_cast<std::size_t>(std::max(0, cfg_.loop_match_minimum_chain_size))) continue;
    const MatchResult r = sequential_.match(scan.points, start, baseScans(chain), false, true);
    if (!(r.response > cfg_.link_match_minimum_response_fine - kTolerance)) continue;
    // Fused even when no edge is made (closest keyframe too far, or the edge exists).
    fusion.poses.push_back(r.sensor_pose);
    fusion.covariances.push_back(r.covariance);
    if (linkClosest(chain, scan, r.sensor_pose, r.covariance, Edge::Type::kNearChain, r.response, false, result)) {
      ++result.near_chain_links;
    }
  }
}

std::vector<ScanGraph2D::ScanPtr> ScanGraph2D::nextLoopCandidate(const Scan & scan, std::size_t & cursor) const
{
  // A run of consecutive keyframes within the loop search distance that the graph does not already connect to the
  // new scan nearby, ended by a keyframe that is too far.
  const bool by_sensor = cfg_.loop_by_sensor_position;
  const Eigen::Vector2d ref = referencePosition(scan, by_sensor);
  std::vector<char> linked(scans_.size(), 0);
  for (const ScanPtr & s : nearLinkedScans(scan, cfg_.loop_search_maximum_distance, by_sensor)) {
    linked[static_cast<std::size_t>(s->id)] = 1;
  }
  const double limit = cfg_.loop_search_maximum_distance * cfg_.loop_search_maximum_distance + kTolerance;
  const auto minimum = static_cast<std::size_t>(std::max(0, cfg_.loop_match_minimum_chain_size));
  std::vector<ScanPtr> run;
  for (; cursor < scans_.size(); ++cursor) {
    const ScanPtr & s = scans_[cursor];
    if (squaredDistance(referencePosition(*s, by_sensor), ref) < limit) {
      if (linked[cursor]) {
        run.clear();  // resets the run without ending the search
      } else {
        run.push_back(s);
      }
    } else if (run.size() >= minimum) {
      return run;  // the cursor stays on the keyframe that ended it
    } else {
      run.clear();
    }
  }
  return run;
}

void ScanGraph2D::closeLoops(Scan & scan, ProcessResult & result)
{
  const bool by_sensor = cfg_.loop_by_sensor_position;
  std::size_t cursor = 0;
  while (true) {
    const std::vector<ScanPtr> chain = nextLoopCandidate(scan, cursor);
    if (chain.empty()) return;
    LoopAttempt attempt;
    attempt.chain_front = chain.front()->id;
    attempt.chain_back = chain.back()->id;
    const std::vector<BaseScan> base = baseScans(chain);

    // Coarse: the wide loop window around the current pose. With anti-aliasing the fine heading pass runs as well, and
    // the position covariance comes from a second coarse pass at the refined heading.
    const MatchResult coarse = loop_.match(scan.points, sensorPose(scan), base, false, cfg_.loop_match_anti_aliasing);
    attempt.coarse_response = coarse.response;
    attempt.coarse_covariance = coarse.covariance;
    const double vc = cfg_.loop_match_maximum_variance_coarse;
    if (!(coarse.response > cfg_.loop_match_minimum_response_coarse && coarse.covariance(0, 0) < vc &&
          coarse.covariance(1, 1) < vc))
    {
      result.loop_attempts.push_back(attempt);
      continue;
    }

    // Fine: the sequential matcher around the coarse result. The scan itself is not moved for it.
    const MatchResult fine = sequential_.match(scan.points, coarse.sensor_pose, base, false, true);
    attempt.fine_response = fine.response;
    attempt.fine_covariance = fine.covariance;
    if (fine.response < cfg_.loop_match_minimum_response_fine) {
      attempt.outcome = LoopAttempt::Outcome::kFineRejected;
      result.loop_attempts.push_back(attempt);
      continue;
    }

    const gtsam::Pose2 before = scan.pose;
    scan.pose = robotPose(fine.sensor_pose);
    const Eigen::Matrix3d cov =
      cfg_.loop_edge_coarse_covariance ? loopEdgeCovariance(fine.covariance, coarse.covariance) : fine.covariance;
    if (linkClosest(chain, scan, fine.sensor_pose, cov, Edge::Type::kLoop, fine.response, by_sensor, result)) {
      attempt.outcome = LoopAttempt::Outcome::kLinked;
      ++result.loop_closures;
    } else {
      // Nothing ties the new pose to the chain: keep the pose the scan had.
      scan.pose = before;
      attempt.outcome = LoopAttempt::Outcome::kUnlinked;
      ++result.unlinked_loop_matches;
    }
    result.loop_attempts.push_back(attempt);
  }
}

void ScanGraph2D::addToRunningBuffer(const ScanPtr & scan)
{
  buffer_.push_back(scan);
  const double limit = cfg_.scan_buffer_maximum_scan_distance * cfg_.scan_buffer_maximum_scan_distance - kTolerance;
  while (!buffer_.empty()) {
    const bool too_many = buffer_.size() > static_cast<std::size_t>(cfg_.scan_buffer_size);
    const gtsam::Pose2 oldest = sensorPose(*buffer_.front());
    const gtsam::Pose2 newest = sensorPose(*buffer_.back());
    if (!too_many && !(squaredDistance(oldest, newest) > limit)) break;
    buffer_.pop_front();
  }
}

std::optional<ProcessResult> ScanGraph2D::process(const std::shared_ptr<Scan> & scan, const gtsam::Pose2 & initial_pose)
{
  if (!scan || !passesGate(*scan)) return std::nullopt;
  ProcessResult result;
  const bool first = scans_.empty();
  const auto minimum_points = static_cast<std::size_t>(std::max(0, cfg_.sequential_match_minimum_points));
  const bool few_points = scan->points.size() < minimum_points;

  // Prediction: the last keyframe's correction carried over to this scan's odometry.
  scan->pose = first ? initial_pose : carryOver(scans_.back()->odom_pose, scans_.back()->pose, scan->odom_pose);
  Eigen::Matrix3d cov = Eigen::Matrix3d::Identity();
  if (!first) cov = matchSequential(*scan, result);

  scan->id = static_cast<int>(scans_.size());
  result.id = scan->id;
  scans_.push_back(scan);
  neighbours_.emplace_back();
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const Eigen::Vector2d & p : scan->points) mean += p;
  if (!scan->points.empty()) mean /= static_cast<double>(scan->points.size());
  mean_point_.push_back(mean);

  Fusion fusion;
  if (!first) {
    const gtsam::Pose2 mu = sensorPose(*scan);
    const Scan & previous = *scans_[scans_.size() - 2];
    addEdge(previous, *scan, mu, cov, Edge::Type::kSequential, result.response, result);
    fusion.poses.push_back(mu);
    fusion.covariances.push_back(cov);
    const std::vector<ScanPtr> buffer(buffer_.begin(), buffer_.end());
    linkClosest(buffer, *scan, mu, cov, Edge::Type::kRunningBuffer, result.response, false, result);
  }
  // A keyframe placed by the prediction is not matched against earlier passes.
  if (!result.sequential_fallback) linkNearChains(*scan, fusion, result);
  if (!fusion.poses.empty()) {
    if (const auto fused = fusePoses(fusion.poses, fusion.covariances)) scan->pose = robotPose(*fused);
  }

  addToRunningBuffer(scan);
  if (cfg_.do_loop_closing && !few_points) closeLoops(*scan, result);
  return result;
}

}  // namespace eidos::scan2d
