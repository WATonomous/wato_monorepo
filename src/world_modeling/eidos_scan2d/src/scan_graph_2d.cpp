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

#include "eidos_scan2d/scan_graph_2d.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <Eigen/Dense>
#include <limits>
#include <memory>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace eidos::scan2d
{
namespace
{
constexpr double kTolerance = 1e-6;

MatcherConfig loopMatcherConfig(const GraphConfig & config)
{
  MatcherConfig m = config.loop;
  m.max_pool_grid = m.max_pool_grid || config.loop_match_anti_aliasing;
  return m;
}
}  // namespace

gtsam::Pose2 weightedMean(const std::vector<gtsam::Pose2> & means, const std::vector<Eigen::Matrix3d> & covs)
{
  Eigen::Matrix3d sum_inv = Eigen::Matrix3d::Zero();
  for (const auto & c : covs) sum_inv += c.inverse();
  const Eigen::Matrix3d inv_sum = sum_inv.inverse();
  Eigen::Vector3d acc = Eigen::Vector3d::Zero();
  double tx = 0.0, ty = 0.0;
  for (std::size_t i = 0; i < means.size(); ++i) {
    const Eigen::Vector3d v(means[i].x(), means[i].y(), means[i].theta());
    acc += inv_sum * covs[i].inverse() * v;
    tx += std::cos(means[i].theta());
    ty += std::sin(means[i].theta());
  }
  return gtsam::Pose2(acc.x(), acc.y(), std::atan2(ty, tx));
}

void setSlamToolboxVariances(
  GraphConfig & cfg,
  double distance_variance_penalty,
  double angle_variance_penalty,
  double loop_match_maximum_variance_coarse)
{
  const double distance_var = distance_variance_penalty * distance_variance_penalty;
  const double angle_var = angle_variance_penalty * angle_variance_penalty;
  cfg.sequential.distance_variance_penalty = distance_var;
  cfg.sequential.angle_variance_penalty = angle_var;
  cfg.loop.distance_variance_penalty = distance_var;
  cfg.loop.angle_variance_penalty = angle_var;
  cfg.loop_match_maximum_variance_coarse = loop_match_maximum_variance_coarse * loop_match_maximum_variance_coarse;
}

Eigen::Matrix3d loopEdgeCovariance(const Eigen::Matrix3d & fine, const Eigen::Matrix3d & coarse)
{
  Eigen::Matrix3d out = fine;
  const Eigen::Matrix2d f = fine.topLeftCorner<2, 2>();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(coarse.topLeftCorner<2, 2>());
  for (int i = 0; i < 2; ++i) {
    const Eigen::Vector2d v = es.eigenvectors().col(i);
    const double extra = es.eigenvalues()(i) - v.dot(f * v);
    if (extra > 0.0) out.topLeftCorner<2, 2>() += extra * v * v.transpose();
  }
  return out;
}

ScanGraph2D::ScanGraph2D(const GraphConfig & config, const gtsam::Pose2 & base_to_sensor)
: cfg_(config)
, base_to_sensor_(base_to_sensor)
, sequential_(config.sequential)
, loop_(loopMatcherConfig(config))
{}

Eigen::Vector2d ScanGraph2D::referencePosition(const Scan & s) const
{
  const gtsam::Pose2 sp = sensorPose(s);
  if (cfg_.use_scan_barycenter) return sp.transformFrom(gtsam::Point2(s.barycenter_local));
  return Eigen::Vector2d(sp.x(), sp.y());
}

Eigen::Vector2d ScanGraph2D::position(const Scan & s, bool by_sensor) const
{
  if (!by_sensor) return referencePosition(s);
  const gtsam::Pose2 sp = sensorPose(s);
  return Eigen::Vector2d(sp.x(), sp.y());
}

bool ScanGraph2D::shouldProcess(const Scan & scan)
{
  // slam_toolbox's front-end gate: time and (position-only) travel since the last scan it passed on.
  if (!gate_last_odom_) {
    gate_last_odom_ = scan.odom_pose;
    gate_last_time_ = scan.time;
    return true;
  }
  if (scan.time - gate_last_time_ < cfg_.minimum_time_interval) return false;
  const double d2 = (scan.odom_pose.translation() - gate_last_odom_->translation()).squaredNorm();
  if (d2 < 0.8 * cfg_.minimum_travel_distance * cfg_.minimum_travel_distance) return false;
  gate_last_odom_ = scan.odom_pose;
  gate_last_time_ = scan.time;
  return true;
}

bool ScanGraph2D::hasMovedEnough(const Scan & scan) const
{
  // Karto's Mapper::HasMovedEnough(). Its time test (kSlamToolbox) accepts every scan that passes shouldProcess(),
  // which already required minimum_time_interval. Without it (kTwoStage) the travel or heading since the last
  // keyframe decides.
  const Scan & last = *scans_.back();
  if (cfg_.keyframe_gate == KeyframeGate::kSlamToolbox && scan.time - last.time >= cfg_.minimum_time_interval) {
    return true;
  }
  const gtsam::Pose2 a = last.odom_pose.compose(base_to_sensor_);
  const gtsam::Pose2 b = scan.odom_pose.compose(base_to_sensor_);
  const double dh = std::atan2(std::sin(b.theta() - a.theta()), std::cos(b.theta() - a.theta()));
  if (std::abs(dh) >= cfg_.minimum_travel_heading) return true;
  const double d2 = (b.translation() - a.translation()).squaredNorm();
  return d2 >= cfg_.minimum_travel_distance * cfg_.minimum_travel_distance - kTolerance;
}

std::vector<BaseScan> ScanGraph2D::asBase(const std::vector<int> & ids) const
{
  std::vector<BaseScan> out;
  out.reserve(ids.size());
  for (int id : ids) out.push_back({sensorPose(*scans_[id]), &scans_[id]->points});
  return out;
}

std::optional<gtsam::Pose2> ScanGraph2D::predict(const gtsam::Pose2 & odom) const
{
  if (scans_.empty()) return std::nullopt;
  const Scan & last = *scans_.back();
  return last.pose.compose(last.odom_pose.between(odom));
}

std::optional<ProcessResult> ScanGraph2D::process(const std::shared_ptr<Scan> & scan, const gtsam::Pose2 & initial_pose)
{
  if (!shouldProcess(*scan)) return std::nullopt;
  if (scans_.empty()) {
    scan->pose = initial_pose;
  } else {
    scan->pose = *predict(scan->odom_pose);
    if (!hasMovedEnough(*scan)) return std::nullopt;
  }

  Eigen::Vector2d sum = Eigen::Vector2d::Zero();
  for (const auto & p : scan->points) sum += p;
  scan->barycenter_local = scan->points.empty() ? Eigen::Vector2d::Zero() : Eigen::Vector2d(sum / scan->points.size());

  ProcessResult out;
  Eigen::Matrix3d cov = Eigen::Matrix3d::Identity();
  if (!scans_.empty()) cov = matchSequential(*scan, out);

  // A handful of points matches somewhere in any search window: such a scan gets no near-chain or loop link,
  // only its sequential and running links (with the window covariance, see matchSequential).
  const bool enough_points = static_cast<int>(scan->points.size()) >= cfg_.sequential_match_minimum_points;
  scan->id = static_cast<int>(scans_.size());
  scans_.push_back(scan);
  addEdges(*scan, cov, out, enough_points);
  addRunningScan(scan->id);
  if (cfg_.do_loop_closing && enough_points) tryCloseLoop(*scan, out);
  out.id = scan->id;
  return out;
}

Eigen::Matrix3d ScanGraph2D::matchSequential(Scan & scan, ProcessResult & out)
{
  const MatcherConfig & mc = sequential_.config();
  const double window_var = mc.search_space_dimension * mc.search_space_dimension;
  const double window_angle_var = std::max(
    mc.coarse_search_angle_offset * mc.coarse_search_angle_offset,
    4.0 * mc.coarse_angle_resolution * mc.coarse_angle_resolution);
  const std::vector<int> running(running_.begin(), running_.end());
  const auto base = asBase(running);
  MatchResult m;
  const bool enough_points = static_cast<int>(scan.points.size()) >= cfg_.sequential_match_minimum_points;
  if (enough_points) {
    const gtsam::Pose2 prediction = sensorPose(scan);
    m = sequential_.match(scan.points, prediction, base, true, true);
    if ((m.at_border_xy || m.at_border_theta) && m.response < cfg_.sequential_research_maximum_response) {
      // The penalty stays centred on the prediction: re-centred on the optimum it would let the estimate walk
      // along corridors. The better match under that penalty wins.
      out.sequential_research = true;
      const MatchResult again = sequential_.match(scan.points, m.sensor_pose, base, true, true, &prediction);
      if (penalizedResponse(again, prediction, mc) > penalizedResponse(m, prediction, mc)) m = again;
    }
    // Still on the border: the window truncates the near-best set, so its covariance is too small.
    if (m.at_border_xy) {
      m.covariance(0, 0) = std::max(m.covariance(0, 0), window_var);
      m.covariance(1, 1) = std::max(m.covariance(1, 1), window_var);
    }
    if (m.at_border_theta) m.covariance(2, 2) = std::max(m.covariance(2, 2), window_angle_var);
  }
  out.response = m.response;
  if (!enough_points || m.response < cfg_.sequential_match_minimum_response) {
    // Not trustworthy (few points, or nothing in the buffer matches): keep the odometry prediction, with
    // the search window as its uncertainty, so the keyframe stays connected without a confident wrong edge.
    out.sequential_fallback = true;
    return Eigen::Vector3d(window_var, window_var, window_angle_var).asDiagonal();
  }
  scan.pose = robotPoseFromSensor(m.sensor_pose);
  return m.covariance;
}

void ScanGraph2D::addEdges(Scan & scan, const Eigen::Matrix3d & cov, ProcessResult & out, bool link_near_chains)
{
  std::vector<gtsam::Pose2> means;
  std::vector<Eigen::Matrix3d> covs;
  if (scan.id > 0) {
    const gtsam::Pose2 sp = sensorPose(scan);
    linkScans(scan.id - 1, scan, sp, cov, Edge::Type::kSequential, out.response, out);
    means.push_back(sp);
    covs.push_back(cov);
    std::vector<int> running(running_.begin(), running_.end());
    linkChainToScan(running, scan, sp, cov, Edge::Type::kRunning, out.response, out);
  }

  for (const auto & chain : link_near_chains ? findNearChains(scan) : std::vector<std::vector<int>>{}) {
    if (static_cast<int>(chain.size()) < cfg_.loop_match_minimum_chain_size) continue;
    const MatchResult m = sequential_.match(scan.points, sensorPose(scan), asBase(chain), false, true);
    if (m.response > cfg_.link_match_minimum_response_fine - kTolerance) {
      means.push_back(m.sensor_pose);
      covs.push_back(m.covariance);
      const std::size_t before = out.edges.size();
      linkChainToScan(chain, scan, m.sensor_pose, m.covariance, Edge::Type::kNearChain, m.response, out);
      if (out.edges.size() > before) ++out.near_chain_links;
    }
  }

  if (!means.empty()) scan.pose = robotPoseFromSensor(weightedMean(means, covs));
}

void ScanGraph2D::linkScans(
  int from,
  Scan & to,
  const gtsam::Pose2 & sensor_mean,
  const Eigen::Matrix3d & cov,
  Edge::Type type,
  double response,
  ProcessResult & out)
{
  if (from == to.id || from < 0) return;
  if (!edge_set_.insert({from, to.id}).second) return;
  adjacency_[from].push_back(to.id);
  adjacency_[to.id].push_back(from);

  const gtsam::Pose2 & p1 = scans_[from]->pose;
  const gtsam::Pose2 p2 = robotPoseFromSensor(sensor_mean);
  Edge e;
  e.from = from;
  e.to = to.id;
  e.measurement = p1.between(p2);
  // The matcher's covariance is in map axes; express it in the `from` scan's frame.
  const double c = std::cos(p1.theta());
  const double s = std::sin(p1.theta());
  Eigen::Matrix3d R;
  R << c, s, 0, -s, c, 0, 0, 0, 1;
  e.covariance = R * cov * R.transpose();
  e.type = type;
  e.response = response;
  out.edges.push_back(e);
}

void ScanGraph2D::linkChainToScan(
  const std::vector<int> & chain,
  Scan & scan,
  const gtsam::Pose2 & sensor_mean,
  const Eigen::Matrix3d & cov,
  Edge::Type type,
  double response,
  ProcessResult & out,
  bool by_sensor_position)
{
  if (chain.empty()) return;
  const Eigen::Vector2d ref = position(scan, by_sensor_position);
  int closest = -1;
  double best = std::numeric_limits<double>::max();
  for (int id : chain) {
    const double d2 = (position(*scans_[id], by_sensor_position) - ref).squaredNorm();
    if (d2 < best) {
      best = d2;
      closest = id;
    }
  }
  const double max_d = cfg_.link_scan_maximum_distance;
  if (closest >= 0 && best < max_d * max_d + kTolerance) {
    linkScans(closest, scan, sensor_mean, cov, type, response, out);
  }
}

std::unordered_set<int> ScanGraph2D::findNearLinkedScans(const Scan & scan, double max_distance, bool by_sensor) const
{
  // Breadth-first walk over graph edges, only through scans within max_distance of `scan`.
  std::unordered_set<int> found;
  std::unordered_set<int> seen{scan.id};
  std::queue<int> todo;
  todo.push(scan.id);
  const Eigen::Vector2d ref = position(scan, by_sensor);
  const double max_sq = max_distance * max_distance - kTolerance;
  while (!todo.empty()) {
    const int v = todo.front();
    todo.pop();
    if ((position(*scans_[v], by_sensor) - ref).squaredNorm() > max_sq) continue;
    found.insert(v);
    auto it = adjacency_.find(v);
    if (it == adjacency_.end()) continue;
    for (int n : it->second) {
      if (seen.insert(n).second) todo.push(n);
    }
  }
  return found;
}

std::vector<std::vector<int>> ScanGraph2D::findNearChains(const Scan & scan) const
{
  std::vector<std::vector<int>> chains;
  const std::unordered_set<int> near = findNearLinkedScans(scan, cfg_.link_scan_maximum_distance);
  std::vector<int> near_sorted(near.begin(), near.end());
  std::sort(near_sorted.begin(), near_sorted.end());
  std::unordered_set<int> processed;
  const Eigen::Vector2d ref = referencePosition(scan);
  const double max_sq = cfg_.link_scan_maximum_distance * cfg_.link_scan_maximum_distance + kTolerance;
  const int n = static_cast<int>(scans_.size());
  for (int s : near_sorted) {
    if (s == scan.id || processed.count(s)) continue;
    processed.insert(s);
    std::deque<int> chain{s};
    bool valid = true;
    for (int c = s - 1; c >= 0; --c) {
      if (c == scan.id) valid = false;
      if ((referencePosition(*scans_[c]) - ref).squaredNorm() < max_sq) {
        chain.push_front(c);
        processed.insert(c);
      } else {
        break;
      }
    }
    for (int c = s + 1; c < n; ++c) {
      if (c == scan.id) valid = false;
      if ((referencePosition(*scans_[c]) - ref).squaredNorm() < max_sq) {
        chain.push_back(c);
        processed.insert(c);
      } else {
        break;
      }
    }
    if (valid) chains.emplace_back(chain.begin(), chain.end());
  }
  return chains;
}

std::vector<int> ScanGraph2D::findPossibleLoopClosure(const Scan & scan, std::size_t & start) const
{
  // A run of >= loop_match_minimum_chain_size consecutive earlier scans that are within the search
  // distance but have no graph path to `scan` through nearby scans.
  std::vector<int> chain;
  const bool by_sensor = cfg_.loop_by_sensor_position;
  const std::unordered_set<int> linked = findNearLinkedScans(scan, cfg_.loop_search_maximum_distance, by_sensor);
  const Eigen::Vector2d ref = position(scan, by_sensor);
  const double max_sq = cfg_.loop_search_maximum_distance * cfg_.loop_search_maximum_distance + kTolerance;
  for (; start < scans_.size(); ++start) {
    const Scan & c = *scans_[start];
    if ((position(c, by_sensor) - ref).squaredNorm() < max_sq) {
      if (linked.count(c.id)) {
        chain.clear();
      } else {
        chain.push_back(c.id);
      }
    } else {
      if (static_cast<int>(chain.size()) >= cfg_.loop_match_minimum_chain_size) return chain;
      chain.clear();
    }
  }
  return {};
}

void ScanGraph2D::tryCloseLoop(Scan & scan, ProcessResult & out)
{
  std::size_t start = 0;
  std::vector<int> chain = findPossibleLoopClosure(scan, start);
  while (!chain.empty()) {
    const auto base = asBase(chain);
    LoopAttempt attempt;
    attempt.chain_front = chain.front();
    attempt.chain_back = chain.back();
    const MatchResult coarse = loop_.match(scan.points, sensorPose(scan), base, false, cfg_.loop_match_anti_aliasing);
    attempt.coarse_response = coarse.response;
    attempt.coarse_covariance = coarse.covariance;
    if (
      coarse.response > cfg_.loop_match_minimum_response_coarse &&
      coarse.covariance(0, 0) < cfg_.loop_match_maximum_variance_coarse &&
      coarse.covariance(1, 1) < cfg_.loop_match_maximum_variance_coarse)
    {
      const MatchResult fine = sequential_.match(scan.points, coarse.sensor_pose, base, false, true);
      attempt.fine_response = fine.response;
      attempt.fine_covariance = fine.covariance;
      attempt.outcome = LoopAttempt::Outcome::kFineRejected;
      if (fine.response >= cfg_.loop_match_minimum_response_fine) {
        const gtsam::Pose2 before_pose = scan.pose;
        scan.pose = robotPoseFromSensor(fine.sensor_pose);
        const std::size_t before = out.edges.size();
        const Eigen::Matrix3d cov =
          cfg_.loop_edge_coarse_covariance ? loopEdgeCovariance(fine.covariance, coarse.covariance) : fine.covariance;
        linkChainToScan(
          chain, scan, fine.sensor_pose, cov, Edge::Type::kLoop, fine.response, out, cfg_.loop_by_sensor_position);
        if (out.edges.size() > before) {
          ++out.loop_closures;
          attempt.outcome = LoopAttempt::Outcome::kLinked;
        } else {
          // Not linked: no constraint is behind the pose change. (slam_toolbox's re-solve after a closure
          // overwrites it as well.)
          scan.pose = before_pose;
          ++out.unlinked_loop_matches;
          attempt.outcome = LoopAttempt::Outcome::kUnlinked;
        }
      }
    }
    out.loop_attempts.push_back(attempt);
    chain = findPossibleLoopClosure(scan, start);
  }
}

void ScanGraph2D::addRunningScan(int id)
{
  running_.push_back(id);
  const double max_sq = cfg_.scan_buffer_maximum_scan_distance * cfg_.scan_buffer_maximum_scan_distance - kTolerance;
  while (!running_.empty()) {
    const gtsam::Pose2 f = sensorPose(*scans_[running_.front()]);
    const gtsam::Pose2 b = sensorPose(*scans_[running_.back()]);
    const double d2 = (f.translation() - b.translation()).squaredNorm();
    if (static_cast<int>(running_.size()) > cfg_.scan_buffer_size || d2 > max_sq) {
      running_.pop_front();
    } else {
      break;
    }
  }
}

void ScanGraph2D::applyPoses(const std::unordered_map<int, gtsam::Pose2> & poses)
{
  int newest = -1;
  for (const auto & [id, p] : poses) {
    if (id >= 0 && id < static_cast<int>(scans_.size()) && id > newest) newest = id;
  }
  if (newest < 0) return;
  const gtsam::Pose2 old_newest = scans_[newest]->pose;
  for (const auto & [id, p] : poses) {
    if (id >= 0 && id < static_cast<int>(scans_.size())) scans_[id]->pose = p;
  }
  const gtsam::Pose2 & new_newest = scans_[newest]->pose;
  for (std::size_t i = newest + 1; i < scans_.size(); ++i) {
    scans_[i]->pose = new_newest.compose(old_newest.between(scans_[i]->pose));
  }
}

std::vector<std::pair<double, double>> keyframeSpacingSpeedRanges(const GraphConfig & cfg, double spacing)
{
  const double inf = std::numeric_limits<double>::infinity();
  const double d = cfg.minimum_travel_distance;
  const double t = cfg.minimum_time_interval;
  const double step_min = std::sqrt(0.8) * d;  // node-level step at low speed (shouldProcess)
  // Highest speed whose time-limited node-level step (speed x t) is <= s.
  const auto top = [t, inf](double s) { return t > 0.0 ? s / t : inf; };
  std::vector<std::pair<double, double>> out;
  if (cfg.keyframe_gate == KeyframeGate::kSlamToolbox) {
    if (spacing >= step_min) out.emplace_back(0.0, top(spacing));
    return out;
  }
  // kTwoStage: below v_gate a node-level step (max(step_min, speed x t) < d) is rejected and the next one passes.
  const double v_gate = top(d);
  if (2.0 * step_min <= spacing) out.emplace_back(0.0, std::min(top(0.5 * spacing), v_gate));
  // At and above v_gate every node-level step is a keyframe: speed x t.
  if (t > 0.0 && spacing >= d) {
    if (!out.empty() && out.back().second >= v_gate) {
      out.back().second = top(spacing);
    } else {
      out.emplace_back(v_gate, top(spacing));
    }
  }
  return out;
}

void KeyframeSpacingMeter::addScan(double time, const gtsam::Pose2 & odom)
{
  if (last_odom_ && time > last_time_) {
    const double dt = time - last_time_;
    if ((odom.translation() - last_odom_->translation()).norm() > kStandstillSpeed * dt) moving_ += dt;
  }
  last_odom_ = odom;
  last_time_ = time;
}

bool KeyframeSpacingMeter::keyframe()
{
  if (!last_odom_) return false;
  const bool known = keyframe_odom_.has_value();
  if (known) {
    const double d = (last_odom_->translation() - keyframe_odom_->translation()).norm();
    spacing_ = spacing_ < 0.0 ? d : 0.9 * spacing_ + 0.1 * d;
    interval_ = interval_ < 0.0 ? moving_ : 0.9 * interval_ + 0.1 * moving_;
  }
  keyframe_odom_ = last_odom_;
  moving_ = 0.0;
  return known;
}

void KeyframeSpacingMeter::reset()
{
  last_odom_.reset();
  keyframe_odom_.reset();
  last_time_ = 0.0;
  moving_ = 0.0;
  spacing_ = -1.0;
  interval_ = -1.0;
}

}  // namespace eidos::scan2d
