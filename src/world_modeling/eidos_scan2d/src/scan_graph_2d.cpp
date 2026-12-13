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
}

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

ScanGraph2D::ScanGraph2D(const GraphConfig & config, const gtsam::Pose2 & base_to_sensor)
: cfg_(config)
, base_to_sensor_(base_to_sensor)
, sequential_(config.sequential)
, loop_(config.loop)
{}

void ScanGraph2D::reset()
{
  scans_.clear();
  running_.clear();
  adjacency_.clear();
  edge_set_.clear();
  gate_last_odom_.reset();
  gate_last_time_ = -1.0;
}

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
  const Scan & last = *scans_.back();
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
  if (!scans_.empty()) {
    std::vector<int> running(running_.begin(), running_.end());
    const MatchResult m = sequential_.match(scan->points, sensorPose(*scan), asBase(running), true, true);
    scan->pose = robotPoseFromSensor(m.sensor_pose);
    cov = m.covariance;
    out.response = m.response;
  }

  scan->id = static_cast<int>(scans_.size());
  scans_.push_back(scan);
  addEdges(*scan, cov, out);
  addRunningScan(scan->id);
  if (cfg_.do_loop_closing) tryCloseLoop(*scan, out);
  out.id = scan->id;
  return out;
}

void ScanGraph2D::addEdges(Scan & scan, const Eigen::Matrix3d & cov, ProcessResult & out)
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

  for (const auto & chain : findNearChains(scan)) {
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
    const MatchResult coarse = loop_.match(scan.points, sensorPose(scan), base, false, false);
    if (
      coarse.response > cfg_.loop_match_minimum_response_coarse &&
      coarse.covariance(0, 0) < cfg_.loop_match_maximum_variance_coarse &&
      coarse.covariance(1, 1) < cfg_.loop_match_maximum_variance_coarse)
    {
      const MatchResult fine = sequential_.match(scan.points, coarse.sensor_pose, base, false, true);
      if (fine.response >= cfg_.loop_match_minimum_response_fine) {
        const gtsam::Pose2 before_pose = scan.pose;
        scan.pose = robotPoseFromSensor(fine.sensor_pose);
        const std::size_t before = out.edges.size();
        linkChainToScan(
          chain,
          scan,
          fine.sensor_pose,
          fine.covariance,
          Edge::Type::kLoop,
          fine.response,
          out,
          cfg_.loop_by_sensor_position);
        if (out.edges.size() > before) {
          ++out.loop_closures;
        } else {
          // Not linked: the pose change has no constraint behind it. slam_toolbox's re-solve after the
          // closure overwrites it with the graph's estimate; do the same instead of keeping an orphan jump.
          scan.pose = before_pose;
          ++out.unlinked_loop_matches;
        }
      }
    }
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

}  // namespace eidos::scan2d
