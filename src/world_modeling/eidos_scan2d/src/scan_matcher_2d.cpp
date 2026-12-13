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

#include "eidos_scan2d/scan_matcher_2d.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace eidos::scan2d
{
namespace
{
constexpr double kTolerance = 1e-6;
constexpr double kMaxVariance = 500.0;
constexpr double kPenaltyGain = 0.2;

inline bool nearlyEqual(double a, double b)
{
  return std::abs(a - b) < kTolerance;
}

inline double normalizeAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}
}  // namespace

double distancePenalty(double squared_distance, const MatcherConfig & cfg)
{
  return std::max(1.0 - kPenaltyGain * squared_distance / cfg.distance_variance_penalty, cfg.minimum_distance_penalty);
}

double anglePenalty(double angle_difference, const MatcherConfig & cfg)
{
  return std::max(
    1.0 - kPenaltyGain * angle_difference * angle_difference / cfg.angle_variance_penalty, cfg.minimum_angle_penalty);
}

double penalizedResponse(const MatchResult & result, const gtsam::Pose2 & center, const MatcherConfig & cfg)
{
  const double dx = result.sensor_pose.x() - center.x();
  const double dy = result.sensor_pose.y() - center.y();
  const double dth = normalizeAngle(result.sensor_pose.theta() - center.theta());
  return result.response * distancePenalty(dx * dx + dy * dy, cfg) * anglePenalty(dth, cfg);
}

// Port of Karto's ScanMatcher::FindValidPoints().
Points2 findValidPoints(const Points2 & pts, const Eigen::Vector2d & viewpoint)
{
  // Walk the scan in angular order; every time the walk has moved more than 10 cm, test on which side
  // of the line (previous anchor -> viewpoint) the new point lies. Segments that sweep clockwise as seen
  // from the viewpoint belong to surfaces facing away from it and are dropped.
  constexpr double kMinSquareDistance = 0.1 * 0.1;
  Points2 valid;
  if (pts.empty()) return valid;
  valid.reserve(pts.size());
  Eigen::Vector2d first = pts.front();
  std::size_t trailing = 0;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const Eigen::Vector2d & p = pts[i];
    if ((first - p).squaredNorm() > kMinSquareDistance) {
      const double a = viewpoint.y() - first.y();
      const double b = first.x() - viewpoint.x();
      const double c = first.y() * viewpoint.x() - first.x() * viewpoint.y();
      const double ss = p.x() * a + p.y() * b + c;
      first = p;
      if (ss < 0.0) {
        trailing = i;
      } else {
        for (; trailing < i; ++trailing) valid.push_back(pts[trailing]);
      }
    }
  }
  return valid;
}

Points2 scanToPoints(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max,
  const gtsam::Pose3 & laser_in_base,
  const gtsam::Pose2 & base_to_sensor,
  std::vector<std::size_t> * used)
{
  Points2 pts;
  pts.reserve(ranges.size());
  if (used) {
    used->clear();
    used->reserve(ranges.size());
  }
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r <= 0.0 || r < range_min || r > range_max) continue;
    const double a = angle_min + static_cast<double>(i) * angle_increment;
    const gtsam::Point3 pb = laser_in_base.transformFrom(gtsam::Point3(r * std::cos(a), r * std::sin(a), 0.0));
    pts.push_back(base_to_sensor.transformTo(gtsam::Point2(pb.x(), pb.y())));
    if (used) used->push_back(i);
  }
  const bool upside_down = laser_in_base.rotation().matrix()(2, 2) < 0.0;
  if (upside_down != (angle_increment < 0.0)) {
    std::reverse(pts.begin(), pts.end());
    if (used) std::reverse(used->begin(), used->end());
  }
  return pts;
}

ScanMatcher2D::ScanMatcher2D(const MatcherConfig & config)
: cfg_(config)
, res_(config.search_space_resolution)
{
  // The smear must be between half a cell and ten cells wide to be meaningful.
  cfg_.smear_deviation = std::clamp(cfg_.smear_deviation, 0.5 * res_, 10.0 * res_);
  side_ = static_cast<int>(std::lround(cfg_.search_space_dimension / res_)) + 1;
  const int margin = static_cast<int>(std::ceil(cfg_.range_threshold / res_));
  roi_ = side_ + 2 * margin;
  kernel_half_ = static_cast<int>(std::lround(2.0 * cfg_.smear_deviation / res_));
  border_ = kernel_half_ + 1;
  width_ = roi_ + 2 * border_;
  grid_.assign(static_cast<std::size_t>(width_) * width_, 0);

  const int k = 2 * kernel_half_ + 1;
  kernel_.resize(static_cast<std::size_t>(k) * k);
  for (int j = -kernel_half_; j <= kernel_half_; ++j) {
    for (int i = -kernel_half_; i <= kernel_half_; ++i) {
      const double d = std::hypot(i * res_, j * res_) / cfg_.smear_deviation;
      kernel_[(j + kernel_half_) * k + (i + kernel_half_)] =
        static_cast<std::uint8_t>(std::lround(100.0 * std::exp(-0.5 * d * d)));
    }
  }
}

int ScanMatcher2D::cellX(double x) const
{
  return static_cast<int>(std::lround((x - offset_.x()) / res_)) + border_;
}

int ScanMatcher2D::cellY(double y) const
{
  return static_cast<int>(std::lround((y - offset_.y()) / res_)) + border_;
}

void ScanMatcher2D::resetGrid(const Eigen::Vector2d & center)
{
  offset_ = center - Eigen::Vector2d::Constant(0.5 * (roi_ - 1) * res_);
  std::fill(grid_.begin(), grid_.end(), 0);
}

void ScanMatcher2D::addPoint(const Eigen::Vector2d & w)
{
  const int cx = cellX(w.x());
  const int cy = cellY(w.y());
  if (cx - border_ < 0 || cx - border_ >= roi_ || cy - border_ < 0 || cy - border_ >= roi_) return;
  const std::size_t idx = static_cast<std::size_t>(cy) * width_ + cx;
  if (grid_[idx] == 100) return;
  grid_[idx] = 100;
  const int k = 2 * kernel_half_ + 1;
  for (int j = -kernel_half_; j <= kernel_half_; ++j) {
    std::uint8_t * row = &grid_[static_cast<std::size_t>(cy + j) * width_ + cx];
    const std::uint8_t * krow = &kernel_[(j + kernel_half_) * k + kernel_half_];
    for (int i = -kernel_half_; i <= kernel_half_; ++i) {
      if (krow[i] > row[i]) row[i] = krow[i];
    }
  }
}

void ScanMatcher2D::addScans(const std::vector<BaseScan> & base, const Eigen::Vector2d & viewpoint)
{
  Points2 world;
  for (const auto & b : base) {
    if (!b.points) continue;
    world.clear();
    world.reserve(b.points->size());
    for (const auto & p : *b.points) world.push_back(b.sensor_pose.transformFrom(gtsam::Point2(p)));
    for (const auto & w : findValidPoints(world, viewpoint)) addPoint(w);
  }
}

void ScanMatcher2D::maxPoolGrid()
{
  // 3x3 max filter, separable: rows into pool_rows_, then columns back into grid_.
  const int w = width_;
  pool_rows_.resize(grid_.size());
  for (int y = 0; y < w; ++y) {
    const std::uint8_t * g = &grid_[static_cast<std::size_t>(y) * w];
    std::uint8_t * r = &pool_rows_[static_cast<std::size_t>(y) * w];
    r[0] = std::max(g[0], g[1]);
    for (int x = 1; x < w - 1; ++x) r[x] = std::max({g[x - 1], g[x], g[x + 1]});
    r[w - 1] = std::max(g[w - 2], g[w - 1]);
  }
  for (int y = 0; y < w; ++y) {
    const std::uint8_t * a = &pool_rows_[static_cast<std::size_t>(std::max(y - 1, 0)) * w];
    const std::uint8_t * b = &pool_rows_[static_cast<std::size_t>(y) * w];
    const std::uint8_t * c = &pool_rows_[static_cast<std::size_t>(std::min(y + 1, w - 1)) * w];
    std::uint8_t * g = &grid_[static_cast<std::size_t>(y) * w];
    for (int x = 0; x < w; ++x) g[x] = std::max({a[x], b[x], c[x]});
  }
}

void ScanMatcher2D::computeOffsets(const Points2 & pts, const std::vector<double> & angles)
{
  offsets_.resize(angles.size());
  for (std::size_t k = 0; k < angles.size(); ++k) {
    const double c = std::cos(angles[k]);
    const double s = std::sin(angles[k]);
    auto & off = offsets_[k];
    off.resize(pts.size());
    for (std::size_t i = 0; i < pts.size(); ++i) {
      const double qx = c * pts[i].x() - s * pts[i].y();
      const double qy = s * pts[i].x() + c * pts[i].y();
      off[i] = static_cast<int>(std::lround(qy / res_)) * width_ + static_cast<int>(std::lround(qx / res_));
    }
  }
}

double ScanMatcher2D::responseAt(int cell, std::size_t angle_index) const
{
  const auto & off = offsets_[angle_index];
  const std::uint8_t * g = grid_.data() + cell;
  long sum = 0;  // NOLINT(runtime/int)
  for (int o : off) sum += g[o];
  return static_cast<double>(sum) / (static_cast<double>(n_points_) * 100.0);
}

ScanMatcher2D::Search ScanMatcher2D::correlate(
  const Points2 & pts,
  const gtsam::Pose2 & center,
  double pos_offset,
  double pos_step,
  double angle_offset,
  double angle_step,
  bool penalize,
  bool fine,
  const gtsam::Pose2 & penalty_center)
{
  const int nx = static_cast<int>(std::lround(2.0 * pos_offset / pos_step)) + 1;
  const int ny = nx;
  const int na = static_cast<int>(std::lround(2.0 * angle_offset / angle_step)) + 1;
  std::vector<double> angles(na);
  for (int k = 0; k < na; ++k) angles[k] = center.theta() - angle_offset + k * angle_step;
  computeOffsets(pts, angles);

  std::vector<int> cells(static_cast<std::size_t>(nx) * ny);
  for (int iy = 0; iy < ny; ++iy) {
    const double y = center.y() - pos_offset + iy * pos_step;
    for (int ix = 0; ix < nx; ++ix) {
      const double x = center.x() - pos_offset + ix * pos_step;
      cells[iy * nx + ix] = cellY(y) * width_ + cellX(x);
    }
  }

  const std::size_t plane = static_cast<std::size_t>(nx) * ny;
  std::vector<double> resp(plane * na);
  const double pen_dx = center.x() - penalty_center.x();
  const double pen_dy = center.y() - penalty_center.y();
#pragma omp parallel for schedule(static)
  for (int k = 0; k < na; ++k) {
    double da = angles[k] - penalty_center.theta();
    if (std::abs(da) > M_PI) da = normalizeAngle(da);
    const double angle_penalty = anglePenalty(da, cfg_);
    for (int iy = 0; iy < ny; ++iy) {
      const double y = -pos_offset + iy * pos_step + pen_dy;
      for (int ix = 0; ix < nx; ++ix) {
        const double x = -pos_offset + ix * pos_step + pen_dx;
        double r = responseAt(cells[iy * nx + ix], k);
        if (penalize && !nearlyEqual(r, 0.0)) r *= distancePenalty(x * x + y * y, cfg_) * angle_penalty;
        resp[k * plane + iy * nx + ix] = r;
      }
    }
  }

  Search out;
  out.best = -1.0;
  if (!fine) search_probs_.assign(plane, 0.0);
  for (int k = 0; k < na; ++k) {
    for (std::size_t c = 0; c < plane; ++c) {
      const double r = resp[k * plane + c];
      if (!fine && r > search_probs_[c]) search_probs_[c] = r;
      if (r > out.best) out.best = r;
    }
  }

  // Average every pose that ties with the best one (exact symmetry resolves to the middle).
  double sx = 0.0, sy = 0.0, ss = 0.0, sc = 0.0;
  int n = 0;
  for (int k = 0; k < na; ++k) {
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        if (!nearlyEqual(resp[k * plane + iy * nx + ix], out.best)) continue;
        sx += center.x() - pos_offset + ix * pos_step;
        sy += center.y() - pos_offset + iy * pos_step;
        ss += std::sin(angles[k]);
        sc += std::cos(angles[k]);
        ++n;
      }
    }
  }
  out.mean = gtsam::Pose2(sx / n, sy / n, std::atan2(ss, sc));

  if (!fine) {
    // Positional covariance from the spread of near-best responses, scaled by 1 / best.
    out.cov.setZero();
    if (out.best < kTolerance) {
      out.cov(0, 0) = kMaxVariance;
      out.cov(1, 1) = kMaxVariance;
    } else {
      const double dx = out.mean.x() - center.x();
      const double dy = out.mean.y() - center.y();
      double norm = 0.0, vxx = 0.0, vxy = 0.0, vyy = 0.0;
      for (int iy = 0; iy < ny; ++iy) {
        const double y = -pos_offset + iy * pos_step;
        for (int ix = 0; ix < nx; ++ix) {
          const double x = -pos_offset + ix * pos_step;
          const double r = search_probs_[iy * nx + ix];
          if (r >= out.best - 0.1) {
            norm += r;
            vxx += (x - dx) * (x - dx) * r;
            vxy += (x - dx) * (y - dy) * r;
            vyy += (y - dy) * (y - dy) * r;
          }
        }
      }
      if (norm > kTolerance) {
        const double floor_var = 0.1 * pos_step * pos_step;
        const double m = 1.0 / out.best;
        out.cov(0, 0) = std::max(vxx / norm, floor_var) * m;
        out.cov(0, 1) = out.cov(1, 0) = (vxy / norm) * m;
        out.cov(1, 1) = std::max(vyy / norm, floor_var) * m;
      }
    }
    out.cov(2, 2) = 4.0 * angle_step * angle_step;
    if (out.cov(0, 0) == 0.0) out.cov(0, 0) = kMaxVariance;
    if (out.cov(1, 1) == 0.0) out.cov(1, 1) = kMaxVariance;
  } else {
    // Angular variance from the unpenalised responses at the best position.
    const double best_angle = center.theta() + normalizeAngle(out.mean.theta() - center.theta());
    const int cell = cellY(out.mean.y()) * width_ + cellX(out.mean.x());
    double norm = 0.0, s = 0.0;
    for (int k = 0; k < na; ++k) {
      const double r = responseAt(cell, k);
      if (r >= out.best - 0.1) {
        norm += r;
        s += (angles[k] - best_angle) * (angles[k] - best_angle) * r;
      }
    }
    double var;
    if (norm > kTolerance) {
      if (s < kTolerance) s = angle_step * angle_step;
      var = s / norm;
    } else {
      var = 1000.0 * angle_step * angle_step;
    }
    out.cov(2, 2) = var;
  }
  return out;
}

MatchResult ScanMatcher2D::match(
  const Points2 & scan_points,
  const gtsam::Pose2 & guess,
  const std::vector<BaseScan> & base,
  bool penalize,
  bool refine,
  const gtsam::Pose2 * penalty_center)
{
  const gtsam::Pose2 pc = penalty_center ? *penalty_center : guess;
  MatchResult out;
  out.sensor_pose = guess;
  Points2 pts;
  pts.reserve(scan_points.size());
  const double max_sq = cfg_.range_threshold * cfg_.range_threshold;
  for (const auto & p : scan_points) {
    if (p.allFinite() && p.squaredNorm() <= max_sq) pts.push_back(p);
  }
  if (pts.empty()) {
    out.covariance =
      Eigen::Vector3d(kMaxVariance, kMaxVariance, 4.0 * std::pow(cfg_.coarse_angle_resolution, 2)).asDiagonal();
    return out;
  }
  n_points_ = pts.size();
  resetGrid(Eigen::Vector2d(guess.x(), guess.y()));
  addScans(base, Eigen::Vector2d(guess.x(), guess.y()));
  if (cfg_.max_pool_grid) maxPoolGrid();

  const double pos_offset = 0.5 * (side_ - 1) * res_;
  const double pos_step = 2.0 * res_;
  double angle_offset = cfg_.coarse_search_angle_offset;
  Search coarse =
    correlate(pts, guess, pos_offset, pos_step, angle_offset, cfg_.coarse_angle_resolution, penalize, false, pc);

  if (cfg_.use_response_expansion && nearlyEqual(coarse.best, 0.0)) {
    for (int i = 0; i < 3; ++i) {
      angle_offset += 20.0 * M_PI / 180.0;
      coarse =
        correlate(pts, guess, pos_offset, pos_step, angle_offset, cfg_.coarse_angle_resolution, penalize, false, pc);
      if (!nearlyEqual(coarse.best, 0.0)) break;
    }
  }

  // An optimum on the outermost lattice row / column / heading may only be the window's edge.
  // (Only for windows wider than one lattice node.)
  const double pos_edge = pos_offset - 0.5 * pos_step;
  const double angle_edge = angle_offset - 0.5 * cfg_.coarse_angle_resolution;
  out.at_border_xy = pos_edge > 0.0 && (std::abs(coarse.mean.x() - guess.x()) > pos_edge ||
                                        std::abs(coarse.mean.y() - guess.y()) > pos_edge);
  out.at_border_theta = angle_edge > 0.0 && std::abs(normalizeAngle(coarse.mean.theta() - guess.theta())) > angle_edge;
  out.sensor_pose = coarse.mean;
  out.covariance = coarse.cov;
  double best = coarse.best;
  if (refine) {
    const Search f = correlate(
      pts,
      coarse.mean,
      res_,
      res_,
      0.5 * cfg_.coarse_angle_resolution,
      cfg_.fine_search_angle_offset,
      penalize,
      true,
      coarse.mean);
    out.sensor_pose = f.mean;
    out.covariance(2, 2) = f.cov(2, 2);
    best = f.best;
    if (cfg_.max_pool_grid) {
      // The coarse headings can lie half a step off the true one; far points then miss, which changes the
      // positional variance. Take it from a coarse pass whose headings run through the refined one.
      const Search c = correlate(
        pts,
        gtsam::Pose2(guess.x(), guess.y(), f.mean.theta()),
        pos_offset,
        pos_step,
        cfg_.coarse_search_angle_offset,
        cfg_.coarse_angle_resolution,
        penalize,
        false,
        pc);
      out.covariance.topLeftCorner<2, 2>() = c.cov.topLeftCorner<2, 2>();
    }
  }
  out.response = std::min(best, 1.0);
  return out;
}

}  // namespace eidos::scan2d
