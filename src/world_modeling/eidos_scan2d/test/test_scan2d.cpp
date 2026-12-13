// Copyright (c) 2025-present WATonomous. All rights reserved.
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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "eidos_scan2d/scan_graph_2d.hpp"
#include "eidos_scan2d/scan_matcher_2d.hpp"

using eidos::scan2d::BaseScan;
using eidos::scan2d::GraphConfig;
using eidos::scan2d::MatcherConfig;
using eidos::scan2d::Points2;
using eidos::scan2d::Scan;
using eidos::scan2d::ScanGraph2D;
using eidos::scan2d::ScanMatcher2D;

namespace
{

struct Segment
{
  Eigen::Vector2d a, b;
};

/// A rectangular corridor ring: outer box 20 x 12 m, inner box 16 x 8 m (2 m wide corridors),
/// with a few bumps on the walls so corridors are not perfectly featureless.
std::vector<Segment> world()
{
  auto box = [](double x0, double y0, double x1, double y1) {
    return std::vector<Segment>{{{x0, y0}, {x1, y0}}, {{x1, y0}, {x1, y1}}, {{x1, y1}, {x0, y1}}, {{x0, y1}, {x0, y0}}};
  };
  std::vector<Segment> w = box(-2, -2, 18, 10);
  for (const auto & s : box(0, 0, 16, 8)) w.push_back(s);
  for (const auto & s : box(5, -2, 5.6, -1.6)) w.push_back(s);  // pillar on the bottom outer wall
  for (const auto & s : box(17.5, 4, 18, 5)) w.push_back(s);  // pillar on the right outer wall
  for (const auto & s : box(9, 9.5, 10, 10)) w.push_back(s);  // pillar on the top outer wall
  for (const auto & s : box(-2, 2, -1.6, 2.8)) w.push_back(s);  // pillar on the left outer wall
  return w;
}

/// Ray-cast a 270 deg, 0.5 deg-step scan from a sensor pose; returns points in the sensor frame.
Points2 simulate(const gtsam::Pose2 & sensor, const std::vector<Segment> & segs, double max_range = 20.0)
{
  Points2 pts;
  for (double a = -0.75 * M_PI; a <= 0.75 * M_PI + 1e-9; a += M_PI / 360.0) {
    const double ga = sensor.theta() + a;
    const Eigen::Vector2d o(sensor.x(), sensor.y());
    const Eigen::Vector2d d(std::cos(ga), std::sin(ga));
    double best = std::numeric_limits<double>::infinity();
    for (const auto & s : segs) {
      const Eigen::Vector2d e = s.b - s.a;
      const double den = d.x() * e.y() - d.y() * e.x();
      if (std::abs(den) < 1e-12) continue;
      const Eigen::Vector2d w = s.a - o;
      const double t = (w.x() * e.y() - w.y() * e.x()) / den;
      const double u = (w.x() * d.y() - w.y() * d.x()) / den;
      if (t > 0.05 && u >= 0.0 && u <= 1.0) best = std::min(best, t);
    }
    if (best <= max_range) pts.emplace_back(best * std::cos(a), best * std::sin(a));
  }
  return pts;
}

/// Ground-truth lap around the ring through the corridor centre line (y=-1, x=17, y=9, x=-1).
std::vector<gtsam::Pose2> lap(double step)
{
  std::vector<gtsam::Pose2> out;
  const std::vector<Eigen::Vector2d> corners{{-1, -1}, {17, -1}, {17, 9}, {-1, 9}, {-1, -1}};
  for (std::size_t c = 0; c + 1 < corners.size(); ++c) {
    const Eigen::Vector2d a = corners[c], b = corners[c + 1];
    const double len = (b - a).norm();
    const double th = std::atan2(b.y() - a.y(), b.x() - a.x());
    for (double s = 0.0; s < len - 1e-9; s += step)
      out.emplace_back(a.x() + (b.x() - a.x()) * s / len, a.y() + (b.y() - a.y()) * s / len, th);
  }
  return out;
}

}  // namespace

TEST(ScanMatcher2D, RecoversOffsetFromGuess)
{
  const auto segs = world();
  const gtsam::Pose2 base_pose(3.0, -1.0, 0.0);
  const gtsam::Pose2 truth(3.6, -0.9, 0.08);
  const Points2 base_pts = simulate(base_pose, segs);
  const Points2 scan_pts = simulate(truth, segs);

  MatcherConfig cfg;
  ScanMatcher2D matcher(cfg);
  const gtsam::Pose2 guess(3.5, -1.0, 0.0);  // 0.1 m / 0.1 m / 4.6 deg off
  const auto r = matcher.match(scan_pts, guess, {BaseScan{base_pose, &base_pts}}, true, true);
  EXPECT_NEAR(r.sensor_pose.x(), truth.x(), 0.03);
  EXPECT_NEAR(r.sensor_pose.y(), truth.y(), 0.02);
  EXPECT_NEAR(r.sensor_pose.theta(), truth.theta(), 0.01);
  EXPECT_GT(r.response, 0.5);
  EXPECT_GT(r.covariance(0, 0), 0.0);
  EXPECT_GT(r.covariance(2, 2), 0.0);
}

TEST(ScanMatcher2D, EmptyScanReturnsGuessWithHugeVariance)
{
  ScanMatcher2D matcher(MatcherConfig{});
  const Points2 none;
  const auto r = matcher.match(none, gtsam::Pose2(1, 2, 0.3), {}, true, true);
  EXPECT_DOUBLE_EQ(r.response, 0.0);
  EXPECT_DOUBLE_EQ(r.sensor_pose.x(), 1.0);
  EXPECT_GT(r.covariance(0, 0), 100.0);
}

TEST(ScanGraph2D, ClosesLoopOnSecondLapDespiteHeadingDrift)
{
  const auto segs = world();
  GraphConfig cfg;
  ScanGraph2D graph(cfg, gtsam::Pose2());

  // Two laps; odometry has a 0.5 deg/m heading drift and 2 % over-read distance.
  std::vector<gtsam::Pose2> truth = lap(0.25);
  const std::size_t one_lap = truth.size();
  const auto second = lap(0.25);
  truth.insert(truth.end(), second.begin(), second.end());

  gtsam::Pose2 odom = truth.front();
  double t = 0.0;
  int loop_edges = 0;
  double worst_loop_error = 0.0;
  std::vector<gtsam::Pose2> truth_of_id;
  for (std::size_t i = 0; i < truth.size(); ++i) {
    if (i > 0) {
      const gtsam::Pose2 d = truth[i - 1].between(truth[i]);
      const double dist = d.translation().norm();
      odom = odom.compose(gtsam::Pose2(d.x() * 1.02, d.y() * 1.02, d.theta() + 0.5 * M_PI / 180.0 * dist));
    }
    t += 0.5;
    auto scan = std::make_shared<Scan>();
    scan->time = t;
    scan->odom_pose = odom;
    scan->points = simulate(truth[i], segs);
    const auto res = graph.process(scan, truth.front());
    if (!res) continue;
    truth_of_id.push_back(truth[i]);
    for (const auto & e : res->edges) {
      // Every edge must agree with ground truth.
      const gtsam::Pose2 expected = truth_of_id[e.from].between(truth_of_id[e.to]);
      const double err = (e.measurement.translation() - expected.translation()).norm();
      if (e.type == eidos::scan2d::Edge::Type::kLoop) {
        ++loop_edges;
        worst_loop_error = std::max(worst_loop_error, err);
      }
      EXPECT_LT(err, 0.15) << "edge " << e.from << " -> " << e.to;
    }
  }
  EXPECT_GT(graph.scans().size(), one_lap / 3);
  EXPECT_GE(loop_edges, 1);
  EXPECT_LT(worst_loop_error, 0.1);
}

TEST(ScanGraph2D, GatesOnTravel)
{
  const auto segs = world();
  ScanGraph2D graph(GraphConfig{}, gtsam::Pose2());
  int accepted = 0;
  for (int i = 0; i < 20; ++i) {
    auto scan = std::make_shared<Scan>();
    scan->time = i * 1.0;
    scan->odom_pose = gtsam::Pose2(0.1 * i, -1.0, 0.0);  // 10 cm per scan
    scan->points = simulate(gtsam::Pose2(0.1 * i, -1.0, 0.0), segs);
    if (graph.process(scan, gtsam::Pose2(0, -1, 0))) ++accepted;
  }
  // First scan plus one every ~0.5 m over 1.9 m of travel.
  EXPECT_GE(accepted, 3);
  EXPECT_LE(accepted, 5);
}
