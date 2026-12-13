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
#include <cstdio>
#include <Eigen/Dense>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "eidos_scan2d/input_checks.hpp"
#include "eidos_scan2d/scan_graph_2d.hpp"
#include "eidos_scan2d/scan_matcher_2d.hpp"

using eidos::scan2d::BaseScan;
using eidos::scan2d::GraphConfig;
using eidos::scan2d::LoopAttempt;
using eidos::scan2d::MatcherConfig;
using eidos::scan2d::Points2;
using eidos::scan2d::ProcessResult;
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

/// Ranges of a 270 deg, 0.5 deg-step scan, counter-clockwise from -135 deg (inf = no return).
std::vector<float> simulateRanges(const gtsam::Pose2 & sensor, const std::vector<Segment> & segs)
{
  std::vector<float> ranges;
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
    ranges.push_back(static_cast<float>(best));
  }
  return ranges;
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

/// The loop matcher as the plugin configures it (loop_search_space_dimension 8 m, resolution 5 cm, smear 3 cm).
GraphConfig shippedLoopConfig()
{
  GraphConfig cfg;
  cfg.loop.search_space_dimension = 8.0;
  cfg.loop.search_space_resolution = 0.05;
  cfg.loop.smear_deviation = 0.03;
  return cfg;
}

/// Two laps of the ring at 0.25 m steps, one scan per 0.5 s; odometry with a 0.5 deg/m heading drift and 2 %
/// over-read distance. thin(i) may shorten the scan of step i. Returns the result of every keyframe.
std::vector<ProcessResult> runTwoLaps(
  ScanGraph2D & graph, const std::function<void(std::size_t, std::size_t, Points2 &)> & thin = {})
{
  const auto segs = world();
  std::vector<gtsam::Pose2> truth = lap(0.25);
  const std::size_t one_lap = truth.size();
  const auto second = lap(0.25);
  truth.insert(truth.end(), second.begin(), second.end());
  std::vector<ProcessResult> out;
  gtsam::Pose2 odom = truth.front();
  for (std::size_t i = 0; i < truth.size(); ++i) {
    if (i > 0) {
      const gtsam::Pose2 d = truth[i - 1].between(truth[i]);
      const double dist = d.translation().norm();
      odom = odom.compose(gtsam::Pose2(d.x() * 1.02, d.y() * 1.02, d.theta() + 0.5 * M_PI / 180.0 * dist));
    }
    auto scan = std::make_shared<Scan>();
    scan->time = 0.5 * static_cast<double>(i + 1);
    scan->odom_pose = odom;
    scan->points = simulate(truth[i], segs);
    if (thin) thin(i, one_lap, scan->points);
    if (auto res = graph.process(scan, truth.front())) out.push_back(std::move(*res));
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

TEST(ScanMatcher2D, PenaltyCentreCanDifferFromTheWindowCentre)
{
  // A straight corridor whose ends are out of range: along it every pose matches about equally well, so the
  // distance penalty places the match. Searching a window shifted 0.2 m along the corridor must still end at the
  // penalty centre when one is given; without one the penalty follows the window and drags the match along.
  const std::vector<Segment> corridor{{{-200, -1}, {200, -1}}, {{-200, 1}, {200, 1}}};
  const gtsam::Pose2 truth(0.0, 0.0, 0.0);
  std::vector<Points2> base_pts;
  std::vector<BaseScan> base;
  for (int i = -4; i <= 4; ++i) base_pts.push_back(simulate(gtsam::Pose2(0.5 * i, 0.0, 0.0), corridor));
  for (int i = -4; i <= 4; ++i) base.push_back(BaseScan{gtsam::Pose2(0.5 * i, 0.0, 0.0), &base_pts[i + 4]});
  const Points2 scan_pts = simulate(truth, corridor);
  ScanMatcher2D matcher(MatcherConfig{});
  const gtsam::Pose2 window(0.2, 0.0, 0.0);
  const auto kept = matcher.match(scan_pts, window, base, true, true, &truth);
  EXPECT_NEAR(kept.sensor_pose.x(), truth.x(), 0.03);
  EXPECT_NEAR(kept.sensor_pose.y(), truth.y(), 0.02);
  const auto moved = matcher.match(scan_pts, window, base, true, true);
  EXPECT_GT(moved.sensor_pose.x(), kept.sensor_pose.x() + 0.05);
  EXPECT_NEAR(moved.sensor_pose.y(), truth.y(), 0.02);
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

TEST(ScanGraph2D, SlowDrivingSpacingFollowsTheGate)
{
  // 0.5 m/s at 20 Hz (2.5 cm steps): keyframes every sqrt(0.8) x minimum_travel_distance, as in slam_toolbox.
  const auto segs = world();
  GraphConfig cfg;
  ScanGraph2D graph(cfg, gtsam::Pose2());
  std::vector<double> xs;
  for (int i = 0; i <= 400; ++i) {
    const gtsam::Pose2 p(0.025 * i, -1.0, 0.0);
    auto scan = std::make_shared<Scan>();
    scan->time = 0.05 * i;
    scan->odom_pose = p;
    scan->points = simulate(p, segs);
    if (graph.process(scan, gtsam::Pose2(0, -1, 0))) xs.push_back(p.x());
  }
  ASSERT_GE(xs.size(), 20u);
  const double expected = std::sqrt(0.8) * cfg.minimum_travel_distance;
  for (std::size_t k = 1; k < xs.size(); ++k) {
    EXPECT_GE(xs[k] - xs[k - 1], expected - 1e-6) << "keyframe " << k;
    EXPECT_LE(xs[k] - xs[k - 1], expected + 0.025 + 1e-6) << "keyframe " << k;
  }
}

TEST(ScanGraph2D, TwoStageGateSpacingDependsOnSpeed)
{
  // keyframe_gate two_stage: below minimum_travel_distance / minimum_time_interval (1 m/s) a candidate also needs
  // minimum_travel_distance since the last keyframe and a rejected one still moves the node-level reference, so
  // keyframes come every second node-level step; faster, every candidate passes (speed x minimum_time_interval).
  // 16 Hz scans (exact binary times and positions). At 0.5 m/s (3.125 cm steps) the node-level check passes after
  // 0.46875 m (>= sqrt(0.8) x 0.5 m), so keyframes are 0.9375 m apart; at 2 m/s every 0.5 s = 1 m.
  const auto segs = world();
  GraphConfig cfg;
  cfg.keyframe_gate = eidos::scan2d::KeyframeGate::kTwoStage;
  for (const double speed : {0.5, 2.0}) {
    ScanGraph2D graph(cfg, gtsam::Pose2());
    std::vector<double> xs;
    for (int i = 0; i <= 600; ++i) {
      const gtsam::Pose2 p(-1.0 + speed * 0.0625 * i, -1.0, 0.0);
      if (p.x() > 17.0) break;
      auto scan = std::make_shared<Scan>();
      scan->time = 0.0625 * i;
      scan->odom_pose = p;
      scan->points = simulate(p, segs);
      if (graph.process(scan, gtsam::Pose2(-1, -1, 0))) xs.push_back(p.x());
    }
    ASSERT_GE(xs.size(), 8u) << "speed " << speed;
    const double expected = speed < 1.0 ? 2.0 * 0.46875 : speed * cfg.minimum_time_interval;
    for (std::size_t k = 1; k < xs.size(); ++k) {
      EXPECT_NEAR(xs[k] - xs[k - 1], expected, 1e-6) << "speed " << speed << ", keyframe " << k;
    }
  }
}

TEST(ScanGraph2D, KeyframeSpacingSpeedRangesFollowTheGate)
{
  // 10 keyframes within loop_search_maximum_distance 3 m need <= 0.667 m spacing. slam_toolbox's gate meets that
  // below 1.33 m/s; two_stage only at 1.00-1.33 m/s, because slower its keyframes are 0.89-1 m apart.
  using eidos::scan2d::KeyframeGate;
  using eidos::scan2d::keyframeSpacingSpeedRanges;
  using Ranges = std::vector<std::pair<double, double>>;
  const double inf = std::numeric_limits<double>::infinity();
  const auto expect_ranges = [](const Ranges & got, const Ranges & want, const char * what) {
    ASSERT_EQ(got.size(), want.size()) << what;
    for (std::size_t i = 0; i < want.size(); ++i) {
      EXPECT_NEAR(got[i].first, want[i].first, 1e-9) << what << " range " << i;
      if (std::isinf(want[i].second)) {
        EXPECT_TRUE(std::isinf(got[i].second)) << what << " range " << i;
      } else {
        EXPECT_NEAR(got[i].second, want[i].second, 1e-9) << what << " range " << i;
      }
    }
  };
  const double loop = 2.0 * 3.0 / 9.0;
  GraphConfig cfg;  // minimum_travel_distance 0.5 m, minimum_time_interval 0.5 s
  cfg.keyframe_gate = KeyframeGate::kSlamToolbox;
  expect_ranges(keyframeSpacingSpeedRanges(cfg, loop), {{0.0, loop / 0.5}}, "slam_toolbox 0.667 m");
  expect_ranges(keyframeSpacingSpeedRanges(cfg, 0.4), {}, "slam_toolbox 0.4 m");
  cfg.keyframe_gate = KeyframeGate::kTwoStage;
  expect_ranges(keyframeSpacingSpeedRanges(cfg, loop), {{1.0, loop / 0.5}}, "two_stage 0.667 m");
  expect_ranges(keyframeSpacingSpeedRanges(cfg, 0.5), {{1.0, 1.0}}, "two_stage 0.5 m");
  expect_ranges(keyframeSpacingSpeedRanges(cfg, 0.45), {}, "two_stage 0.45 m");
  // 0.9 m >= 2 x sqrt(0.8) x 0.5 m: slow driving fits up to 0.9 m/s (two 0.45 m steps), then a gap below 1 m/s.
  expect_ranges(keyframeSpacingSpeedRanges(cfg, 0.9), {{0.0, 0.9}, {1.0, 1.8}}, "two_stage 0.9 m");
  expect_ranges(keyframeSpacingSpeedRanges(cfg, 1.0), {{0.0, 2.0}}, "two_stage 1.0 m");
  cfg.minimum_time_interval = 0.0;  // no time test: spacing 2 x sqrt(0.8) x 0.5 m at any speed
  expect_ranges(keyframeSpacingSpeedRanges(cfg, 0.9), {{0.0, inf}}, "two_stage, no time test, 0.9 m");
  expect_ranges(keyframeSpacingSpeedRanges(cfg, 0.8), {}, "two_stage, no time test, 0.8 m");

  // The ranges agree with the gate itself (16 Hz scans on a straight, as above).
  const auto segs = world();
  for (const auto gate : {KeyframeGate::kSlamToolbox, KeyframeGate::kTwoStage}) {
    GraphConfig c;
    c.keyframe_gate = gate;
    const Ranges ranges = keyframeSpacingSpeedRanges(c, loop);
    for (const double speed : {0.5, 0.8, 1.2, 1.4}) {
      ScanGraph2D graph(c, gtsam::Pose2());
      std::vector<double> xs;
      for (int i = 0; i <= 600; ++i) {
        const gtsam::Pose2 p(-1.0 + speed * 0.0625 * i, -1.0, 0.0);
        if (p.x() > 17.0) break;
        auto scan = std::make_shared<Scan>();
        scan->time = 0.0625 * i;
        scan->odom_pose = p;
        scan->points = simulate(p, segs);
        if (graph.process(scan, gtsam::Pose2(-1, -1, 0))) xs.push_back(p.x());
      }
      ASSERT_GE(xs.size(), 8u);
      double widest = 0.0;
      for (std::size_t k = 1; k < xs.size(); ++k) widest = std::max(widest, xs[k] - xs[k - 1]);
      bool in_range = false;
      for (const auto & [lo, hi] : ranges) in_range = in_range || (speed >= lo && speed <= hi);
      EXPECT_EQ(widest <= loop, in_range)
        << "gate " << static_cast<int>(gate) << ", speed " << speed << ", spacing " << widest;
    }
  }
}

TEST(ScanGraph2D, KeyframeSpacingSpeedLeavesOutStandstill)
{
  // Parked 7.5 s with the first keyframe at the start, then 0.2 m/s for 0.5 s and 1 m/s on; the second keyframe is
  // 0.98 m on. The whole interval would give 0.11 m/s; the moving part gives about 0.7 m/s.
  using eidos::scan2d::KeyframeSpacingMeter;
  constexpr double kDt = 0.025;  // 40 Hz scans
  KeyframeSpacingMeter m;
  double t = 0.0, x = 0.0;
  const auto drive = [&](double v, double until_x, double until_t) {
    while (x < until_x && t < until_t) {
      t += kDt;
      x += v * kDt;
      m.addScan(t, gtsam::Pose2(x, 0.0, 0.0));
    }
  };
  m.addScan(t, gtsam::Pose2(0.0, 0.0, 0.0));
  EXPECT_FALSE(m.keyframe());  // the first keyframe: no spacing yet
  EXPECT_LT(m.spacing(), 0.0);
  EXPECT_DOUBLE_EQ(m.speed(), 0.0);
  drive(0.0, 1.0, 7.5 - 1e-9);  // parked
  const double t_move = t;
  drive(0.2, 1.0, 8.0 - 1e-9);
  drive(1.0, 0.98, 1e9);
  ASSERT_TRUE(m.keyframe());
  EXPECT_NEAR(m.spacing(), x, 1e-12);
  EXPECT_NEAR(m.speed(), x / (t - t_move), 1e-9);
  EXPECT_GT(m.speed(), 0.65);
  EXPECT_LT(m.speed(), 0.75);

  // Steady 1 m/s with keyframes 0.67 m apart: the means converge to 0.67 m and 1 m/s.
  for (int k = 0; k < 40; ++k) {
    drive(1.0, x + 0.67, 1e9);
    m.keyframe();
  }
  EXPECT_NEAR(m.spacing(), 0.675, 0.02);
  EXPECT_NEAR(m.speed(), 1.0, 0.02);

  // A stop inside an interval does not count either: 0.3 m, 20 s stopped, 0.3 m, all at 1 m/s.
  KeyframeSpacingMeter stop;
  t = 0.0;
  stop.addScan(t, gtsam::Pose2(0.0, 0.0, 0.0));
  stop.keyframe();
  const std::vector<std::pair<double, double>> legs = {{1.0, 0.3}, {0.0, 20.0}, {1.0, 0.3}};  // (speed, s or m)
  x = 0.0;
  for (const auto & [v, amount] : legs) {
    const double end = v > 0.0 ? x + amount : t + amount;
    while (v > 0.0 ? x < end - 1e-9 : t < end - 1e-9) {
      t += kDt;
      x += v * kDt;
      stop.addScan(t, gtsam::Pose2(x, 0.0, 0.0));
    }
  }
  ASSERT_TRUE(stop.keyframe());
  EXPECT_NEAR(stop.spacing(), 0.6, 0.03);
  EXPECT_NEAR(stop.speed(), 1.0, 0.05);

  // reset() starts over (a new scan graph).
  m.reset();
  EXPECT_LT(m.spacing(), 0.0);
  EXPECT_DOUBLE_EQ(m.speed(), 0.0);
  m.addScan(0.0, gtsam::Pose2(5.0, 0.0, 0.0));
  EXPECT_FALSE(m.keyframe());
}

TEST(ScanToPoints, ReadingOrderIsCounterClockwiseForEveryMountingAndDirection)
{
  // The same scene published four ways: upright or upside-down laser, positive or negative angle_increment.
  const auto segs = world();
  const gtsam::Pose2 sensor(3.0, -1.0, 0.0);
  const std::vector<float> ccw = simulateRanges(sensor, segs);
  std::vector<float> reversed(ccw.rbegin(), ccw.rend());
  const double a0 = -0.75 * M_PI;
  const double inc = M_PI / 360.0;
  const double a1 = a0 + static_cast<double>(ccw.size() - 1) * inc;
  const gtsam::Pose3 upright;
  const gtsam::Pose3 upside_down(gtsam::Rot3::Rx(M_PI), gtsam::Point3(0, 0, 0));
  const gtsam::Pose2 planar;

  const Points2 ref = eidos::scan2d::scanToPoints(ccw, a0, inc, 0.0, 20.0, upright, planar);
  ASSERT_GT(ref.size(), 400u);
  // Counter-clockwise: the bearing of consecutive points increases.
  EXPECT_LT(std::atan2(ref.front().y(), ref.front().x()), std::atan2(ref.back().y(), ref.back().x()));

  // Clockwise driver (angle_min > angle_max, negative increment), upright.
  const Points2 cw = eidos::scan2d::scanToPoints(reversed, a1, -inc, 0.0, 20.0, upright, planar);
  // Upside-down laser, positive increment: laser angle a looks along -a in the base frame.
  const Points2 ud = eidos::scan2d::scanToPoints(reversed, a0, inc, 0.0, 20.0, upside_down, planar);
  // Upside-down laser with a negative increment: counter-clockwise again, nothing to reverse.
  const Points2 ud_cw = eidos::scan2d::scanToPoints(ccw, a1, -inc, 0.0, 20.0, upside_down, planar);
  for (const Points2 * p : {&cw, &ud, &ud_cw}) {
    ASSERT_EQ(p->size(), ref.size());
    for (std::size_t i = 0; i < ref.size(); ++i) EXPECT_LT(((*p)[i] - ref[i]).norm(), 1e-6) << "point " << i;
  }

  // The clockwise scan survives back-face culling and matches as well as the counter-clockwise one.
  std::vector<std::size_t> used;
  const Points2 world_cw = eidos::scan2d::scanToPoints(reversed, a1, -inc, 0.0, 20.0, upright, planar, &used);
  EXPECT_EQ(used.size(), world_cw.size());
  Points2 in_map;
  for (const auto & p : world_cw) in_map.push_back(sensor.transformFrom(gtsam::Point2(p)));
  EXPECT_GT(eidos::scan2d::findValidPoints(in_map, Eigen::Vector2d(3.5, -1.0)).size(), world_cw.size() / 2);
  const gtsam::Pose2 truth(3.5, -0.95, 0.03);
  const Points2 scan_pts = simulate(truth, segs);
  ScanMatcher2D matcher(MatcherConfig{});
  const auto r = matcher.match(scan_pts, gtsam::Pose2(3.45, -1.0, 0.0), {BaseScan{sensor, &cw}}, true, true);
  EXPECT_GT(r.response, 0.5);
  EXPECT_NEAR(r.sensor_pose.x(), truth.x(), 0.03);
  EXPECT_NEAR(r.sensor_pose.y(), truth.y(), 0.03);
}

TEST(ScanToPoints, SkipsInvalidReadings)
{
  const std::vector<float> ranges{
    0.0f, -1.0f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), 0.05f, 25.0f, 2.0f};
  std::vector<std::size_t> used;
  const Points2 p = eidos::scan2d::scanToPoints(ranges, 0.0, 0.1, 0.1, 20.0, gtsam::Pose3(), gtsam::Pose2(), &used);
  ASSERT_EQ(p.size(), 1u);
  ASSERT_EQ(used.size(), 1u);
  EXPECT_EQ(used[0], 6u);
  EXPECT_NEAR(p[0].norm(), 2.0, 1e-6);
}

TEST(ScanGraph2D, LoopEdgeCovarianceKeepsTheCoarseAmbiguity)
{
  // Fine re-match: 2 cm, saturated by its +-0.25 m window. Coarse loop match: a 1.6 m ridge along a corridor
  // running at 30 deg, 4 cm across it.
  Eigen::Matrix3d fine = Eigen::Matrix3d::Zero();
  fine(0, 0) = 0.02 * 0.02;
  fine(1, 1) = 0.03 * 0.03;
  fine(0, 1) = fine(1, 0) = 0.0001;
  fine(2, 2) = 0.01 * 0.01;
  fine(0, 2) = fine(2, 0) = 0.00005;
  const double th = M_PI / 6.0;
  const Eigen::Vector2d along(std::cos(th), std::sin(th));
  const Eigen::Vector2d across(-std::sin(th), std::cos(th));
  Eigen::Matrix3d coarse = Eigen::Matrix3d::Zero();
  coarse.topLeftCorner<2, 2>() = 1.6 * 1.6 * along * along.transpose() + 0.04 * 0.04 * across * across.transpose();
  coarse(2, 2) = 0.05;

  const Eigen::Matrix3d c = eidos::scan2d::loopEdgeCovariance(fine, coarse);
  const Eigen::Matrix2d p = c.topLeftCorner<2, 2>();
  EXPECT_NEAR(along.dot(p * along), 1.6 * 1.6, 1e-6);  // the corridor ambiguity survives
  EXPECT_LT(across.dot(p * across), 0.04 * 0.04 + 1e-6);  // across the corridor: max(fine, coarse)
  EXPECT_GE(across.dot(p * across), across.dot(fine.topLeftCorner<2, 2>() * across) - 1e-12);
  EXPECT_DOUBLE_EQ(c(2, 2), fine(2, 2));
  EXPECT_DOUBLE_EQ(c(0, 2), fine(0, 2));
  EXPECT_TRUE(c.isApprox(c.transpose()));
  EXPECT_GT(Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(c).eigenvalues().minCoeff(), 0.0);

  // A coarse covariance tighter than the fine one on every axis changes nothing.
  const Eigen::Matrix3d tight = 0.01 * fine;
  EXPECT_TRUE(eidos::scan2d::loopEdgeCovariance(fine, tight).isApprox(fine));
}

TEST(ScanMatcher2D, LoopGateDoesNotDependOnTheLatticePhase)
{
  // The default loop matcher (8 m window, 5 cm grid, 3 cm smear, so a 10 cm / 2 deg coarse lattice). Same
  // scene, same scan, same truth; only where the drift falls on the coarse lattice changes.
  const auto segs = world();
  std::vector<Points2> chain_pts;
  std::vector<gtsam::Pose2> chain_poses;
  for (int i = 0; i < 10; ++i) {
    chain_poses.emplace_back(1.0 + 0.5 * i, -1.0, 0.0);
    chain_pts.push_back(simulate(chain_poses.back(), segs));
  }
  std::vector<BaseScan> base;
  for (std::size_t i = 0; i < chain_pts.size(); ++i) base.push_back({chain_poses[i], &chain_pts[i]});
  const gtsam::Pose2 truth(3.53, -0.97, 0.012);
  const Points2 scan_pts = simulate(truth, segs);

  MatcherConfig cfg;
  cfg.search_space_dimension = 8.0;
  cfg.search_space_resolution = 0.05;
  cfg.smear_deviation = 0.03;
  cfg.max_pool_grid = true;
  ScanMatcher2D loop(cfg);
  const double deg = M_PI / 180.0;
  const std::vector<std::pair<double, double>> pos_phase{{0.0, 0.0}, {0.05, 0.0}, {0.05, 0.05}, {0.025, 0.075}};
  double lo = 1.0, hi = 0.0;
  for (const auto & [px, py] : pos_phase) {
    for (const double pa : {0.0, 0.5 * deg, 1.0 * deg}) {
      // Drift of about 0.9 m / 0.2 m / 3 deg, shifted by a fraction of the coarse step.
      const gtsam::Pose2 guess(truth.x() + 0.9 + px, truth.y() + 0.2 + py, truth.theta() + 3.0 * deg + pa);
      const auto r = loop.match(scan_pts, guess, base, false, true);  // what tryCloseLoop gates on
      // Without pooling and refinement the x variance is 1.9-13.9 m^2 over these phases, on both sides of the gate.
      const GraphConfig defaults;
      EXPECT_LT(r.covariance(0, 0), defaults.loop_match_maximum_variance_coarse) << "phase " << px << ", " << py;
      EXPECT_LT(r.covariance(1, 1), defaults.loop_match_maximum_variance_coarse) << "phase " << px << ", " << py;
      lo = std::min(lo, r.response);
      hi = std::max(hi, r.response);
      EXPECT_GT(r.response, 0.35) << "phase " << px << ", " << py << ", " << pa;
      EXPECT_NEAR(r.sensor_pose.x(), truth.x(), 0.08) << "phase " << px << ", " << py << ", " << pa;
      EXPECT_NEAR(r.sensor_pose.y(), truth.y(), 0.08) << "phase " << px << ", " << py << ", " << pa;
      EXPECT_NEAR(r.sensor_pose.theta(), truth.theta(), 0.6 * deg) << "phase " << px << ", " << py << ", " << pa;
    }
  }
  EXPECT_GE(lo, 0.9 * hi) << "response varies from " << lo << " to " << hi << " with the lattice phase";
}

TEST(ScanGraph2D, SequentialMatchSurvivesAnOdometryJump)
{
  // Drive along the bottom corridor with exact odometry, then the odometry jumps 0.4 / 0.6 m across the
  // corridor: beyond the +-0.25 m sequential window. The edge must find the truth or cover the error.
  const auto segs = world();
  for (const double jump : {0.4, 0.6}) {
    ScanGraph2D graph(GraphConfig{}, gtsam::Pose2());
    double t = 0.0;
    for (int i = 0; i <= 6; ++i) {
      const gtsam::Pose2 p(0.5 * i, -1.0, 0.0);
      auto scan = std::make_shared<Scan>();
      scan->time = t += 0.6;
      scan->odom_pose = p;
      scan->points = simulate(p, segs);
      ASSERT_TRUE(graph.process(scan, gtsam::Pose2(0, -1, 0))) << "keyframe " << i;
    }
    const gtsam::Pose2 truth(3.5, -1.0, 0.0);
    auto scan = std::make_shared<Scan>();
    scan->time = t + 0.6;
    scan->odom_pose = gtsam::Pose2(3.5, -1.0 + jump, 0.0);
    scan->points = simulate(truth, segs);
    const auto res = graph.process(scan, gtsam::Pose2(0, -1, 0));
    ASSERT_TRUE(res);
    EXPECT_TRUE(res->sequential_research) << "jump " << jump;
    EXPECT_FALSE(res->sequential_fallback) << "jump " << jump;
    int seen = 0;
    for (const auto & e : res->edges) {
      if (e.type != eidos::scan2d::Edge::Type::kSequential) continue;
      ++seen;
      const gtsam::Pose2 expected = graph.scans()[e.from]->pose.between(truth);
      const double err = (e.measurement.translation() - expected.translation()).norm();
      const double sigma = std::sqrt(std::max(e.covariance(0, 0), e.covariance(1, 1)));
      EXPECT_TRUE(err < 0.05 || err < 3.0 * sigma) << "jump " << jump << ": error " << err << " m, sigma " << sigma;
    }
    EXPECT_EQ(seen, 1);
  }
}

TEST(ScanGraph2D, SequentialMatchSurvivesAnAlongCorridorJump)
{
  // The same with the odometry jumping 0.4 / 0.6 m forwards along the corridor (wheel slip): the edge must find the
  // truth or cover the error, whether or not the border optimum was weak enough to be searched again.
  const auto segs = world();
  for (const double jump : {0.4, 0.6}) {
    ScanGraph2D graph(GraphConfig{}, gtsam::Pose2());
    double t = 0.0;
    for (int i = 0; i <= 6; ++i) {
      const gtsam::Pose2 p(0.5 * i, -1.0, 0.0);
      auto scan = std::make_shared<Scan>();
      scan->time = t += 0.6;
      scan->odom_pose = p;
      scan->points = simulate(p, segs);
      ASSERT_TRUE(graph.process(scan, gtsam::Pose2(0, -1, 0))) << "keyframe " << i;
    }
    const gtsam::Pose2 truth(3.5, -1.0, 0.0);
    auto scan = std::make_shared<Scan>();
    scan->time = t + 0.6;
    scan->odom_pose = gtsam::Pose2(3.5 + jump, -1.0, 0.0);
    scan->points = simulate(truth, segs);
    const auto res = graph.process(scan, gtsam::Pose2(0, -1, 0));
    ASSERT_TRUE(res);
    EXPECT_FALSE(res->sequential_fallback) << "jump " << jump;
    int seen = 0;
    for (const auto & e : res->edges) {
      if (e.type != eidos::scan2d::Edge::Type::kSequential) continue;
      ++seen;
      const gtsam::Pose2 expected = graph.scans()[e.from]->pose.between(truth);
      const double err = (e.measurement.translation() - expected.translation()).norm();
      const double sigma = std::sqrt(std::max(e.covariance(0, 0), e.covariance(1, 1)));
      EXPECT_TRUE(err < 0.05 || err < 3.0 * sigma) << "jump " << jump << ": error " << err << " m, sigma " << sigma;
    }
    EXPECT_EQ(seen, 1);
  }
}

TEST(ScanGraph2D, BorderReSearchFollowsTheResponseLimit)
{
  // sequential_research_maximum_response: only a border optimum whose response is below it is searched again; one
  // that is kept gets the window-scale variance on that axis. 0 turns the re-search off, > 1 makes it unconditional.
  const auto segs = world();
  for (const double limit : {0.0, 1.01}) {
    GraphConfig cfg;
    cfg.sequential_research_maximum_response = limit;
    ScanGraph2D graph(cfg, gtsam::Pose2());
    double t = 0.0;
    for (int i = 0; i <= 6; ++i) {
      const gtsam::Pose2 p(0.5 * i, -1.0, 0.0);
      auto scan = std::make_shared<Scan>();
      scan->time = t += 0.6;
      scan->odom_pose = p;
      scan->points = simulate(p, segs);
      ASSERT_TRUE(graph.process(scan, gtsam::Pose2(0, -1, 0)));
    }
    const gtsam::Pose2 truth(3.5, -1.0, 0.0);
    auto scan = std::make_shared<Scan>();
    scan->time = t + 0.6;
    scan->odom_pose = gtsam::Pose2(3.5, -0.6, 0.0);  // 0.4 m across the corridor: the optimum is on the border
    scan->points = simulate(truth, segs);
    const auto res = graph.process(scan, gtsam::Pose2(0, -1, 0));
    ASSERT_TRUE(res);
    EXPECT_EQ(res->sequential_research, limit > 1.0) << "limit " << limit;
    for (const auto & e : res->edges) {
      if (e.type != eidos::scan2d::Edge::Type::kSequential || limit > 1.0) continue;
      // Kept on the border: the across-corridor variance is at least the window's.
      const double window = MatcherConfig{}.search_space_dimension;
      EXPECT_GE(std::max(e.covariance(0, 0), e.covariance(1, 1)), window * window - 1e-9);
    }
  }
}

TEST(ScanGraph2D, FewPointsKeepThePredictionWithAWindowCovariance)
{
  // A nearly blocked lidar: 5 readings. The keyframe keeps the odometry prediction with a window-sized
  // covariance instead of a confident match on a handful of hits.
  const auto segs = world();
  ScanGraph2D graph(GraphConfig{}, gtsam::Pose2());
  double t = 0.0;
  for (int i = 0; i <= 3; ++i) {
    const gtsam::Pose2 p(0.5 * i, -1.0, 0.0);
    auto scan = std::make_shared<Scan>();
    scan->time = t += 0.6;
    scan->odom_pose = p;
    scan->points = simulate(p, segs);
    ASSERT_TRUE(graph.process(scan, gtsam::Pose2(0, -1, 0)));
  }
  const gtsam::Pose2 p(2.0, -1.0, 0.0);
  auto scan = std::make_shared<Scan>();
  scan->time = t + 0.6;
  scan->odom_pose = p;
  scan->points = simulate(p, segs);
  scan->points.resize(5);
  const auto res = graph.process(scan, gtsam::Pose2(0, -1, 0));
  ASSERT_TRUE(res);
  EXPECT_TRUE(res->sequential_fallback);
  const double window = MatcherConfig{}.search_space_dimension;
  bool seen = false;
  for (const auto & e : res->edges) {
    if (e.type != eidos::scan2d::Edge::Type::kSequential) continue;
    seen = true;
    EXPECT_NEAR(e.measurement.x(), 0.5, 1e-6);  // the odometry motion
    EXPECT_NEAR(e.measurement.y(), 0.0, 1e-6);
    EXPECT_GE(e.covariance(0, 0), window * window - 1e-9);
    EXPECT_GE(e.covariance(1, 1), window * window - 1e-9);
  }
  EXPECT_TRUE(seen);
}

TEST(ScanMatcher2D, PenaltiesFollowKartoWithSquaredParameters)
{
  // slam_toolbox's setters square distance_variance_penalty, angle_variance_penalty and
  // loop_match_maximum_variance_coarse. Karto's CorrelateScan penalty at 0.25 m with the YAML's 0.5 is then
  // 1 - 0.2 * 0.25^2 / 0.5^2 = 0.95 (it would be 0.975 with 0.5 taken as the variance).
  GraphConfig g;
  eidos::scan2d::setSlamToolboxVariances(g, 0.5, 1.0, 3.0);
  EXPECT_NEAR(eidos::scan2d::distancePenalty(0.25 * 0.25, g.sequential), 1.0 - 0.2 * 0.0625 / 0.25, 1e-12);
  EXPECT_NEAR(eidos::scan2d::distancePenalty(0.25 * 0.25, g.loop), 0.95, 1e-12);
  EXPECT_NEAR(eidos::scan2d::anglePenalty(0.2, g.sequential), 1.0 - 0.2 * 0.04 / 1.0, 1e-12);
  EXPECT_DOUBLE_EQ(eidos::scan2d::distancePenalty(10.0, g.sequential), g.sequential.minimum_distance_penalty);
  EXPECT_DOUBLE_EQ(eidos::scan2d::anglePenalty(1.0, g.sequential), g.sequential.minimum_angle_penalty);
  EXPECT_DOUBLE_EQ(g.loop_match_maximum_variance_coarse, 9.0);

  // The struct defaults are slam_toolbox's defaults, squared.
  const GraphConfig defaults;
  EXPECT_DOUBLE_EQ(defaults.sequential.distance_variance_penalty, g.sequential.distance_variance_penalty);
  EXPECT_DOUBLE_EQ(defaults.sequential.angle_variance_penalty, g.sequential.angle_variance_penalty);
  EXPECT_DOUBLE_EQ(defaults.loop_match_maximum_variance_coarse, g.loop_match_maximum_variance_coarse);

  // The values of the F1TENTH YAML give 0.5 m^2 and 3 m^2.
  GraphConfig tuned;
  eidos::scan2d::setSlamToolboxVariances(tuned, 0.70710678, 1.0, 1.7320508);
  EXPECT_NEAR(tuned.sequential.distance_variance_penalty, 0.5, 1e-7);
  EXPECT_NEAR(tuned.loop.distance_variance_penalty, 0.5, 1e-7);
  EXPECT_NEAR(tuned.loop_match_maximum_variance_coarse, 3.0, 1e-6);
}

TEST(ScanGraph2D, LoopEdgeCarriesTheFineOrTheInflatedCovariance)
{
  // End to end through tryCloseLoop, loop matcher as the plugin ships it. Every linked loop attempt adds one
  // loop edge. Its covariance, rotated back to map axes, is the fine re-match's covariance (slam_toolbox), or with
  // loop_edge_coarse_covariance the fine one raised to the coarse variance along each coarse principal axis.
  for (const bool inflate : {false, true}) {
    GraphConfig cfg = shippedLoopConfig();
    cfg.loop_edge_coarse_covariance = inflate;
    ScanGraph2D graph(cfg, gtsam::Pose2());
    const auto results = runTwoLaps(graph);
    int linked = 0;
    int widened = 0;
    for (const auto & r : results) {
      std::vector<const eidos::scan2d::Edge *> loops;
      for (const auto & e : r.edges) {
        if (e.type == eidos::scan2d::Edge::Type::kLoop) loops.push_back(&e);
      }
      std::vector<const LoopAttempt *> attempts;
      for (const auto & a : r.loop_attempts) {
        if (a.outcome == LoopAttempt::Outcome::kLinked) attempts.push_back(&a);
      }
      ASSERT_EQ(loops.size(), attempts.size()) << "keyframe " << r.id;
      for (std::size_t i = 0; i < loops.size(); ++i) {
        const auto & e = *loops[i];
        const auto & a = *attempts[i];
        const double th = graph.scans()[e.from]->pose.theta();
        Eigen::Matrix3d R;
        R << std::cos(th), std::sin(th), 0, -std::sin(th), std::cos(th), 0, 0, 0, 1;
        const Eigen::Matrix3d map_cov = R.transpose() * e.covariance * R;
        const Eigen::Matrix3d expected =
          inflate ? eidos::scan2d::loopEdgeCovariance(a.fine_covariance, a.coarse_covariance) : a.fine_covariance;
        EXPECT_TRUE(map_cov.isApprox(expected, 1e-9)) << "edge " << e.from << " -> " << e.to << "\n" << map_cov;
        if (inflate) {
          const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(a.coarse_covariance.topLeftCorner<2, 2>());
          const Eigen::Matrix2d p = map_cov.topLeftCorner<2, 2>();
          const Eigen::Matrix2d f = a.fine_covariance.topLeftCorner<2, 2>();
          for (int k = 0; k < 2; ++k) {
            const Eigen::Vector2d v = es.eigenvectors().col(k);
            EXPECT_GE(v.dot(p * v), es.eigenvalues()(k) - 1e-9) << "edge " << e.from << " -> " << e.to;
          }
          const Eigen::Vector2d major = es.eigenvectors().col(1);
          if (es.eigenvalues()(1) > 4.0 * major.dot(f * major)) ++widened;
        }
        ++linked;
      }
    }
    EXPECT_GE(linked, 1) << "inflate " << inflate;
    if (inflate) {
      EXPECT_GE(widened, 1);
    }
  }
}

TEST(ScanMatcher2D, TunedLoopGateRejectsOtherCorridors)
{
  // A chain in the bottom corridor and the loop guess there (0.3 m / 0.1 m / 1.7 deg of drift), but the scan taken
  // elsewhere in the ring. The coarse gate as tryCloseLoop applies it (response > loop_match_minimum_response_coarse,
  // variance below the gate on both axes) at the F1TENTH YAML's 1.7320508 (= 3 m^2) must reject every wrong place
  // and accept the right one, with and without anti-aliasing. (slam_toolbox's 9 m^2 lets 3 of these 7 wrong places
  // through, 4 with anti-aliasing.)
  const auto segs = world();
  std::vector<Points2> chain_pts;
  std::vector<gtsam::Pose2> chain_poses;
  for (int i = 0; i < 10; ++i) {
    chain_poses.emplace_back(1.0 + 0.5 * i, -1.0, 0.0);
    chain_pts.push_back(simulate(chain_poses.back(), segs));
  }
  std::vector<BaseScan> base;
  for (std::size_t i = 0; i < chain_pts.size(); ++i) base.push_back({chain_poses[i], &chain_pts[i]});
  const gtsam::Pose2 guess(3.8, -0.9, 0.03);

  struct Place
  {
    const char * name;
    gtsam::Pose2 sensor;
    bool right;
  };

  const std::vector<Place> places{
    {"right corridor", gtsam::Pose2(17.0, 4.5, M_PI / 2), false},
    {"right corridor, low", gtsam::Pose2(17.0, 2.0, M_PI / 2), false},
    {"top corridor (point-symmetric place)", gtsam::Pose2(12.5, 9.0, M_PI), false},
    {"top corridor, middle", gtsam::Pose2(8.0, 9.0, M_PI), false},
    {"left corridor", gtsam::Pose2(-1.0, 4.0, -M_PI / 2), false},
    {"bottom-right corner", gtsam::Pose2(17.0, -1.0, M_PI / 2), false},
    {"bottom corridor, 8.5 m further", gtsam::Pose2(12.0, -1.0, 0.0), false},
    {"the chain's place", gtsam::Pose2(3.5, -1.0, 0.0), true},
  };
  GraphConfig tuned = shippedLoopConfig();
  eidos::scan2d::setSlamToolboxVariances(tuned, 0.70710678, 1.0, 1.7320508);
  for (const bool anti_aliasing : {false, true}) {
    MatcherConfig lc = tuned.loop;
    lc.max_pool_grid = anti_aliasing;
    ScanMatcher2D loop(lc);
    for (const auto & place : places) {
      const Points2 pts = simulate(place.sensor, segs);
      const auto coarse = loop.match(pts, guess, base, false, anti_aliasing);
      const bool accepted = coarse.response > tuned.loop_match_minimum_response_coarse &&
                            coarse.covariance(0, 0) < tuned.loop_match_maximum_variance_coarse &&
                            coarse.covariance(1, 1) < tuned.loop_match_maximum_variance_coarse;
      EXPECT_EQ(accepted, place.right) << place.name << ", anti-aliasing " << anti_aliasing << ": response "
                                       << coarse.response << ", variance " << coarse.covariance(0, 0) << " / "
                                       << coarse.covariance(1, 1);
    }
  }
}

TEST(ScanGraph2D, FewPointScansGetNoLoopOrNearChainLink)
{
  // The second lap with every scan cut to about 12 points. Karto's path (sequential_match_minimum_points 0) still
  // runs loop closure on these scans and links some of them; with the default 20 they get only their sequential
  // and running links (window covariance).
  const auto thin = [](std::size_t i, std::size_t one_lap, Points2 & pts) {
    if (i < one_lap) return;
    Points2 sub;
    const std::size_t step = std::max<std::size_t>(1, pts.size() / 12);
    for (std::size_t k = 0; k < pts.size(); k += step) sub.push_back(pts[k]);
    pts = sub;
  };
  for (const int minimum_points : {20, 0}) {
    GraphConfig cfg = shippedLoopConfig();
    cfg.sequential_match_minimum_points = minimum_points;
    ScanGraph2D graph(cfg, gtsam::Pose2());
    const auto results = runTwoLaps(graph, thin);
    int few = 0;
    int attempts = 0;
    int links = 0;
    for (const auto & r : results) {
      if (graph.scans()[r.id]->points.size() >= 20) continue;
      ++few;
      attempts += static_cast<int>(r.loop_attempts.size());
      for (const auto & e : r.edges) {
        if (e.type == eidos::scan2d::Edge::Type::kLoop || e.type == eidos::scan2d::Edge::Type::kNearChain) ++links;
      }
    }
    ASSERT_GT(few, 50);
    if (minimum_points > 0) {
      EXPECT_EQ(attempts, 0);
      EXPECT_EQ(links, 0);
    } else {
      EXPECT_GT(attempts, 0);
      EXPECT_GT(links, 0);
    }
  }
}

namespace
{

using eidos::scan2d::InputMonitor;
using eidos::scan2d::OdometryContinuity;

/// True pose at time t of a car driving 1 m/s on a circle of 2 m radius, started at (5, 3).
gtsam::Pose2 circleAt(double t)
{
  return gtsam::Pose2(5.0, 3.0, 0.4).compose(gtsam::Pose2::Expmap(gtsam::Vector3(t, 0.0, 0.5 * t)));
}

}  // namespace

TEST(OdometryContinuity, PassesNormalOdometryUnchanged)
{
  // 100 Hz with stamp jitter, a 0.5 s outage, and a stop within it: the poses come back bit for bit.
  OdometryContinuity c;
  gtsam::Pose2 out;
  for (int i = 0; i < 1000; ++i) {
    if (i > 400 && i < 450) continue;
    const gtsam::Pose2 raw = circleAt(0.01 * std::min(i, 420));
    const double t = 100.0 + 0.01 * i + ((i % 3) - 1) * 0.004;
    ASSERT_EQ(c.add(t, raw, out), OdometryContinuity::Event::kOk) << i;
    ASSERT_EQ(out.x(), raw.x());
    ASSERT_EQ(out.y(), raw.y());
    ASSERT_EQ(out.theta(), raw.theta());
  }
  // A duplicate or slightly older stamp is refused.
  EXPECT_EQ(c.add(109.9, circleAt(4.2), out), OdometryContinuity::Event::kNotNewer);
}

TEST(OdometryContinuity, ResetAddsNoMotion)
{
  // The source restarts at its origin after 5 s, without an outage and after a 1 s one.
  for (const int outage : {1, 100}) {
    OdometryContinuity c;
    gtsam::Pose2 out;
    int jumps = 0;
    const int restart = 500 + outage;
    for (int i = 0; i < 1000; ++i) {
      if (i > 500 && i < restart) continue;
      const gtsam::Pose2 truth = circleAt(0.01 * i);
      const gtsam::Pose2 raw = i < restart ? truth : circleAt(0.01 * restart).between(truth);
      if (c.add(0.01 * i, raw, out) == OdometryContinuity::Event::kJump) {
        ++jumps;
        EXPECT_EQ(i, restart);
        EXPECT_GT(c.jump().translation().norm(), 1.0);
      }
      EXPECT_LT((out.translation() - truth.translation()).norm(), 0.01) << i;
      EXPECT_NEAR(std::remainder(out.theta() - truth.theta(), 2.0 * M_PI), 0.0, 0.01) << i;
    }
    EXPECT_EQ(jumps, 1);
  }
}

TEST(OdometryContinuity, GlitchAndNonFiniteSamplesLeaveNoOffset)
{
  OdometryContinuity c;
  gtsam::Pose2 out;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (int i = 0; i < 300; ++i) {
    const double t = 0.01 * i;
    if (i == 100 || i == 101) {
      out = gtsam::Pose2(7.0, 7.0, 0.0);
      EXPECT_EQ(c.add(t, gtsam::Pose2(nan, 0.0, 0.0), out), OdometryContinuity::Event::kNonFinite);
      EXPECT_EQ(out.x(), 7.0);
      continue;
    }
    const gtsam::Pose2 raw = i == 200 ? gtsam::Pose2(-40.0, 10.0, 2.0) : circleAt(t);
    const auto event = c.add(t, raw, out);
    EXPECT_EQ(event, i == 200 || i == 201 ? OdometryContinuity::Event::kJump : OdometryContinuity::Event::kOk) << i;
    EXPECT_LT((out.translation() - circleAt(t).translation()).norm(), 0.01) << i;
  }
}

TEST(OdometryContinuity, TimeStepBackKeepsThePose)
{
  // A clock set back 5 s: the source moves on. A looped bag: the source is back at its start, which adds nothing.
  for (const bool looped : {false, true}) {
    OdometryContinuity c;
    gtsam::Pose2 out;
    for (int i = 0; i <= 600; ++i) c.add(100.0 + 0.01 * i, circleAt(0.01 * i), out);
    const gtsam::Pose2 before = out;
    const auto event = c.add(101.0, looped ? circleAt(1.0) : circleAt(6.01), out);
    EXPECT_EQ(event, looped ? OdometryContinuity::Event::kJump : OdometryContinuity::Event::kTimeBack);
    EXPECT_LT((out.translation() - before.translation()).norm(), 0.011);
    EXPECT_EQ(c.add(101.01, looped ? circleAt(1.01) : circleAt(6.02), out), OdometryContinuity::Event::kOk);
    EXPECT_LT((out.translation() - before.translation()).norm(), 0.025);
  }
}

TEST(OdometryContinuity, AClockSetBackWhileDrivingFastIsNoJump)
{
  // 10 Hz odometry at 5 m/s: 0.5 m per sample, twice the limit for a source at rest.
  OdometryContinuity c;
  gtsam::Pose2 out;
  for (int i = 0; i < 30; ++i) c.add(100.0 + 0.1 * i, gtsam::Pose2(0.5 * i, 0.0, 0.0), out);
  for (int i = 30; i < 60; ++i) {
    const auto event = c.add(98.0 + 0.1 * i, gtsam::Pose2(0.5 * i, 0.0, 0.0), out);
    EXPECT_EQ(event, i == 30 ? OdometryContinuity::Event::kTimeBack : OdometryContinuity::Event::kOk) << i;
    EXPECT_EQ(out.x(), 0.5 * i);
  }
}

TEST(OdometryContinuity, ASmallStepBackLosesNoMotion)
{
  // 50 Hz odometry at 1 m/s, the clock set back by less than 1 s: every pose passes unchanged, also when the stamps
  // pass the newest one from before the step.
  for (const double back : {0.2, 0.5, 0.95}) {
    SCOPED_TRACE(back);
    OdometryContinuity c;
    gtsam::Pose2 out;
    for (int i = 0; i < 200; ++i) {
      const gtsam::Pose2 raw(0.02 * i, 0.0, 0.0);
      const auto event = c.add(100.0 + 0.02 * i - (i < 100 ? 0.0 : back), raw, out);
      const auto expected = i == 100   ? OdometryContinuity::Event::kNotNewer
                            : i == 101 ? OdometryContinuity::Event::kTimeBack
                                       : OdometryContinuity::Event::kOk;
      EXPECT_EQ(event, expected) << i;
      EXPECT_EQ(out.x(), raw.x()) << i;
    }
  }
}

TEST(OdometryContinuity, OneDelayedSampleIsIgnored)
{
  // 50 Hz at 1 m/s; now and then a sample arrives again 0.5 s late, between two that are on time.
  OdometryContinuity c;
  gtsam::Pose2 out;
  for (int i = 0; i < 200; ++i) {
    const gtsam::Pose2 raw(0.02 * i, 0.0, 0.0);
    EXPECT_EQ(c.add(100.0 + 0.02 * i, raw, out), OdometryContinuity::Event::kOk) << i;
    EXPECT_EQ(out.x(), raw.x()) << i;
    if (i % 50 == 49) {
      const gtsam::Pose2 late(0.02 * (i - 25), 0.0, 0.0);
      EXPECT_EQ(c.add(100.0 + 0.02 * (i - 25), late, out), OdometryContinuity::Event::kNotNewer) << i;
    }
  }
}

TEST(OdometryContinuity, MotionDuringAGapIsNoJump)
{
  // 50 Hz odometry that stops for 0.6 s while the car sets off from rest, or turns 25 deg at 1 m/s: real motion.
  for (const bool turning : {false, true}) {
    SCOPED_TRACE(turning);
    OdometryContinuity c;
    gtsam::Pose2 out;
    const double v = turning ? 1.0 : 0.0;
    for (int i = 0; i <= 50; ++i) c.add(0.02 * i, gtsam::Pose2(v * 0.02 * i, 0.0, 0.0), out);
    const gtsam::Pose2 after = turning ? gtsam::Pose2(1.58, 0.13, 25.0 * M_PI / 180.0) : gtsam::Pose2(0.4, 0.0, 0.0);
    EXPECT_EQ(c.add(1.6, after, out), OdometryContinuity::Event::kOk);
    EXPECT_EQ(out.x(), after.x());
    EXPECT_EQ(out.theta(), after.theta());
    // Faster than a car could have gone in the gap: the source restarted elsewhere.
    EXPECT_EQ(c.add(2.2, gtsam::Pose2(20.0, 0.0, 0.0), out), OdometryContinuity::Event::kJump);
    // The same step as above within one sample period is a jump.
    EXPECT_EQ(c.add(2.22, gtsam::Pose2(20.4, 0.0, 25.0 * M_PI / 180.0), out), OdometryContinuity::Event::kJump);
  }
}

TEST(OdometryContinuity, ARestartAfterAGapIsAJump)
{
  // The car stands, or drives at 1 m/s, when the odometry stops for 0.6 s; the source then starts again at its origin.
  for (const double x : {0.8, 2.0}) {
    for (const double v : {0.0, 1.0}) {
      SCOPED_TRACE(x);
      SCOPED_TRACE(v);
      OdometryContinuity c;
      gtsam::Pose2 out;
      for (int i = 0; i <= 50; ++i) c.add(0.02 * i, gtsam::Pose2(x - v * (1.0 - 0.02 * i), 0.0, 0.0), out);
      EXPECT_EQ(c.add(1.6, gtsam::Pose2(), out), OdometryContinuity::Event::kJump);
      EXPECT_NEAR(out.x(), x + 0.6 * v, 1e-6);
    }
  }
}

TEST(OdometryContinuity, MaxGapSkipsTheCheck)
{
  // TF mode after a scan outage: standing still before it, 30 m further after it.
  for (const double max_gap : {0.5, 10.0}) {
    OdometryContinuity c;
    gtsam::Pose2 out;
    c.add(0.0, gtsam::Pose2(), out);
    c.add(0.1, gtsam::Pose2(), out);
    const auto event = c.add(4.0, gtsam::Pose2(30.0, 0.0, 0.0), out, max_gap);
    EXPECT_EQ(event, max_gap < 1.0 ? OdometryContinuity::Event::kOk : OdometryContinuity::Event::kJump);
    EXPECT_NEAR(out.x(), max_gap < 1.0 ? 30.0 : 0.0, 1e-9);
  }
}

TEST(InputMonitor, ReportsMissingAndSkippedScans)
{
  InputMonitor m;
  EXPECT_FALSE(m.lost(1e9));  // not configured: never lost
  m.configure(2.0, false);
  m.reset(0.0);  // use_sim_time before the first /clock: the time counts from the first poll
  EXPECT_FALSE(m.lost(1000.0));
  EXPECT_FALSE(m.lost(1001.9));
  ASSERT_TRUE(m.lost(1002.0));
  EXPECT_NE(m.lost(1002.0)->find("no laser scan for 2.0 s"), std::string::npos);

  m.reset(1010.0);
  for (double t = 1010.0; t < 1020.0; t += 0.025) {
    m.scanReceived(t, t);
    m.scanUsed(t, t);
    EXPECT_FALSE(m.lost(t + 0.35));
  }
  for (double t = 1020.0; t < 1023.0; t += 0.025) {
    m.scanReceived(t, t);
    m.scanSkipped("no odometry at the scan time");
  }
  ASSERT_TRUE(m.lost(1023.0));
  EXPECT_NE(m.lost(1023.0)->find("no odometry"), std::string::npos);
  m.scanReceived(1023.1, 1023.1);
  m.scanUsed(1023.1, 1023.1);
  EXPECT_FALSE(m.lost(1023.2));

  // The node's clock steps back (looped bag): counted from there, not only once it has caught up.
  m.scanReceived(500.0, 500.0);
  m.scanSkipped("scan stamps went back");
  EXPECT_FALSE(m.lost(501.0));
  m.scanReceived(502.5, 502.5);
  ASSERT_TRUE(m.lost(502.5));
  EXPECT_NE(m.lost(502.5)->find("scan stamps went back"), std::string::npos);
}

TEST(InputMonitor, OdometryOutageIsLostInTimeAndUntilTheOutputIsCurrent)
{
  // No odometry from 140 to 144 s, 8 old scans placed at 5 Hz until 141.6 s, the backlog worked off from 144.05 to
  // 144.85 s. Then the same with an outage of 2.5 s.
  for (const double outage : {4.0, 2.5}) {
    const double back = 140.0 + outage;
    InputMonitor m;
    m.configure(2.0, true);
    m.reset(139.0);
    double lost_at = 0.0;
    double recovered_at = 0.0;
    for (int i = 0; i < 280; ++i) {
      const double t = 139.0 + 0.025 * i;
      m.scanReceived(t, t);
      if (t <= 140.0 || t >= back) m.odometryReceived(t);
      double used = t;
      if (t > 140.0) used = std::min(140.0 + (t - 140.0) / 8.0, 140.19);
      if (t >= back + 0.05) used = std::min(t, 140.19 + (t - back - 0.05) * (outage + 0.7) / 0.8);
      if (t <= 141.6 || t >= back + 0.05) m.scanUsed(t, used);
      const bool lost = m.lost(t).has_value();
      if (lost && lost_at == 0.0) lost_at = t;
      if (!lost && lost_at > 0.0 && recovered_at == 0.0) {
        recovered_at = t;
        EXPECT_LT(t - used, 0.5);
      }
      if (recovered_at > 0.0) {
        EXPECT_FALSE(lost) << t;
      }
    }
    EXPECT_NEAR(lost_at, 142.0, 0.03);
    EXPECT_GT(recovered_at, back + 0.3);
    EXPECT_LT(recovered_at, back + 0.9);
  }
}

TEST(InputMonitor, LateMatchingIsNoLoss)
{
  // A loaded machine: the matcher falls 3 s behind and stays there. No loss; after a real one (no scan for 2.5 s,
  // during which it catches up, then 3 s behind again) tracking recovers although the output never gets current.
  InputMonitor m;
  m.configure(2.0, true);
  m.reset(100.0);
  double recovered_at = 0.0;
  for (int i = 0; i < 800; ++i) {
    const double t = 100.0 + 0.025 * i;
    m.odometryReceived(t);
    if (t <= 110.0 || t >= 112.5) {
      m.scanReceived(t, t);
      m.scanUsed(t, std::max(100.0, t - 3.0));
    }
    const bool lost = m.lost(t).has_value();
    if (t < 111.99) {
      EXPECT_FALSE(lost) << t;
    }
    if (t > 112.01 && t < 112.49) {
      EXPECT_TRUE(lost) << t;
    }
    if (t >= 112.5 && !lost && recovered_at == 0.0) recovered_at = t;
  }
  EXPECT_NEAR(recovered_at, 112.5 + 3.0 + 2.0, 0.05);
}
