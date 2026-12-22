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

// Cases of the matcher's behaviour spec: small synthetic matches, view-point culling, configuration checks, the
// two-stage gate example and the edges' covariances.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <Eigen/Dense>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "eidos_scan2d/scan_graph_2d.hpp"
#include "eidos_scan2d/scan_matcher_2d.hpp"

using eidos::scan2d::BaseScan;
using eidos::scan2d::GraphConfig;
using eidos::scan2d::MatcherConfig;
using eidos::scan2d::Points2;
using eidos::scan2d::ScanMatcher2D;

namespace
{

MatcherConfig config(double dimension, double resolution, double smear, double range)
{
  MatcherConfig c;
  c.search_space_dimension = dimension;
  c.search_space_resolution = resolution;
  c.smear_deviation = smear;
  c.range_threshold = range;
  return c;
}

using Walls = std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>>;

/// A 12 x 9 m room with an inner wall stub, a pillar and a slanted corner, as wall segments.
Walls room()
{
  Walls w{
    {{0, 0}, {12, 0}},
    {{12, 0}, {12, 7}},
    {{12, 7}, {10, 9}},
    {{10, 9}, {0, 9}},
    {{0, 9}, {0, 0}},
    {{4, 0}, {4, 3}},  // wall stub
    {{8, 5}, {8.6, 5}},
    {{8.6, 5}, {8.6, 5.4}},
    {{8.6, 5.4}, {8, 5.4}},
    {{8, 5.4}, {8, 5}}};  // pillar
  return w;
}

/// The corridor ring of test_scan2d.cpp: outer box 20 x 12 m, inner box 16 x 8 m, a pillar on each outer wall.
Walls corridorRing()
{
  Walls w;
  const auto box = [&w](double x0, double y0, double x1, double y1) {
    w.push_back({{x0, y0}, {x1, y0}});
    w.push_back({{x1, y0}, {x1, y1}});
    w.push_back({{x1, y1}, {x0, y1}});
    w.push_back({{x0, y1}, {x0, y0}});
  };
  box(-2, -2, 18, 10);
  box(0, 0, 16, 8);
  box(5, -2, 5.6, -1.6);
  box(17.5, 4, 18, 5);
  box(9, 9.5, 10, 10);
  box(-2, 2, -1.6, 2.8);
  return w;
}

/// Scan over `fov` (360 deg: from straight behind) with 0.5 deg steps from a sensor pose; points in the sensor frame,
/// counter-clockwise.
Points2 rayCast(const gtsam::Pose2 & sensor, const Walls & walls = room(), double fov = 2.0 * M_PI)
{
  Points2 out;
  const int rays = fov < 2.0 * M_PI ? static_cast<int>(std::lround(fov / (M_PI / 360.0))) + 1 : 720;
  for (int k = 0; k < rays; ++k) {
    const double a = -0.5 * fov + k * M_PI / 360.0;
    const Eigen::Vector2d o(sensor.x(), sensor.y());
    const Eigen::Vector2d d(std::cos(sensor.theta() + a), std::sin(sensor.theta() + a));
    double best = std::numeric_limits<double>::infinity();
    for (const auto & [p, q] : walls) {
      const Eigen::Vector2d e = q - p;
      const double den = d.x() * e.y() - d.y() * e.x();
      if (std::abs(den) < 1e-12) continue;
      const Eigen::Vector2d w = p - o;
      const double t = (w.x() * e.y() - w.y() * e.x()) / den;
      const double u = (w.x() * d.y() - w.y() * d.x()) / den;
      if (t > 0.05 && u >= 0.0 && u <= 1.0) best = std::min(best, t);
    }
    if (best <= 20.0) out.emplace_back(best * std::cos(a), best * std::sin(a));
  }
  return out;
}

}  // namespace

TEST(Scan2DSpec, RecoversAShiftedAndRotatedCopyWithinOneCell)
{
  const gtsam::Pose2 reference(3.0, 4.0, 0.3);
  const Points2 ref_pts = rayCast(reference);
  ScanMatcher2D seq{MatcherConfig{}};
  // No offset, and shifts with rotations near the coarse heading lattice (steps of 0.0349 rad): within one cell, both
  // unpenalised and penalised, with a finite positive position uncertainty.
  const std::vector<gtsam::Pose2> offsets{
    gtsam::Pose2(0.0, 0.0, 0.0),
    gtsam::Pose2(0.07, -0.04, 0.0),
    gtsam::Pose2(-0.12, 0.09, -0.1),
    gtsam::Pose2(0.03, 0.11, 2.0 * 0.0349)};
  for (const bool penalize : {false, true}) {
    for (const gtsam::Pose2 & offset : offsets) {
      const gtsam::Pose2 truth(
        reference.x() + offset.x(), reference.y() + offset.y(), reference.theta() + offset.theta());
      const Points2 pts = rayCast(truth);
      const auto r = seq.match(pts, reference, {BaseScan{reference, &ref_pts}}, penalize, true);
      EXPECT_NEAR(r.sensor_pose.x(), truth.x(), 0.01 + 1e-9) << penalize;
      EXPECT_NEAR(r.sensor_pose.y(), truth.y(), 0.01 + 1e-9) << penalize;
      EXPECT_NEAR(r.sensor_pose.theta(), truth.theta(), 0.0035) << penalize;
      EXPECT_GT(r.response, 0.5);
      EXPECT_TRUE(r.covariance.allFinite()) << penalize;
      EXPECT_GT(r.covariance(0, 0), 0.0) << penalize;
      EXPECT_GT(r.covariance(1, 1), 0.0) << penalize;
    }
  }
  // Halfway between two coarse headings, the coarse position compensates the heading error and the fine pass can
  // move it back by one cell only: within two cells.
  const gtsam::Pose2 between(3.07, 3.96, 0.35);
  const Points2 between_pts = rayCast(between);
  const auto b = seq.match(between_pts, reference, {BaseScan{reference, &ref_pts}}, false, true);
  EXPECT_NEAR(b.sensor_pose.x(), between.x(), 0.02 + 1e-9);
  EXPECT_NEAR(b.sensor_pose.y(), between.y(), 0.02 + 1e-9);
  EXPECT_NEAR(b.sensor_pose.theta(), between.theta(), 0.0035);

  // Loop matcher: 1.2 m / 0.7 m / 0.1 rad off, recovered within one 5 cm cell by the coarse lattice alone.
  ScanMatcher2D loop(config(8.0, 0.05, 0.03, 20.0));
  const gtsam::Pose2 truth(4.2, 3.3, 0.4);
  const Points2 pts = rayCast(truth);
  const auto r = loop.match(pts, reference, {BaseScan{reference, &ref_pts}}, false, false);
  EXPECT_NEAR(r.sensor_pose.x(), truth.x(), 0.05);
  EXPECT_NEAR(r.sensor_pose.y(), truth.y(), 0.05);
  EXPECT_NEAR(r.sensor_pose.theta(), truth.theta(), 0.0349);
  EXPECT_LT(r.covariance(0, 0), 9.0);
  EXPECT_LT(r.covariance(1, 1), 9.0);

  // A 270 deg scan in the corridor ring, searched around a guess that is not the reference pose (0.1 m / 0.1 m /
  // 4.6 deg off the truth).
  {
    const Walls ring = corridorRing();
    const gtsam::Pose2 base_pose(3.0, -1.0, 0.0);
    const gtsam::Pose2 corridor_truth(3.6, -0.9, 0.08);
    const Points2 base_pts = rayCast(base_pose, ring, 1.5 * M_PI);
    const Points2 scan_pts = rayCast(corridor_truth, ring, 1.5 * M_PI);
    ScanMatcher2D matcher{MatcherConfig{}};
    const auto c = matcher.match(scan_pts, gtsam::Pose2(3.5, -1.0, 0.0), {BaseScan{base_pose, &base_pts}}, true, true);
    EXPECT_NEAR(c.sensor_pose.x(), corridor_truth.x(), 0.03);
    EXPECT_NEAR(c.sensor_pose.y(), corridor_truth.y(), 0.02);
    EXPECT_NEAR(c.sensor_pose.theta(), corridor_truth.theta(), 0.01);
    EXPECT_GT(c.response, 0.5);
    EXPECT_GT(c.covariance(0, 0), 0.0);
    EXPECT_GT(c.covariance(2, 2), 0.0);
  }
}

TEST(Scan2DSpec, CullingKeepsCounterClockwiseSegmentsWithoutTheTail)
{
  // A circle of points around the view point, 0.06 rad apart (12 cm chords): every point is a checkpoint.
  Points2 ccw;
  for (int k = 0; k < 50; ++k) ccw.emplace_back(2.0 * std::cos(0.06 * k), 2.0 * std::sin(0.06 * k));
  const Points2 kept = eidos::scan2d::findValidPoints(ccw, Eigen::Vector2d::Zero());
  ASSERT_EQ(kept.size(), ccw.size() - 1);  // the last checkpoint is the never-emitted tail
  for (std::size_t k = 0; k < kept.size(); ++k) EXPECT_EQ(kept[k], ccw[k]);
  // Clockwise, every segment turns away from the view point.
  const Points2 cw(ccw.rbegin(), ccw.rend());
  EXPECT_TRUE(eidos::scan2d::findValidPoints(cw, Eigen::Vector2d::Zero()).empty());
  // Points within 10 cm of the first one are never emitted.
  const Points2 clump{{1.0, 1.0}, {1.01, 1.0}, {1.02, 1.01}};
  EXPECT_TRUE(eidos::scan2d::findValidPoints(clump, Eigen::Vector2d::Zero()).empty());
}

TEST(Scan2DSpec, InvalidConfigurationsAreRejected)
{
  EXPECT_THROW(ScanMatcher2D(config(0.51, 0.01, 0.1, 20.0)), std::invalid_argument);  // odd window / resolution
  EXPECT_THROW(ScanMatcher2D(config(0.5, 0.01, 0.11, 20.0)), std::invalid_argument);  // smear > 10 cells
  EXPECT_THROW(ScanMatcher2D(config(0.5, 0.01, 0.004, 20.0)), std::invalid_argument);  // smear < 0.5 cells
  EXPECT_THROW(ScanMatcher2D(config(0.5, 0.01, 0.1, 0.0)), std::invalid_argument);  // no range
  EXPECT_NO_THROW(ScanMatcher2D(config(0.3, 0.01, 0.005, 20.0)));
  GraphConfig g;
  g.scan_buffer_size = 0;
  EXPECT_THROW(eidos::scan2d::validateGraphConfig(g), std::invalid_argument);

  // Penalty floors are score factors (at most 1, not NaN); the coarse heading step is a whole number of fine steps.
  const auto shipped_with = [](auto change) {
    MatcherConfig c = config(0.5, 0.01, 0.1, 20.0);
    change(c);
    return c;
  };
  const std::vector<std::pair<MatcherConfig, bool>> cases{
    // (configuration, valid)
    {shipped_with([](MatcherConfig &) {}), true},
    {shipped_with([](MatcherConfig & c) { c.minimum_distance_penalty = c.minimum_angle_penalty = 1.0; }), true},
    {shipped_with([](MatcherConfig & c) { c.minimum_distance_penalty = 1.01; }), false},
    {shipped_with([](MatcherConfig & c) { c.minimum_angle_penalty = 1.5; }), false},
    {shipped_with([](MatcherConfig & c) { c.minimum_angle_penalty = std::nan(""); }), false},
    {shipped_with([](MatcherConfig & c) { c.fine_search_angle_offset = 0.003; }), false},  // 11.63 steps
    {shipped_with([](MatcherConfig & c) { c.fine_search_angle_offset = 0.00698; }), true},  // 5 steps
    {shipped_with([](MatcherConfig & c) {  // the library values, in degrees
       c.coarse_angle_resolution = 2.0 * M_PI / 180.0;
       c.fine_search_angle_offset = 0.2 * M_PI / 180.0;
     }),
     true},
  };
  for (std::size_t i = 0; i < cases.size(); ++i) {
    if (cases[i].second) {
      EXPECT_NO_THROW(eidos::scan2d::validateMatcherConfig(cases[i].first, "test")) << "case " << i;
    } else {
      EXPECT_THROW(eidos::scan2d::validateMatcherConfig(cases[i].first, "test"), std::invalid_argument) << "case " << i;
    }
  }
}

TEST(Scan2DSpec, OversizedGridsAndSearchesAreRejected)
{
  using eidos::scan2d::validateMatcherConfig;
  // 100 m of range at 2 mm cells: 100 000 cells a side, 10 GB. (Not constructed: validation alone must refuse it.)
  EXPECT_THROW(validateMatcherConfig(config(0.5, 0.002, 0.01, 100.0), "test"), std::invalid_argument);
  EXPECT_THROW(ScanMatcher2D(config(0.5, 0.002, 0.01, 100.0)), std::invalid_argument);
  // A long-range laser at the shipped resolutions is fine (20 093 and 4 165 cells a side).
  EXPECT_NO_THROW(validateMatcherConfig(config(0.5, 0.01, 0.1, 100.0), "test"));
  EXPECT_NO_THROW(validateMatcherConfig(config(8.0, 0.05, 0.03, 100.0), "test"));
  // A small grid, but 801 x 801 coarse positions with up to 81 headings each.
  EXPECT_THROW(validateMatcherConfig(config(8.0, 0.005, 0.01, 5.0), "test"), std::invalid_argument);
  // A heading step that gives millions of headings (the ratio to the fine step is still an integer).
  MatcherConfig c = config(0.5, 0.01, 0.1, 20.0);
  c.coarse_angle_resolution = 1e-6;
  c.fine_search_angle_offset = 1e-7;
  EXPECT_THROW(validateMatcherConfig(c, "test"), std::invalid_argument);
  c = config(0.5, 0.01, 0.1, 20.0);
  c.fine_search_angle_offset = c.coarse_angle_resolution / 100000.0;
  EXPECT_THROW(validateMatcherConfig(c, "test"), std::invalid_argument);
}

TEST(Scan2DSpec, RangeThresholdIsClippedIntoTheLaserRange)
{
  using eidos::scan2d::rangeThreshold;
  EXPECT_DOUBLE_EQ(rangeThreshold(25.0, 0.1, 30.0), 25.0);
  EXPECT_DOUBLE_EQ(rangeThreshold(40.0, 0.1, 30.0), 30.0);  // not beyond range_max
  EXPECT_DOUBLE_EQ(rangeThreshold(0.0, 0.1, 30.0), 30.0);  // not set: range_max
  EXPECT_DOUBLE_EQ(rangeThreshold(-1.0, 0.1, 30.0), 30.0);
  EXPECT_DOUBLE_EQ(rangeThreshold(0.05, 0.1, 30.0), 0.1);  // clipped up to range_min
  EXPECT_DOUBLE_EQ(rangeThreshold(20.0, 0.1, 0.0), 0.0);  // a laser without a range: no grid can be built
}

TEST(Scan2DSpec, GateComparesStampsAsIntegerNanoseconds)
{
  // Two stamps of a recorded drive, 499 999 772 ns apart: less than minimum_time_interval (0.5 s). As double seconds
  // they are exactly 0.5 s apart, because doubles near 1.8e9 s resolve only 238 ns.
  const std::int64_t sec = 1796349365;
  const std::int64_t first = sec * 1000000000 + 132383241;
  const std::int64_t second = sec * 1000000000 + 632383013;
  const auto seconds = [sec](std::int64_t stamp) {
    return static_cast<double>(sec) + static_cast<double>(stamp - sec * 1000000000) * 1e-9;
  };
  ASSERT_EQ(second - first, 499999772);
  ASSERT_EQ(std::llround(seconds(second) * 1e9) - std::llround(seconds(first) * 1e9), 500000000);

  const auto scan_at = [&seconds](double x, std::int64_t stamp, bool with_stamp) {
    auto s = std::make_shared<eidos::scan2d::Scan>();
    s->time = seconds(stamp);
    if (with_stamp) s->stamp_ns = stamp;
    s->odom_pose = gtsam::Pose2(2.0 + x, 4.5, 0.0);
    s->points = rayCast(s->odom_pose);
    return s;
  };
  const gtsam::Pose2 start(2.0, 4.5, 0.0);
  eidos::scan2d::ScanGraph2D graph(GraphConfig{}, gtsam::Pose2());
  EXPECT_TRUE(graph.process(scan_at(0.0, first, true), start));
  EXPECT_FALSE(graph.process(scan_at(0.6, second, true), start));  // 228 ns too early
  EXPECT_TRUE(graph.process(scan_at(0.6, first + 500000000, true), start));
  // Without the integer stamp only the double is left, and the early scan passes.
  eidos::scan2d::ScanGraph2D by_seconds(GraphConfig{}, gtsam::Pose2());
  EXPECT_TRUE(by_seconds.process(scan_at(0.0, first, false), start));
  EXPECT_TRUE(by_seconds.process(scan_at(0.6, second, false), start));
}

TEST(Scan2DSpec, EdgeCovarianceForTheSolverIsNeverSingular)
{
  using eidos::scan2d::conditionedCovariance;
  using eidos::scan2d::kMinimumEdgeVariance;
  // A healthy covariance passes unchanged.
  Eigen::Matrix3d good;
  good << 0.02, -0.001, 0.0, -0.001, 0.0015, 0.0, 0.0, 0.0, 0.00013;
  EXPECT_EQ(conditionedCovariance(good), good);
  // Rank 1 (a variance along one direction only): the two null directions get the minimum variance, the third stays.
  const Eigen::Vector3d v = Eigen::Vector3d(1.0, 2.0, 0.5).normalized();
  const Eigen::Matrix3d singular = 0.04 * v * v.transpose();
  const Eigen::Matrix3d fixed = conditionedCovariance(singular);
  EXPECT_TRUE(fixed.isApprox(fixed.transpose(), 0.0));
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(fixed);
  EXPECT_GE(es.eigenvalues().minCoeff(), 0.999 * kMinimumEdgeVariance);
  EXPECT_NEAR(es.eigenvalues().maxCoeff(), 0.04, 1e-9);
  EXPECT_NEAR(v.dot(fixed * v), 0.04, 1e-9);
  EXPECT_TRUE(fixed.inverse().allFinite());
  // Zero and slightly indefinite matrices as well.
  const Eigen::Matrix3d floor = kMinimumEdgeVariance * Eigen::Matrix3d::Identity();
  EXPECT_TRUE(conditionedCovariance(Eigen::Matrix3d::Zero()).isApprox(floor));
  Eigen::Matrix3d indefinite = good;
  indefinite(2, 2) = -1e-12;
  EXPECT_GE(
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(conditionedCovariance(indefinite)).eigenvalues().minCoeff(),
    0.999 * kMinimumEdgeVariance);
  // No information: as wide as an undetermined match.
  Eigen::Matrix3d broken = good;
  broken(0, 1) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(conditionedCovariance(broken).isApprox(eidos::scan2d::kMaximumVariance * Eigen::Matrix3d::Identity()));
}

TEST(Scan2DSpec, TwoStageReferencesDriftApart)
{
  // Edge-case example of the spec: keyframe at x = 0. A scan at 0.45 m passes the travel gate (0.2025 >= 0.2 m^2)
  // but not the keyframe distance (0.2025 < 0.25 m^2), and moves the travel gate's reference to 0.45 m. A scan at
  // 0.60 m is then only 0.15 m from it and is dropped, although it is 0.60 m from the keyframe.
  GraphConfig cfg;
  cfg.keyframe_gate = eidos::scan2d::KeyframeGate::kTwoStage;
  eidos::scan2d::ScanGraph2D graph(cfg, gtsam::Pose2());
  const auto scan_at = [](double x, double t) {
    auto s = std::make_shared<eidos::scan2d::Scan>();
    s->time = t;
    s->odom_pose = gtsam::Pose2(2.0 + x, 4.5, 0.0);
    s->points = rayCast(s->odom_pose);
    return s;
  };
  EXPECT_TRUE(graph.process(scan_at(0.0, 1.0), gtsam::Pose2(2.0, 4.5, 0.0)));
  EXPECT_FALSE(graph.process(scan_at(0.45, 2.0), gtsam::Pose2()));
  EXPECT_FALSE(graph.process(scan_at(0.60, 3.0), gtsam::Pose2()));
  EXPECT_TRUE(graph.process(scan_at(0.90, 4.0), gtsam::Pose2()));
  // The default gate takes the 0.45 m scan.
  eidos::scan2d::ScanGraph2D plain(GraphConfig{}, gtsam::Pose2());
  EXPECT_TRUE(plain.process(scan_at(0.0, 1.0), gtsam::Pose2(2.0, 4.5, 0.0)));
  EXPECT_TRUE(plain.process(scan_at(0.45, 2.0), gtsam::Pose2()));
}

TEST(Scan2DSpec, EdgesCarryTheRelativePoseAndTheRotatedCovariance)
{
  // Mounting offset: the edge relates robot poses, its covariance is the match's rotated into the `from` frame.
  const gtsam::Pose2 mount(0.3, 0.1, 0.2);
  eidos::scan2d::ScanGraph2D graph(GraphConfig{}, mount);
  const gtsam::Pose2 start(2.0, 4.5, 0.4);
  std::vector<gtsam::Pose2> truth{start, start.compose(gtsam::Pose2(0.6, 0.05, 0.03))};
  for (std::size_t i = 0; i < truth.size(); ++i) {
    auto s = std::make_shared<eidos::scan2d::Scan>();
    s->time = 1.0 + static_cast<double>(i);
    s->odom_pose = i == 0 ? truth[0] : truth[0].compose(gtsam::Pose2(0.58, 0.0, 0.0));  // 2-6 cm odometry error
    s->points = rayCast(truth[i].compose(mount));
    const auto res = graph.process(s, start);
    ASSERT_TRUE(res);
    if (i == 0) continue;
    ASSERT_FALSE(res->edges.empty());
    const auto & e = res->edges.front();
    EXPECT_EQ(e.type, eidos::scan2d::Edge::Type::kSequential);
    const gtsam::Pose2 expected = truth[0].between(truth[1]);
    EXPECT_NEAR(e.measurement.x(), expected.x(), 0.015);
    EXPECT_NEAR(e.measurement.y(), expected.y(), 0.015);
    EXPECT_NEAR(e.measurement.theta(), expected.theta(), 0.005);
    EXPECT_TRUE(e.covariance.isApprox(e.covariance.transpose()));
    EXPECT_GT(e.covariance(0, 0), 0.0);
  }
}
