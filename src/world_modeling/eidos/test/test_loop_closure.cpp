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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <utility>
#include <vector>

#include <small_gicp/registration/registration_helper.hpp>

#include "eidos/plugins/factors/loop_closure_utils.hpp"
#include "eidos/utils/small_gicp_ros.hpp"

namespace lc = eidos::loop_closure;

namespace
{

// ---------------------------------------------------------------------------
// Synthetic flat (2D-scan) worlds
// ---------------------------------------------------------------------------

struct Segment
{
  Eigen::Vector2d a, b;
};

/// Straight corridor along x, 2 m wide, from x=-12 to 12. With recesses, the upper wall has a
/// 0.8 m wide, 0.5 m deep recess every 4 m.
std::vector<Segment> corridor(bool recesses)
{
  std::vector<Segment> w{{{-12, -1}, {12, -1}}};
  if (!recesses) {
    w.push_back({{-12, 1}, {12, 1}});
    return w;
  }
  double x = -12;
  for (int k = -3; k < 3; ++k) {
    const double r0 = 4.0 * k + 1.0, r1 = r0 + 0.8;
    w.push_back({{x, 1}, {r0, 1}});
    w.push_back({{r0, 1}, {r0, 1.5}});
    w.push_back({{r0, 1.5}, {r1, 1.5}});
    w.push_back({{r1, 1.5}, {r1, 1}});
    x = r1;
  }
  w.push_back({{x, 1}, {12, 1}});
  return w;
}

/// Points sampled every `step` along the segments, seen from a sensor at (sx, 0) facing +x, kept
/// within `range` of the sensor, in the sensor frame, with in-plane noise; z = 0 (flat cloud).
std::shared_ptr<small_gicp::PointCloud> scan(
  const std::vector<Segment> & world, double sx, double range, double step, double phase, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, 0.01);
  auto cloud = std::make_shared<small_gicp::PointCloud>();
  for (const auto & s : world) {
    const double len = (s.b - s.a).norm();
    for (double d = phase; d < len; d += step) {
      const Eigen::Vector2d p = s.a + (s.b - s.a) * (d / len);
      if (std::abs(p.x() - sx) > range) continue;
      cloud->points.emplace_back(p.x() - sx + noise(rng), p.y() + noise(rng), 0.0, 1.0);
    }
  }
  return cloud;
}

struct Prepared
{
  small_gicp::PointCloud::Ptr cloud;
  std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> tree;
};

Prepared prepare(const small_gicp::PointCloud & raw, bool planar)
{
  auto [cloud, tree] = eidos::preprocessPoints(raw, 0.1, 10, 1, planar);
  return {cloud, tree};
}

/// Translational information along x over that along y (corridor axis over across), from H's
/// translation block ([rot, trans] order).
double alongOverAcross(const small_gicp::RegistrationResult & r)
{
  return r.H(3, 3) / r.H(4, 4);
}

small_gicp::RegistrationResult align(const Prepared & target, const Prepared & source, const Eigen::Isometry3d & init)
{
  small_gicp::RegistrationSetting setting;
  setting.type = small_gicp::RegistrationSetting::GICP;
  setting.max_correspondence_distance = 0.5;
  setting.max_iterations = 100;
  setting.num_threads = 1;
  return small_gicp::align(*target.cloud, *source.cloud, *target.tree, init, setting);
}

}  // namespace

// ---------------------------------------------------------------------------
// Covariance model for flat scans
// ---------------------------------------------------------------------------

TEST(LoopClosurePlanar, OutOfPlaneRmsSeparatesFlatFrom3D)
{
  // The plugin's tolerance on the source scan is 5 mm.
  auto flat = scan(corridor(true), 0.0, 8.0, 0.05, 0.0, 1);
  EXPECT_LT(eidos::planeRms(*flat), 1e-6);

  small_gicp::PointCloud box;
  for (int i = 0; i < 20; ++i) {
    for (int j = 0; j < 20; ++j) {
      box.points.emplace_back(i * 0.1, j * 0.1, 0.0, 1.0);
      box.points.emplace_back(i * 0.1, 0.0, j * 0.1, 1.0);
    }
  }
  EXPECT_GT(eidos::planeRms(box), 0.1);
}

TEST(LoopClosurePlanar, PlanarCovariancesRecoverAlongCorridorOffset)
{
  // The source keyframe is really 0.3 m further along the corridor than the initial guess says.
  const auto world = corridor(true);
  auto target_raw = scan(world, 0.0, 10.0, 0.05, 0.0, 2);
  auto source_raw = scan(world, 0.3, 8.0, 0.05, 0.023, 3);
  auto target = prepare(*target_raw, true);
  auto source = prepare(*source_raw, true);

  auto result = align(target, source, Eigen::Isometry3d::Identity());
  ASSERT_TRUE(result.converged);
  EXPECT_NEAR(result.T_target_source.translation().x(), 0.3, 0.05);
  EXPECT_NEAR(result.T_target_source.translation().y(), 0.0, 0.05);

  // The 3D surface model recovers this offset too (the recess side walls pull it along), but its Hessian
  // weighs the corridor axis as much as the direction across the walls; the line model's does not.
  auto r3d = align(prepare(*target_raw, false), prepare(*source_raw, false), Eigen::Isometry3d::Identity());
  std::cout << "along-corridor offset 0.300 m: planar model " << result.T_target_source.translation().x()
            << " m, 3d model " << r3d.T_target_source.translation().x() << " m; information along/across: planar "
            << alongOverAcross(result) << ", 3d " << alongOverAcross(r3d) << std::endl;
  EXPECT_NEAR(alongOverAcross(r3d), 1.0, 0.2);
  EXPECT_LT(alongOverAcross(result), 0.5);
}

TEST(LoopClosurePlanar, CorridorShiftIsRecoveredOnlyWithLineCovariances)
{
  // Side walls y = +-1 m for x in [-10, 10], an end wall at x = 6, points every 2 cm, z = 0, 1 cm in-plane
  // noise (without noise every wall neighbourhood is exactly collinear and the eigen solver's tie order
  // decides the result). The source is the same scene 0.3 m further along; the initial guess is identity.
  // At the 0.4 m leaf the end wall that fixes the offset is only six voxels whose neighbourhoods reach
  // into the side walls, so less of the shift is recovered than at 0.1 m.
  auto make = [](double dx, unsigned seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> n(0.0, 0.01);
    small_gicp::PointCloud c;
    auto add = [&](double x, double y) {
      const double ex = n(rng);
      const double ey = n(rng);
      c.points.emplace_back(x + dx + ex, y + ey, 0.0, 1.0);
    };
    for (int i = 0; i <= 1000; ++i) {
      add(-10.0 + 0.02 * i, 1.0);
      add(-10.0 + 0.02 * i, -1.0);
    }
    for (int i = 0; i <= 100; ++i) add(6.0, -1.0 + 0.02 * i);
    return c;
  };

  struct Setting
  {
    const char * name;
    double leaf;
    double correspondence;
    double min_recovered;  ///< of the line model
  };

  const double shift = 0.3;
  const auto target_raw = make(0.0, 11);
  const auto source_raw = make(-shift, 23);
  for (const Setting & cfg : {Setting{"EVE", 0.4, 2.0, 0.5}, Setting{"F1TENTH", 0.1, 0.5, 0.85}}) {
    auto recovered = [&](bool planar) {
      auto [target, target_tree] = eidos::preprocessPoints(target_raw, cfg.leaf, 10, 1, planar);
      auto [source, source_tree] = eidos::preprocessPoints(source_raw, cfg.leaf, 10, 1, planar);
      small_gicp::RegistrationSetting setting;
      setting.type = small_gicp::RegistrationSetting::GICP;
      setting.max_correspondence_distance = cfg.correspondence;
      setting.max_iterations = 100;
      setting.num_threads = 1;
      const auto r = small_gicp::align(*target, *source, *target_tree, Eigen::Isometry3d::Identity(), setting);
      EXPECT_TRUE(r.converged);
      return r.T_target_source.translation().x() / shift;
    };
    const double line_model = recovered(true);
    const double surface_model = recovered(false);
    std::cout << cfg.name << " loop-closure settings, 0.3 m along-corridor shift recovered: planar "
              << 100.0 * line_model << " %, 3d " << 100.0 * surface_model << " %" << std::endl;
    EXPECT_LT(surface_model, 0.5) << cfg.name << ": the stall is reproduced";
    EXPECT_GT(line_model, cfg.min_recovered) << cfg.name;
    EXPECT_GT(line_model, 1.3 * surface_model) << cfg.name;
    EXPECT_LT(line_model, 1.15) << cfg.name;
  }
}

// ---------------------------------------------------------------------------
// Acceptance test at the registered pose
// ---------------------------------------------------------------------------

TEST(LoopClosureAcceptance, CorridorDegeneracyIsVisibleOnlyWithPlanarCovariances)
{
  // Correct registration (identity) of two scans of the same corridor, 0.023 m sampling phase apart.
  for (bool recesses : {true, false}) {
    const auto world = corridor(recesses);
    auto target_raw = scan(world, 0.0, 10.0, 0.05, 0.0, 4);
    auto source_raw = scan(world, 0.0, 8.0, 0.05, 0.023, 5);

    auto planar = align(prepare(*target_raw, true), prepare(*source_raw, true), Eigen::Isometry3d::Identity());
    auto flat3d = align(prepare(*target_raw, false), prepare(*source_raw, false), Eigen::Isometry3d::Identity());
    const double info_planar = lc::weakestTranslationInformation(planar.H, planar.num_inliers);
    const double info_3d = lc::weakestTranslationInformation(flat3d.H, flat3d.num_inliers);
    std::cout << (recesses ? "recess" : "featureless") << " corridor: weakest translation information planar "
              << info_planar << ", 3d " << info_3d << std::endl;

    // The 3D surface model is isotropic in the scan plane: about 0.5 per point whatever the geometry.
    EXPECT_LT(info_3d, 2.0);
    if (recesses) {
      EXPECT_GT(info_planar, 10.0);  // recess side walls fix the along-corridor position
    } else {
      EXPECT_LT(info_planar, 2.0);  // featureless: nothing constrains the corridor axis
    }
  }
}

TEST(LoopClosureAcceptance, SparseScanNeedsAbsolutelyConstrainingPoints)
{
  // A featureless corridor plus one short obstacle facing its axis (a leg, a post). Its few points lift
  // the per-inlier information above 2.0, although the along-corridor position rests on them alone; the
  // absolute floor rejects it. The recess corridor has many facing points and passes both.
  auto stub_corridor = corridor(false);
  stub_corridor.push_back({{2.0, -0.3}, {2.0, 0.3}});

  auto information = [](const std::vector<Segment> & world) {
    const auto target = prepare(*scan(world, 0.0, 10.0, 0.05, 0.0, 8), true);
    const auto source = prepare(*scan(world, 0.0, 8.0, 0.05, 0.023, 9), true);
    const auto r = align(target, source, Eigen::Isometry3d::Identity());
    EXPECT_TRUE(r.converged);
    return std::make_pair(lc::weakestTranslationInformation(r.H, r.num_inliers), lc::constrainingPoints(r.H));
  };
  const auto [stub_per_inlier, stub_points] = information(stub_corridor);
  const auto [recess_per_inlier, recess_points] = information(corridor(true));
  std::cout << "stub corridor: per inlier " << stub_per_inlier << ", constraining points " << stub_points
            << "; recess corridor: per inlier " << recess_per_inlier << ", constraining points " << recess_points
            << std::endl;

  lc::AcceptanceGates gates;  // per inlier 2.0, 10 constraining points
  EXPECT_GT(stub_per_inlier, gates.min_information);  // the per-inlier gate alone would accept it
  EXPECT_LT(stub_points, gates.min_constraining_points);
  EXPECT_GT(recess_per_inlier, gates.min_information);
  EXPECT_GT(recess_points, gates.min_constraining_points);

  // Synthetic H: 173 wall points (0.5 each along the axis) and one fully
  // facing point (500): 3.4 per inlier passes 2.0, 1.2 constraining points fail 10.
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  H.topLeftCorner<3, 3>() = 1e4 * Eigen::Matrix3d::Identity();
  H.bottomRightCorner<3, 3>().diagonal() << 173 * 0.5 + 500.0, 174 * 500.0, 174 * 500.0;
  EXPECT_NEAR(lc::weakestTranslationInformation(H, 174), 3.37, 0.01);
  EXPECT_NEAR(lc::constrainingPoints(H), 1.17, 0.01);
}

TEST(LoopClosureAcceptance, FitnessAtRegisteredPose)
{
  const auto world = corridor(true);
  auto target = prepare(*scan(world, 0.0, 10.0, 0.05, 0.0, 6), true);
  auto source = prepare(*scan(world, 0.0, 8.0, 0.05, 0.023, 7), true);

  const auto good = lc::evaluateFitness(*source.cloud, *target.tree, Eigen::Isometry3d::Identity(), 0.5, 0.2);
  EXPECT_EQ(good.source_size, source.cloud->size());
  EXPECT_GT(static_cast<double>(good.tight_matches) / good.source_size, 0.9);
  EXPECT_LT(good.tight_rms, 0.05);

  // Wrong pose: 0.7 m across the corridor. Walls no longer coincide.
  Eigen::Isometry3d off = Eigen::Isometry3d::Identity();
  off.translation() = Eigen::Vector3d(0.0, 0.7, 0.0);
  const auto bad = lc::evaluateFitness(*source.cloud, *target.tree, off, 0.5, 0.2);
  EXPECT_LT(static_cast<double>(bad.tight_matches) / bad.source_size, 0.25);
  EXPECT_LE(bad.loose_matches, good.loose_matches);
}

TEST(LoopClosureAcceptance, RejectReasonOrderAndDisabledGates)
{
  lc::AcceptanceGates gates;  // defaults: ratio 0.3, 50 matches, overlap 0.25, rms 0.4, info 2, caps off
  lc::AcceptanceMetrics m;
  m.inlier_ratio = 0.9;
  m.tight_matches = 500;
  m.overlap = 0.8;
  m.rms = 0.05;
  m.information = 50.0;
  m.constraining_points = 200.0;
  m.correction_m = 7.4;
  m.correction_deg = 72.0;
  EXPECT_EQ(lc::rejectReason(m, gates), nullptr);  // correction caps are off by default

  gates.max_correction_deg = 30.0;
  EXPECT_STREQ(lc::rejectReason(m, gates), "correction");
  gates.max_correction_deg = 0.0;

  m.constraining_points = 3.0;
  EXPECT_STREQ(lc::rejectReason(m, gates), "constraining_points");
  gates.min_constraining_points = 0.0;
  EXPECT_EQ(lc::rejectReason(m, gates), nullptr);

  m.information = 0.6;
  EXPECT_STREQ(lc::rejectReason(m, gates), "degenerate");
  gates.min_information = 0.0;
  EXPECT_EQ(lc::rejectReason(m, gates), nullptr);

  m.rms = 0.5;
  EXPECT_STREQ(lc::rejectReason(m, gates), "rms");
  m.overlap = 0.1;
  EXPECT_STREQ(lc::rejectReason(m, gates), "overlap");
  m.tight_matches = 10;
  EXPECT_STREQ(lc::rejectReason(m, gates), "min_inliers");
  m.inlier_ratio = 0.2;
  EXPECT_STREQ(lc::rejectReason(m, gates), "inlier_ratio");
}

// ---------------------------------------------------------------------------
// Candidate search gates
// ---------------------------------------------------------------------------

namespace
{

/// Keyframes along a polyline of 2D waypoints, one every `spacing` m, at `speed` m/s; a `pause`
/// (s) is inserted before keyframe `pause_before` (no keyframes while stopped).
std::vector<lc::KeyframeEntry> drive(
  const std::vector<Eigen::Vector2d> & waypoints,
  double spacing,
  double speed,
  int pause_before = -1,
  double pause = 0.0)
{
  std::vector<lc::KeyframeEntry> out;
  double t = 0.0;
  Eigen::Vector2d last = waypoints.front();
  double carry = 0.0;  // distance travelled since the last keyframe
  auto add = [&](const Eigen::Vector2d & p, double yaw) {
    if (static_cast<int>(out.size()) == pause_before) t += pause;
    lc::KeyframeEntry e;
    e.key = out.size() + 1;
    e.position = Eigen::Vector3d(p.x(), p.y(), 0.0);
    e.yaw = yaw;  // facing the direction of travel
    e.time = t;
    out.push_back(e);
  };
  const Eigen::Vector2d d0 = waypoints[1] - waypoints[0];
  add(last, std::atan2(d0.y(), d0.x()));
  for (size_t w = 1; w < waypoints.size(); ++w) {
    const Eigen::Vector2d d = waypoints[w] - last;
    const double len = d.norm();
    double s = spacing - carry;
    bool placed = false;
    for (; s <= len; s += spacing) {
      t += spacing / speed;
      add(last + d * (s / len), std::atan2(d.y(), d.x()));
      placed = true;
    }
    carry = placed ? len - (s - spacing) : carry + len;
    last = waypoints[w];
  }
  lc::accumulatePath(out);
  return out;
}

std::vector<Eigen::Vector2d> circle(double radius, double laps)
{
  std::vector<Eigen::Vector2d> pts;
  const int n = static_cast<int>(360 * laps);
  for (int i = 0; i <= n; ++i) {
    const double a = i * M_PI / 180.0;
    pts.emplace_back(radius * std::cos(a), radius * std::sin(a));
  }
  return pts;
}

}  // namespace

TEST(LoopClosureCandidates, DriveHelperSpacing)
{
  auto kf = drive(circle(100.0 / (2.0 * M_PI), 1.0), 5.0, 5.0);
  ASSERT_GE(kf.size(), 20u);
  for (size_t i = 1; i < kf.size(); ++i) {
    EXPECT_NEAR(kf[i].path - kf[i - 1].path, 5.0, 0.05);
    EXPECT_NEAR(kf[i].time - kf[i - 1].time, 1.0, 1e-9);
  }
}

TEST(LoopClosureCandidates, SlowDriveDoesNotCloseOnOwnTrail)
{
  // A slow platform: 2 m keyframes at 0.2 m/s, search_radius 10 m, search_time_diff 30 s.
  auto kf = drive({{0, 0}, {200, 0}}, 2.0, 0.2);
  lc::CandidateGates gates;
  gates.search_radius = 10.0;
  gates.search_time_diff = 30.0;
  gates.search_path_diff = 0.0;  // time gate only
  gates.min_heading_span_deg = 0.0;
  int own_trail = 0;
  for (size_t s = 0; s < kf.size(); ++s) own_trail += lc::selectCandidate(kf, s, gates) >= 0;
  EXPECT_GT(own_trail, 50);  // most keyframes find a keyframe a few positions back

  gates.search_path_diff = 2.0 * gates.search_radius;
  for (size_t s = 0; s < kf.size(); ++s) EXPECT_EQ(lc::selectCandidate(kf, s, gates), -1) << "source " << s;

  // The heading gate alone also rejects the own trail: driving straight on is no return.
  gates.search_path_diff = 0.0;
  gates.min_heading_span_deg = 90.0;
  for (size_t s = 0; s < kf.size(); ++s) EXPECT_EQ(lc::selectCandidate(kf, s, gates), -1) << "source " << s;
}

TEST(LoopClosureCandidates, PauseDoesNotCloseOnOwnTrail)
{
  // EVE-like: 5 m keyframes at 10 m/s, a 100 s stop before keyframe 6, search 20 m / 80 s.
  auto kf = drive({{0, 0}, {100, 0}}, 5.0, 10.0, 6, 100.0);
  lc::CandidateGates gates;
  gates.search_radius = 20.0;
  gates.search_time_diff = 80.0;
  gates.search_path_diff = 0.0;
  gates.min_heading_span_deg = 0.0;
  EXPECT_EQ(lc::selectCandidate(kf, 6, gates), 5);  // the keyframe just before the stop
  gates.min_heading_span_deg = 90.0;
  EXPECT_EQ(lc::selectCandidate(kf, 6, gates), -1);  // standing still is no turn either
  gates.search_path_diff = 40.0;
  for (size_t s = 0; s < kf.size(); ++s) EXPECT_EQ(lc::selectCandidate(kf, s, gates), -1) << "source " << s;
}

TEST(LoopClosureCandidates, SecondLapFindsFirstLap)
{
  // Two laps of a 100 m circle, 5 m keyframes at 5 m/s.
  auto kf = drive(circle(100.0 / (2.0 * M_PI), 2.0), 5.0, 5.0);
  lc::CandidateGates gates;
  gates.search_radius = 10.0;
  gates.search_time_diff = 15.0;
  gates.search_path_diff = 20.0;
  const size_t source = kf.size() - 5;  // late in lap 2
  const int c = lc::selectCandidate(kf, source, gates);
  ASSERT_GE(c, 0);
  EXPECT_LT(kf[c].path, 100.0);  // on lap 1
  EXPECT_LT((kf[c].position - kf[source].position).norm(), 2.6);  // the same place
}

TEST(LoopClosureCandidates, HeadingUnwrapsAlongTheTrajectory)
{
  // Two laps of a circle: the yaw wraps at +-180 deg every lap, the unwrapped heading keeps turning.
  auto kf = drive(circle(100.0 / (2.0 * M_PI), 2.0), 5.0, 5.0);
  ASSERT_GE(kf.size(), 40u);
  for (size_t i = 1; i < kf.size(); ++i) {
    EXPECT_GT(kf[i].heading, kf[i - 1].heading);  // counter-clockwise: always turning left
    EXPECT_LT(kf[i].heading - kf[i - 1].heading, 0.5);
  }
  EXPECT_NEAR(kf.back().heading - kf.front().heading, 4.0 * M_PI, 0.4);
}

TEST(LoopClosureCandidates, HeadingGateRejectsOdometrySlideKeepsRevisits)
{
  // The vehicle drives straight down a corridor, but the estimate goes 10 m forward and slides 10 m back
  // with the heading unchanged.
  lc::CandidateGates gates;  // F1TENTH: 3 m, 15 s, 6 m, heading 90 deg (default)
  gates.search_radius = 3.0;
  gates.search_time_diff = 15.0;
  gates.search_path_diff = 6.0;
  std::vector<lc::KeyframeEntry> slide;
  for (int k = 0; k <= 20; ++k) {
    lc::KeyframeEntry e;
    e.key = k + 1;
    e.position = Eigen::Vector3d(k <= 10 ? 1.0 * k : 10.0 - 1.0 * (k - 10), 0.02 * k, 0.0);
    e.yaw = 0.01 * std::sin(k);  // straight on, a little heading noise
    e.time = k;
    slide.push_back(e);
  }
  lc::accumulatePath(slide);
  lc::CandidateGates no_heading = gates;
  no_heading.min_heading_span_deg = 0.0;
  EXPECT_GE(lc::selectCandidate(slide, 20, no_heading), 0);  // the other gates take it
  lc::CandidateStats stats;
  EXPECT_EQ(lc::selectCandidate(slide, 20, gates, &stats), -1);
  EXPECT_GT(stats.heading_rejected, 0u);
  EXPECT_EQ(stats.heading_rejected, stats.path_ok);
  EXPECT_LT(stats.max_rejected_span_deg, 2.0);

  // True revisits turn: a loop (360 deg) ...
  auto loop = drive(circle(100.0 / (2.0 * M_PI), 2.0), 5.0, 5.0);
  gates.search_radius = 10.0;
  gates.search_path_diff = 20.0;
  EXPECT_GE(lc::selectCandidate(loop, loop.size() - 5, gates), 0);
  // ... and an out-and-back route with a U-turn (180 deg).
  auto back = drive({{0, 0}, {50, 0}, {50, 4}, {0, 4}}, 5.0, 5.0);
  const size_t source = back.size() - 3;  // on the way back, at (14, 4)
  stats = {};
  const int c = lc::selectCandidate(back, source, gates, &stats);
  ASSERT_GE(c, 0);
  EXPECT_LT(back[c].path, 50.0);  // the outbound leg
  EXPECT_EQ(stats.heading_rejected, 0u);
  // A vehicle that comes back by reversing needs the gate off.
  gates.min_heading_span_deg = 200.0;
  EXPECT_EQ(lc::selectCandidate(back, source, gates), -1);
}

// ---------------------------------------------------------------------------
// The candidate submap never contains the source's own stretch of trajectory
// ---------------------------------------------------------------------------

TEST(LoopClosureTarget, MembersAreTheCandidatesStretchOnly)
{
  // Three laps of a 100 m circle (radius 15.9 m), 5 m keyframes at 5 m/s. Every keyframe of laps 2
  // and 3 has the previous lap within reach, and earlier closures would have linked the laps.
  auto kf = drive(circle(100.0 / (2.0 * M_PI), 3.0), 5.0, 5.0);
  lc::CandidateGates cg;
  cg.search_radius = 10.0;
  cg.search_time_diff = 15.0;
  cg.search_path_diff = 20.0;
  lc::TargetGates tg;
  tg.submap_radius = 25.0;
  tg.max_states = 15;
  tg.search_time_diff = cg.search_time_diff;
  tg.search_path_diff = cg.search_path_diff;

  int checked = 0;
  for (size_t source = 0; source < kf.size(); ++source) {
    const int c = lc::selectCandidate(kf, source, cg);
    if (c < 0) continue;
    const auto members = lc::collectTarget(kf, source, static_cast<size_t>(c), tg);
    ASSERT_FALSE(members.empty()) << "source " << source;
    EXPECT_EQ(members.front(), static_cast<size_t>(c));
    EXPECT_LE(members.size(), 15u);
    size_t lo = members.front(), hi = members.front();
    for (size_t m : members) {
      EXPECT_NE(m, source);
      EXPECT_LE((kf[m].position - kf[c].position).norm(), tg.submap_radius + 1e-9);
      EXPECT_GE(std::abs(kf[m].time - kf[source].time), tg.search_time_diff);
      EXPECT_GE(std::abs(kf[m].path - kf[source].path), tg.search_path_diff);
      lo = std::min(lo, m);
      hi = std::max(hi, m);
    }
    EXPECT_EQ(hi - lo + 1, members.size()) << "members must be one contiguous stretch, source " << source;
    ++checked;
  }
  EXPECT_GT(checked, 30);
}

TEST(LoopClosureTarget, WalkStopsAtRadiusAndAtTheSourceWindow)
{
  // Straight line, 1 m keyframes, 1 s apart. Source 60, candidate 30 (pretend it is a revisit).
  auto kf = drive({{0, 0}, {100, 0}}, 1.0, 1.0);
  lc::TargetGates tg;
  tg.submap_radius = 5.0;
  tg.max_states = 100;
  tg.search_time_diff = 0.0;
  tg.search_path_diff = 0.0;
  auto members = lc::collectTarget(kf, 60, 30, tg);
  EXPECT_EQ(members.size(), 11u);  // 25..35: radius 5 m both ways

  tg.search_path_diff = 27.5;  // keyframes 33..60 are within 27.5 m of the source
  members = lc::collectTarget(kf, 60, 30, tg);
  for (size_t m : members) EXPECT_LE(m, 32u);
  EXPECT_EQ(members.size(), 8u);  // 25..32

  tg.max_states = 3;
  members = lc::collectTarget(kf, 60, 30, tg);
  EXPECT_EQ(members, (std::vector<size_t>{30, 31, 29}));
}

// ---------------------------------------------------------------------------
// One closure per stretch of a revisit
// ---------------------------------------------------------------------------

TEST(LoopClosureSpacing, OneClosurePerSpacingAlongARevisit)
{
  // A 200 m revisit with 5 m keyframes in which every registration would be accepted.
  auto count = [](double min_spacing) {
    lc::ClosureSpacing spacing(min_spacing);
    int accepted = 0;
    for (int k = 0; k <= 40; ++k) {
      const double path = 1000.0 + 5.0 * k;
      if (!spacing.allows(path)) continue;
      spacing.accept(path);
      ++accepted;
    }
    return accepted;
  };
  EXPECT_EQ(count(0.0), 41);  // off: one closure per keyframe
  EXPECT_EQ(count(20.0), 11);  // every 4th keyframe
}

TEST(LoopClosureSpacing, RejectedRegistrationsDoNotCountAndResetClears)
{
  lc::ClosureSpacing spacing(20.0);
  EXPECT_TRUE(spacing.allows(100.0));
  // A rejected registration at 100 m is never accepted: the next source is tried at once.
  EXPECT_TRUE(spacing.allows(105.0));
  spacing.accept(105.0);
  EXPECT_FALSE(spacing.allows(110.0));
  EXPECT_TRUE(spacing.allows(125.0));
  spacing.reset();
  EXPECT_TRUE(spacing.allows(110.0));
}

// ---------------------------------------------------------------------------
// Correlated closures (opt-in variance inflation)
// ---------------------------------------------------------------------------

TEST(LoopClosureCorrelation, SharedTargetKeyframesGiveTheCorrelation)
{
  std::vector<gtsam::Key> a, b, c;
  for (gtsam::Key k = 1; k <= 10; ++k) a.push_back(k);
  for (gtsam::Key k = 6; k <= 15; ++k) b.push_back(k);
  for (gtsam::Key k = 21; k <= 25; ++k) c.push_back(k);
  EXPECT_DOUBLE_EQ(lc::targetCorrelation(a, a), 1.0);
  EXPECT_DOUBLE_EQ(lc::targetCorrelation(a, b), 0.5);
  EXPECT_DOUBLE_EQ(lc::targetCorrelation(a, c), 0.0);
  EXPECT_DOUBLE_EQ(lc::targetCorrelation({}, a), 0.0);
  // 4 of 16 and 4 of 4: 4 / sqrt(64) = 0.5, order and duplicates do not matter.
  std::vector<gtsam::Key> big, few{3, 1, 2, 4, 4};
  for (gtsam::Key k = 16; k >= 1; --k) big.push_back(k);
  EXPECT_DOUBLE_EQ(lc::targetCorrelation(big, few), 0.5);

  EXPECT_DOUBLE_EQ(lc::correlatedVarianceScale(0.0), 1.0);
  EXPECT_DOUBLE_EQ(lc::correlatedVarianceScale(0.5), 3.0);
  EXPECT_DOUBLE_EQ(lc::correlatedVarianceScale(1.0), 19.0);  // capped at 0.9
  EXPECT_DOUBLE_EQ(lc::correlatedVarianceScale(-0.3), 1.0);

  lc::ClosureCorrelation chain;
  EXPECT_DOUBLE_EQ(chain.accept(a, 100.0), 0.0);  // the first closure of a session is independent
  EXPECT_DOUBLE_EQ(chain.accept(b, 105.0), 0.5);
  EXPECT_DOUBLE_EQ(chain.accept(c, 110.0), 0.0);
  chain.reset();
  EXPECT_DOUBLE_EQ(chain.accept(c, 115.0), 0.0);
}

TEST(LoopClosureCorrelation, ALaterPassOverTheSameTargetStartsANewChain)
{
  // Two closures onto the same target from sources more than max_path_gap apart are independent.
  std::vector<gtsam::Key> t1, t2;
  for (gtsam::Key k = 525; k <= 535; ++k) t1.push_back(k);
  for (gtsam::Key k = 526; k <= 536; ++k) t2.push_back(k);
  lc::ClosureCorrelation chain(40.0);
  EXPECT_DOUBLE_EQ(chain.accept(t1, 2900.0), 0.0);
  EXPECT_NEAR(chain.accept(t2, 2905.0), 10.0 / 11.0, 1e-12);  // next keyframe of the same pass
  EXPECT_DOUBLE_EQ(chain.accept(t1, 3195.0), 0.0);  // the same target, a later pass
  EXPECT_DOUBLE_EQ(lc::correlatedVarianceScale(0.0), 1.0);
  EXPECT_NEAR(chain.accept(t2, 3200.0), 10.0 / 11.0, 1e-12);  // and its own chain continues
  // Default: no gap limit (every closure chains to the previous one).
  lc::ClosureCorrelation unlimited;
  EXPECT_DOUBLE_EQ(unlimited.accept(t1, 0.0), 0.0);
  EXPECT_NEAR(unlimited.accept(t2, 1.0e6), 10.0 / 11.0, 1e-12);
}

// ---------------------------------------------------------------------------
// Scan-pair verification of flat-scan closures
// ---------------------------------------------------------------------------

namespace
{

/// Office corridor along x (walls y = +-1, end walls at x = -6 and 46) with 1 m doorways into
/// rooms. period > 0: one 2 x 3 m room on each side every `period` m (look-alike stretches); else
/// rooms of different sizes at irregular places.
std::vector<Segment> office(double period)
{
  std::vector<double> upper, lower;
  if (period > 0.0) {
    for (double x = -4.0; x < 43.0; x += period) {
      upper.push_back(x + 1.0);
      lower.push_back(x + 3.5);
    }
  } else {
    upper = {-3.0, 1.0, 4.5, 9.0, 11.5, 16.0, 21.5, 25.0, 30.5, 36.0, 41.0};
    lower = {-1.0, 2.5, 7.0, 13.5, 19.0, 23.5, 28.0, 33.0, 38.5, 43.0};
  }
  const double half_widths[] = {1.0, 0.8, 1.2, 0.9, 1.1}, depths[] = {3.0, 2.0, 3.5, 2.5, 4.0};
  const double x0 = -6.0, x1 = 46.0;
  std::vector<Segment> w{{{x0, -1}, {x0, 1}}, {{x1, -1}, {x1, 1}}};
  for (double side : {1.0, -1.0}) {
    double x = x0;
    const auto & doors = side > 0 ? upper : lower;
    for (size_t i = 0; i < doors.size(); ++i) {
      const double c = doors[i], h = period > 0.0 ? 1.0 : half_widths[i % 5];
      const double y = side * (1.0 + (period > 0.0 ? 3.0 : depths[i % 5]));
      w.push_back({{x, side}, {c - 0.5, side}});
      w.push_back({{c - h, side}, {c - h, y}});
      w.push_back({{c + h, side}, {c + h, y}});
      w.push_back({{c - h, y}, {c + h, y}});
      x = c + 0.5;
    }
    w.push_back({{x, side}, {x1, side}});
  }
  return w;
}

/// 2D laser scan of `world` from (x, y, yaw): a beam every 0.5 deg over +-113 deg (the F1TENTH
/// scanner's forward field of view), first hit within `range`, 1 cm range noise; sensor frame, z = 0.
std::shared_ptr<small_gicp::PointCloud> laser(
  const std::vector<Segment> & world, const Eigen::Vector3d & pose, double range, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, 0.01);
  auto cross = [](const Eigen::Vector2d & a, const Eigen::Vector2d & b) { return a.x() * b.y() - a.y() * b.x(); };
  auto cloud = std::make_shared<small_gicp::PointCloud>();
  for (double deg = -113.0; deg <= 113.0 + 1e-9; deg += 0.5) {
    const double a = deg * M_PI / 180.0;
    const Eigen::Vector2d o(pose.x(), pose.y()), d(std::cos(pose.z() + a), std::sin(pose.z() + a));
    double hit = std::numeric_limits<double>::infinity();
    for (const auto & s : world) {
      const Eigen::Vector2d e = s.b - s.a, w = s.a - o;
      const double den = cross(d, e);
      if (std::abs(den) < 1e-12) continue;
      const double t = cross(w, e) / den, u = cross(w, d) / den;
      if (t > 0.01 && u >= 0.0 && u <= 1.0) hit = std::min(hit, t);
    }
    if (hit > range) continue;
    const double r = hit + noise(rng);
    cloud->points.emplace_back(r * std::cos(a), r * std::sin(a), 0.0, 1.0);
  }
  return cloud;
}

/// Planar pose (x, y, yaw) as an isometry.
Eigen::Isometry3d planarPose(double x, double y, double yaw_deg)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, 0.0);
  return T;
}

/// A first pass along the office corridor: keyframes at x = 0, 1, ..., 14 heading +x (the target
/// members of a candidate near x = 7), and a revisit scan taken at `truth`.
struct ScanPairScene
{
  std::vector<Eigen::Isometry3d> poses;
  std::vector<Prepared> scans;
  Prepared source;
  Eigen::Isometry3d truth;

  ScanPairScene(const std::vector<Segment> & world, const Eigen::Isometry3d & source_truth)
  : truth(source_truth)
  {
    for (int k = 0; k <= 14; ++k) {
      poses.push_back(planarPose(k, 0.0, 0.0));
      scans.push_back(prepare(*laser(world, Eigen::Vector3d(k, 0.0, 0.0), 10.0, 100 + k), true));
    }
    const double yaw = std::atan2(truth.linear()(1, 0), truth.linear()(0, 0));
    source =
      prepare(*laser(world, Eigen::Vector3d(truth.translation().x(), truth.translation().y(), yaw), 10.0, 7), true);
  }

  /// matchScanPair against every keyframe, guessing the source at `guess` (world).
  std::vector<lc::ScanPairMatch> match(const Eigen::Isometry3d & guess) const
  {
    lc::ScanPairSettings settings;  // the F1TENTH loop-closure settings: 0.5 m correspondences, 0.1 m overlap
    std::vector<lc::ScanPairMatch> out;
    for (size_t k = 0; k < poses.size(); ++k) {
      out.push_back(
        lc::matchScanPair(*scans[k].cloud, *scans[k].tree, *source.cloud, poses[k].inverse() * guess, settings));
    }
    return out;
  }

  std::vector<size_t> places() const
  {
    std::vector<size_t> p(poses.size());
    for (size_t k = 0; k < p.size(); ++k) p[k] = k;
    return p;
  }
};

double translationError(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b)
{
  return (a.inverse() * b).translation().norm();
}

double rotationErrorDeg(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b)
{
  return Eigen::AngleAxisd(Eigen::Matrix3d((a.inverse() * b).linear())).angle() * 180.0 / M_PI;
}

}  // namespace

TEST(LoopClosureScanPair, StartsAreTheGuessAndTheKeyframesOwnPlace)
{
  const Eigen::Isometry3d guess = planarPose(2.4, -0.7, 30.0) * Eigen::Translation3d(0.0, 0.0, 0.05);
  const auto starts = lc::scanPairStarts(guess, 0.5, 10.0);
  ASSERT_EQ(starts.size(), 10u);
  EXPECT_TRUE(starts[0].isApprox(guess));
  size_t k = 1;
  for (double x : {-0.5, 0.0, 0.5}) {
    for (double yaw : {20.0, 30.0, 40.0}) {
      EXPECT_NEAR(starts[k].translation().x(), x, 1e-12);
      EXPECT_NEAR(starts[k].translation().y(), 0.0, 1e-12);
      EXPECT_NEAR(starts[k].translation().z(), 0.05, 1e-12);
      EXPECT_NEAR(std::atan2(starts[k].linear()(1, 0), starts[k].linear()(0, 0)) * 180.0 / M_PI, yaw, 1e-9);
      ++k;
    }
  }
  EXPECT_EQ(lc::scanPairStarts(guess, 0.0, 10.0).size(), 4u);
  EXPECT_EQ(lc::scanPairStarts(guess, 0.0, 0.0).size(), 2u);
}

TEST(LoopClosureScanPair, SelectionTakesTheBestKeyframeAndItsFarRival)
{
  auto match = [](bool valid, double overlap) {
    lc::ScanPairMatch m;
    m.valid = valid;
    m.scan_overlap = overlap;
    return m;
  };
  // Places 10..16: the best (0.93) at 13; 0.95 at 16 is invalid (source too far from it).
  std::vector<lc::ScanPairMatch> m{
    match(true, 0.80),
    match(true, 0.86),
    match(true, 0.90),
    match(true, 0.93),
    match(true, 0.91),
    match(false, 0.0),
    match(false, 0.95)};
  const std::vector<size_t> places{10, 11, 12, 13, 14, 15, 16};
  auto sel = lc::selectScanPair(m, places, 4);
  EXPECT_EQ(sel.best, 3);
  EXPECT_EQ(sel.rival, -1);  // 10 is only 3 places away, 16 is invalid
  lc::ScanPairGates gates;  // 0.85, rival 0.9
  EXPECT_EQ(lc::scanPairRejectReason(m, sel, gates), nullptr);

  sel = lc::selectScanPair(m, places, 3);  // now place 10 (0.80) is far enough
  EXPECT_EQ(sel.rival, 0);
  EXPECT_NEAR(sel.rival_ratio, 0.80 / 0.93, 1e-12);
  EXPECT_EQ(lc::scanPairRejectReason(m, sel, gates), nullptr);  // 0.86 x best: not ambiguous
  m[0].scan_overlap = 0.84;  // 0.903 x best
  sel = lc::selectScanPair(m, places, 3);
  EXPECT_STREQ(lc::scanPairRejectReason(m, sel, gates), "ambiguous");
  gates.rival_overlap_ratio = 0.0;  // off
  EXPECT_EQ(lc::scanPairRejectReason(m, sel, gates), nullptr);

  gates.min_scan_overlap = 0.95;
  EXPECT_STREQ(lc::scanPairRejectReason(m, sel, gates), "scan_overlap");
  for (auto & x : m) x.valid = false;
  sel = lc::selectScanPair(m, places, 4);
  EXPECT_EQ(sel.best, -1);
  EXPECT_STREQ(lc::scanPairRejectReason(m, sel, gates), "no_match");

  // Ties: the first keyframe (the candidate comes first in the target order) wins.
  std::vector<lc::ScanPairMatch> tie{match(true, 0.9), match(true, 0.9)};
  EXPECT_EQ(lc::selectScanPair(tie, {5, 6}, 4).best, 0);
}

TEST(LoopClosureScanPair, MergedSubmapOverlapCarriesNoPositionButOneScanDoes)
{
  // The revisit is really at x = 10; the odometry puts it at x = 7, 3 m back along the corridor.
  const auto world = office(0.0);
  const ScanPairScene scene(world, planarPose(10.0, 0.05, 1.0));
  const Eigen::Isometry3d guess = planarPose(7.0, 0.05, 1.0);

  // The 15 target keyframes merged in the candidate's (x = 7) frame.
  auto merged_raw = std::make_shared<small_gicp::PointCloud>();
  for (size_t k = 0; k < scene.poses.size(); ++k) {
    const Eigen::Isometry3d T = scene.poses[7].inverse() * scene.poses[k];
    for (const auto & p : scene.scans[k].cloud->points) {
      merged_raw->points.emplace_back((T * p.head<3>()).homogeneous());
    }
  }
  const auto merged = prepare(*merged_raw, true);
  // GICP against the merged submap from the guess.
  const auto shipped = align(merged, scene.source, scene.poses[7].inverse() * guess);
  const Eigen::Isometry3d truth_cs = scene.poses[7].inverse() * scene.truth;
  const auto at_result = lc::evaluateFitness(*scene.source.cloud, *merged.tree, shipped.T_target_source, 0.5, 0.2);
  const auto one_scan =
    lc::evaluateFitness(*scene.source.cloud, *scene.scans[7].tree, shipped.T_target_source, 0.1, 0.1);
  const double merged_overlap = static_cast<double>(at_result.tight_matches) / at_result.source_size;
  const double scan_overlap = static_cast<double>(one_scan.tight_matches) / one_scan.source_size;
  std::cout << "source " << scene.source.cloud->size() << " pts; merged-submap GICP from 3 m off: error "
            << translationError(truth_cs, shipped.T_target_source) << " m, merged overlap (0.2 m) " << merged_overlap
            << ", one-scan overlap (0.1 m) at that pose " << scan_overlap << std::endl;
  EXPECT_GT(translationError(truth_cs, shipped.T_target_source), 1.0);  // it confirms a wrong place
  EXPECT_GT(merged_overlap, scan_overlap);
  EXPECT_LT(scan_overlap, lc::ScanPairGates{}.min_scan_overlap);

  // Scan-pair verification finds the true place from "the source is at this keyframe".
  const auto matches = scene.match(guess);
  const auto sel = lc::selectScanPair(matches, scene.places(), 4);
  ASSERT_GE(sel.best, 0);
  const auto & best = matches[sel.best];
  const Eigen::Isometry3d truth_ms = scene.poses[sel.best].inverse() * scene.truth;
  std::cout << "best keyframe x=" << sel.best << " scan_overlap " << best.scan_overlap << " start " << best.start
            << " error " << translationError(truth_ms, best.result.T_target_source) << " m, rival " << sel.rival
            << " ratio " << sel.rival_ratio << std::endl;
  EXPECT_EQ(sel.best, 10);
  EXPECT_GE(best.scan_overlap, 0.9);
  EXPECT_GE(best.start, 1);  // a "here" start: GICP from the guess cannot bridge 3 m
  EXPECT_LT(translationError(truth_ms, best.result.T_target_source), 0.05);
  EXPECT_LT(rotationErrorDeg(truth_ms, best.result.T_target_source), 0.5);
  EXPECT_EQ(lc::scanPairRejectReason(matches, sel, lc::ScanPairGates{}), nullptr);
}

TEST(LoopClosureScanPair, SameDirectionRevisitClosesOnTheNearestKeyframe)
{
  // Truth 0.3 m past keyframe 7, odometry 2.5 m behind it.
  const auto world = office(0.0);
  const ScanPairScene scene(world, planarPose(7.3, 0.1, 2.0));
  const auto matches = scene.match(planarPose(4.8, 0.0, 0.0));
  const auto sel = lc::selectScanPair(matches, scene.places(), 4);
  ASSERT_GE(sel.best, 0);
  const auto & best = matches[sel.best];
  const Eigen::Isometry3d truth_ms = scene.poses[sel.best].inverse() * scene.truth;
  std::cout << "best keyframe x=" << sel.best << " scan_overlap " << best.scan_overlap
            << " (x=6: " << matches[6].scan_overlap << ", x=8: " << matches[8].scan_overlap << "), rival " << sel.rival
            << " ratio " << sel.rival_ratio << std::endl;
  EXPECT_EQ(sel.best, 7);
  EXPECT_GE(best.scan_overlap, 0.9);
  EXPECT_LT(translationError(truth_ms, best.result.T_target_source), 0.05);
  EXPECT_LT(rotationErrorDeg(truth_ms, best.result.T_target_source), 0.5);
  EXPECT_LT(sel.rival_ratio, 0.9);
  EXPECT_EQ(lc::scanPairRejectReason(matches, sel, lc::ScanPairGates{}), nullptr);
  // Every valid keyframe match holds the source within 1.5 m of its keyframe.
  for (size_t k = 0; k < matches.size(); ++k) {
    if (matches[k].valid) {
      EXPECT_LE(matches[k].result.T_target_source.translation().head<2>().norm(), 1.5);
    }
  }
}

TEST(LoopClosureScanPair, LookAlikeStretchesAreAmbiguous)
{
  // Doorways repeat every 6 m: from x = 3 and x = 9 the scans are the same.
  const auto world = office(6.0);
  const ScanPairScene scene(world, planarPose(9.2, 0.05, 1.0));
  const auto matches = scene.match(planarPose(8.5, 0.0, 0.0));
  const auto sel = lc::selectScanPair(matches, scene.places(), 4);
  ASSERT_GE(sel.best, 0);
  ASSERT_GE(sel.rival, 0);
  std::cout << "best keyframe x=" << sel.best << " " << matches[sel.best].scan_overlap << ", rival x=" << sel.rival
            << " " << matches[sel.rival].scan_overlap << " ratio " << sel.rival_ratio << std::endl;
  EXPECT_EQ(std::abs(sel.best - sel.rival) % 6, 0);
  EXPECT_GE(sel.rival_ratio, 0.9);
  EXPECT_STREQ(lc::scanPairRejectReason(matches, sel, lc::ScanPairGates{}), "ambiguous");
}

TEST(LoopClosureScanPair, DirectionalNoiseWidensOnlyWeakDirections)
{
  // Translation information in the source frame: x faced by 2 points (a corridor axis), y by 50,
  // z by 300 (the scan plane); no rotation coupling.
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  H.topLeftCorner<3, 3>() = 1e5 * Eigen::Matrix3d::Identity();
  H.bottomRightCorner<3, 3>().diagonal() << 2.0 * lc::kFacingPointInformation, 50.0 * lc::kFacingPointInformation,
    300.0 * lc::kFacingPointInformation;
  const Eigen::Vector3d base(0.04, 0.04, 0.04);

  Eigen::Vector3d scales;
  Eigen::Matrix3d cov =
    lc::directionalTranslationCovariance(H, Eigen::Matrix3d::Identity(), base, 10.0, 100.0, &scales);
  EXPECT_NEAR(scales(0), 5.0, 1e-9);  // 10 / 2 facing points
  EXPECT_NEAR(scales(1), 1.0, 1e-12);
  EXPECT_NEAR(scales(2), 1.0, 1e-12);
  EXPECT_NEAR(cov(0, 0), 0.2, 1e-9);  // sigma 0.2 m x sqrt(5)
  EXPECT_NEAR(cov(1, 1), 0.04, 1e-12);
  EXPECT_NEAR(cov(2, 2), 0.04, 1e-12);

  // The factor's frame is the target keyframe: a source turned 90 deg sees its weak x as target y.
  const Eigen::Matrix3d R = Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  cov = lc::directionalTranslationCovariance(H, R, base, 10.0);
  EXPECT_NEAR(cov(0, 0), 0.04, 1e-9);
  EXPECT_NEAR(cov(1, 1), 0.2, 1e-9);
  EXPECT_NEAR(cov(0, 1), 0.0, 1e-9);

  // Well constrained, or reference 0: loop_closure_cov unchanged. Nothing facing: capped.
  EXPECT_TRUE(lc::directionalTranslationCovariance(H, R, base, 0.0).isApprox(Eigen::Matrix3d(base.asDiagonal())));
  EXPECT_TRUE(lc::directionalTranslationCovariance(H, R, base, 1.0).isApprox(Eigen::Matrix3d(base.asDiagonal())));
  H(3, 3) = 0.0;
  cov = lc::directionalTranslationCovariance(H, Eigen::Matrix3d::Identity(), base, 10.0, 100.0, &scales);
  EXPECT_NEAR(scales(0), 100.0, 1e-9);
  EXPECT_NEAR(cov(0, 0), 4.0, 1e-9);  // sigma x 10
}

TEST(LoopClosureScanPair, PairConfirmationHoldsUntilANeighbourAgrees)
{
  // Old lap: members m<k> at (k, 0); new lap: sources s<k> at (k, 0.1) in the graph, but the graph's
  // new lap is 2 m behind the truth. Correct closures say s<k> is at (k + 2, 0.1) relative to the old lap.
  auto member = [](size_t k) { return gtsam::Key(1000 + k); };
  auto source = [](size_t k) { return gtsam::Key(2000 + k); };
  lc::PoseLookup graph = [&](gtsam::Key key) -> std::optional<Eigen::Isometry3d> {
    if (key >= 2000) return planarPose(static_cast<double>(key - 2000), 0.1, 0.0);
    if (key >= 1000) return planarPose(static_cast<double>(key - 1000), 0.0, 0.0);
    return std::nullopt;
  };
  // Closure of source k onto member m (its true place), optionally off by `dx`.
  auto record = [&](size_t k, size_t m, double dx, uint64_t epoch = 1) {
    lc::PairRecord r;
    r.epoch = epoch;
    r.source_key = source(k);
    r.member_key = member(m);
    r.source_index = k;
    r.T_member_source = planarPose(static_cast<double>(k) + 2.0 - static_cast<double>(m) + dx, 0.1, 0.0);
    return r;
  };

  lc::PairConfirmation<int> pairs(3, 0.3, 3.0);
  // Below confirmed_scan_overlap: held until a neighbour agrees, then both go.
  auto out = pairs.offer(record(10, 12, 0.0), 10, false, graph);
  EXPECT_TRUE(out.held);
  EXPECT_TRUE(out.deliver.empty());
  EXPECT_EQ(pairs.held(), 1u);
  out = pairs.offer(record(11, 13, 0.0), 11, false, graph);
  EXPECT_FALSE(out.held);
  EXPECT_EQ(out.deliver, (std::vector<int>{10, 11}));
  EXPECT_EQ(out.partners, (std::vector<gtsam::Key>{source(10)}));
  EXPECT_EQ(pairs.held(), 0u);

  // A strong closure goes alone; a later weak one that agrees with it is confirmed by it.
  out = pairs.offer(record(20, 22, 0.0), 20, true, graph);
  EXPECT_EQ(out.deliver, (std::vector<int>{20}));
  out = pairs.offer(record(22, 24, 0.1), 22, false, graph);  // 0.1 m apart: agrees
  EXPECT_EQ(out.deliver, (std::vector<int>{22}));
  EXPECT_EQ(out.partners, (std::vector<gtsam::Key>{source(20)}));

  // Disagreement (0.5 m along the corridor: the next door frame) does not confirm.
  out = pairs.offer(record(30, 32, 0.5), 30, false, graph);
  EXPECT_TRUE(out.held);
  out = pairs.offer(record(31, 33, 0.0), 31, true, graph);
  EXPECT_EQ(out.deliver, (std::vector<int>{31}));  // 30 stays held: it disagrees with 31
  EXPECT_EQ(pairs.held(), 1u);
  out = pairs.offer(record(33, 35, 0.5), 33, false, graph);  // agrees with 30 (same 0.5 m offset)
  EXPECT_EQ(out.deliver, (std::vector<int>{30, 33}));

  // A held closure expires once no later source within the window can confirm it.
  out = pairs.offer(record(40, 42, 0.0), 40, false, graph);
  EXPECT_TRUE(out.held);
  out = pairs.offer(record(44, 46, 0.0), 44, false, graph);  // 4 keyframes later: too far
  EXPECT_EQ(out.expired, 1u);
  EXPECT_TRUE(out.held);
  // A new session (epoch) never pairs with the old one.
  out = pairs.offer(record(45, 47, 0.0, 2), 45, false, graph);
  EXPECT_EQ(out.expired, 1u);
  EXPECT_TRUE(out.held);
  // Unknown keyframes in the graph snapshot: no agreement.
  lc::PoseLookup empty = [](gtsam::Key) -> std::optional<Eigen::Isometry3d> { return std::nullopt; };
  out = pairs.offer(record(46, 48, 0.0, 2), 46, false, empty);
  EXPECT_TRUE(out.held);
  pairs.reset();
  EXPECT_EQ(pairs.held(), 0u);
}
