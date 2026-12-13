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
#include <atomic>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "eidos/utils/bnb_search.hpp"
#include "eidos/utils/utm.hpp"
#include "eidos/utils/voxel_pyramid.hpp"

using eidos::reloc::branchAndBound;
using eidos::reloc::Hypothesis;
using eidos::reloc::kBnbPi;
using eidos::reloc::RootCell;
using eidos::reloc::SearchConfig;
using eidos::reloc::SearchStats;
using eidos::reloc::VoxelPyramid;
using eidos::reloc::yawBinAdmitted;

namespace
{

constexpr double kDeg = kBnbPi / 180.0;

// A few vertical walls of different lengths and orientations (no symmetry) as body-frame points 0.5-3 m
// high, within about 10 m.
std::vector<Eigen::Vector3d> bodyScene()
{
  struct Wall
  {
    Eigen::Vector2d a, b;
  };

  const std::vector<Wall> walls = {
    {{-8.0, 6.0}, {7.0, 6.5}},
    {{7.0, 6.5}, {8.0, -2.0}},
    {{-6.0, -7.0}, {2.0, -8.0}},
    {{-8.5, -3.0}, {-8.0, 4.0}},
    {{1.0, 1.0}, {3.0, -1.5}},
  };
  std::vector<Eigen::Vector3d> pts;
  for (const auto & w : walls) {
    const double len = (w.b - w.a).norm();
    const int n = static_cast<int>(len / 0.25);
    for (int i = 0; i <= n; ++i) {
      const Eigen::Vector2d xy = w.a + (w.b - w.a) * (static_cast<double>(i) / n);
      for (double z = 0.5; z <= 3.0; z += 0.5) pts.emplace_back(xy.x(), xy.y(), z);
    }
  }
  return pts;
}

Eigen::Vector3d toMap(const Eigen::Vector3d & b, double yaw, const Eigen::Vector3d & t)
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  return Eigen::Vector3d(c * b.x() - s * b.y() + t.x(), s * b.x() + c * b.y() + t.y(), b.z() + t.z());
}

// Pyramid (1 m finest, 4 levels -> 8 m coarsest by default) of the scene placed at (yaw, t).
void buildPyramid(VoxelPyramid & pyramid, double yaw, const Eigen::Vector3d & t, int num_levels = 4)
{
  VoxelPyramid::Config cfg;
  cfg.min_voxel_size = 1.0;
  cfg.num_levels = num_levels;
  cfg.max_height = 0.0;
  cfg.score_mode = eidos::reloc::ScoreMode::DistanceField;
  pyramid.beginInsert(cfg);
  for (const auto & b : bodyScene()) pyramid.insert(toMap(b, yaw, t));
  pyramid.finalize();
}

std::vector<Eigen::Vector3d> strided(const std::vector<Eigen::Vector3d> & pts, std::size_t target)
{
  std::vector<Eigen::Vector3d> out;
  const double step = static_cast<double>(pts.size()) / static_cast<double>(target);
  for (std::size_t k = 0; k < target; ++k) out.push_back(pts[static_cast<std::size_t>(k * step)]);
  return out;
}

RootCell rootAt(const Eigen::Vector3d & t, double coarse_res)
{
  return RootCell{
    eidos::reloc::voxelIndex(t.x(), 1.0 / coarse_res),
    eidos::reloc::voxelIndex(t.y(), 1.0 / coarse_res),
    eidos::reloc::voxelIndex(t.z(), 1.0 / coarse_res)};
}

}  // namespace

// The bins the gate admits cover every yaw inside the window, also for a window narrower than a bin.
TEST(BnbHeadingGate, AdmittedBinsCoverTheWholeWindow)
{
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> heading_pick(-kBnbPi, kBnbPi);
  std::uniform_real_distribution<double> tol_pick(0.0, 40.0 * kDeg);
  for (int bins : {8, 12, 32, 79}) {
    const double width = 2.0 * kBnbPi / bins;
    for (int trial = 0; trial < 200; ++trial) {
      const double heading = heading_pick(rng);
      const double tol = tol_pick(rng);
      for (bool reverse : {false, true}) {
        for (int s = -50; s <= 50; ++s) {
          const double base = reverse ? heading + kBnbPi : heading;
          const double yaw = base + tol * static_cast<double>(s) / 50.0;
          double wrapped = std::fmod(yaw, 2.0 * kBnbPi);
          if (wrapped < 0.0) wrapped += 2.0 * kBnbPi;
          const int k = std::min(bins - 1, static_cast<int>(wrapped / width));
          const double centre = (k + 0.5) * width;
          EXPECT_TRUE(yawBinAdmitted(centre, width / 2.0, heading, tol, true))
            << "bins=" << bins << " heading=" << heading << " tol=" << tol << " yaw=" << yaw;
        }
      }
    }
  }
  // Far outside the window (and its reverse) stays rejected.
  EXPECT_FALSE(yawBinAdmitted(90.0 * kDeg, 5.0 * kDeg, 0.0, 10.0 * kDeg, true));
  EXPECT_FALSE(yawBinAdmitted(kBnbPi, 5.0 * kDeg, 0.0, 10.0 * kDeg, false));
}

// A short-range query gives wide coarse bins, here 8 of 45 deg. A +/-10 deg window between two bin centres
// must still be searched.
TEST(BnbHeadingGate, NarrowWindowBetweenBinCentresStillSearches)
{
  const double true_yaw = 45.0 * kDeg;  // bin centres sit at 22.5 and 67.5 deg
  const Eigen::Vector3d true_t(3.3, -2.1, 0.0);
  VoxelPyramid pyramid;
  buildPyramid(pyramid, true_yaw, true_t);
  const auto query = strided(bodyScene(), 300);

  const double coarse_res = pyramid.level(pyramid.numLevels() - 1).resolution;
  const std::vector<RootCell> roots = {rootAt(true_t, coarse_res)};
  const std::vector<float> headings = {static_cast<float>(true_yaw)};
  ASSERT_EQ(eidos::reloc::YawDiscretization::compute(query, pyramid).numBins(pyramid.numLevels() - 1), 8);

  SearchConfig cfg;
  cfg.heading_tolerance_rad = 10.0 * kDeg;
  cfg.allow_reverse_heading = false;
  SearchStats stats;
  const auto hyps = branchAndBound(pyramid, query, roots, cfg, stats, &headings);
  ASSERT_FALSE(hyps.empty());
  EXPECT_LT((hyps[0].translation - true_t).head<2>().norm(), 1.5);
  EXPECT_LT(std::abs(std::remainder(hyps[0].yaw - true_yaw, 2.0 * kBnbPi)), 5.0 * kDeg);
}

// Without a node cap the search is exact: its best leaf scores as well as the exhaustive optimum.
TEST(BnbSearch, UncappedSearchMatchesBruteForce)
{
  const double true_yaw = 30.0 * kDeg;
  const Eigen::Vector3d true_t(3.3, -2.1, 0.0);
  VoxelPyramid pyramid;
  buildPyramid(pyramid, true_yaw, true_t);
  const auto query = strided(bodyScene(), 200);

  const double coarse_res = pyramid.level(pyramid.numLevels() - 1).resolution;
  const RootCell root = rootAt(true_t, coarse_res);
  SearchConfig cfg;
  SearchStats stats;
  const auto hyps = branchAndBound(pyramid, query, {root}, cfg, stats);
  ASSERT_FALSE(hyps.empty());
  EXPECT_FALSE(stats.hit_node_cap);

  const Eigen::Vector3d box_min(root.ix * coarse_res, root.iy * coarse_res, root.iz * coarse_res);
  const Eigen::Vector3d box_max = box_min + Eigen::Vector3d::Constant(coarse_res - 0.5);
  const auto brute = eidos::reloc::bruteForceLeaf(pyramid, query, box_min, box_max, 1);
  ASSERT_FALSE(brute.empty());
  EXPECT_EQ(hyps[0].score, brute[0].score);
}

// A search cut off by max_nodes keeps the exact leaves it has scored: with two levels, the one allowed
// expansion yields 16 of them.
TEST(BnbSearch, CappedSearchKeepsScoredLeaves)
{
  const Eigen::Vector3d true_t(3.3, -2.1, 0.0);
  VoxelPyramid pyramid;
  buildPyramid(pyramid, 30.0 * kDeg, true_t, 2);
  const auto query = strided(bodyScene(), 200);

  SearchConfig cfg;
  cfg.max_nodes = 1;
  cfg.nms_radius = 0.1;  // keep every distinct leaf position
  SearchStats stats;
  const auto hyps = branchAndBound(pyramid, query, {rootAt(true_t, 2.0)}, cfg, stats);
  EXPECT_TRUE(stats.hit_node_cap);
  EXPECT_GE(stats.leaves_scored, 16u);
  ASSERT_GE(hyps.size(), 2u);
  for (std::size_t i = 1; i < hyps.size(); ++i) EXPECT_GE(hyps[i - 1].score, hyps[i].score);
}

// A raised stop flag ends the search early instead of running to the node cap.
TEST(BnbSearch, StopFlagEndsSearch)
{
  const Eigen::Vector3d true_t(3.3, -2.1, 0.0);
  VoxelPyramid pyramid;
  buildPyramid(pyramid, 30.0 * kDeg, true_t);
  const auto query = strided(bodyScene(), 200);
  const double coarse_res = pyramid.level(pyramid.numLevels() - 1).resolution;
  std::vector<RootCell> roots;
  for (int dx = -2; dx <= 2; ++dx) {
    for (int dy = -2; dy <= 2; ++dy) {
      RootCell r = rootAt(true_t, coarse_res);
      r.ix += dx;
      r.iy += dy;
      roots.push_back(r);
    }
  }
  std::atomic<bool> stop{true};
  SearchConfig cfg;
  cfg.stop_flag = &stop;
  SearchStats stats;
  branchAndBound(pyramid, query, roots, cfg, stats);
  EXPECT_TRUE(stats.stopped);
  EXPECT_EQ(stats.nodes_expanded, 0u);
}

namespace
{

// Random occupied points in a 60 x 60 x 8 m box: enough voxels to take the parallel splat path.
std::vector<Eigen::Vector3d> randomCloud()
{
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> xy(-30.0, 30.0);
  std::uniform_real_distribution<double> z(0.0, 8.0);
  std::vector<Eigen::Vector3d> pts;
  for (int i = 0; i < 20000; ++i) pts.emplace_back(xy(rng), xy(rng), z(rng));
  return pts;
}

void buildField(VoxelPyramid & pyramid, int threads, std::size_t max_score_voxels)
{
  VoxelPyramid::Config cfg;
  cfg.min_voxel_size = 1.0;
  cfg.num_levels = 3;
  cfg.max_height = 0.0;
  cfg.score_mode = eidos::reloc::ScoreMode::DistanceField;
  cfg.build_threads = threads;
  cfg.max_score_voxels = max_score_voxels;
  pyramid.beginInsert(cfg);
  for (const auto & p : randomCloud()) pyramid.insert(p);
  pyramid.finalize();
}

}  // namespace

// The parallel build (disjoint output strips) gives exactly the serial distance field.
TEST(VoxelPyramidDistanceField, ParallelSplatMatchesSerial)
{
  VoxelPyramid serial, parallel;
  buildField(serial, 1, 40000000);
  buildField(parallel, 4, 40000000);
  ASSERT_GT(serial.level(0).voxels.size(), 4096u);
  ASSERT_FALSE(serial.distanceFieldAbandoned());
  ASSERT_FALSE(parallel.distanceFieldAbandoned());
  for (int l = 0; l < serial.numLevels(); ++l) {
    const auto & a = serial.level(l).scores;
    const auto & b = parallel.level(l).scores;
    ASSERT_EQ(a.size(), b.size()) << "level " << l;
    std::size_t mismatches = 0;
    a.forEach([&](int64_t key, uint8_t v) {
      if (b.at(key) != v) ++mismatches;
    });
    EXPECT_EQ(mismatches, 0u) << "level " << l;
  }
}

// Both builds agree on when the field exceeds max_score_voxels, down to one entry.
TEST(VoxelPyramidDistanceField, ParallelSplatHonoursBudgetLikeSerial)
{
  VoxelPyramid reference;
  buildField(reference, 1, 40000000);
  const std::size_t n0 = reference.level(0).scores.size();
  for (std::size_t budget : {std::size_t{1000}, n0 - 1, n0, std::size_t{40000000}}) {
    VoxelPyramid serial, parallel;
    buildField(serial, 1, budget);
    buildField(parallel, 4, budget);
    EXPECT_EQ(serial.distanceFieldAbandoned(), parallel.distanceFieldAbandoned()) << "budget " << budget;
    if (budget < n0) {
      EXPECT_TRUE(parallel.distanceFieldAbandoned()) << "budget " << budget;
    }
  }

  // The parallel build stops early: each thread may exceed the budget by one flush (4096 entries) plus one
  // voxel's kernel (5^3 at df_truncation_voxels 2).
  constexpr std::size_t kThreads = 4;
  constexpr std::size_t kSlack = kThreads * (4096 + 125);
  const std::size_t small_budget = 1000;
  ASSERT_GT(n0, 2 * (small_budget + kSlack));  // the field is big enough to tell the two apart
  VoxelPyramid serial, parallel;
  buildField(serial, 1, small_budget);
  buildField(parallel, static_cast<int>(kThreads), small_budget);
  EXPECT_LE(serial.distanceFieldEntriesBuilt(), small_budget + 125);
  EXPECT_LE(parallel.distanceFieldEntriesBuilt(), small_budget + kSlack);
  EXPECT_GT(parallel.distanceFieldEntriesBuilt(), small_budget);
}

namespace
{

// True when `yaw` lies inside the +/-tol window of some label (or its reverse, if allowed).
bool labelAdmits(const std::vector<float> & labels, double yaw, double tol, bool reverse)
{
  for (float h : labels) {
    if (std::abs(std::remainder(yaw - h, 2.0 * kBnbPi)) <= tol) return true;
    if (reverse && std::abs(std::remainder(yaw - h - kBnbPi, 2.0 * kBnbPi)) <= tol) return true;
  }
  return false;
}

}  // namespace

// Every keyframe's own root cell admits that keyframe's yaw, on a 90 deg corner, a half circle and an
// out-and-back road. A cell 40 m off the route gets no label.
TEST(BnbRootHeadings, EveryKeyframeCellAdmitsItsOwnYaw)
{
  const double res = 8.0;
  const double tol = 30.0 * kDeg;
  std::vector<Eigen::Vector3d> pos;
  std::vector<double> yaw;
  // L: east along y=0 to x=100, then north along x=100.
  for (double x = 0.0; x <= 100.0; x += 1.5) {
    pos.emplace_back(x, 0.0, 0.0);
    yaw.push_back(0.0);
  }
  for (double y = 1.5; y <= 100.0; y += 1.5) {
    pos.emplace_back(100.0, y, 0.0);
    yaw.push_back(90.0 * kDeg);
  }
  // Half-circle arc of radius 30 m centred at (300, 0).
  for (double a = 0.0; a <= kBnbPi; a += 0.05) {
    pos.emplace_back(300.0 + 30.0 * std::cos(a), 30.0 * std::sin(a), 0.0);
    yaw.push_back(a + kBnbPi / 2.0);
  }
  // Out-and-back along y=-200: out heading 0, back heading 180.
  for (double x = 0.0; x <= 80.0; x += 1.5) {
    pos.emplace_back(x, -200.0, 0.0);
    yaw.push_back(0.0);
  }
  for (double x = 80.0; x >= 0.0; x -= 1.5) {
    pos.emplace_back(x, -201.0, 0.0);
    yaw.push_back(kBnbPi);
  }

  std::vector<RootCell> roots;
  for (const auto & p : pos) roots.push_back(rootAt(p, res));
  roots.push_back(rootAt(Eigen::Vector3d(50.0, -40.0, 0.0), res));  // 40 m off the first leg

  for (bool reverse : {false, true}) {
    const auto labels = eidos::reloc::labelRootHeadings(roots, res, pos, yaw, res, tol, reverse);
    ASSERT_EQ(labels.size(), roots.size());
    for (std::size_t i = 0; i < pos.size(); ++i) {
      EXPECT_TRUE(labelAdmits(labels[i], yaw[i], tol, reverse))
        << "keyframe " << i << " at (" << pos[i].x() << "," << pos[i].y() << ") yaw " << yaw[i] / kDeg
        << " reverse=" << reverse;
    }
    EXPECT_TRUE(labels.back().empty());
  }
}

// An unlabelled root (NaN heading) is searched at every yaw even with the heading gate on.
TEST(BnbRootHeadings, NanHeadingLeavesRootUngated)
{
  const double true_yaw = 200.0 * kDeg;
  const Eigen::Vector3d true_t(3.3, -2.1, 0.0);
  VoxelPyramid pyramid;
  buildPyramid(pyramid, true_yaw, true_t);
  const auto query = strided(bodyScene(), 300);
  const double coarse_res = pyramid.level(pyramid.numLevels() - 1).resolution;

  SearchConfig cfg;
  cfg.heading_tolerance_rad = 10.0 * kDeg;
  cfg.allow_reverse_heading = false;
  const std::vector<float> nan_heading = {std::numeric_limits<float>::quiet_NaN()};
  SearchStats stats;
  const auto hyps = branchAndBound(pyramid, query, {rootAt(true_t, coarse_res)}, cfg, stats, &nan_heading);
  ASSERT_FALSE(hyps.empty());
  EXPECT_LT(std::abs(std::remainder(hyps[0].yaw - true_yaw, 2.0 * kBnbPi)), 5.0 * kDeg);
}

// A hypothesis sampled off its peak climbs back to it, and its score never drops.
TEST(BnbRefine, LatticeSampleClimbsToItsPeak)
{
  const double true_yaw = 30.0 * kDeg;
  const Eigen::Vector3d true_t(3.0, -2.0, 0.0);
  VoxelPyramid pyramid;
  buildPyramid(pyramid, true_yaw, true_t);
  const auto query = strided(bodyScene(), 300);

  Hypothesis start;
  start.translation = true_t + Eigen::Vector3d(0.9, -0.8, 1.5);
  start.yaw = true_yaw + 4.0 * kDeg;
  start.score = eidos::reloc::scorePoseAtLevel(pyramid, query, start.translation, start.yaw, 0);
  const Hypothesis refined =
    eidos::reloc::refineHypothesis(pyramid, query, start, 1.0, 2.0, 5.0 * kDeg, 0.5, 0.7 * kDeg);
  EXPECT_GT(refined.score, start.score);
  EXPECT_LT((refined.translation - true_t).norm(), (start.translation - true_t).norm());
  EXPECT_LT(std::abs(std::remainder(refined.yaw - true_yaw, 2.0 * kBnbPi)), 3.0 * kDeg);
  EXPECT_GT(refined.normalized, 0.0);

  const Hypothesis again =
    eidos::reloc::refineHypothesis(pyramid, query, refined, 1.0, 2.0, 5.0 * kDeg, 0.5, 0.7 * kDeg);
  EXPECT_GE(again.score, refined.score);
}

// In a point-symmetric map the 180 deg flip at the winner's place scores as well as the winner and must be
// found. In the asymmetric scene it stays well below, and a narrow window admits none.
TEST(BnbHeadingRival, FindsTheFlipInASymmetricScene)
{
  const double yaw = 20.0 * kDeg;
  const Eigen::Vector3d t(4.0, -3.0, 0.0);
  const auto query = strided(bodyScene(), 400);
  const auto any_yaw = [](double) { return true; };

  VoxelPyramid symmetric;
  {
    VoxelPyramid::Config cfg;
    cfg.min_voxel_size = 1.0;
    cfg.num_levels = 4;
    cfg.max_height = 0.0;
    cfg.score_mode = eidos::reloc::ScoreMode::DistanceField;
    symmetric.beginInsert(cfg);
    for (const auto & b : bodyScene()) {
      symmetric.insert(toMap(b, yaw, t));
      symmetric.insert(toMap(b, yaw + kBnbPi, t));
    }
    symmetric.finalize();
  }
  const auto winner = eidos::reloc::scoreBreakdownAtLevel(symmetric, query, t, yaw, 0);
  const double winner_norm = static_cast<double>(winner.raw) / winner.max_possible;
  const double flip = eidos::reloc::bestHeadingRival(symmetric, query, t, yaw, 45.0 * kDeg, 2.0 * kDeg, any_yaw);
  EXPECT_GT(flip, 0.95 * winner_norm);

  VoxelPyramid asymmetric;
  buildPyramid(asymmetric, yaw, t);
  const auto own = eidos::reloc::scoreBreakdownAtLevel(asymmetric, query, t, yaw, 0);
  const double own_norm = static_cast<double>(own.raw) / own.max_possible;
  const double rival = eidos::reloc::bestHeadingRival(asymmetric, query, t, yaw, 45.0 * kDeg, 2.0 * kDeg, any_yaw);
  EXPECT_GE(rival, 0.0);
  EXPECT_LT(rival, 0.9 * own_norm);

  const auto narrow = [yaw](double y) { return std::abs(std::remainder(y - yaw, 2.0 * kBnbPi)) <= 10.0 * kDeg; };
  EXPECT_LT(eidos::reloc::bestHeadingRival(symmetric, query, t, yaw, 45.0 * kDeg, 2.0 * kDeg, narrow), 0.0);
}

// Scores recorded on a 2 km road map. The excess ratio alone passes a wrong place whose raw margin is 0.05;
// min_score_margin rejects it and keeps the true places.
TEST(BnbUniquenessGate, MarginRejectsNearTiesTheFloorInflates)
{
  using eidos::reloc::uniquenessGate;
  // Wrong place: the ratio passes (1.28), the margin does not (0.049).
  const auto wrong = uniquenessGate(0.6704, 0.6215, true, 0.4469, 1.20, 0.06);
  EXPECT_TRUE(wrong.ratio_ok);
  EXPECT_FALSE(wrong.margin_ok);
  EXPECT_FALSE(wrong.ok);
  EXPECT_TRUE(uniquenessGate(0.6704, 0.6215, true, 0.4469, 1.20, 0.0).ok);  // the ratio alone
  // True places, with margins 0.070 and 0.128.
  EXPECT_TRUE(uniquenessGate(0.8419, 0.7716, true, 0.4414, 1.20, 0.06).ok);
  EXPECT_TRUE(uniquenessGate(0.9716, 0.8433, true, 0.4424, 1.20, 0.06).ok);
  // The ratio still decides when the margin is large: 0.97 vs 0.90 over a 0.22 floor is 1.10.
  EXPECT_FALSE(uniquenessGate(0.97, 0.90, true, 0.22, 1.20, 0.06).ok);
  // No runner-up, or one at or below the floor: no evidence against the winner.
  EXPECT_TRUE(uniquenessGate(0.70, 0.0, false, 0.45, 1.20, 0.06).ok);
  EXPECT_TRUE(uniquenessGate(0.50, 0.44, true, 0.45, 1.20, 0.06).ok);
}

// The fine prefilter stops a sample once it cannot beat the root's best. Maximum and argmax must equal those
// of the full scan, with fewer point lookups.
TEST(BnbPrefilter, EarlyExitKeepsTheRootMaximum)
{
  VoxelPyramid pyramid;
  const Eigen::Vector3d t_true(2.3, 1.4, 0.0);
  buildPyramid(pyramid, 0.3, t_true);
  const auto query = strided(bodyScene(), 128);
  std::size_t tests_full = 0, tests_exit = 0;
  for (int root = 0; root < 4; ++root) {
    const double lo_x = -8.0 + 8.0 * (root % 2), lo_y = -8.0 + 8.0 * (root / 2);
    int best_full = -1, best_exit = -1;
    Eigen::Vector3d arg_full = Eigen::Vector3d::Zero(), arg_exit = Eigen::Vector3d::Zero();
    double yaw_full = 0.0, yaw_exit = 0.0;
    for (double x = lo_x + 1.0; x < lo_x + 8.0; x += 2.0) {
      for (double y = lo_y + 1.0; y < lo_y + 8.0; y += 2.0) {
        for (double z : {-0.5, 0.5}) {
          for (double yaw = -kBnbPi; yaw < kBnbPi; yaw += 10.0 * kDeg) {
            const Eigen::Vector3d p(x, y, z);
            const int full = eidos::reloc::scorePoseAtLevel(pyramid, query, p, yaw, 0, 3, 0, &tests_full);
            const int cut = eidos::reloc::scorePoseAtLevel(pyramid, query, p, yaw, 0, 3, best_exit + 1, &tests_exit);
            if (full > best_full) {
              best_full = full;
              arg_full = p;
              yaw_full = yaw;
            }
            if (cut > best_exit) {
              EXPECT_EQ(cut, full);  // a sample that beats the best is always scored in full
              best_exit = cut;
              arg_exit = p;
              yaw_exit = yaw;
            }
          }
        }
      }
    }
    EXPECT_EQ(best_exit, best_full);
    EXPECT_TRUE(arg_exit.isApprox(arg_full));
    EXPECT_DOUBLE_EQ(yaw_exit, yaw_full);
  }
  EXPECT_LT(tests_exit, tests_full);
}

// The convergence at a UTM position equals atan(tan(lon - lon0) * sin(lat)) of the latitude and longitude
// that project there, on both hemispheres and across a zone.
TEST(BnbGridConvergence, MatchesTheProjectedLatLon)
{
  struct Case
  {
    double lat, lon;
    int zone;
    bool north;
  };

  const std::vector<Case> cases = {
    {43.4723, -80.5489, 17, true},
    {43.4723, -83.9, 17, true},
    {60.0, 2.9, 31, true},
    {-33.9, 151.2, 56, true},
    {-33.9, 151.2, 56, false},
    {0.5, -77.5, 18, true}};
  for (const auto & k : cases) {
    const auto utm = eidos::latLonToUtm(k.lat, k.lon, 0.0, k.zone, k.north);
    const double expected =
      std::atan(std::tan((k.lon - eidos::utmCentralMeridian(k.zone)) * kDeg) * std::sin(k.lat * kDeg));
    EXPECT_NEAR(eidos::reloc::utmGridConvergenceAt(utm.easting, utm.northing, k.north), expected, 2e-6)
      << k.lat << ", " << k.lon;
  }
  // A recorded map anchor: offset (-680562.67, 4795110.79), yaw -0.25199 rad, zone 17 north.
  const double yaw = -0.251987116067721, bx = -680562.6683915949, by = 4795110.793312873;
  const double e = std::cos(yaw) * bx - std::sin(yaw) * by, n = std::sin(yaw) * bx + std::cos(yaw) * by;
  EXPECT_NEAR(eidos::reloc::utmGridConvergenceAt(e, n, true) / kDeg, 0.310, 0.001);
}

// A road along x at z = 0, which is a face between coarse cells, with an upper deck at z = 6 for x in
// [17, 24]. A column samples z at the ground heights of the keyframes around it, or of the nearest one, and
// each root cell clamps them inside itself.
TEST(BnbGroundHeights, PrefilterSamplesZAtTheRoad)
{
  using eidos::reloc::columnGroundHeights;
  using eidos::reloc::packVoxel;
  using eidos::reloc::rootZSamples;
  constexpr double kRes = 8.0, kMerge = 0.5;
  std::vector<Eigen::Vector3d> traj;
  for (double x = 0.0; x <= 40.0; x += 1.0) traj.emplace_back(x, 0.3, 0.0);
  for (double x = 17.0; x <= 24.0; x += 1.0) traj.emplace_back(x, 0.3, 6.0);
  const std::vector<RootCell> roots = {{0, 0, -1}, {0, 0, 0}, {2, 0, 0}, {0, 3, 0}, {20, 0, 0}};
  const auto heights = columnGroundHeights(roots, kRes, traj, kRes, 30.0 + kRes, kMerge);

  const auto & start = heights.at(packVoxel(0, 0, 0));
  ASSERT_EQ(start.size(), 1u);
  EXPECT_NEAR(start[0], 0.0, 1e-6);
  const auto & decks = heights.at(packVoxel(2, 0, 0));  // both levels
  ASSERT_EQ(decks.size(), 2u);
  EXPECT_NEAR(decks[0], 0.0, 1e-6);
  EXPECT_NEAR(decks[1], 6.0, 1e-6);
  const auto & off_route = heights.at(packVoxel(0, 3, 0));  // 23.7 m from the road: nearest entry
  ASSERT_EQ(off_route.size(), 1u);
  EXPECT_NEAR(off_route[0], 0.0, 1e-6);
  EXPECT_TRUE(heights.at(packVoxel(20, 0, 0)).empty());  // beyond max_radius

  // Both cells at the start sample within 0.08 m of the road.
  const auto below = rootZSamples(start, -kRes, kRes, kMerge);
  const auto above = rootZSamples(start, 0.0, kRes, kMerge);
  ASSERT_EQ(below.size(), 1u);
  ASSERT_EQ(above.size(), 1u);
  EXPECT_NEAR(below[0], -0.08, 1e-9);
  EXPECT_NEAR(above[0], 0.08, 1e-9);
  const auto deck_cell = rootZSamples(decks, 0.0, kRes, kMerge);
  ASSERT_EQ(deck_cell.size(), 2u);
  EXPECT_NEAR(deck_cell[1], 6.0, 1e-6);
  const auto high_cell = rootZSamples(start, kRes, kRes, kMerge);  // a layer above the road
  ASSERT_EQ(high_cell.size(), 1u);
  EXPECT_NEAR(high_cell[0], kRes + 0.08, 1e-9);
  EXPECT_TRUE(rootZSamples({}, 0.0, kRes, kMerge).empty());  // caller falls back to the even grid

  // A sloped column: every height within kMerge of a sample.
  std::vector<Eigen::Vector3d> slope;
  const std::vector<double> zs = {0.0, 0.2, 0.4, 0.9, 1.0, 1.6};
  for (double z : zs) slope.emplace_back(4.0, 4.0, z);
  const auto sloped = columnGroundHeights({{0, 0, 0}}, kRes, slope, kRes, kRes, kMerge).at(packVoxel(0, 0, 0));
  EXPECT_EQ(sloped.size(), 2u);
  for (double z : zs) {
    double best = 1e9;
    for (float h : sloped) best = std::min(best, std::abs(z - static_cast<double>(h)));
    EXPECT_LE(best, kMerge + 1e-6);
  }
}

// Each polished candidate counts with its polished score against the others: one that GICP did not confirm does
// not block a lower candidate, one that failed only another check still does.
TEST(BnbPolishEvidence, LowerCandidatePassesOnlyWhenTheFirstWasNotConfirmed)
{
  using eidos::reloc::bestOtherPlaceScore;
  using eidos::reloc::uniquenessGate;
  const auto at = [](double x, double score) {
    Hypothesis h;
    h.translation = Eigen::Vector3d(x, 0.0, 0.0);
    h.normalized = score;
    return h;
  };
  std::vector<Hypothesis> hyps = {at(0.0, 0.95), at(40.0, 0.82), at(80.0, 0.70)};
  const Eigen::Vector3d polished1(40.5, 0.0, 0.0);  // candidate 1 after GICP, scoring 0.94
  constexpr double kFloor = 0.45, kRatio = 1.20, kMargin = 0.06;
  bool found = false;
  double other = bestOtherPlaceScore(hyps, polished1, 5.0, found);
  ASSERT_TRUE(found);
  EXPECT_DOUBLE_EQ(other, 0.95);
  EXPECT_FALSE(uniquenessGate(0.94, other, found, kFloor, kRatio, kMargin).ok);

  hyps[0].normalized = 0.60;  // candidate 0 polished to a pose scoring 0.60: not confirmed
  other = bestOtherPlaceScore(hyps, polished1, 5.0, found);
  EXPECT_DOUBLE_EQ(other, 0.70);
  EXPECT_TRUE(uniquenessGate(0.94, other, found, kFloor, kRatio, kMargin).ok);

  hyps[0].normalized = 0.99;  // candidate 0 polished to 0.99 but failed, say, min_inlier_ratio
  other = bestOtherPlaceScore(hyps, polished1, 5.0, found);
  EXPECT_FALSE(uniquenessGate(0.94, other, found, kFloor, kRatio, kMargin).ok);

  // A candidate's own place (within nms_radius) is never its rival.
  bestOtherPlaceScore({at(0.0, 0.9)}, Eigen::Vector3d(1.0, 0.0, 0.0), 5.0, found);
  EXPECT_FALSE(found);
}

// The candidate loop with scripted GICP outcomes. A candidate whose GICP did not converge counts with the score
// of the pose GICP stopped at.
TEST(BnbPolishLoop, NonConvergedCandidateCountsWhereGicpStopped)
{
  using eidos::reloc::CandidatePolish;
  using eidos::reloc::polishCandidates;
  using eidos::reloc::uniquenessGate;
  constexpr double kFloor = 0.45, kRatio = 1.20, kMargin = 0.06, kNms = 5.0;
  const auto at = [](double x, double score) {
    Hypothesis h;
    h.translation = Eigen::Vector3d(x, 0.0, 0.0);
    h.normalized = score;
    return h;
  };
  const auto outcome = [](bool converged, double x, double post) {
    CandidatePolish p;
    p.attempted = true;
    p.converged = converged;
    p.translation = Eigen::Vector3d(x, 0.0, 0.0);
    p.post_normalized = post;
    return p;
  };
  // Candidate 0 (search 0.95) as scripted; candidate 1 (another place, search 0.82) polishes to
  // 0.94; candidate 2 (0.70) to 0.71. `post` = the score where GICP got to.
  const auto run = [&](std::vector<Hypothesis> & hyps, bool c0_converged, double c0_post, std::vector<int> & polished) {
    const std::vector<CandidatePolish> script = {
      outcome(c0_converged, 0.6, c0_post), outcome(true, 40.5, 0.94), outcome(true, 80.2, 0.71)};
    return polishCandidates(
      hyps,
      3,
      kNms,
      [&](int c) {
        polished.push_back(c);
        return script[static_cast<std::size_t>(c)];
      },
      [&](int c, double other, bool has_other) {
        const double post = script[static_cast<std::size_t>(c)].post_normalized;
        return uniquenessGate(post, other, has_other, kFloor, kRatio, kMargin).ok;
      });
  };

  // GICP stopped at a pose scoring 0.60: the place is not confirmed, candidate 1 is unique
  // against the rest (0.70) and is accepted.
  std::vector<Hypothesis> hyps = {at(0.0, 0.95), at(40.0, 0.82), at(80.0, 0.70)};
  std::vector<int> polished;
  EXPECT_EQ(run(hyps, false, 0.60, polished), 1);
  EXPECT_EQ(polished, (std::vector<int>{0, 1}));
  EXPECT_DOUBLE_EQ(hyps[0].normalized, 0.60);  // the write-back, converged or not
  EXPECT_DOUBLE_EQ(hyps[1].normalized, 0.94);

  // GICP stopped near the place (0.97): candidate 0 still blocks candidate 1 (0.94) and candidate
  // 2 (0.71); nothing is accepted.
  hyps = {at(0.0, 0.95), at(40.0, 0.82), at(80.0, 0.70)};
  polished.clear();
  EXPECT_EQ(run(hyps, false, 0.97, polished), -1);
  EXPECT_EQ(polished, (std::vector<int>{0, 1, 2}));
  EXPECT_DOUBLE_EQ(hyps[0].normalized, 0.97);

  // A converged candidate 0 that passes its checks is accepted first.
  hyps = {at(0.0, 0.95), at(40.0, 0.82), at(80.0, 0.70)};
  polished.clear();
  EXPECT_EQ(run(hyps, true, 0.97, polished), 0);
  EXPECT_EQ(polished, (std::vector<int>{0}));

  // A candidate skipped before GICP (e.g. its search score is below min_match_score) keeps its
  // score; `abort` (stop requested) ends the loop at once.
  hyps = {at(0.0, 0.95), at(40.0, 0.82), at(80.0, 0.70)};
  int calls = 0;
  const int aborted = polishCandidates(
    hyps,
    3,
    kNms,
    [&](int c) {
      ++calls;
      CandidatePolish p;
      p.abort = c == 1;
      return p;
    },
    [](int, double, bool) { return true; });
  EXPECT_EQ(aborted, -1);
  EXPECT_EQ(calls, 2);
  EXPECT_DOUBLE_EQ(hyps[0].normalized, 0.95);
  // num_gicp_candidates bounds the loop.
  calls = 0;
  polishCandidates(
    hyps,
    1,
    kNms,
    [&](int) {
      ++calls;
      return CandidatePolish{};
    },
    [](int, double, bool) { return true; });
  EXPECT_EQ(calls, 1);
}

// The hypothesis first, then `step` ahead, behind and to either side; no extra seeds for step <= 0.
TEST(BnbGicpSeeds, AheadBehindAndAside)
{
  using eidos::reloc::gicpSeeds;
  const Eigen::Vector3d t(-36.0, 31.5, 2.94);
  const double yaw = 131.1 * kDeg;
  const auto seeds = gicpSeeds(t, yaw, 1.0);
  ASSERT_EQ(seeds.size(), 5u);
  EXPECT_TRUE(seeds[0].translation.isApprox(t));
  const Eigen::Vector3d along(std::cos(yaw), std::sin(yaw), 0.0);
  EXPECT_TRUE(seeds[1].translation.isApprox(t + along));
  EXPECT_TRUE(seeds[2].translation.isApprox(t - along));
  for (std::size_t i = 1; i < seeds.size(); ++i) {
    EXPECT_NEAR((seeds[i].translation - t).norm(), 1.0, 1e-9);
    EXPECT_DOUBLE_EQ(seeds[i].translation.z(), t.z());
    EXPECT_DOUBLE_EQ(seeds[i].yaw, yaw);
  }
  EXPECT_NEAR((seeds[3].translation - t).dot(along), 0.0, 1e-9);
  EXPECT_NEAR((seeds[4].translation - t).dot(along), 0.0, 1e-9);
  // Recorded case: GICP from this hypothesis converged 0.71 m off, from the seed ahead at the true pose.
  EXPECT_NEAR(seeds[1].translation.x(), -36.66, 0.01);
  EXPECT_NEAR(seeds[1].translation.y(), 32.25, 0.01);
  EXPECT_EQ(gicpSeeds(t, yaw, 0.0).size(), 1u);
  EXPECT_EQ(gicpSeeds(t, yaw, -1.0).size(), 1u);
}

// The lowest error among the converged runs with about the most inliers wins; the run from the hypothesis
// (trial 0) gives way only to a clearly lower error. Errors and inlier counts are from recorded scans.
// First case: trial 0 converged 0.71 m off, trial 1 at the true pose.
TEST(BnbGicpSeeds, PickLowestErrorAmongConvergedRuns)
{
  using eidos::reloc::pickGicpTrial;
  constexpr double kSlack = 0.02, kGain = 0.10;  // the plugin's values
  EXPECT_EQ(
    pickGicpTrial(
      {{true, 12966, 6227.3},
       {true, 12970, 2373.7},
       {true, 12966, 6228.6},
       {true, 12966, 6196.6},
       {true, 12966, 6220.0}},
      kSlack,
      kGain),
    1);
  // The runs at the lock's pose differ by 0.05 %: trial 0 stays.
  EXPECT_EQ(
    pickGicpTrial(
      {{true, 13843, 1360.5},
       {true, 13843, 2739.7},
       {true, 13843, 1360.3},
       {true, 13843, 1365.4},
       {true, 13843, 1359.8}},
      kSlack,
      kGain),
    0);
  // Without the margin the lowest error wins.
  EXPECT_EQ(
    pickGicpTrial(
      {{true, 13843, 1360.5},
       {true, 13843, 2739.7},
       {true, 13843, 1360.3},
       {true, 13843, 1365.4},
       {true, 13843, 1359.8}},
      kSlack,
      0.0),
    4);
  // A 2.7 % lower error does not tell two minima apart: trial 0 stays.
  EXPECT_EQ(
    pickGicpTrial(
      {{true, 14323, 4535.0},
       {true, 14323, 4413.0},
       {true, 14323, 4600.0},
       {true, 14323, 4550.0},
       {true, 14323, 4540.0}},
      kSlack,
      kGain),
    0);
  // Beyond the margin, the lowest error among the rest wins.
  EXPECT_EQ(pickGicpTrial({{true, 1000, 500.0}, {true, 1000, 460.0}, {true, 1000, 440.0}}, kSlack, kGain), 2);
  EXPECT_EQ(pickGicpTrial({{true, 1000, 500.0}, {true, 1000, 451.0}}, kSlack, kGain), 0);
  // Without an eligible trial 0 there is nothing to defer to.
  EXPECT_EQ(pickGicpTrial({{false, 1000, 500.0}, {true, 1000, 499.0}, {true, 1000, 498.0}}, kSlack, kGain), 2);
  EXPECT_EQ(pickGicpTrial({{true, 900, 500.0}, {true, 1000, 499.0}, {true, 1000, 498.0}}, kSlack, kGain), 2);
  // A non-converged run never wins, however low its error.
  EXPECT_EQ(pickGicpTrial({{true, 1000, 500.0}, {false, 1000, 100.0}}, kSlack, kGain), 0);
  // Nor one that got its low error by dropping points.
  EXPECT_EQ(pickGicpTrial({{true, 1000, 500.0}, {true, 900, 300.0}}, kSlack, kGain), 0);
  EXPECT_EQ(pickGicpTrial({{true, 1000, 500.0}, {true, 985, 300.0}}, kSlack, kGain), 1);
  EXPECT_EQ(pickGicpTrial({{false, 1000, 500.0}, {false, 1000, 100.0}}, kSlack, kGain), -1);
  EXPECT_EQ(pickGicpTrial({}, kSlack, kGain), -1);
}

// The extra seeds are skipped for a candidate that no GICP pose can make acceptable.
TEST(BnbGicpSeeds, SkipExtraSeedsOnlyWhenNoPoseCanBeAccepted)
{
  using eidos::reloc::bestOtherPlaceScore;
  using eidos::reloc::polishCanBeAccepted;
  using eidos::reloc::uniquenessGate;
  constexpr double kFloor = 0.481, kRatio = 1.20, kMargin = 0.06, kNms = 5.0, kShift = 2.0;
  const auto at = [](double x, double y, double score) {
    Hypothesis h;
    h.translation = Eigen::Vector3d(x, y, 0.0);
    h.normalized = score;
    return h;
  };
  // Candidate 0 polished to 0.992; the others are at other places with scores of 0.80-0.83.
  std::vector<Hypothesis> hyps = {
    at(685.0, 149.5, 0.992), at(-478.0, -277.0, 0.832), at(361.5, -85.5, 0.823), at(120.0, 40.0, 0.80)};
  double rival = 0.0;
  EXPECT_FALSE(polishCanBeAccepted(hyps, hyps[1].translation, kNms, kShift, kFloor, kRatio, kMargin, rival));
  EXPECT_DOUBLE_EQ(rival, 0.992);
  // Candidate 0 itself, before its polish: its rivals are the others (0.832), so it can win.
  hyps[0].normalized = 0.966;
  EXPECT_TRUE(polishCanBeAccepted(hyps, hyps[0].translation, kNms, kShift, kFloor, kRatio, kMargin, rival));
  EXPECT_DOUBLE_EQ(rival, 0.832);
  // Candidate 0 not confirmed by GICP (polished to 0.60): candidate 1 can still win.
  hyps[0].normalized = 0.60;
  EXPECT_TRUE(polishCanBeAccepted(hyps, hyps[1].translation, kNms, kShift, kFloor, kRatio, kMargin, rival));
  // No other place at all: nothing to be unique against.
  EXPECT_TRUE(
    polishCanBeAccepted({at(0.0, 0.0, 0.9)}, Eigen::Vector3d::Zero(), kNms, kShift, kFloor, kRatio, kMargin, rival));
  // A strong place within nms_radius + max_shift is not counted: an accepted pose (within max_shift
  // of the hypothesis) may be at that place, which is then not its rival.
  EXPECT_TRUE(polishCanBeAccepted(
    {at(0.0, 0.0, 0.83), at(6.5, 0.0, 0.99)}, Eigen::Vector3d::Zero(), kNms, kShift, kFloor, kRatio, kMargin, rival));
  EXPECT_FALSE(polishCanBeAccepted(
    {at(0.0, 0.0, 0.83), at(7.5, 0.0, 0.99)}, Eigen::Vector3d::Zero(), kNms, kShift, kFloor, kRatio, kMargin, rival));

  // The bound is safe: whenever it says no, no pose within max_shift of the hypothesis, at any
  // score, passes the gate the plugin applies after GICP (against bestOtherPlaceScore() there).
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> pos(-15.0, 15.0), score(0.0, 1.0), unit(-1.0, 1.0);
  int refused = 0;
  for (int trial = 0; trial < 2000; ++trial) {
    std::vector<Hypothesis> hs = {at(0.0, 0.0, score(rng))};
    for (int i = 0; i < 4; ++i) hs.push_back(at(pos(rng), pos(rng), score(rng)));
    const double floor = 0.3 + 0.3 * score(rng);
    if (polishCanBeAccepted(hs, Eigen::Vector3d::Zero(), kNms, kShift, floor, kRatio, kMargin, rival)) continue;
    ++refused;
    for (int k = 0; k < 20; ++k) {
      Eigen::Vector3d p(unit(rng), unit(rng), 0.0);
      if (p.norm() > 1.0) p.normalize();
      p *= kShift;
      bool found = false;
      const double other = bestOtherPlaceScore(hs, p, kNms, found);
      EXPECT_FALSE(uniquenessGate(score(rng), other, found, floor, kRatio, kMargin).ok);
      EXPECT_FALSE(uniquenessGate(1.0, other, found, floor, kRatio, kMargin).ok);
    }
  }
  EXPECT_GT(refused, 100);
}

// Recorded scores at the lock and of the fresh scan there. Locks of vehicles that had driven on along a
// repetitive road are rejected, those of parked vehicles kept.
TEST(BnbLockFirst, RejectsLookAlikesKeepsParkedLocks)
{
  using eidos::reloc::lockFirstCheck;
  constexpr double kRatio = 1.20, kMargin = 0.06, kMinReach = 0.25;
  // Vehicles that had driven 120-155 m; the scans align 0.9-1.3 m from the lock.
  EXPECT_FALSE(lockFirstCheck(1.28, 250.0, kMinReach, 0.998, 0.732, 0.46, kRatio, kMargin).ok);
  EXPECT_FALSE(lockFirstCheck(1.26, 250.0, kMinReach, 0.996, 0.697, 0.46, kRatio, kMargin).ok);
  EXPECT_FALSE(lockFirstCheck(0.86, 250.0, kMinReach, 0.996, 0.525, 0.47, kRatio, kMargin).ok);
  // Even with no floor at all (raw ratio 1.36, margin 0.27).
  EXPECT_FALSE(lockFirstCheck(1.28, 250.0, kMinReach, 0.998, 0.732, 0.0, kRatio, kMargin).ok);
  // Parked vehicles.
  EXPECT_TRUE(lockFirstCheck(0.00, 234.0, kMinReach, 0.990, 0.993, 0.48, kRatio, kMargin).ok);
  EXPECT_TRUE(lockFirstCheck(0.00, 250.0, kMinReach, 0.971, 0.970, 0.39, kRatio, kMargin).ok);
  EXPECT_TRUE(lockFirstCheck(0.00, 250.0, kMinReach, 0.991, 0.986, 0.39, kRatio, kMargin).ok);
  EXPECT_TRUE(lockFirstCheck(0.00, 250.0, kMinReach, 0.993, 0.992, 0.44, kRatio, kMargin).ok);
  EXPECT_TRUE(lockFirstCheck(0.00, 237.0, kMinReach, 0.989, 0.992, 0.48, kRatio, kMargin).ok);
  EXPECT_TRUE(lockFirstCheck(0.01, 87.0, kMinReach, 0.999, 0.999, 0.47, kRatio, kMargin).ok);
  // Passing traffic costs a parked scan a few points: still the same place.
  EXPECT_TRUE(lockFirstCheck(0.05, 250.0, kMinReach, 0.99, 0.93, 0.46, kRatio, kMargin).ok);
  // The speed limit alone rejects the shift: a reach of 0.157 m against 1.26 m.
  const auto strict = lockFirstCheck(1.26, 0.157, kMinReach, 0.996, 0.99, 0.46, kRatio, kMargin);
  EXPECT_FALSE(strict.ok);
  EXPECT_DOUBLE_EQ(strict.reach, kMinReach);
  // No newer scan (gap 0, reach 0): registration jitter on the searched scan itself still passes.
  EXPECT_TRUE(lockFirstCheck(0.01, 0.0, kMinReach, 0.99, 0.99, 0.46, kRatio, kMargin).ok);
  // A fresh score at or below the floor is no support at all.
  EXPECT_FALSE(lockFirstCheck(0.10, 250.0, kMinReach, 0.99, 0.40, 0.46, kRatio, kMargin).ok);
}

// The newest scan within max_hop of the pose, else the earliest beyond; never one already tried.
TEST(BnbCatchup, PicksNewestWithinHopElseEarliestBeyond)
{
  using eidos::reloc::pickCatchupScan;
  const std::vector<double> stamps = {10.25, 10.5, 10.75, 11.0, 11.07};
  EXPECT_EQ(pickCatchupScan(stamps, 10.0, 10.0, 0.5), 1);  // 10.5, not 10.25
  EXPECT_EQ(pickCatchupScan(stamps, 10.5, 10.5, 0.5), 3);  // 11.0
  EXPECT_EQ(pickCatchupScan(stamps, 11.0, 11.0, 0.5), 4);  // the live scan
  EXPECT_EQ(pickCatchupScan(stamps, 11.07, 11.07, 0.5), -1);
  // After a failed 10.5, retry from the pose at 10.0 with the next scan.
  EXPECT_EQ(pickCatchupScan(stamps, 10.0, 10.5, 0.5), 2);
  // Thinned buffer: nothing within the hop, take the earliest beyond it.
  const std::vector<double> thinned = {14.0, 12.0, 16.0};
  EXPECT_EQ(pickCatchupScan(thinned, 10.0, 10.0, 0.5), 1);
  // Unusable entries (-inf) are never picked.
  const double bad = -std::numeric_limits<double>::infinity();
  EXPECT_EQ(pickCatchupScan({bad, bad}, 10.0, 10.0, 0.5), -1);
}

// The bounds grow with the hop, so a vehicle braking at 3 m/s^2 stays inside them over 0.5 s.
TEST(BnbCatchup, BoundsGrowWithTheHop)
{
  using eidos::reloc::catchupBound;
  EXPECT_DOUBLE_EQ(catchupBound(2.0, 4.0, 0.0), 2.0);
  EXPECT_NEAR(catchupBound(2.0, 4.0, 0.25), 2.25, 1e-12);
  EXPECT_NEAR(catchupBound(2.0, 4.0, 0.5), 3.0, 1e-12);
  // Braking at 3 m/s^2: the guess from the previous hop's mean velocity is off by up to a*dt^2.
  const double dt = 0.5;
  EXPECT_LT(3.0 * dt * dt, catchupBound(2.0, 4.0, dt));
  EXPECT_NEAR(catchupBound(5.0, 40.0, 0.5), 15.0, 1e-12);
}
