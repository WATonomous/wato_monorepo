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
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/Values.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/visualization/factor_graph_visualization.hpp"
#include "eidos/plugins/visualization/keyframe_map_visualization.hpp"
#include "eidos/utils/atomic_slot.hpp"

using eidos::FactorGraphVisualization;
using eidos::MapManager;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace
{

gtsam::Key X(size_t i)
{
  return gtsam::Symbol('x', i);
}

gtsam::Key V(size_t i)
{
  return gtsam::Symbol('v', i);
}

struct Graph
{
  gtsam::Values values;
  std::map<gtsam::Key, std::string> owners;
  std::vector<MapManager::Edge> edges;
};

// n states 1 m apart along x, odometry edges between neighbours, and a velocity key per state
// connected to its pose (like ImuFactor), which must not be drawn.
Graph makeChain(size_t n)
{
  Graph g;
  for (size_t i = 0; i < n; i++) {
    g.values.insert(X(i), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(static_cast<double>(i), 0.0, 0.0)));
    g.values.insert(V(i), gtsam::Vector3(0.0, 0.0, 0.0));
    g.owners[X(i)] = "liso_factor";
    if (i > 0) g.edges.push_back({X(i - 1), X(i), "liso_factor"});
    g.edges.push_back({X(i), V(i), "imu_factor"});
  }
  return g;
}

const Marker * findMarker(const MarkerArray & array, const std::string & ns)
{
  for (const auto & m : array.markers) {
    if (m.ns == ns && m.action == Marker::ADD) return &m;
  }
  return nullptr;
}

size_t countNs(const MarkerArray & array, const std::string & ns)
{
  size_t n = 0;
  for (const auto & m : array.markers) n += (m.ns == ns);
  return n;
}

FactorGraphVisualization::MarkerParams noLabels()
{
  FactorGraphVisualization::MarkerParams p;
  p.frame_id = "map";
  p.show_labels = false;
  return p;
}

size_t pointsInNs(const MarkerArray & array, const std::string & ns)
{
  size_t n = 0;
  for (const auto & m : array.markers) {
    if (m.ns == ns && m.action == Marker::ADD) n += m.points.size();
  }
  return n;
}

size_t serializedBytes(const MarkerArray & array)
{
  rclcpp::Serialization<MarkerArray> serialization;
  rclcpp::SerializedMessage out;
  serialization.serialize_message(&array, &out);
  return out.size();
}

}  // namespace

constexpr size_t kChunk = 64;  // MarkerParams::chunk_size default

TEST(FactorGraphVisualization, ListMarkersAreChunked)
{
  EXPECT_EQ(FactorGraphVisualization::MarkerParams().chunk_size, kChunk);
  const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
  for (size_t n : {10u, 1000u}) {
    auto g = makeChain(n);
    auto out = FactorGraphVisualization::buildMarkers(g.values, g.owners, g.edges, {}, noLabels(), stamp);
    // No DELETEALL (MarkerDiff adds it on a refresh), no labels by default; states and edges
    // in list markers per range of chunk_size (64) state indices; edge x(i-1)-x(i) goes with x(i).
    const size_t chunks = (n + kChunk - 1) / kChunk;
    const size_t edge_chunks = (n - 1) / kChunk + 1;
    ASSERT_EQ(out.markers.size(), chunks + edge_chunks) << "n=" << n;
    for (const auto & m : out.markers) {
      EXPECT_EQ(m.action, Marker::ADD);
      EXPECT_EQ(m.type, m.ns == "states" ? Marker::SPHERE_LIST : Marker::LINE_LIST);
      EXPECT_EQ(m.colors.size(), m.points.size());
      EXPECT_LE(m.points.size(), m.ns == "states" ? kChunk : 2 * kChunk);
    }
    EXPECT_EQ(countNs(out, "states"), chunks);
    EXPECT_EQ(pointsInNs(out, "states"), n);
    // Only x-x edges are drawn; x-v edges are skipped.
    EXPECT_EQ(pointsInNs(out, "edges"), 2 * (n - 1));
  }

  // One marker per kind when the chunks are large enough.
  auto g = makeChain(1000);
  auto params = noLabels();
  params.chunk_size = 5000;
  auto out = FactorGraphVisualization::buildMarkers(g.values, g.owners, g.edges, {}, params, stamp);
  EXPECT_EQ(out.markers.size(), 2u);
}

TEST(FactorGraphVisualization, DefaultParamsHaveNoLabels)
{
  EXPECT_FALSE(FactorGraphVisualization::MarkerParams().show_labels);
}

TEST(FactorGraphVisualization, LabelsArePerStateWhenEnabled)
{
  auto g = makeChain(20);
  auto params = noLabels();
  params.show_labels = true;
  auto out = FactorGraphVisualization::buildMarkers(
    g.values, g.owners, g.edges, {X(3), X(7)}, params, rclcpp::Time(0, 0, RCL_ROS_TIME));
  EXPECT_EQ(countNs(out, "state_labels"), 20u);
  EXPECT_EQ(countNs(out, "gps_labels"), 2u);
  const Marker * gps = findMarker(out, "gps_factors");
  ASSERT_NE(gps, nullptr);
  EXPECT_EQ(gps->points.size(), 2u);
}

TEST(FactorGraphVisualization, WindowedModeDrawsOnlyStatesNearNewest)
{
  auto g = makeChain(100);  // newest state x99 at (99, 0, 0)
  auto params = noLabels();
  params.windowed = true;
  params.window_radius = 10.5;
  auto out = FactorGraphVisualization::buildMarkers(
    g.values, g.owners, g.edges, {X(5), X(95)}, params, rclcpp::Time(0, 0, RCL_ROS_TIME));

  const Marker * states = findMarker(out, "states");
  ASSERT_NE(states, nullptr);
  EXPECT_EQ(states->points.size(), 11u);  // x89 .. x99
  for (const auto & p : states->points) EXPECT_GE(p.x, 89.0);

  // Edges with at least one end in the window: x88-x89 .. x98-x99.
  const Marker * edges = findMarker(out, "edges");
  ASSERT_NE(edges, nullptr);
  EXPECT_EQ(edges->points.size(), 2u * 11u);

  // Only the GPS state inside the window is drawn.
  const Marker * gps = findMarker(out, "gps_factors");
  ASSERT_NE(gps, nullptr);
  ASSERT_EQ(gps->points.size(), 1u);
  EXPECT_DOUBLE_EQ(gps->points[0].x, 95.0);
}

TEST(FactorGraphVisualization, MarkersFollowTheStateIndex)
{
  // Window x89..x99 of 100 states: the states and edges are in the markers of their index range
  // (64..127 -> id 1), not renumbered from 0 because x0..x88 are not drawn.
  auto g = makeChain(100);
  auto params = noLabels();
  params.windowed = true;
  params.window_radius = 10.5;
  params.show_labels = true;
  const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
  auto out = FactorGraphVisualization::buildMarkers(g.values, g.owners, g.edges, {X(95)}, params, stamp);
  ASSERT_NE(findMarker(out, "states"), nullptr);
  EXPECT_EQ(findMarker(out, "states")->id, 1);
  ASSERT_NE(findMarker(out, "edges"), nullptr);
  EXPECT_EQ(findMarker(out, "edges")->id, 1);
  for (const auto & m : out.markers) {
    if (m.ns == "state_labels") {
      EXPECT_GE(m.id, 89);
      EXPECT_EQ(m.text, "L" + std::to_string(m.id));
    }
  }
  EXPECT_EQ(findMarker(out, "gps_labels")->id, 95);

  // A loop closure x130 -> x10 goes with its newer end (130 / 64 = 2): the other edge markers
  // are unchanged, whatever the order of the edges.
  auto h = makeChain(200);
  auto before = FactorGraphVisualization::buildMarkers(h.values, h.owners, h.edges, {}, noLabels(), stamp);
  h.edges.insert(h.edges.begin(), MapManager::Edge{X(10), X(130), "loop_closure"});
  auto after = FactorGraphVisualization::buildMarkers(h.values, h.owners, h.edges, {}, noLabels(), stamp);
  ASSERT_EQ(after.markers.size(), before.markers.size());
  for (size_t i = 0; i < after.markers.size(); i++) {
    const auto & a = after.markers[i];
    const auto & b = before.markers[i];
    ASSERT_EQ(a.ns, b.ns);
    ASSERT_EQ(a.id, b.id);
    const bool changed = a.points != b.points || a.colors != b.colors;
    EXPECT_EQ(changed, a.ns == "edges" && a.id == 2) << a.ns << " " << a.id;
  }
}

TEST(FactorGraphVisualization, EmptyGraphOnlyClears)
{
  auto out =
    FactorGraphVisualization::buildMarkers(gtsam::Values(), {}, {}, {}, noLabels(), rclcpp::Time(0, 0, RCL_ROS_TIME));
  EXPECT_TRUE(out.markers.empty());
  FactorGraphVisualization::MarkerDiff diff;
  auto msg = diff.update(out, true, 0.01);
  ASSERT_EQ(msg.markers.size(), 1u);
  EXPECT_EQ(msg.markers[0].action, Marker::DELETEALL);
  EXPECT_TRUE(diff.update(out, false, 0.01).markers.empty());
}

// ---- FactorGraphVisualization::MarkerDiff ----

namespace
{

MarkerArray build(const Graph & g, const std::vector<gtsam::Key> & gps = {}, bool labels = false)
{
  auto params = noLabels();
  params.show_labels = labels;
  return FactorGraphVisualization::buildMarkers(
    g.values, g.owners, g.edges, gps, params, rclcpp::Time(0, 0, RCL_ROS_TIME));
}

void movePose(Graph & g, size_t i, double dx)
{
  auto pose = g.values.at<gtsam::Pose3>(X(i));
  g.values.update(X(i), gtsam::Pose3(pose.rotation(), pose.translation() + gtsam::Point3(dx, 0.0, 0.0)));
}

}  // namespace

TEST(FactorGraphMarkerDiff, RefreshSendsDeleteAllAndEverything)
{
  FactorGraphVisualization::MarkerDiff diff;
  auto full = build(makeChain(1000));
  auto msg = diff.update(full, true, 0.01);
  ASSERT_EQ(msg.markers.size(), full.markers.size() + 1);
  EXPECT_EQ(msg.markers[0].action, Marker::DELETEALL);
  EXPECT_EQ(pointsInNs(msg, "states"), 1000u);

  // A refresh sends everything again even when nothing changed.
  EXPECT_EQ(diff.update(full, true, 0.01).markers.size(), full.markers.size() + 1);
}

TEST(FactorGraphMarkerDiff, UnchangedGraphSendsNothing)
{
  FactorGraphVisualization::MarkerDiff diff;
  diff.update(build(makeChain(1000), {X(10)}, true), true, 0.01);
  EXPECT_TRUE(diff.update(build(makeChain(1000), {X(10)}, true), false, 0.01).markers.empty());
}

TEST(FactorGraphMarkerDiff, NewStateSendsOnlyTheLastChunksWhateverTheGraphSize)
{
  std::vector<size_t> bytes;
  for (size_t n : {1000u, 5000u}) {
    FactorGraphVisualization::MarkerDiff diff;
    auto full = build(makeChain(n));
    diff.update(full, true, 0.01);

    auto msg = diff.update(build(makeChain(n + 1)), false, 0.01);
    // The state marker and the edge marker of the new state's index range (x(n) and x(n-1)-x(n)).
    ASSERT_EQ(msg.markers.size(), 2u) << "n=" << n;
    for (const auto & m : msg.markers) {
      EXPECT_EQ(m.action, Marker::ADD);
      EXPECT_EQ(m.id, static_cast<int>(n / kChunk));
    }
    bytes.push_back(serializedBytes(msg));
    EXPECT_LT(bytes.back(), serializedBytes(full) / 20) << "n=" << n;
  }
  // The diff does not grow with the graph: at most one range of 64 states (40 B per sphere) and
  // their edges (80 B each), plus headers.
  EXPECT_LT(bytes[0], 10000u);
  EXPECT_LT(bytes[1], 10000u);
}

TEST(FactorGraphMarkerDiff, MovesBeyondTheToleranceResendTheirChunks)
{
  FactorGraphVisualization::MarkerDiff diff;
  auto g = makeChain(1000);
  diff.update(build(g), true, 0.01);

  // 5 mm: not re-sent; repeated small moves are compared with what was sent, so they add up.
  movePose(g, 600, 0.005);
  EXPECT_TRUE(diff.update(build(g), false, 0.01).markers.empty());
  movePose(g, 600, 0.008);
  auto msg = diff.update(build(g), false, 0.01);
  // x600 is in state marker 600 / 64 = 9 (576..639); its edges x599-x600 and x600-x601 go with
  // their newer end, both in edge marker 9.
  ASSERT_EQ(msg.markers.size(), 2u);
  for (const auto & m : msg.markers) EXPECT_EQ(m.id, 9);
  EXPECT_NEAR(msg.markers[0].points[600 - 576].x, 600.013, 1e-9);
  EXPECT_TRUE(diff.update(build(g), false, 0.01).markers.empty());
}

TEST(FactorGraphMarkerDiff, MarkersNoLongerDrawnAreDeleted)
{
  FactorGraphVisualization::MarkerDiff diff;
  diff.update(build(makeChain(600), {X(5)}, true), true, 0.01);

  // Session cleared, a new graph of 100 states without GPS: the remaining chunks change, the
  // others and every label beyond the 100th go away.
  auto msg = diff.update(build(makeChain(100), {}, true), false, 0.01);
  size_t deletes = 0;
  for (const auto & m : msg.markers) {
    EXPECT_NE(m.action, Marker::DELETEALL);
    if (m.action == Marker::DELETE) deletes++;
  }
  // states and edges 2..9 (x0..x99 are in 0 and 1); gps_factors 0; gps_labels 5; state_labels
  // 100..599.
  EXPECT_EQ(deletes, 8u + 8u + 1u + 1u + 500u);
  // x0..x63 did not change; x64..x99 replace x64..x127.
  EXPECT_EQ(pointsInNs(msg, "states"), 100u - kChunk);
  EXPECT_TRUE(diff.update(build(makeChain(100), {}, true), false, 0.01).markers.empty());
}

namespace
{

// Graph of a car's drive: states 1 m apart along x, an odometry edge per state, a loop closure edge
// from every 6th state from x200 on to the state 150 before it, a GPS state every 30.
struct DriveGraph
{
  Graph g;
  std::vector<gtsam::Key> gps;
  size_t n = 0;

  void add(bool loop_edge)
  {
    const size_t i = n++;
    g.values.insert(X(i), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(static_cast<double>(i), 0.0, 0.0)));
    g.owners[X(i)] = "liso_factor";
    if (i > 0) g.edges.push_back({X(i - 1), X(i), "liso_factor"});
    if (i >= 150 && loop_edge) g.edges.push_back({X(i - 150), X(i), "loop_closure"});
    if (i % 30 == 0) gps.push_back(X(i));
  }

  void shift(size_t i, double dx, double dy, double dz)
  {
    auto pose = g.values.at<gtsam::Pose3>(X(i));
    g.values.update(X(i), gtsam::Pose3(pose.rotation(), pose.translation() + gtsam::Point3(dx, dy, dz)));
  }

  // A loop closure that pulls the newest `span` states sideways, linearly up to `amount` (m).
  void pullTail(size_t span, double amount)
  {
    for (size_t k = 1; k <= span && k <= n; k++) {
      shift(n - k, 0.0, amount * static_cast<double>(span - k + 1) / static_cast<double>(span), 0.0);
    }
  }

  MarkerArray build() const
  {
    return FactorGraphVisualization::buildMarkers(
      g.values, g.owners, g.edges, gps, noLabels(), rclcpp::Time(0, 0, RCL_ROS_TIME));
  }
};

DriveGraph makeDriveGraph(size_t n)
{
  DriveGraph drive;
  while (drive.n < n) drive.add(drive.n >= 200 && drive.n % 6 == 0);
  return drive;
}

// What a viewer shows after applying the published messages in order.
struct Viewer
{
  std::map<std::pair<std::string, int32_t>, Marker> shown;

  void apply(const MarkerArray & msg)
  {
    for (const auto & m : msg.markers) {
      if (m.action == Marker::DELETEALL) {
        shown.clear();
      } else if (m.action == Marker::DELETE) {
        shown.erase(std::make_pair(m.ns, m.id));
      } else {
        shown[std::make_pair(m.ns, m.id)] = m;
      }
    }
  }

  // Largest per-axis distance between a state as shown and in the graph (infinity if missing).
  double worstStateError(const DriveGraph & drive) const
  {
    double worst = 0.0;
    for (size_t i = 0; i < drive.n; i++) {
      auto it = shown.find({"states", static_cast<int32_t>(i / kChunk)});
      if (it == shown.end() || it->second.points.size() <= i % kChunk) return std::numeric_limits<double>::infinity();
      const auto & p = it->second.points[i % kChunk];
      const gtsam::Point3 t = drive.g.values.at<gtsam::Pose3>(X(i)).translation();
      worst = std::max({worst, std::abs(p.x - t.x()), std::abs(p.y - t.y()), std::abs(p.z - t.z())});
    }
    return worst;
  }
};

}  // namespace

TEST(FactorGraphMarkerDiff, ToleranceIsATenthOfTheSphere)
{
  auto params = noLabels();
  EXPECT_DOUBLE_EQ(FactorGraphVisualization::moveTolerance(params), 0.1);  // 1 m spheres
  params.state_scale = 0.2;
  EXPECT_DOUBLE_EQ(FactorGraphVisualization::moveTolerance(params), 0.02);
  params.state_scale = -1.0;
  EXPECT_DOUBLE_EQ(FactorGraphVisualization::moveTolerance(params), 0.0);
}

TEST(FactorGraphMarkerDiff, CorrectionsBelowTheToleranceSendNothing)
{
  // A GPS factor or a relinearization typically moves the whole trajectory by a few centimetres.
  auto drive = makeDriveGraph(700);
  const double tol = FactorGraphVisualization::moveTolerance(noLabels());
  const auto full = drive.build();
  FactorGraphVisualization::MarkerDiff diff;
  FactorGraphVisualization::MarkerDiff strict;
  diff.update(full, true, tol);
  strict.update(full, true, 0.01);

  std::mt19937 rng(7);
  std::uniform_real_distribution<double> jitter(-0.035, 0.035);
  for (size_t i = 0; i < drive.n; i++) {
    const double dx = 0.04 + jitter(rng);
    const double dy = -0.03 + jitter(rng);
    drive.shift(i, dx, dy, jitter(rng));
  }
  const auto moved = drive.build();
  EXPECT_TRUE(diff.update(moved, false, tol).markers.empty());
  // A tolerance of 1 cm would send the whole graph again.
  EXPECT_EQ(strict.update(moved, false, 0.01).markers.size(), full.markers.size());
}

TEST(FactorGraphMarkerDiff, LoopClosureSendsOnlyTheRangesThatVisiblyMoved)
{
  auto drive = makeDriveGraph(700);
  const double tol = FactorGraphVisualization::moveTolerance(noLabels());
  FactorGraphVisualization::MarkerDiff diff;
  Viewer viewer;
  const auto full = diff.update(drive.build(), true, tol);
  viewer.apply(full);

  // The last 150 states (x550..x699) pulled by up to 30 cm: x600..x699 moved more than 10 cm.
  drive.pullTail(150, 0.30);
  const auto msg = diff.update(drive.build(), false, tol);
  std::set<std::pair<std::string, int32_t>> sent;
  for (const auto & m : msg.markers) {
    EXPECT_EQ(m.action, Marker::ADD);
    sent.insert({m.ns, m.id});
  }
  // States and edges of 576..639 and 640..703, and the GPS list (x600, x630, x660, x690 moved).
  const std::set<std::pair<std::string, int32_t>> expected = {
    {"states", 9}, {"states", 10}, {"edges", 9}, {"edges", 10}, {"gps_factors", 0}};
  EXPECT_EQ(sent, expected);
  EXPECT_LT(serializedBytes(msg), serializedBytes(full) / 4);

  viewer.apply(msg);
  EXPECT_LE(viewer.worstStateError(drive), tol + 1e-9);
}

TEST(FactorGraphMarkerDiff, MinuteOfDrivingStaysBelow10kBPerSecond)
{
  // One publish per second for 60 s. Each second adds 1.25 states on average, with an odometry edge and,
  // every second state, a loop closure edge. Each second moves every state a little (up to 3 cm for the
  // newest ones, decaying over 60 states, plus up to 1 cm growing along the trajectory). A few loop closures
  // pull the last 150 states, and one GPS factor stretches the trajectory.
  auto run = [](double tol, Viewer * viewer) {
    auto drive = makeDriveGraph(619);
    FactorGraphVisualization::MarkerDiff diff;
    std::mt19937 rng(1);
    std::uniform_real_distribution<double> unit(-1.0, 1.0);
    const std::map<int, double> loop_closures = {{3, 0.265}, {8, 0.072}, {16, 0.062}, {33, 0.10}, {53, 0.10}};
    size_t diff_bytes = 0;
    for (int s = 0; s < 60; s++) {
      const int new_states = s % 4 == 0 ? 2 : 1;
      for (int k = 0; k < new_states; k++) drive.add(drive.n % 2 == 0);
      const double gx = unit(rng);
      const double gy = unit(rng);
      const double gz = unit(rng);
      for (size_t i = 0; i < drive.n; i++) {
        const double local = 0.03 * std::exp(-static_cast<double>(drive.n - 1 - i) / 60.0);
        const double global = 0.01 * static_cast<double>(i) / static_cast<double>(drive.n);
        const double dx = local * unit(rng) + global * gx;
        const double dy = local * unit(rng) + global * gy;
        const double dz = local * unit(rng) + global * gz;
        drive.shift(i, dx, dy, dz);
      }
      if (loop_closures.count(s)) drive.pullTail(150, loop_closures.at(s));
      if (s == 44) {
        for (size_t i = 0; i < drive.n; i++) {
          drive.shift(i, 0.04 * static_cast<double>(i) / static_cast<double>(drive.n), 0.0, 0.0);
        }
      }
      const bool refresh = s % 10 == 0;
      const auto msg = diff.update(drive.build(), refresh, tol);
      if (!refresh) diff_bytes += serializedBytes(msg);
      if (viewer) {
        viewer->apply(msg);
        EXPECT_LE(viewer->worstStateError(drive), tol + 1e-9) << "s=" << s;
      }
    }
    return static_cast<double>(diff_bytes) / 60.0;
  };

  Viewer viewer;
  const double bytes_per_second = run(FactorGraphVisualization::moveTolerance(noLabels()), &viewer);
  EXPECT_LT(bytes_per_second, 10000.0);
  // With a 1 cm tolerance the same minute is over the target.
  EXPECT_GT(run(0.01, nullptr), 15000.0);
}

// ---- KeyframeMapVisualization::voxelDownsample ----

using eidos::KeyframeMapVisualization;
using eidos::PointType;

namespace
{

PointType pt(float x, float y, float z)
{
  PointType p;
  p.x = x;
  p.y = y;
  p.z = z;
  p.intensity = 1.0f;
  return p;
}

}  // namespace

TEST(KeyframeMapVisualization, VoxelDownsampleKeepsOnePointPerVoxel)
{
  pcl::PointCloud<PointType> cloud;
  // 10 x 10 x 10 points on a 1 cm grid inside one 10 cm voxel, plus one point per neighbour voxel.
  for (int i = 0; i < 10; i++) {
    for (int j = 0; j < 10; j++) {
      for (int k = 0; k < 10; k++) cloud.push_back(pt(0.005f + 0.01f * i, 0.005f + 0.01f * j, 0.005f + 0.01f * k));
    }
  }
  cloud.push_back(pt(0.15f, 0.05f, 0.05f));
  cloud.push_back(pt(-0.05f, 0.05f, 0.05f));
  cloud.push_back(pt(0.05f, 0.05f, -0.05f));

  auto out = KeyframeMapVisualization::voxelDownsample(cloud, 0.1f);
  EXPECT_EQ(out.size(), 4u);
  EXPECT_EQ(out.width, out.size());
  // The first point of each voxel is kept as is, intensity included.
  EXPECT_FLOAT_EQ(out.points[0].x, 0.005f);
  EXPECT_FLOAT_EQ(out.points[0].intensity, 1.0f);
}

TEST(KeyframeMapVisualization, VoxelDownsampleHandlesLargeExtentsAndBadPoints)
{
  pcl::PointCloud<PointType> cloud;
  // A 5 cm leaf over a 20 km extent overflows pcl::VoxelGrid's int32 index; the hash grid does not.
  cloud.push_back(pt(-10000.0f, 0.0f, 0.0f));
  cloud.push_back(pt(10000.02f, 0.0f, 0.0f));
  cloud.push_back(pt(10000.03f, 0.0f, 0.0f));  // same voxel as the previous point
  cloud.push_back(pt(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f));
  cloud.push_back(pt(1e9f, 0.0f, 0.0f));  // beyond the grid range

  auto out = KeyframeMapVisualization::voxelDownsample(cloud, 0.05f);
  EXPECT_EQ(out.size(), 2u);
}

TEST(KeyframeMapVisualization, VoxelDownsampleDisabledForNonPositiveLeaf)
{
  pcl::PointCloud<PointType> cloud;
  cloud.push_back(pt(0.0f, 0.0f, 0.0f));
  cloud.push_back(pt(0.0f, 0.0f, 0.0f));
  EXPECT_EQ(KeyframeMapVisualization::voxelDownsample(cloud, 0.0f).size(), 2u);
  EXPECT_EQ(KeyframeMapVisualization::voxelDownsample(cloud, -1.0f).size(), 2u);
}

namespace
{

/// Exposes render() so a test can drive the plugin without its timer.
class TestableKeyframeMap : public eidos::KeyframeMapVisualization
{
public:
  using KeyframeMapVisualization::render;
};

/// Exposes render() so a test can drive the plugin without its timer.
class TestableFactorGraph : public FactorGraphVisualization
{
public:
  using FactorGraphVisualization::render;
};

class VisualizationNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  static rclcpp_lifecycle::LifecycleNode::SharedPtr makeNode(
    const std::string & name, const std::vector<rclcpp::Parameter> & overrides = {})
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(name, options);
    node->declare_parameter("frames.map", std::string("map"));
    return node;
  }

  eidos::MapManager map_manager;
  eidos::AtomicSlot<gtsam::Values> values;
};

}  // namespace

TEST_F(VisualizationNodeTest, PluginsCanBeCreatedAgainOnTheSameNode)
{
  // Plugins are created anew by every configure while the node keeps its parameters: the second
  // onInitialize() must not throw "already declared".
  auto node = makeNode("viz_recreate_test", {{"keyframe_map.voxel_leaf_size", 0.2}});
  for (int i = 0; i < 2; i++) {
    auto map_viz = std::make_unique<eidos::KeyframeMapVisualization>();
    EXPECT_NO_THROW(map_viz->initialize("keyframe_map", node, nullptr, &map_manager, &values, 1.0));
    auto graph_viz = std::make_unique<FactorGraphVisualization>();
    EXPECT_NO_THROW(graph_viz->initialize("factor_graph", node, nullptr, &map_manager, &values, 1.0));
  }
  EXPECT_EQ(node->get_parameter("keyframe_map.pointcloud_from").as_string(), "liso_factor/cloud");
  EXPECT_DOUBLE_EQ(node->get_parameter("keyframe_map.voxel_leaf_size").as_double(), 0.2);
  EXPECT_FALSE(node->get_parameter("factor_graph.show_labels").as_bool());
  EXPECT_DOUBLE_EQ(node->get_parameter("factor_graph.full_refresh_period").as_double(), 10.0);
}

TEST_F(VisualizationNodeTest, LateSubscriberGetsTheMapWhenItsFirstRenderIsThrottled)
{
  // A volatile subscriber (RViz default) that joins while renders are throttled must still get
  // the unchanged map once the throttle allows a publish.
  using sensor_msgs::msg::PointCloud2;
  const std::string topic = "kfmap_resend_" + std::to_string(::getpid());
  const double rate = 0.25;  // throttle window 0.9 / rate = 3.6 s
  auto node = makeNode(
    "kfmap_resend_test",
    {{"keyframe_map.topic", topic}, {"keyframe_map.publish_rate", rate}, {"keyframe_map.voxel_leaf_size", 0.0}});

  eidos::PoseType pose{};
  map_manager.addKeyframe(gtsam::Symbol('x', 0), pose, "liso_factor");
  auto cloud = pcl::make_shared<pcl::PointCloud<PointType>>();
  cloud->push_back(pt(1.0f, 2.0f, 3.0f));
  map_manager.store(gtsam::Symbol('x', 0), "liso_factor/cloud", pcl::PointCloud<PointType>::Ptr(cloud));

  TestableKeyframeMap viz;
  viz.initialize("keyframe_map", node, nullptr, &map_manager, &values, 1.0);
  viz.activate();

  auto sub_node = std::make_shared<rclcpp::Node>("kfmap_resend_sub_" + std::to_string(::getpid()));
  int received_a = 0;
  int received_b = 0;
  auto sub_a = sub_node->create_subscription<PointCloud2>(
    topic, rclcpp::QoS(1), [&](PointCloud2::ConstSharedPtr) { received_a++; });
  const gtsam::Values empty;
  auto spin_until = [&](const std::function<bool()> & done, double seconds) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      viz.render(empty);
      rclcpp::spin_some(sub_node);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return done();
  };

  // First subscriber: the map is published as soon as the publisher sees it.
  if (!spin_until([&] { return received_a > 0; }, 10.0)) GTEST_SKIP() << "no DDS discovery in this environment";
  const auto first_publish = std::chrono::steady_clock::now();
  EXPECT_EQ(received_a, 1);

  // Second subscriber joins while every render is throttled (well inside the 3.6 s window).
  auto sub_b = sub_node->create_subscription<PointCloud2>(
    topic, rclcpp::QoS(1), [&](PointCloud2::ConstSharedPtr) { received_b++; });
  spin_until([&] { return node->count_subscribers(topic) >= 2; }, 2.0);
  spin_until([] { return false; }, 0.3);  // a few more throttled renders after discovery
  const bool throttled_throughout = std::chrono::steady_clock::now() - first_publish < std::chrono::milliseconds(3400);
  if (throttled_throughout) {
    EXPECT_EQ(received_b, 0);
  }

  // Once the throttle allows it, the unchanged map is re-sent for the new subscriber.
  EXPECT_TRUE(spin_until([&] { return received_b > 0; }, 6.0))
    << "late subscriber never got the map (render throttled throughout: " << throttled_throughout << ")";
}

TEST_F(VisualizationNodeTest, FactorGraphSendsChangesAndTheWholeGraphToNewSubscribers)
{
  const std::string topic = "fg_diff_" + std::to_string(::getpid());
  auto node = makeNode(
    "fg_diff_test",
    {{"factor_graph.topic", topic}, {"factor_graph.publish_rate", 0.0}, {"factor_graph.full_refresh_period", 1000.0}});

  TestableFactorGraph viz;
  viz.initialize("factor_graph", node, nullptr, &map_manager, &values, 1.0);
  viz.activate();

  auto sub_node = std::make_shared<rclcpp::Node>("fg_diff_sub_" + std::to_string(::getpid()));
  std::vector<MarkerArray> got_a;
  std::vector<MarkerArray> got_b;
  auto sub_a = sub_node->create_subscription<MarkerArray>(
    topic, rclcpp::QoS(10), [&](MarkerArray::ConstSharedPtr msg) { got_a.push_back(*msg); });
  auto g = makeChain(300);  // no edges in the MapManager: states only, markers 0..4 (x256..x299)
  auto spin_until = [&](const std::function<bool()> & done, double seconds) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      viz.render(g.values);
      rclcpp::spin_some(sub_node);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return done();
  };

  // First subscriber: DELETEALL and the whole graph.
  if (!spin_until([&] { return !got_a.empty(); }, 10.0)) GTEST_SKIP() << "no DDS discovery in this environment";
  ASSERT_FALSE(got_a[0].markers.empty());
  EXPECT_EQ(got_a[0].markers[0].action, Marker::DELETEALL);
  EXPECT_EQ(pointsInNs(got_a[0], "states"), 300u);

  // Unchanged graph: nothing is published.
  spin_until([] { return false; }, 0.3);
  EXPECT_EQ(got_a.size(), 1u);

  // One more state: only the chunk that holds it.
  g = makeChain(301);
  ASSERT_TRUE(spin_until([&] { return got_a.size() >= 2; }, 5.0));
  ASSERT_EQ(got_a[1].markers.size(), 1u);
  EXPECT_EQ(got_a[1].markers[0].action, Marker::ADD);
  EXPECT_EQ(got_a[1].markers[0].id, static_cast<int>(300 / kChunk));
  EXPECT_EQ(pointsInNs(got_a[1], "states"), 301u - 300u / kChunk * kChunk);

  // A second subscriber: the whole graph again, without waiting for the periodic refresh.
  auto sub_b = sub_node->create_subscription<MarkerArray>(
    topic, rclcpp::QoS(10), [&](MarkerArray::ConstSharedPtr msg) { got_b.push_back(*msg); });
  ASSERT_TRUE(spin_until([&] { return !got_b.empty(); }, 6.0)) << "new subscriber never got the graph";
  EXPECT_EQ(got_b.back().markers[0].action, Marker::DELETEALL);
  EXPECT_EQ(pointsInNs(got_b.back(), "states"), 301u);
}

TEST_F(VisualizationNodeTest, ClearedStoreClearsTheMapAndReleasesTheCache)
{
  using sensor_msgs::msg::PointCloud2;
  const std::string topic = "kfmap_clear_" + std::to_string(::getpid());
  auto node = makeNode(
    "kfmap_clear_test",
    {{"keyframe_map.topic", topic}, {"keyframe_map.publish_rate", 0.0}, {"keyframe_map.voxel_leaf_size", 0.0}});

  std::weak_ptr<pcl::PointCloud<PointType>> stored;
  {
    eidos::PoseType pose{};
    map_manager.addKeyframe(gtsam::Symbol('x', 0), pose, "liso_factor");
    auto cloud = pcl::make_shared<pcl::PointCloud<PointType>>();
    cloud->push_back(pt(1.0f, 2.0f, 3.0f));
    stored = cloud;
    map_manager.store(gtsam::Symbol('x', 0), "liso_factor/cloud", pcl::PointCloud<PointType>::Ptr(cloud));
  }

  TestableKeyframeMap viz;
  viz.initialize("keyframe_map", node, nullptr, &map_manager, &values, 1.0);
  viz.activate();

  auto sub_node = std::make_shared<rclcpp::Node>("kfmap_clear_sub_" + std::to_string(::getpid()));
  std::vector<size_t> sizes;  // points per received message
  auto sub = sub_node->create_subscription<PointCloud2>(
    topic, rclcpp::QoS(1), [&](PointCloud2::ConstSharedPtr msg) { sizes.push_back(msg->width * msg->height); });
  const gtsam::Values empty;
  auto spin_until = [&](const std::function<bool()> & done, double seconds) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      viz.render(empty);
      rclcpp::spin_some(sub_node);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return done();
  };
  if (!spin_until([&] { return !sizes.empty(); }, 10.0)) GTEST_SKIP() << "no DDS discovery in this environment";
  EXPECT_EQ(sizes.front(), 1u);

  // The session is cleared (no prior map): subscribers get an empty cloud instead of a stale map.
  map_manager.clearSession();
  EXPECT_TRUE(spin_until([&] { return sizes.back() == 0u; }, 5.0));

  // With nobody subscribed, a replaced store must not stay pinned by the render cache.
  {
    eidos::PoseType pose{};
    map_manager.addKeyframe(gtsam::Symbol('x', 1), pose, "liso_factor");
    auto cloud = pcl::make_shared<pcl::PointCloud<PointType>>();
    cloud->push_back(pt(1.0f, 2.0f, 3.0f));
    stored = cloud;
    map_manager.store(gtsam::Symbol('x', 1), "liso_factor/cloud", pcl::PointCloud<PointType>::Ptr(cloud));
  }
  const size_t before = sizes.size();
  ASSERT_TRUE(spin_until([&] { return sizes.size() > before; }, 5.0));  // cached and published
  sub.reset();
  spin_until([&] { return node->count_subscribers(topic) == 0; }, 5.0);
  spin_until([] { return false; }, 0.2);
  map_manager.clearSession();
  viz.render(empty);
  EXPECT_TRUE(stored.expired());
}

TEST_F(VisualizationNodeTest, EvictedCloudsAreReadOnceNotOnEveryRender)
{
  // With a memory budget MapManager evicts stored clouds to disk. A render must read a cloud only when it
  // is new or was replaced.
  using sensor_msgs::msg::PointCloud2;
  const std::string topic = "kfmap_evicted_" + std::to_string(::getpid());
  const auto spill = std::filesystem::temp_directory_path() / ("eidos_viz_spill_" + std::to_string(::getpid()));
  auto node = makeNode(
    "kfmap_evicted_test",
    {{"keyframe_map.topic", topic},
     {"keyframe_map.publish_rate", 0.0},
     {"keyframe_map.voxel_leaf_size", 0.0},
     {"keyframe_map.accumulate.skip_factor", 1}});

  map_manager.registerKeyframeFormat("liso_factor/cloud", "pcl_pcd_binary");
  map_manager.setMemoryBudget(1, spill.string());  // evict every cloud once it is on disk
  auto make_cloud = [](size_t n, float y) {
    auto cloud = pcl::make_shared<pcl::PointCloud<PointType>>();
    for (size_t j = 0; j < n; j++) cloud->push_back(pt(static_cast<float>(j), y, 0.0f));
    return pcl::PointCloud<PointType>::Ptr(cloud);
  };
  for (size_t i = 0; i < 5; i++) {
    eidos::PoseType pose{};
    pose.x = static_cast<float>(i);
    map_manager.addKeyframe(X(i), pose, "liso_factor");
    map_manager.store(X(i), "liso_factor/cloud", make_cloud(500, static_cast<float>(i)));
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (map_manager.memoryStats().evicted_entries < 5 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_EQ(map_manager.memoryStats().evicted_entries, 5u);

  TestableKeyframeMap viz;
  viz.initialize("keyframe_map", node, nullptr, &map_manager, &values, 1.0);
  viz.activate();
  auto sub_node = std::make_shared<rclcpp::Node>("kfmap_evicted_sub_" + std::to_string(::getpid()));
  std::vector<size_t> sizes;
  auto sub = sub_node->create_subscription<PointCloud2>(
    topic, rclcpp::QoS(1), [&](PointCloud2::ConstSharedPtr msg) { sizes.push_back(msg->width * msg->height); });
  const gtsam::Values empty;
  auto spin_until = [&](const std::function<bool()> & done, double seconds) {
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (!done() && std::chrono::steady_clock::now() < until) {
      viz.render(empty);
      rclcpp::spin_some(sub_node);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return done();
  };
  if (!spin_until([&] { return !sizes.empty(); }, 10.0)) GTEST_SKIP() << "no DDS discovery in this environment";
  EXPECT_EQ(sizes.back(), 2500u);
  const auto reads = map_manager.memoryStats().disk_reads;
  EXPECT_EQ(reads, 5u);

  // Many more renders (the clouds are evicted again right away): no further reads.
  spin_until([] { return false; }, 0.3);
  EXPECT_EQ(map_manager.memoryStats().disk_reads, reads);

  // A replaced cloud is picked up: read once (at most from disk, if already evicted again).
  map_manager.store(X(2), "liso_factor/cloud", make_cloud(100, 2.0f));
  EXPECT_TRUE(spin_until([&] { return sizes.back() == 2100u; }, 5.0));
  spin_until([] { return false; }, 0.2);
  EXPECT_LE(map_manager.memoryStats().disk_reads, reads + 1);

  viz.deactivate();
  std::error_code ec;
  std::filesystem::remove_all(spill, ec);
}
