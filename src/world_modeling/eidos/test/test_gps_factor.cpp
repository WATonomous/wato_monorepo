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

// GpsFactor: lifecycle, matching, anchor and tracking-consistency check.

#include <gtest/gtest.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <rcutils/logging.h>

#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "eidos/map/map_manager.hpp"
#include "eidos/plugins/factors/gps_factor.hpp"
#include "eidos/plugins/relocalization/gps_icp_relocalization.hpp"
#include "eidos/utils/gps_utils.hpp"
#include "eidos/utils/utm.hpp"
#include "fixtures/gps_plugins.hpp"

namespace eidos
{

TEST_F(GpsFactorTest, ParametersSurviveRecreationOnTheSameNode)
{
  // EidosNode destroys plugins in on_cleanup and re-creates them in on_configure on the same node.
  auto node = makeNode({{"gps.min_radius", 42.0}, {"gps_icp.gps_candidate_radius", 12.0}});
  for (int i = 0; i < 2; ++i) {
    auto gps = std::make_unique<GpsFactor>();
    EXPECT_NO_THROW(gps->initialize("gps", node, buffer_.get(), group_, &map_manager_, &estimator_pose_, &state_));
    gps->onCleanup();
    auto icp = std::make_unique<GpsIcpRelocalization>();
    EXPECT_NO_THROW(icp->initialize("gps_icp", node, buffer_.get(), group_, &map_manager_));
    icp->onCleanup();
  }
  EXPECT_DOUBLE_EQ(node->get_parameter("gps.min_radius").as_double(), 42.0);
  EXPECT_DOUBLE_EQ(node->get_parameter("gps_icp.gps_candidate_radius").as_double(), 12.0);
}

TEST_F(GpsFactorTest, MalformedNoiseFloorFailsAtInitialize)
{
  auto node = makeNode({{"gps.gps_cov", std::vector<double>{1.0, 0.0, 1.0}}});
  auto gps = std::make_unique<GpsFactor>();
  EXPECT_THROW(
    gps->initialize("gps", node, buffer_.get(), group_, &map_manager_, &estimator_pose_, &state_),
    std::invalid_argument);
}

TEST_F(GpsFactorTest, SubscriptionQosIsSensorDataOrReliable)
{
  // Default: best effort (live). reliable: deterministic replays with a player publishing reliable.
  auto live = make();
  auto [gps_qos, imu_qos] = subscriptionQos(*live);
  EXPECT_EQ(gps_qos.reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(imu_qos.reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  live->onCleanup();

  auto replay = make({{"gps.gps_qos", std::string("reliable")}, {"gps.imu_qos", std::string("reliable")}});
  std::tie(gps_qos, imu_qos) = subscriptionQos(*replay);
  EXPECT_EQ(gps_qos.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(imu_qos.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_GE(imu_qos.depth(), 1000u);
  replay->onCleanup();

  auto node = makeNode({{"gps.imu_qos", std::string("best_effort")}});
  auto gps = std::make_unique<GpsFactor>();
  EXPECT_THROW(
    gps->initialize("gps", node, buffer_.get(), group_, &map_manager_, &estimator_pose_, &state_),
    std::invalid_argument);
}

TEST_F(GpsFactorTest, FactorArrivesOnTheNextTickOnTheLatchedState)
{
  auto p = make();
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);

  // The latch only records the fix; the factor is built after the optimization and delivered by
  // the next produceFactor, on the latched key.
  FactorPlugin & base = *p;
  EXPECT_TRUE(base.latchFactor(LatchContext{X(1), 10.0, gtsam::Pose3(), "liso_factor"}).factors.empty());
  EXPECT_TRUE(base.produceFactor(0, 10.05).factors.empty());
  gtsam::Values values;
  values.insert(X(1), gtsam::Pose3());
  base.onOptimizationComplete(values, false);
  EXPECT_TRUE(anchored(*p));
  auto out = base.produceFactor(0, 10.1);
  ASSERT_EQ(out.factors.size(), 1u);
  EXPECT_TRUE(out.correction);
  EXPECT_FALSE(out.timestamp.has_value());
  EXPECT_EQ(out.factors[0]->keys(), gtsam::KeyVector{X(1)});
  EXPECT_NE(boost::dynamic_pointer_cast<gtsam::GPSFactor>(out.factors[0]), nullptr);
  EXPECT_TRUE(base.produceFactor(0, 10.2).factors.empty());  // delivered once
  const auto stored_anchor = map_manager_.retrieveGlobal<std::array<double, 5>>("gps_factor/utm_to_map");
  EXPECT_TRUE(stored_anchor.has_value());

  // The next fix 50 m east lands on a state 50 m east: the factor agrees with the state.
  fix(*p, 20.0, 50.0, 0.0);
  auto graph = tick(*p, 2, 20.0, 50.0);
  ASSERT_EQ(graph.size(), 1u);
  gtsam::Values v2;
  v2.insert(X(2), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(50.0, 0.0, 0.0)));
  EXPECT_LT(graph.error(v2), 1e-3);
}

TEST_F(GpsFactorTest, NothingIsDeliveredWhileRelocalizingAndTrackingBeginDropsIt)
{
  auto p = make();
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);
  FactorPlugin & base = *p;
  base.latchFactor(LatchContext{X(1), 10.0, gtsam::Pose3(), "liso_factor"});
  gtsam::Values values;
  values.insert(X(1), gtsam::Pose3());
  base.onOptimizationComplete(values, false);

  state_ = SlamState::RELOCALIZING;
  EXPECT_TRUE(base.produceFactor(0, 10.1).factors.empty());
  base.onTrackingBegin(TrackingStart{});
  state_ = SlamState::TRACKING;
  EXPECT_TRUE(base.produceFactor(0, 10.2).factors.empty());  // the old graph's factor is gone
  EXPECT_FALSE(anchored(*p));  // no prior map: the next fix anchors anew
}

TEST_F(GpsFactorTest, FlaggedImuOrientationIsIgnoredAndTheQueueIsKept)
{
  auto p = make();
  imu(*p, 10.0, 0.0, -1.0);  // orientation "not provided"
  fix(*p, 10.0, 0.0, 0.0);
  EXPECT_TRUE(tick(*p, 1, 10.0, 0.0).empty());
  EXPECT_FALSE(anchored(*p));
  EXPECT_EQ(queued(*p), 1u);  // still waiting for a heading

  imu(*p, 10.05, 0.0);
  auto graph = tick(*p, 2, 10.1, 0.0);
  EXPECT_TRUE(anchored(*p));
  EXPECT_EQ(graph.size(), 1u);
}

TEST_F(GpsFactorTest, NanAltitudeNeverAnchorsWithElevation)
{
  // use_elevation ties map z to GPS altitude: a fix without one must not set the anchor; the first one with an altitude
  // anchors as usual.
  auto p = make({{"gps.use_elevation", true}});
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0, "", std::numeric_limits<double>::quiet_NaN());
  EXPECT_TRUE(tick(*p, 1, 10.0, 0.0).empty());
  EXPECT_FALSE(anchored(*p));

  imu(*p, 11.0, 0.0);
  fix(*p, 11.0, 0.0, 0.0);
  EXPECT_EQ(tick(*p, 2, 11.0, 0.0).size(), 1u);
  EXPECT_TRUE(anchored(*p));
}

TEST_F(GpsFactorTest, ExplicitGpsFrameWaitsForItsTransform)
{
  auto p = make({{"gps.gps_frame", std::string("gps_antenna")}});
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);
  EXPECT_TRUE(tick(*p, 1, 10.0, 0.0).empty());
  EXPECT_FALSE(anchored(*p));  // a zero lever would anchor base_link at the antenna

  addStaticTf("gps_antenna", 1.0, 0.0, 1.5);
  imu(*p, 11.0, 0.0);
  fix(*p, 11.0, 0.0, 0.0);
  auto graph = tick(*p, 2, 11.0, 0.0);
  ASSERT_EQ(graph.size(), 1u);
  auto lever_factor = boost::dynamic_pointer_cast<GpsLeverArmFactor>(graph[0]);
  ASSERT_NE(lever_factor, nullptr);
  EXPECT_TRUE(lever_factor->lever().isApprox(gtsam::Point3(1.0, 0.0, 1.5)));
  gtsam::Values values;
  values.insert(X(2), gtsam::Pose3());
  EXPECT_LT(graph.error(values), 1e-9);  // the anchor maps the fix onto the antenna
}

TEST_F(GpsFactorTest, APriorMapAnchorKeepsTheLeverArmItWasMadeWith)
{
  // A map without a stored lever was anchored with the fix on base_link, so fixes keep a zero lever on it although
  // gps_frame resolves to one. A map that stores its lever is used with that one, whatever the TF says.
  const UtmCoordinate ref = latLonToUtm(kLat0, kLon0, 0.0);
  for (const bool store_lever : {false, true}) {
    const std::string path = ::testing::TempDir() + "/gps_lever_" + std::to_string(store_lever) + ".map";
    {
      MapManager source;
      source.registerGlobalFormat("gps_factor/utm_to_map", "raw_double5");
      source.storeGlobal("gps_factor/utm_to_map", std::array<double, 5>{ref.easting, ref.northing, 0.0, 171.0, 0.0});
      if (store_lever) {
        source.registerGlobalFormat("gps_factor/anchor_lever", "raw_double3");
        source.storeGlobal("gps_factor/anchor_lever", gtsam::Point3(1.0, 0.0, 1.5));
      }
      PoseType pose{};
      source.addKeyframe(X(0), pose, "liso_factor");
      ASSERT_TRUE(source.saveMap(path));
    }
    ASSERT_TRUE(map_manager_.loadMap(path));
    auto p = make({{"gps.gps_frame", std::string("gps_antenna")}});
    addStaticTf("gps_antenna", 2.0, 0.0, 1.5);
    ASSERT_TRUE(anchored(*p));  // loaded on activate()
    imu(*p, 10.0, 0.0);
    fix(*p, 10.0, 0.0, 0.0);
    auto graph = tick(*p, 1, 10.0, 0.0);
    ASSERT_EQ(graph.size(), 1u);
    auto lever_factor = boost::dynamic_pointer_cast<GpsLeverArmFactor>(graph[0]);
    if (store_lever) {
      ASSERT_NE(lever_factor, nullptr);
      EXPECT_TRUE(lever_factor->lever().isApprox(gtsam::Point3(1.0, 0.0, 1.5)));
    } else {
      EXPECT_EQ(lever_factor, nullptr);
      EXPECT_NE(boost::dynamic_pointer_cast<gtsam::GPSFactor>(graph[0]), nullptr);
    }
    p->deactivate();
    std::remove(path.c_str());
  }
}

TEST_F(GpsFactorTest, AnAnchorStoresItsLeverArm)
{
  auto p = make({{"gps.gps_frame", std::string("gps_antenna")}});
  addStaticTf("gps_antenna", 1.0, 0.0, 1.5);
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);
  ASSERT_EQ(tick(*p, 1, 10.0, 0.0).size(), 1u);
  const auto lever = map_manager_.retrieveGlobal<gtsam::Point3>("gps_factor/anchor_lever");
  ASSERT_TRUE(lever.has_value());
  EXPECT_TRUE(lever->isApprox(gtsam::Point3(1.0, 0.0, 1.5)));
}

TEST_F(GpsFactorTest, AHeadingFromBeforeAReactivationOrATimeJumpDoesNotAnchor)
{
  // After a bag seek with overlapping stamps, the old heading (90 deg) is as near to the state as the new one (0).
  auto p = make();
  imu(*p, 10.0, 0.5 * M_PI);
  p->deactivate();
  p->activate();
  EXPECT_FALSE(hasImuHeading(*p));
  fix(*p, 10.0, 0.0, 0.0);
  EXPECT_TRUE(tick(*p, 1, 10.0, 0.0).empty()) << "anchored with the previous session's heading";

  imu(*p, 10.0, 0.5 * M_PI);
  imu(*p, 10.2, 0.5 * M_PI);
  imu(*p, 10.0, 0.0);  // back in time
  fix(*p, 10.1, 0.0, 0.0);
  ASSERT_EQ(tick(*p, 2, 10.1, 0.0).size(), 1u);
  const auto anchor = map_manager_.retrieveGlobal<std::array<double, 5>>("gps_factor/utm_to_map");
  ASSERT_TRUE(anchor.has_value());
  EXPECT_NEAR((*anchor)[4], 0.0, 0.02) << "anchored with a heading of the old time line";
}

TEST_F(GpsFactorTest, AnchorIsFittedToTheTrackBeforeFactorsPull)
{
  // The IMU-heading anchor is 3.1 deg off the GPS track: 150 m on, the fix is 8 m from its state and the gate rejects it
  // and those after it. With anchor_refine_distance the anchor is fitted to the track first, and the fixes agree.
  for (const double refine : {0.0, 100.0}) {
    all_values_ = gtsam::Values();
    auto p = make(
      {{"gps.innovation_gate", 13.8},
       {"gps.innovation_drift_ratio", 0.01},
       {"gps.min_radius", 150.0},
       {"gps.anchor_refine_distance", refine}});
    const double err = 3.1 * M_PI / 180.0;
    size_t factors = 0;
    for (int k = 0; k <= 40; ++k) {
      const double d = 5.0 * k;
      const double t = 100.0 * (refine + 1.0) + k;  // each pass on its own clock
      imu(*p, t, err);  // the state heads along local x, the IMU says 3.1 deg left of it
      fix(*p, t, d, 0.0);
      auto graph = tickAll(*p, 1 + k, t, d);
      if (k == 0) {
        EXPECT_EQ(graph.size(), refine > 0.0 ? 0u : 1u);  // a provisional anchor gives no factor
        EXPECT_TRUE(anchored(*p));
        continue;
      }
      if (graph.empty()) continue;
      ++factors;
      gtsam::Values v;
      v.insert(X(1 + k), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(d, 0.0, 0.0)));
      EXPECT_LT(graph.error(v), 1e-3) << "factor at " << d << " m disagrees with its state";
      EXPECT_DOUBLE_EQ(d, 150.0);  // min_radius after the anchor
    }
    const auto stored = map_manager_.retrieveGlobal<std::array<double, 5>>("gps_factor/enu_to_map");
    const auto stored_utm = map_manager_.retrieveGlobal<std::array<double, 5>>("gps_factor/utm_to_map");
    ASSERT_TRUE(stored.has_value());
    ASSERT_TRUE(stored_utm.has_value());
    const double convergence = utmGridConvergence(kLat0, kLon0, 17);
    if (refine > 0.0) {
      EXPECT_EQ(factors, 1u);
      EXPECT_NEAR((*stored)[4], 0.0, 1e-6);  // ENU heading minus map heading: both 0
      EXPECT_NEAR((*stored_utm)[4], convergence, 1e-6);  // grid heading minus map heading
    } else {
      EXPECT_EQ(factors, 0u);  // 8.1 m off at 150 m: rejected (chi2 20 > 13.8)
      EXPECT_NEAR((*stored)[4], err, 1e-9);
      EXPECT_NEAR((*stored_utm)[4], err + convergence, 1e-9);
    }
    p->deactivate();
  }
}

// The anchor is a rigid fit over the first 100 m; the first fix is an ordinary sample.
class GpsAnchorFitTest : public GpsFactorTest
{
protected:
  /// A straight drive east with a state and a fix every 5 m, from a new session; @p north and @p up are the fix's
  /// offset from the state k (0, 1, ...). @p link_at: that state's link to the one before is loose.
  /// @return The number of factors of each state.
  std::vector<size_t> drive(
    int states,
    const std::function<double(int)> & north,
    const std::function<double(int)> & up = [](int) { return 0.0; },
    int link_at = -1)
  {
    all_values_ = gtsam::Values();
    p_ = make(
      {{"gps.innovation_gate", 13.8},
       {"gps.innovation_drift_ratio", 0.01},
       {"gps.min_radius", 150.0},
       {"gps.use_elevation", true},
       {"gps.gps_cov", std::vector<double>{2.0, 2.0, 4.0}},
       {"gps.anchor_refine_distance", 100.0}});
    imu(*p_, 0.0, 0.0);
    std::vector<size_t> factors;
    for (int k = 0; k < states; ++k) {
      const double x = 5.0 * k;
      const double t = 0.5 * k;
      fix(*p_, t, x, north(k), "", 100.0 + up(k));
      factors.push_back(tickAll(*p_, 1 + k, t, x, 0.0, k == link_at ? 16.0 : 0.0).size());
    }
    return factors;
  }

  /// enu_to_map: offset x, y, z, convention, yaw
  std::array<double, 5> anchor() const
  {
    return map_manager_.retrieveGlobal<std::array<double, 5>>("gps_factor/enu_to_map").value();
  }

  static size_t sum(const std::vector<size_t> & n)
  {
    return std::accumulate(n.begin(), n.end(), size_t{0});
  }

  std::unique_ptr<GpsFactor> p_;
};

TEST_F(GpsAnchorFitTest, ABadFirstFixDoesNotTurnTheMap)
{
  // If the fit turned about the first fix, 5 m sideways would give 4 deg, i.e. 5 m at the first factor
  for (const double off : {5.0, 8.0, 60.0}) {
    const auto factors = drive(60, [off](int k) { return k == 0 ? off : 0.0; });
    EXPECT_LT(std::abs(anchor()[4]) * 180.0 / M_PI, off < 6.0 ? 1.0 : 0.01) << off;
    EXPECT_EQ(sum(factors), 1u) << off;
    EXPECT_EQ(factors[30], 1u) << off;  // min_radius after the first fix
  }
}

TEST_F(GpsAnchorFitTest, TheHeightIsTheMedianOfTheTrack)
{
  // Neither a first fix 3 m too high nor one 210 m spike (x/y good) among 21 fixes moves it
  drive(25, [](int) { return 0.0; }, [](int k) { return k == 0 ? 3.0 : k == 10 ? 210.0 : 0.1 * (k % 3 - 1); });
  EXPECT_NEAR(anchor()[2], 100.0, 0.11);
}

TEST_F(GpsAnchorFitTest, TheFirstFactorAfterTheFitIsGated)
{
  const auto factors = drive(40, [](int k) { return k == 30 ? 20.0 : 0.0; });
  EXPECT_EQ(factors[30], 0u) << "a 20 m outlier was used as the first factor";
  EXPECT_EQ(factors[31], 1u);
}

TEST_F(GpsAnchorFitTest, ALooseLinkStartsTheFitOver)
{
  // LISO restarts at a guess 8.3 m off after 55 m; a fit across the step would turn the map by 5 deg
  const auto factors = drive(50, [](int k) { return k < 11 ? 0.0 : 8.3; }, [](int) { return 0.0; }, 11);
  EXPECT_LT(std::abs(anchor()[4]) * 180.0 / M_PI, 0.01);
  EXPECT_NEAR(anchor()[1], 8.3, 0.05);
  EXPECT_EQ(sum(factors), 1u);
  EXPECT_EQ(factors[41], 1u);  // min_radius after the link
}

TEST_F(GpsFactorTest, NewAnchorsAreMetricAndStoreTheirConvention)
{
  // With an ENU anchor the factors work in true metres. In the UTM grid the same fixes are 0.04 % closer together here,
  // so a fix 1 km east would pull its state 0.4 m back towards the anchor.
  auto p = make();
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);
  ASSERT_EQ(tick(*p, 1, 10.0, 0.0).size(), 1u);  // the anchor

  const auto enu = map_manager_.retrieveGlobal<std::array<double, 5>>("gps_factor/enu_to_map");
  const auto origin = map_manager_.retrieveGlobal<gtsam::Point3>("gps_factor/enu_origin");
  const auto utm = map_manager_.retrieveGlobal<std::array<double, 5>>("gps_factor/utm_to_map");
  ASSERT_TRUE(enu && origin && utm);
  EXPECT_EQ((*enu)[3], static_cast<double>(kGpsAnchorEnu));
  EXPECT_NEAR(origin->x(), kLat0, 1e-9);
  EXPECT_NEAR(origin->y(), kLon0, 1e-9);
  EXPECT_DOUBLE_EQ(origin->z(), 0.0);
  EXPECT_EQ((*utm)[3], 171.0);
  // utm_to_map (the TF, readers of that key) maps the anchoring fix exactly onto its state.
  const UtmCoordinate ref = latLonToUtm(kLat0, kLon0, 100.0, 17, true);
  const Eigen::Vector3d at_origin = utmToMapFrame(
    Eigen::Vector3d(ref.easting, ref.northing, 100.0), (*utm)[4], Eigen::Vector3d((*utm)[0], (*utm)[1], 0.0));
  EXPECT_LT(at_origin.head<2>().norm(), 1e-6);

  // A fix 1 km east (true metres) lands on a state 1 km east.
  fix(*p, 20.0, 1000.0, 0.0);
  auto graph = tick(*p, 2, 20.0, 1000.0);
  ASSERT_EQ(graph.size(), 1u);
  gtsam::Values metric, grid;
  metric.insert(X(2), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1000.0, 0.0, 0.0)));
  EXPECT_LT(graph.error(metric), 1e-4);
  // The same fix's UTM grid offset is ~0.43 m shorter (scale and height at 100 m).
  const auto [lat, lon] = latLonAt(1000.0, 0.0, true, 100.0);
  const UtmCoordinate u = latLonToUtm(lat, lon, 100.0, 17, true);
  const double grid_distance = std::hypot(u.easting - ref.easting, u.northing - ref.northing);
  EXPECT_NEAR(1000.0 - grid_distance, 0.40, 0.05);
  grid.insert(X(2), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(grid_distance, 0.0, 0.0)));
  EXPECT_GT(graph.error(grid), 0.05);  // 0.5 * 0.4^2 / 1.0
}

TEST_F(GpsFactorTest, APriorMapAnchoredInTheUtmGridKeepsTheGrid)
{
  // Only utm_to_map is stored: the keyframes sit in the grid's frame, so fixes keep being projected into the grid.
  const UtmCoordinate ref = latLonToUtm(kLat0, kLon0, 0.0);
  const std::string path = ::testing::TempDir() + "/gps_grid_map.map";
  {
    MapManager source;
    source.registerGlobalFormat("gps_factor/utm_to_map", "raw_double5");
    source.storeGlobal("gps_factor/utm_to_map", std::array<double, 5>{ref.easting, ref.northing, 0.0, 171.0, 0.0});
    PoseType pose{};
    source.addKeyframe(X(0), pose, "liso_factor");
    ASSERT_TRUE(source.saveMap(path));
  }
  ASSERT_TRUE(map_manager_.loadMap(path));
  auto p = make();  // anchor_frame "enu" (pinned by make()): new anchors only
  enu_ = false;  // the fixes below are given in the grid
  ASSERT_TRUE(anchored(*p));
  EXPECT_FALSE(hasGlobal5("gps_factor/enu_to_map"));
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 1000.0, 0.0);
  auto graph = tick(*p, 1, 10.0, 1000.0);
  ASSERT_EQ(graph.size(), 1u);
  gtsam::Values values;
  values.insert(X(1), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1000.0, 0.0, 0.0)));
  EXPECT_LT(graph.error(values), 1e-6);  // grid offset 1000 m -> map 1000 m
  p->deactivate();
  std::remove(path.c_str());
}

TEST_F(GpsFactorTest, CodeDefaultAnchorFrameIsUtm)
{
  use_code_default_frame_ = true;
  auto p = make();
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);
  ASSERT_EQ(tick(*p, 1, 10.0, 0.0).size(), 1u);
  EXPECT_TRUE(hasGlobal5("gps_factor/utm_to_map"));
  EXPECT_FALSE(hasGlobal5("gps_factor/enu_to_map"));
}

TEST_F(GpsFactorTest, AnchorFrameUtmKeepsTheGridAndRejectsUnknownValues)
{
  auto p = make({{"gps.anchor_frame", std::string("utm")}});
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);
  ASSERT_EQ(tick(*p, 1, 10.0, 0.0).size(), 1u);
  EXPECT_TRUE(hasGlobal5("gps_factor/utm_to_map"));
  EXPECT_FALSE(hasGlobal5("gps_factor/enu_to_map"));
  fix(*p, 20.0, 1000.0, 0.0);
  auto graph = tick(*p, 2, 20.0, 1000.0);
  ASSERT_EQ(graph.size(), 1u);
  gtsam::Values values;
  values.insert(X(2), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1000.0, 0.0, 0.0)));
  EXPECT_LT(graph.error(values), 1e-6);
  p->onCleanup();

  auto node = makeNode({{"gps.anchor_frame", std::string("wgs84")}});
  auto bad = std::make_unique<GpsFactor>();
  EXPECT_THROW(
    bad->initialize("gps", node, buffer_.get(), group_, &map_manager_, &estimator_pose_, &state_),
    std::invalid_argument);
}

TEST_F(GpsFactorTest, ReadyForLatchWaitsForAFixAtOrAfterTheState)
{
  auto p = make();
  const FactorPlugin & base = *p;
  EXPECT_TRUE(base.readyForLatch(10.0));  // no fix ever: none expected
  fix(*p, 9.9, 0.0, 0.0);
  EXPECT_FALSE(base.readyForLatch(10.0));  // a fix nearer to 10.0 may still be on its way
  EXPECT_TRUE(base.readyForLatch(12.5));  // receiver silent for > 2 s before the state
  fix(*p, 10.05, 0.0, 0.0);
  EXPECT_TRUE(base.readyForLatch(10.0));  // later fixes are farther from the state
  p->deactivate();
  EXPECT_TRUE(base.readyForLatch(11.0));
}

TEST_F(GpsFactorTest, TrackingIsLostWhenTheTrackedPoseDisagreesWithGps)
{
  // In localization no GPS factor enters the graph. Every tracked pose is compared with the fix at its stamp; more than
  // max_deviation (and the gate's chi2) over lost_distance of driving reports tracking lost, sustained agreement
  // recovers.
  auto p = make(
    {{"gps.consistency.pose_topic", std::string("test_tracked_pose")},
     {"gps.consistency.max_deviation", 3.0},
     {"gps.consistency.lost_distance", 30.0}});
  const FactorPlugin & base = *p;
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);
  ASSERT_EQ(tick(*p, 1, 10.0, 0.0).size(), 1u);  // anchor: local (0, 0) -> map (0, 0), yaw 0

  // Drive east at 10 m/s, a fix and a tracked pose every 0.1 s; the pose is `offset` m ahead.
  double t = 10.0, x = 0.0;
  auto drive = [&](double metres, double offset) {
    for (double end = x + metres; x < end - 1e-9;) {
      t += 0.1;
      x += 1.0;
      fix(*p, t, x, 0.0);
      trackedPose(*p, t, x + offset, 0.0);
    }
  };
  drive(40.0, 0.5);
  EXPECT_FALSE(base.trackingLost().has_value());
  drive(20.0, 6.0);  // 6 m along-track (chi2 36 > 13.8 with the 1 m^2 floor): not yet 30 m
  EXPECT_FALSE(base.trackingLost().has_value());
  drive(3.0, 0.5);  // a short agreement does not end the streak
  drive(12.0, 6.0);
  const auto reason = base.trackingLost();
  ASSERT_TRUE(reason.has_value());
  EXPECT_NE(reason->find("disagrees with GPS"), std::string::npos) << *reason;
  drive(6.0, 0.5);  // 5 m of agreement: recovered
  EXPECT_FALSE(base.trackingLost().has_value());

  // 2.5 m off (below max_deviation) never counts; poses while relocalizing are ignored.
  drive(60.0, 2.5);
  EXPECT_FALSE(base.trackingLost().has_value());
  state_ = SlamState::RELOCALIZING;
  drive(60.0, 8.0);
  state_ = SlamState::TRACKING;
  EXPECT_FALSE(base.trackingLost().has_value());

  // A new tracking session starts a new streak.
  drive(40.0, 8.0);
  EXPECT_TRUE(base.trackingLost().has_value());
  static_cast<FactorPlugin &>(*p).onTrackingBegin(TrackingStart{});
  EXPECT_FALSE(base.trackingLost().has_value());
}

TEST_F(GpsFactorTest, DrivingThroughAGpsGapIsNoDisagreement)
{
  // A burst of stale fixes, 73 m without GPS, another burst: the path of the gap is no disagreement.
  auto p = make(
    {{"gps.consistency.pose_topic", std::string("test_tracked_pose")},
     {"gps.consistency.max_deviation", 7.0},
     {"gps.consistency.lost_distance", 50.0}});
  const FactorPlugin & base = *p;
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);
  ASSERT_EQ(tick(*p, 1, 10.0, 0.0).size(), 1u);
  double t = 10.0, x = 0.0;
  auto drive = [&](double metres, std::optional<double> offset) {  // 10 m/s; nullopt: no fixes
    for (double end = x + metres; x < end - 1e-9;) {
      t += 0.1;
      x += 1.0;
      if (offset) fix(*p, t, x - *offset, 0.0);
      trackedPose(*p, t, x, 0.0);
    }
  };
  drive(20.0, 0.0);
  drive(4.0, 37.0);
  drive(73.0, std::nullopt);
  drive(4.0, 29.0);
  EXPECT_FALSE(base.trackingLost().has_value()) << "two stale bursts 73 m apart were taken as a lost track";

  // A wrong pose under intermittent GPS is still found, once 50 m were driven with GPS
  for (int k = 0; k < 13; ++k) {
    drive(20.0, std::nullopt);
    drive(5.0, 30.0);
  }
  EXPECT_TRUE(base.trackingLost().has_value());
}

TEST_F(GpsFactorTest, ARelocalizationThatConfirmsTheTrackedPoseLearnsTheGpsBias)
{
  // A relocalization that lands where tracking was (same offset to GPS) teaches the check that GPS is biased; otherwise
  // a lasting bias would report tracking lost again and again. One that moves the pose relative to GPS (a wrong lock
  // fixed) teaches nothing.
  auto p = make(
    {{"gps.consistency.pose_topic", std::string("test_tracked_pose")},
     {"gps.consistency.max_deviation", 3.0},
     {"gps.consistency.lost_distance", 30.0}});
  const FactorPlugin & base = *p;
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);
  ASSERT_EQ(tick(*p, 1, 10.0, 0.0).size(), 1u);

  double t = 10.0, x = 0.0;
  auto drive = [&](double metres, double offset) {
    for (double end = x + metres; x < end - 1e-9;) {
      t += 0.1;
      x += 1.0;
      fix(*p, t, x + offset, 0.0);  // GPS `offset` m ahead of the (correct) tracked pose
      trackedPose(*p, t, x, 0.0);
    }
  };
  size_t state = 1;
  auto relocalize = [&]() {
    ASSERT_TRUE(base.trackingLost().has_value());
    static_cast<FactorPlugin &>(*p).onTrackingBegin(TrackingStart{});
    // Without a prior map the new session re-anchors; this one stands in for the prior map's anchor
    // (the same as before), so the fix is given unbiased.
    t += 0.1;
    imu(*p, t, 0.0);
    fix(*p, t, x, 0.0);
    ASSERT_EQ(tick(*p, ++state, t, x).size(), 1u);
  };
  drive(20.0, 0.0);
  drive(40.0, 6.0);
  relocalize();  // lands at the same pose: GPS still 6 m off
  drive(100.0, 6.0);
  EXPECT_FALSE(base.trackingLost().has_value()) << "the bias was not learned";
  drive(10.0, 0.0);  // the bias ends: agreeing again, the learned bias is cleared
  drive(40.0, 6.0);  // a new 6 m offset is a new disagreement
  relocalize();
  drive(1.0, 6.0);
  drive(40.0, 0.5);  // this relocalization moved the pose onto GPS: nothing learned
  EXPECT_FALSE(base.trackingLost().has_value());
  drive(40.0, 6.0);
  EXPECT_TRUE(base.trackingLost().has_value()) << "a bias was learned from a relocalization that moved the pose";

  // Without a relocalization (same session) the offset is never learned.
  drive(100.0, 6.0);
  EXPECT_TRUE(base.trackingLost().has_value());
}

TEST_F(GpsFactorTest, ARecoveredDisagreementLeavesNoOffsetForTheNextLostReport)
{
  // A lost report that recovered without a relocalization must not leave its offset for the next one: the bias of the
  // next report would be compared with the wrong offset and not be learned.
  auto p = make(
    {{"gps.consistency.pose_topic", std::string("test_tracked_pose")},
     {"gps.consistency.max_deviation", 3.0},
     {"gps.consistency.lost_distance", 30.0}});
  const FactorPlugin & base = *p;
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);
  ASSERT_EQ(tick(*p, 1, 10.0, 0.0).size(), 1u);
  double t = 10.0, x = 0.0;
  auto drive = [&](double metres, double east, double north) {
    for (double end = x + metres; x < end - 1e-9;) {
      t += 0.1;
      x += 1.0;
      fix(*p, t, x + east, north);
      trackedPose(*p, t, x, 0.0);
    }
  };
  drive(40.0, 6.0, 0.0);
  ASSERT_TRUE(base.trackingLost().has_value());
  drive(10.0, 0.0, 0.0);  // recovers before the node relocalizes
  ASSERT_FALSE(base.trackingLost().has_value());
  drive(40.0, 0.0, 7.0);  // a different, lasting bias
  ASSERT_TRUE(base.trackingLost().has_value());
  static_cast<FactorPlugin &>(*p).onTrackingBegin(TrackingStart{});
  t += 0.1;
  imu(*p, t, 0.0);
  fix(*p, t, x, 0.0);  // stands in for the prior map's anchor
  ASSERT_EQ(tick(*p, 2, t, x).size(), 1u);
  drive(100.0, 0.0, 7.0);
  EXPECT_FALSE(base.trackingLost().has_value()) << "the bias was not learned: compared with the recovered offset";
}

TEST_F(GpsFactorTest, CallbacksDoNothingWhileInactive)
{
  // PluginRegistry::clear() relies on it: callbacks that start after deactivate() must not touch what onCleanup()
  // releases.
  auto p = make({{"gps.consistency.pose_topic", std::string("test_tracked_pose")}});
  p->deactivate();
  fix(*p, 10.0, 0.0, 0.0);
  imu(*p, 10.0, 0.0);
  EXPECT_EQ(queued(*p), 0u);
  EXPECT_FALSE(hasImuHeading(*p));
  p->activate();  // anchors normally from messages received once active
  imu(*p, 11.0, 0.0);
  fix(*p, 11.0, 0.0, 0.0);
  EXPECT_EQ(tick(*p, 1, 11.0, 0.0).size(), 1u);
}

TEST_F(GpsFactorTest, ConsistencyCheckIsOffWithoutAPoseTopic)
{
  auto p = make();
  const FactorPlugin & base = *p;
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);
  ASSERT_EQ(tick(*p, 1, 10.0, 0.0).size(), 1u);
  for (int k = 1; k <= 100; ++k) {
    fix(*p, 10.0 + 0.1 * k, k, 0.0);
    trackedPose(*p, 10.0 + 0.1 * k, k + 20.0, 0.0);
  }
  EXPECT_FALSE(base.trackingLost().has_value());
}

TEST_F(GpsFactorTest, FixesRefusedForTheWholeSessionAreReported)
{
  // Fixes refused for max_cov, their status or their stamps must be reported.
  static std::vector<std::string> warnings;
  warnings.clear();
  auto p = make({{"gps.max_cov", 2.0}});
  const auto previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler([](
                                       const rcutils_log_location_t *,
                                       int severity,
                                       const char *,
                                       rcutils_time_point_value_t,
                                       const char * format,
                                       va_list * args) {
    char buf[1024];
    va_list copy;
    va_copy(copy, *args);
    std::vsnprintf(buf, sizeof(buf), format, copy);
    va_end(copy);
    if (severity == RCUTILS_LOG_SEVERITY_WARN) warnings.emplace_back(buf);
  });
  for (size_t i = 0; i < 40; ++i) {
    const double t = 10.0 + 0.5 * static_cast<double>(i);
    const double x = 5.0 * static_cast<double>(i);
    imu(*p, t, 0.0);
    auto msg = fixMsg(i % 4 == 0 ? t - 1.0 : t, x, 0.0);  // every 4th: 1 s before its state
    if (i % 4 == 1) msg->status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
    if (i % 4 >= 2) msg->position_covariance[0] = 9.0;
    feed(*p, msg);
    EXPECT_TRUE(tick(*p, i + 1, t, x).empty());
  }
  rcutils_logging_set_output_handler(previous);
  ASSERT_EQ(warnings.size(), 1u);  // throttled
  EXPECT_NE(warnings[0].find("last 20 states got none that is usable and the map has no GPS anchor"), std::string::npos)
    << warnings[0];
  EXPECT_NE(warnings[0].find("5 without a fix"), std::string::npos) << warnings[0];
  EXPECT_NE(warnings[0].find("5 with a status below FIX, 10 above max_cov (last variance 9.00"), std::string::npos)
    << warnings[0];
}

TEST_F(GpsFactorTest, QueueKeepsTenSecondsOfFixesNotAHundred)
{
  // Bounded by time, not count: a state latched seconds after its scan still finds its fix at a high receiver rate.
  auto p = make();
  for (int k = 0; k <= 600; ++k) fix(*p, 0.02 * k, 0.0, 0.0);  // 12 s at 50 Hz
  EXPECT_GE(queued(*p), 500u);
  EXPECT_LE(queued(*p), 502u);
  imu(*p, 3.0, 0.0);
  EXPECT_EQ(tick(*p, 1, 3.0, 0.0).size(), 1u);  // a state 9 s behind the newest fix anchors
}

TEST_F(GpsFactorTest, ANewSessionWithoutAnAnchorWithdrawsTheOldUtmToMap)
{
  // The previous session's utm->map is latched on the transient-local topic. A new session without an anchor replaces it
  // by the "no utm->map" marker (empty child frame, NaN).
  auto p = make();
  imu(*p, 10.0, 0.0);
  fix(*p, 10.0, 0.0, 0.0);
  ASSERT_EQ(tick(*p, 1, 10.0, 0.0).size(), 1u);
  p->deactivate();
  p->activate();

  const auto got = latchedUtmToMap();
  ASSERT_TRUE(got.has_value());
  EXPECT_TRUE(got->child_frame_id.empty());
  EXPECT_TRUE(std::isnan(got->transform.translation.x));
}

TEST_F(GpsFactorTest, AFreshPluginWithoutAnAnchorWithdrawsTheOldUtmToMap)
{
  // A re-created plugin does not know what an earlier instance published, so its first session without an anchor sends
  // the marker too.
  auto p = make();
  const auto got = latchedUtmToMap();
  ASSERT_TRUE(got.has_value()) << "no marker from a fresh plugin";
  EXPECT_TRUE(got->child_frame_id.empty());
  EXPECT_TRUE(std::isnan(got->transform.translation.x));
}

}  // namespace eidos
