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

// GpsIcpRelocalization: buffers, acceptance, submap cache and handover.

#include <gtest/gtest.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <cmath>
#include <optional>
#include <string>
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

TEST_F(GpsFactorTest, GpsIcpMapsAFixThroughTheAnchorLikeTheFactor)
{
  // GPS-ICP must map a fix and an IMU heading through the stored anchor exactly as GpsFactor does, for both formats.
  for (const std::string frame : {"enu", "utm"}) {
    map_manager_.removeGlobal("gps_factor/utm_to_map");
    map_manager_.removeGlobal("gps_factor/enu_to_map");
    map_manager_.removeGlobal("gps_factor/enu_origin");
    auto p = make({{"gps.anchor_frame", frame}});
    // Local heading 30 deg at a state whose map heading is 10 deg: anchor yaw 20 deg.
    const double local_heading = 30.0 * M_PI / 180.0;
    const double map_heading = 10.0 * M_PI / 180.0;
    imu(*p, 10.0, local_heading);
    fix(*p, 10.0, 0.0, 0.0);
    FactorPlugin & base = *p;
    const gtsam::Pose3 state(gtsam::Rot3::Yaw(map_heading), gtsam::Point3(5.0, -3.0, 0.0));
    base.latchFactor(LatchContext{X(1), 10.0, state, "liso_factor"});
    gtsam::Values values;
    values.insert(X(1), state);
    base.onOptimizationComplete(values, false);
    ASSERT_TRUE(anchored(*p));
    ASSERT_EQ(hasGlobal5("gps_factor/enu_to_map"), frame == "enu");

    // A fix 800 m away: GpsFactor's factor target and GPS-ICP's map position agree.
    const auto far = fixMsg(20.0, 600.0, -530.0);
    feed(*p, far);
    base.latchFactor(LatchContext{X(2), 20.0, gtsam::Pose3(), "liso_factor"});
    values.insert(X(2), gtsam::Pose3());
    base.onOptimizationComplete(values, false);
    std::optional<gtsam::Point3> target;
    for (const auto & f : base.produceFactor(0, 20.1).factors) {
      auto g = boost::dynamic_pointer_cast<gtsam::GPSFactor>(f);
      if (g && g->keys()[0] == X(2)) target = g->measurementIn();
    }
    ASSERT_TRUE(target.has_value());

    GpsIcpRelocalization icp;
    icp.initialize("gps_icp", node_, buffer_.get(), group_, &map_manager_);
    const auto in_map = GpsIcpRelocalizationTest::fixInMap(icp, *far);
    ASSERT_TRUE(in_map.has_value());
    EXPECT_EQ(in_map->convention, frame == "enu" ? kGpsAnchorEnu : kGpsAnchorUtmGrid);
    EXPECT_LT((in_map->position.head<2>() - target->head<2>()).norm(), 1e-6) << frame;
    // The IMU's true heading at the anchoring fix gives the state's map heading back.
    const auto at_anchor = GpsIcpRelocalizationTest::fixInMap(icp, *fixMsg(10.0, 0.0, 0.0));
    ASSERT_TRUE(at_anchor.has_value());
    const double true_heading = frame == "enu" ? local_heading : local_heading - utmGridConvergence(kLat0, kLon0, 17);
    EXPECT_NEAR(wrapAngle(true_heading + at_anchor->heading_offset), map_heading, 1e-9) << frame;
    icp.onCleanup();
    p->deactivate();
    p->onCleanup();
  }
}

// ---- GpsIcpRelocalization ----

TEST_F(GpsIcpRelocalizationTest, BuffersAreReleasedWhenRelocalizationEnds)
{
  auto node = makeNode();
  GpsIcpRelocalization p;
  p.initialize("gps_icp", node, buffer_.get(), group_, &map_manager_);
  scan(p, 1.0);
  EXPECT_FALSE(hasScan(p));  // inactive
  p.activate();
  scan(p, 1.0);
  fix(p, 1.0);
  EXPECT_TRUE(hasScan(p));
  EXPECT_EQ(queued(p), 1u);

  RelocalizationPlugin & base = p;
  base.onRelocalizationEnd();
  EXPECT_FALSE(hasScan(p));
  scan(p, 2.0);
  fix(p, 2.0);
  EXPECT_FALSE(hasScan(p));  // tracking: no per-scan work
  EXPECT_EQ(queued(p), 2u);  // but fixes are kept for canRelocalize()

  base.onRelocalizationBegin(std::nullopt);
  scan(p, 3.0);
  EXPECT_TRUE(hasScan(p));
  p.deactivate();
  p.onCleanup();
}

// An accepted result is handed over only if it is fresh or the vehicle has not moved since its scan; otherwise the next
// attempt runs from its yaw alone instead of sweeping again.
TEST_F(GpsIcpRelocalizationTest, AnOldResultIsHandedOverOnlyIfTheVehicleHasNotMoved)
{
  loadScene();
  // The attempts take a fraction of a second here; a scan stamped 3 s ago stands for a slow sweep (the
  // timestamp argument, which max_scan_age uses, is the time the attempt starts).
  const double slow = 3.0;
  // A fix of the end of the attempt, ahead of the clock when it starts: recent however slow this machine is
  const double at_end = slow + 1.0;
  {
    auto p = sweeping();  // parked: the newest fix is where the one at the scan was
    const double t = node_->now().seconds() - slow;
    sceneScan(*p, t, 0.0);
    fixAt(*p, t, 0.2, 0.1);
    fixAt(*p, t + at_end, 0.3, 0.0);
    const auto r = p->tryRelocalize(t);
    ASSERT_TRUE(r.has_value());
    EXPECT_LT(r->pose.translation().norm(), 0.1);
    EXPECT_GE(yawSeeds(*p), 8u);
    // It was still there at that fix: tracking bridges the motion from then, not over the whole sweep
    EXPECT_EQ(*r->stamp, rclcpp::Time(stampAt(t + at_end)).seconds());
    p->onCleanup();
  }
  {
    auto p = sweeping();  // one more fix 20 ms after the scan's, then GPS stops: it says nothing about now
    const double t = node_->now().seconds() - slow;
    sceneScan(*p, t, 0.0);
    fixAt(*p, t, 0.2, 0.1);
    fixAt(*p, t + 0.02, 0.4, 0.1);
    EXPECT_FALSE(p->tryRelocalize(t).has_value());
    EXPECT_TRUE(hinted(*p));
    p->onCleanup();
  }
  {
    auto p = sweeping();  // driving at 5 m/s
    const double t = node_->now().seconds() - slow;
    sceneScan(*p, t, 0.0);
    fixAt(*p, t, 0.2, 0.1);
    fixAt(*p, t + at_end, 14.5, 0.0);
    EXPECT_FALSE(p->tryRelocalize(t).has_value());
    EXPECT_TRUE(hinted(*p));
    // The same scan again would only be older; the yaw is kept for the next one
    EXPECT_FALSE(p->tryRelocalize(t).has_value());
    EXPECT_GE(yawSeeds(*p), 8u) << "matched the same scan again";
    EXPECT_TRUE(hinted(*p));
    // The next attempt, on the newest scan: one seed (plus the spread), and fresh enough
    const double now = node_->now().seconds() + 1.0;  // ahead of the clock: fresh however slow this machine is
    sceneScan(*p, now, 15.0);
    fixAt(*p, now, 15.2, 0.1);
    const auto r = p->tryRelocalize(now);
    ASSERT_TRUE(r.has_value());
    EXPECT_NEAR(r->pose.translation().x(), 15.0, 0.1);
    EXPECT_EQ(*r->stamp, rclcpp::Time(stampAt(now)).seconds());
    EXPECT_LE(yawSeeds(*p), 3u);
    EXPECT_FALSE(hinted(*p));
    p->onCleanup();
  }
  {
    // Driving, and the last fix jumps back to the start: that one does not make it parked
    auto p = sweeping();
    const double t = node_->now().seconds() - slow;
    sceneScan(*p, t, 0.0);
    fixAt(*p, t, 0.2, 0.1);
    fixAt(*p, t + 2.0, 4.2, 0.1);
    fixAt(*p, t + at_end, 0.3, 0.0);
    EXPECT_FALSE(p->tryRelocalize(t).has_value());
    EXPECT_TRUE(hinted(*p));
    p->onCleanup();
  }
  {
    // Parked, with a 50 Hz receiver: all fixes since the scan's are still there at the end of the attempt
    auto p = sweeping();
    const double t = node_->now().seconds() - slow;
    sceneScan(*p, t, 0.0);
    fixAt(*p, t + 0.01, 0.2, 0.1);  // out of order: the fix of the scan is not the first one queued
    for (double dt = 0.0; dt <= at_end; dt += 0.02) fixAt(*p, t + dt, 0.2, 0.1);
    EXPECT_TRUE(p->tryRelocalize(t).has_value());
    p->onCleanup();
  }
  {
    auto p = sweeping();  // no fix newer than the one used: unknown, so not handed over
    const double t = node_->now().seconds() - slow;
    sceneScan(*p, t, 0.0);
    fixAt(*p, t, 0.2, 0.1);
    EXPECT_FALSE(p->tryRelocalize(t).has_value());
    EXPECT_TRUE(hinted(*p));
    // A hint does not outlive the relocalization
    RelocalizationPlugin & base = *p;
    base.onRelocalizationEnd();
    EXPECT_FALSE(hinted(*p));
    p->onCleanup();
  }
}

// GPS is biased by 12 m. If nothing nearer fits, a match only has to lie within gps_candidate_radius of GPS.
TEST_F(GpsIcpRelocalizationTest, ABiasedFixDoesNotRefuseTheRightPose)
{
  loadScene();
  for (const double radius : {30.0, 10.0}) {
    // The correspondence distance brings GICP to the right pose from 12 m off on this small scene
    auto p = sweeping({{"gps_icp.gps_candidate_radius", radius}, {"gps_icp.max_correspondence_distance", 20.0}});
    addStaticTf("imu_link", 0.0, 0.0, 0.0);
    const double now = node_->now().seconds() + 1.0;  // ahead of the clock: fresh however slow this machine is
    sceneScan(*p, now, -3.0);
    fixAt(*p, now, 9.0, 0.0);  // the keyframe at the origin is a candidate with either radius
    imuAt(*p, now, 0.0);
    const auto r = p->tryRelocalize(now);
    ASSERT_EQ(r.has_value(), radius > 12.0) << radius;
    if (r) {
      EXPECT_NEAR(r->pose.translation().x(), -3.0, 0.1);
    }
    p->onCleanup();
  }
}

// The second step (gps_candidate_radius) only adds acceptances: what passes near GPS is judged among the seeds near GPS.
TEST(GpsIcpJudge, TheWiderGpsToleranceOnlyAddsAcceptances)
{
  auto seed = [](double x, double score, bool fits = true) {
    return GpsIcpSeed{gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 0.0, 0.0)), score, std::abs(x), fits};
  };
  auto judge = [](const std::vector<GpsIcpSeed> & seeds) { return judgeGpsIcpSeeds(seeds, 10.0, 30.0, 1.5); };

  // A seed that slid out of the candidate radius and scores a little better does not hide the one near GPS
  auto v = judge({seed(1.0, 0.20), seed(31.0, 0.19)});
  EXPECT_TRUE(v.accepted);
  EXPECT_EQ(v.seed, 0u);
  // A similar score 15 m off does not make the one near GPS ambiguous
  v = judge({seed(1.0, 0.20), seed(15.0, 0.25)});
  EXPECT_TRUE(v.accepted);
  EXPECT_EQ(v.seed, 0u);
  EXPECT_EQ(v.gps_tolerance, 10.0);
  // Refused near GPS (ambiguous, or a clearly better fit elsewhere): the wider step does not overrule it
  EXPECT_FALSE(judge({seed(1.0, 0.20), seed(8.0, 0.25)}).accepted);
  EXPECT_FALSE(judge({seed(1.0, 0.40), seed(15.0, 0.18)}).accepted);

  // GPS 12 m off: nothing near it fits
  v = judge({seed(2.0, 3.0, false), seed(12.0, 0.20)});
  EXPECT_TRUE(v.accepted);
  EXPECT_EQ(v.seed, 1u);
  EXPECT_EQ(v.gps_tolerance, 30.0);
  // There every converged seed competes, and the radius is the limit
  EXPECT_FALSE(judge({seed(12.0, 0.20), seed(31.0, 0.25)}).accepted);
  EXPECT_FALSE(judge({seed(31.0, 0.20)}).accepted);
  EXPECT_FALSE(judge({seed(2.0, 3.0, false), seed(12.0, 2.5, false)}).accepted);
}

// Two keyframes about equally far from the fix swap places with its noise. That must not rebuild the same submap.
TEST_F(GpsIcpRelocalizationTest, TheSubmapIsReusedWhenTheFixJittersBetweenKeyframes)
{
  loadScene({{-5.0, 0.0}, {5.0, 0.0}});
  auto p = sweeping();
  small_gicp::PointCloud::Ptr first;  // held, so that a rebuilt one cannot get its address
  for (const double east : {-0.1, 0.1}) {
    const double now = node_->now().seconds() + 1.0;  // ahead of the clock: fresh however slow this machine is
    sceneScan(*p, now, 0.0);
    fixAt(*p, now, east, 0.0);
    EXPECT_TRUE(p->tryRelocalize(now).has_value());
    ASSERT_NE(submap(*p), nullptr);
    if (first) {
      EXPECT_EQ(submap(*p), first) << "the submap of the same two keyframes was built again";
    }
    first = submap(*p);
  }
  p->onCleanup();
}

// Two levels 3.2 m apart. The fix is at the antenna's height (1.76 m up), nearer to the upper level's keyframe than to
// the lower one's where the vehicle is.
TEST_F(GpsIcpRelocalizationTest, TheLevelIsChosenAtBaseLinkHeightNotTheAntennas)
{
  const double antenna = 1.76, level = 3.2;
  loadScene({{0.0, 0.0}, {0.0, level}}, antenna);
  for (const double z : {0.0, level}) {
    auto p = sweeping();
    const double now = node_->now().seconds() + 1.0;  // ahead of the clock: fresh however slow this machine is
    sceneScan(*p, now, 0.0);
    fixAt(*p, now, 0.2, 0.1, sensor_msgs::msg::NavSatStatus::STATUS_FIX, kMapAltitude + z + antenna);
    const auto r = p->tryRelocalize(now);
    ASSERT_TRUE(r.has_value()) << z;
    EXPECT_NEAR(r->pose.translation().z(), z, 0.2);
    p->onCleanup();
  }
}

// The attempt pairs the scan with the usable fix nearest to it, also if an unusable one is nearer.
TEST_F(GpsIcpRelocalizationTest, AnUnusableFixDoesNotHideAUsableNeighbour)
{
  const int has_fix = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
  loadScene();
  auto p = sweeping();
  const double now = node_->now().seconds() + 1.0;  // ahead of the clock: fresh however slow this machine is
  sceneScan(*p, now, 0.0);
  fixAt(*p, now, 0.2, 0.1, has_fix, 0.0, 400.0);  // 3 sigma 60 m
  EXPECT_FALSE(p->tryRelocalize(now).has_value());
  fixAt(*p, now + 0.1, 0.2, 0.1);
  EXPECT_TRUE(p->tryRelocalize(now).has_value());
  p->onCleanup();
}

// Also while tracking, the plugin knows whether a fix it could relocalize with is coming in.
TEST_F(GpsIcpRelocalizationTest, CanRelocalizeNeedsARecentUsableFix)
{
  loadScene();
  auto p = sweeping();
  RelocalizationPlugin & base = *p;
  base.onRelocalizationEnd();  // tracking
  const double now = node_->now().seconds();
  EXPECT_FALSE(base.canRelocalize());
  fixAt(*p, now - 10.0, 0.0, 0.0);
  EXPECT_FALSE(base.canRelocalize());
  fixAt(*p, now - 1.0, 0.0, 0.0);
  EXPECT_FALSE(base.canRelocalize()) << "no scan arriving from now on is within max_fix_scan_dt of it";
  fixAt(*p, now, 0.0, 0.0, sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX);
  EXPECT_FALSE(base.canRelocalize());
  fixAt(*p, now, 0.0, 0.0);
  fixAt(*p, now + 0.1, 0.0, 0.0, sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX);
  EXPECT_TRUE(base.canRelocalize());
  map_manager_.removeGlobal("gps_factor/utm_to_map");
  EXPECT_FALSE(base.canRelocalize()) << "the map has no anchor";
  p->deactivate();
  p->activate();
  EXPECT_EQ(queued(*p), 0u);
  p->onCleanup();
}

// Time goes back (bag loop, sim clock reset) and GPS does not come back. The fixes of the old time pair with no scan to
// come.
TEST_F(GpsIcpRelocalizationTest, FixesFromBeforeAClockJumpDoNotCount)
{
  loadScene();
  auto p = sweeping();
  RelocalizationPlugin & base = *p;
  base.onRelocalizationEnd();  // tracking
  const double now = node_->now().seconds();
  fixAt(*p, now + 193.0, 0.0, 0.0);
  EXPECT_FALSE(base.canRelocalize()) << "a fix 193 s ahead of the clock";
  fixAt(*p, now, 0.0, 0.0, sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX);
  EXPECT_EQ(queued(*p), 1u) << "the fixes of the old time are still queued";
  EXPECT_FALSE(base.canRelocalize());
  fixAt(*p, now, 0.0, 0.0);
  EXPECT_TRUE(base.canRelocalize());
  p->onCleanup();
}

// The attempt reads the IMU after seconds of submap building; the heading must be the one at the scan, not the newest.
TEST_F(GpsIcpRelocalizationTest, TheImuHeadingIsTheOneAtTheScan)
{
  loadScene();
  auto p = sweeping();
  addStaticTf("imu_link", 0.0, 0.0, 0.0);
  const double turn = 60.0 * M_PI / 180.0;
  const double t = node_->now().seconds() - 3.0;
  sceneScan(*p, t, 0.0);
  fixAt(*p, t, 0.2, 0.1);
  imuAt(*p, t - 0.01, 0.0);
  imuAt(*p, t + 0.2, 0.1);
  imuAt(*p, t + 2.5, turn);  // arrived while the submap was built
  fixAt(*p, t + 4.0, 14.5, 0.0);
  EXPECT_FALSE(p->tryRelocalize(t).has_value());  // too old, and the vehicle moved on
  EXPECT_LE(yawSeeds(*p), 3u) << "no heading seed: it swept";
  ASSERT_TRUE(hinted(*p));

  // The next attempt runs from the yaw found, turned by what the IMU turned between the two scans
  const double now = node_->now().seconds() + 1.0;
  sceneScan(*p, now, 15.0, turn);
  fixAt(*p, now, 15.2, 0.1);
  imuAt(*p, now, turn);
  const auto r = p->tryRelocalize(now);
  ASSERT_TRUE(r.has_value());
  EXPECT_NEAR(r->pose.rotation().yaw(), turn, 0.02);
  EXPECT_LE(yawSeeds(*p), 3u);
  p->onCleanup();
}

}  // namespace eidos
