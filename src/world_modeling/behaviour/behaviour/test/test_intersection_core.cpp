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
#include <string>
#include <vector>

#include "behaviour/intersection/intersection_core.hpp"

namespace behaviour::intersection
{
namespace
{
using Decision = behaviour_msgs::msg::IntersectionDecision;

geometry_msgs::msg::Point point(double x, double y = 0)
{
  geometry_msgs::msg::Point p;
  p.x = x;
  p.y = y;
  return p;
}

builtin_interfaces::msg::Time source(Time now)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(now / 1000000000);
  stamp.nanosec = static_cast<uint32_t>(now % 1000000000);
  return stamp;
}

lanelet_msgs::msg::Lanelet lane(int64_t id, double begin, double end, int64_t next, bool intersection = false)
{
  lanelet_msgs::msg::Lanelet result;
  result.id = id;
  result.centerline = {point(begin), point(end)};
  result.left_lane_id = result.right_lane_id = -1;
  if (next) result.successor_ids = {next};
  result.is_intersection = intersection;
  return result;
}

lanelet_msgs::msg::LaneletWay line(int64_t id, double x, double y = 0)
{
  lanelet_msgs::msg::LaneletWay result;
  result.way.id = id;
  result.way.points = {point(x, y - 2), point(x, y + 2)};
  result.lanelet_ids = {102};
  return result;
}

Config config()
{
  Config c;
  c.front_offset_m = 2;
  c.vehicle_length_m = 4;
  return c;
}

class Intersection : public testing::Test
{
protected:
  IntersectionCore core{config()};
  std::vector<lanelet_msgs::msg::Lanelet> route{
    lane(101, 0, 20, 102), lane(102, 20, 40, 103), lane(103, 40, 50, 104, true), lane(104, 50, 80, 0)};
  geometry_msgs::msg::PoseStamped ego;
  nav_msgs::msg::Odometry motion;
  world_model_msgs::msg::WorldObjectArray objects;
  Time now{1000000000};
  uint64_t revision{1}, epoch{1};
  bool held{true}, verified{true}, enabled{true};

  Intersection()
  {
    ego.header.frame_id = "map";
    ego.pose.orientation.w = 1;
    ego.pose.position.x = 10;
    motion.header.frame_id = "odom";
    lanelet_msgs::msg::RegulatoryElement control;
    control.id = 214;
    control.subtype = "stop_sign";
    control.ref_lines = {line(601, 38, 10), line(602, 38)};
    lanelet_msgs::msg::Way head;
    head.id = 402;
    head.points = {point(40, 3), point(40, 4)};
    control.refers = {head};
    route[1].regulatory_elements = {control};
    route[2].conflicting_lanelet_ids = {201};
  }

  Result tick(double x = -1, bool fresh_feed = true, bool fresh_motion = true)
  {
    now += 100000000;
    if (x >= 0) ego.pose.position.x = x;
    ego.header.stamp = source(now);
    if (fresh_motion) motion.header.stamp = source(now);
    if (fresh_feed) objects.header.stamp = source(now);
    Observation input;
    input.now = now;
    input.epoch = epoch;
    input.route_revision = revision;
    input.enabled = enabled;
    input.route_verified = verified;
    input.route = &route;
    input.ego = &ego;
    input.motion = &motion;
    input.held = held;
    input.hold_stamp = now;
    input.objects = &objects;
    return core.update(input);
  }

  Result go(double target)
  {
    Result result;
    motion.twist.twist.linear.x = 2;
    while (ego.pose.position.x < target - 0.01) {
      refresh();
      result = tick(std::min(target, ego.pose.position.x + 0.2));
    }
    motion.twist.twist.linear.x = 0;
    return result;
  }

  void signal(const std::string & colour = "red")
  {
    route[1].regulatory_elements[0].subtype = "traffic_light";
    world_model_msgs::msg::WorldObject object;
    object.detection.id = "ego-head";
    object.detection.header.frame_id = "map";
    object.detection.header.stamp = source(now);
    object.detection.results.resize(2);
    object.detection.results[0].hypothesis.class_id = "traffic_light";
    object.detection.results[1].hypothesis.class_id = colour;
    object.detection.results[1].hypothesis.score = 1;
    object.matched_way_id = 402;
    object.regulatory_element.id = 214;
    auto & association = object.signal_association;
    association.status = association.MATCHED;
    association.way_id = 402;
    association.regulatory_id = 214;
    association.source_header = object.detection.header;
    association.source_to_map.header.frame_id = "map";
    association.source_to_map.child_frame_id = "map";
    association.source_to_map.header.stamp = source(now);
    objects.objects = {object};
  }

  void refresh()
  {
    for (auto & object : objects.objects) {
      object.detection.header.stamp = source(now + 100000000);
      object.map_pose.header.stamp = object.detection.header.stamp;
      object.signal_association.source_header = object.detection.header;
      object.signal_association.source_to_map.header.stamp = object.detection.header.stamp;
    }
  }

  world_model_msgs::msg::WorldObject actor(
    const std::string & id, const std::string & type, int64_t lane_id, double x, double y)
  {
    world_model_msgs::msg::WorldObject object;
    object.detection.id = id;
    object.detection.header.frame_id = "map";
    object.detection.header.stamp = source(now);
    object.detection.results.resize(1);
    object.detection.results[0].hypothesis.class_id = type;
    object.map_pose_valid = true;
    object.map_pose.header = object.detection.header;
    object.map_pose.pose.position = point(x, y);
    object.lanelet_ahead.current_lanelet_id = lane_id;
    return object;
  }
};

TEST_F(Intersection, FutureSharedStopKeepsTheCorrectApproachAndLine)
{
  const auto result = tick();
  EXPECT_EQ(result.decision.approach_lanelet_id, 102);
  EXPECT_EQ(result.decision.stop_line_id, 602);
  EXPECT_EQ(result.decision.movement_lanelet_id, 103);
  EXPECT_DOUBLE_EQ(result.decision.signed_distance_m, 26);
  EXPECT_TRUE(result.constraint.active);
  EXPECT_FALSE(result.hard_hold);
}

TEST_F(Intersection, MissingAmbiguousAndDisconnectedMapGeometryHoldExplicitly)
{
  route[1].regulatory_elements[0].ref_lines.clear();
  EXPECT_EQ(tick().decision.reason, Decision::STOP_LINE_MISSING);
  EXPECT_TRUE(tick().hard_hold);
  ++revision;
  route[1].regulatory_elements[0].ref_lines = {line(602, 38), line(603, 39)};
  EXPECT_EQ(tick().decision.reason, Decision::STOP_LINE_AMBIGUOUS);
  ++revision;
  route[0].successor_ids.clear();
  EXPECT_EQ(tick().decision.reason, Decision::ROUTE_UNVERIFIED);
}

TEST_F(Intersection, RedForEgoIgnoresCrossTrafficGreen)
{
  signal("red");
  auto cross = objects.objects[0];
  cross.detection.id = "cross-head";
  cross.matched_way_id = cross.signal_association.way_id = 401;
  cross.regulatory_element.id = cross.signal_association.regulatory_id = 215;
  cross.detection.results[1].hypothesis.class_id = "green";
  objects.objects.push_back(cross);
  const auto result = tick();
  EXPECT_EQ(result.decision.reason, Decision::SIGNAL_RED);
  EXPECT_TRUE(result.constraint.active);
  EXPECT_EQ(result.decision.detection_ids, std::vector<std::string>{"ego-head"});
}

TEST_F(Intersection, MissingUnknownConflictingAndOldSignalPreserveOneTarget)
{
  signal();
  EXPECT_TRUE(tick().constraint.active);
  objects.objects.clear();
  EXPECT_EQ(tick().decision.reason, Decision::SIGNAL_MISSING);
  signal("unknown");
  EXPECT_EQ(tick().decision.reason, Decision::SIGNAL_COLOUR_MISSING);
  signal("green");
  auto red = objects.objects[0];
  red.detection.id = "contradiction";
  red.detection.results[1].hypothesis.class_id = "red";
  objects.objects.push_back(red);
  EXPECT_EQ(tick().decision.reason, Decision::SIGNAL_CONFLICT);
  signal("green");
  for (int i = 0; i < 7; ++i) tick();
  const auto stale = tick();
  EXPECT_EQ(stale.decision.reason, Decision::SIGNAL_STALE);
  EXPECT_EQ(stale.decision.stop_line_id, 602);
  EXPECT_TRUE(stale.constraint.active);
}

TEST_F(Intersection, FreshGreenStillRequiresFreshObservedOccupancy)
{
  signal("green");
  objects.header.stamp = source(0);
  EXPECT_EQ(tick(-1, false).decision.reason, Decision::OCCUPANCY_MISSING);
  refresh();
  EXPECT_FALSE(tick().constraint.active);
  now += 600000000;
  refresh();
  EXPECT_EQ(tick(-1, false).decision.reason, Decision::OCCUPANCY_STALE);
}

TEST_F(Intersection, SignalLossAfterPermittedEntryCannotPlaceATargetBehindTheCar)
{
  signal("green");
  tick();
  go(35);
  refresh();
  EXPECT_FALSE(tick().constraint.active);
  go(37);  // Front has crossed the line with a fresh prior permission.
  objects.objects.clear();
  const auto entered = tick();
  EXPECT_EQ(entered.decision.reason, Decision::ENTERED);
  EXPECT_TRUE(entered.decision.entered);
  EXPECT_FALSE(entered.constraint.active);
  EXPECT_FALSE(entered.hard_hold);
  go(55);
  const auto exited = tick();
  EXPECT_EQ(exited.decision.reason, Decision::NO_CONTROL);
  EXPECT_EQ(exited.decision.stop_line_id, 0);
}

TEST_F(Intersection, SignalLossBeforeEntryRestoresTheSameMappedTarget)
{
  signal("green");
  tick();
  go(33);
  objects.objects.clear();
  const auto missing = tick();
  EXPECT_EQ(missing.decision.reason, Decision::SIGNAL_MISSING);
  EXPECT_TRUE(missing.constraint.active);
  EXPECT_EQ(missing.constraint.stop_line_id, 602);
}

TEST_F(Intersection, PoseJitterDoesNotClearOrReplaceAnActiveStop)
{
  tick();
  go(35.5);
  for (int i = 0; i < 15; ++i) {
    ego.pose.position.y = i % 2 ? 0.15 : -0.15;
    const auto result = tick();
    EXPECT_EQ(result.decision.stop_line_id, 602);
    EXPECT_EQ(result.decision.approach_lanelet_id, 102);
  }
  const auto complete = tick();
  EXPECT_EQ(complete.decision.reason, Decision::STOP_COMPLETE);
  EXPECT_FALSE(complete.constraint.active);
  ego.pose.position.y = 0.2;
  EXPECT_EQ(tick().decision.reason, Decision::STOP_COMPLETE);
}

TEST_F(Intersection, RepeatedOrStaleMotionCannotEarnStopDwell)
{
  ego.pose.position.x = 35.5;
  tick();
  for (int i = 0; i < 20; ++i) EXPECT_EQ(tick(-1, true, false).decision.reason, Decision::STOP_DWELL);
  EXPECT_TRUE(tick(-1, true, false).constraint.active);
  for (int i = 0; i < 12; ++i) tick();
  EXPECT_EQ(tick().decision.reason, Decision::STOP_COMPLETE);
}

TEST_F(Intersection, MotionExcursionAndMissingAppliedHoldResetDwell)
{
  ego.pose.position.x = 35.5;
  for (int i = 0; i < 8; ++i) tick();
  motion.twist.twist.linear.x = 0.2;
  EXPECT_EQ(tick().decision.reason, Decision::STOP_DWELL);
  motion.twist.twist.linear.x = 0;
  for (int i = 0; i < 8; ++i) tick();
  held = false;
  EXPECT_EQ(tick().decision.reason, Decision::STOP_DWELL);
  held = true;
  for (int i = 0; i < 8; ++i) tick();
  EXPECT_TRUE(tick().constraint.active);
  for (int i = 0; i < 5; ++i) tick();
  EXPECT_EQ(tick().decision.reason, Decision::STOP_COMPLETE);
}

TEST_F(Intersection, PriorityTrafficAndPedestriansRemainVisibleBlockers)
{
  ego.pose.position.x = 35.5;
  objects.objects = {actor("priority", "vehicle", 201, 45, 6)};
  for (int i = 0; i < 14; ++i) {
    refresh();
    tick();
  }
  refresh();
  auto result = tick();
  EXPECT_EQ(result.decision.reason, Decision::RIGHT_OF_WAY);
  EXPECT_EQ(result.decision.blocker_ids, std::vector<std::string>{"priority"});
  objects.objects = {actor("pedestrian", "person", 301, 44, 1)};
  refresh();
  result = tick();
  EXPECT_EQ(result.decision.reason, Decision::PEDESTRIAN);
  EXPECT_TRUE(result.constraint.active);
  objects.objects.clear();
  EXPECT_EQ(tick().decision.reason, Decision::STOP_COMPLETE);
}

TEST_F(Intersection, YieldRequiresMappedPriorityAndFreshGapEvidence)
{
  route[1].regulatory_elements[0].subtype = "yield";
  objects.objects = {actor("cross-car", "car", 201, 45, 6)};
  EXPECT_EQ(tick().decision.reason, Decision::RIGHT_OF_WAY);
  objects.objects.clear();
  EXPECT_EQ(tick().decision.reason, Decision::YIELD);
  ++revision;
  route[2].conflicting_lanelet_ids.clear();
  EXPECT_EQ(tick().decision.reason, Decision::RIGHT_OF_WAY_MISSING);
}

TEST_F(Intersection, StopAndEpochResetInvalidatePermissionAndOldContext)
{
  signal("green");
  tick();
  go(35);
  ++epoch;
  enabled = false;
  const auto stopped = tick();
  EXPECT_FALSE(stopped.constraint.active);
  EXPECT_EQ(stopped.decision.reason, Decision::MISSION_HOLD);
  enabled = true;
  signal("red");
  const auto restarted = tick();
  EXPECT_EQ(restarted.decision.reason, Decision::SIGNAL_RED);
  EXPECT_TRUE(restarted.constraint.active);
}

TEST_F(Intersection, VerifiedSameControlHandoffRetainsEarnedStop)
{
  ego.pose.position.x = 35.5;
  for (int i = 0; i < 14; ++i) tick();
  EXPECT_EQ(tick().decision.reason, Decision::STOP_COMPLETE);
  ++revision;
  EXPECT_EQ(tick().decision.reason, Decision::STOP_COMPLETE);
}

TEST_F(Intersection, PoseJumpOrLostRouteCannotBeUsedAsPassageEvidence)
{
  tick();
  EXPECT_EQ(tick(65).decision.reason, Decision::PROJECTION_INVALID);
  ego.pose.position.x = 10;
  verified = false;
  EXPECT_EQ(tick().decision.reason, Decision::ROUTE_UNVERIFIED);
  EXPECT_TRUE(tick().hard_hold);
}

TEST_F(Intersection, RealLoopProgressRearmsTheSameMappedStopAsANewOccurrence)
{
  route[3].successor_ids = {105};
  auto top = lane(105, 0, 1, 106);
  top.centerline = {point(80, 0), point(80, 20), point(0, 20)};
  auto down = lane(106, 0, 1, 101);
  down.centerline = {point(0, 20), point(0, 0)};
  const auto first_route = route;
  route.push_back(top);
  route.push_back(down);
  route.insert(route.end(), first_route.begin(), first_route.end());
  ego.pose.position.x = 35.5;
  const auto first = tick();
  for (int i = 0; i < 14; ++i) tick();
  EXPECT_EQ(tick().decision.reason, Decision::STOP_COMPLETE);
  go(80);
  auto walk = [&](double x, double y, double yaw) {
    ego.pose.position.x = x;
    ego.pose.position.y = y;
    ego.pose.orientation.z = std::sin(yaw / 2);
    ego.pose.orientation.w = std::cos(yaw / 2);
    motion.twist.twist.linear.x = 20;
    const auto result = tick();
    EXPECT_FALSE(result.hard_hold) << result.decision.explanation;
    return result;
  };
  constexpr double pi = 3.14159265358979323846;
  for (int y = 2; y <= 20; y += 2) walk(80, y, pi / 2);
  for (int x = 78; x >= 0; x -= 2) walk(x, 20, pi);
  for (int y = 18; y >= 0; y -= 2) walk(0, y, -pi / 2);
  Result second;
  for (int x = 2; x <= 10; x += 2) second = walk(x, 0, 0);
  EXPECT_EQ(second.decision.stop_line_id, 602);
  EXPECT_EQ(second.decision.reason, Decision::STOP_DWELL);
  EXPECT_TRUE(second.constraint.active);
  EXPECT_GT(second.decision.signed_distance_m, 20);
  EXPECT_NE(second.constraint.context_id, first.constraint.context_id);
}

TEST_F(Intersection, LongitudinalProjectionAloneCannotProveCrossingADifferentLaneLine)
{
  ego.pose.position.x = 35;
  ego.pose.position.y = 2.5;
  signal("green");
  tick();
  refresh();
  const auto result = go(37);
  EXPECT_EQ(result.decision.reason, Decision::CONTROL_OVERRUN);
  EXPECT_FALSE(result.decision.entered);
  EXPECT_TRUE(result.hard_hold);
}

TEST_F(Intersection, AnotherDeckAndUnmeasuredCreepCannotEarnFreshStandstill)
{
  ego.pose.position.z = 5;
  EXPECT_EQ(tick().decision.reason, Decision::PROJECTION_INVALID);
  ego.pose.position.z = 0;
  ego.pose.position.x = 34.5;
  for (int i = 0; i < 18; ++i) {
    const auto result = tick(34.5 + i * 0.08);
    EXPECT_EQ(result.decision.reason, Decision::STOP_DWELL);
  }
}

TEST_F(Intersection, FrontBoundaryKeepsThePlannerBaseLaneUntilTheBodyClears)
{
  const auto initial = tick(19);
  ASSERT_EQ(initial.decision.approach_lanelet_id, 102);
  EXPECT_EQ(initial.route_lanelet_ids.front(), 101);
  const auto passed_body = go(25);
  ASSERT_FALSE(passed_body.route_lanelet_ids.empty());
  EXPECT_EQ(passed_body.route_lanelet_ids.front(), 102);
  EXPECT_EQ(passed_body.decision.stop_line_id, 602);
}

}  // namespace
}  // namespace behaviour::intersection
