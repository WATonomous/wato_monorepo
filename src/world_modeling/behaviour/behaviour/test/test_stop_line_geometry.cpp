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

#include <behaviortree_cpp/bt_factory.h>
#include <gtest/gtest.h>

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "behaviour/nodes/intersection/actions/get_stop_line_pose_action.hpp"
#include "lanelet_msgs/stop_line_geometry.hpp"

namespace
{
using lanelet_msgs::geometry::StopLineStatus;

geometry_msgs::msg::Point point(double x, double y, double z = 0)
{
  geometry_msgs::msg::Point result;
  result.x = x;
  result.y = y;
  result.z = z;
  return result;
}

lanelet_msgs::msg::LaneletWay line(int64_t id, double x, double y = 0)
{
  lanelet_msgs::msg::LaneletWay result;
  result.way.id = id;
  result.way.points = {point(x, y - 2), point(x, y + 2)};
  return result;
}

TEST(StopLineGeometry, FutureApproachUsesItsGeometryAndRejectsForeignSharedLine)
{
  lanelet_msgs::msg::RegulatoryElement reg;
  reg.ref_lines = {line(601, 38, 10), line(602, 38)};
  // Reproduce old enrichment's incorrect labels: geometry remains authoritative.
  for (auto & reference : reg.ref_lines) reference.lanelet_ids = {102};
  const auto result = lanelet_msgs::geometry::resolveStopLine({point(20, 0), point(40, 0)}, reg);
  ASSERT_EQ(result.status, StopLineStatus::Valid);
  ASSERT_TRUE(result.line);
  EXPECT_EQ(result.line->id, 602);
  EXPECT_DOUBLE_EQ(result.crossing.arc_m, 18);
  EXPECT_DOUBLE_EQ(result.crossing.point.x, 38);
  EXPECT_EQ(lanelet_msgs::geometry::resolveStopLine({point(0, 0), point(20, 0)}, reg).status, StopLineStatus::Missing);
}

TEST(StopLineGeometry, SeveralRelevantLinesAreExplicitlyAmbiguous)
{
  lanelet_msgs::msg::RegulatoryElement reg;
  reg.ref_lines = {line(602, 38), line(603, 39)};
  const auto result = lanelet_msgs::geometry::resolveStopLine({point(20, 0), point(40, 0)}, reg);
  EXPECT_EQ(result.status, StopLineStatus::Ambiguous);
  EXPECT_FALSE(result.line);
}

TEST(StopLineGeometry, ReferenceLineAtSharedCenterlineVertexIsUnique)
{
  lanelet_msgs::msg::RegulatoryElement reg;
  auto reference = line(602, 38);
  reference.way.points.insert(reference.way.points.begin() + 1, point(38, 0));
  reg.ref_lines = {reference};
  const auto result = lanelet_msgs::geometry::resolveStopLine({point(20, 0), point(38, 0), point(40, 0)}, reg);
  EXPECT_EQ(result.status, StopLineStatus::Valid);
  EXPECT_DOUBLE_EQ(result.crossing.arc_m, 18);
}

TEST(StopLineGeometry, DenseReferenceLineSamplingPreservesTheCrossing)
{
  lanelet_msgs::msg::RegulatoryElement reg;
  auto reference = line(602, 38);
  reference.way.points.clear();
  for (int i = 0; i <= 40; ++i) reference.way.points.push_back(point(38, -2 + i * 0.1));
  reg.ref_lines = {reference};
  const auto result = lanelet_msgs::geometry::resolveStopLine({point(20, 0), point(40, 0)}, reg);
  EXPECT_EQ(result.status, StopLineStatus::Valid);
  EXPECT_DOUBLE_EQ(result.crossing.arc_m, 18);
}

TEST(StopLineGeometry, LongitudinalDegenerateAndElevatedLinesAreNotStopTargets)
{
  lanelet_msgs::msg::RegulatoryElement reg;
  auto reference = line(602, 38);
  reference.way.points = {point(30, 0), point(39, 0)};
  reg.ref_lines = {reference};
  EXPECT_EQ(lanelet_msgs::geometry::resolveStopLine({point(20, 0), point(40, 0)}, reg).status, StopLineStatus::Missing);
  reference.way.points = {point(38, 0), point(38, 0)};
  reg.ref_lines = {reference};
  EXPECT_EQ(lanelet_msgs::geometry::resolveStopLine({point(20, 0), point(40, 0)}, reg).status, StopLineStatus::Missing);
  reference.way.points = {point(38, -2, 4), point(38, 2, 4)};
  reg.ref_lines = {reference};
  EXPECT_EQ(lanelet_msgs::geometry::resolveStopLine({point(20, 0), point(40, 0)}, reg).status, StopLineStatus::Missing);
}

TEST(StopLineGeometry, MissingOrInvalidGeometryCannotFallBackToLaneEnd)
{
  lanelet_msgs::msg::RegulatoryElement reg;
  EXPECT_EQ(lanelet_msgs::geometry::resolveStopLine({point(20, 0), point(40, 0)}, reg).status, StopLineStatus::Missing);
  reg.ref_lines = {line(602, 38)};
  EXPECT_EQ(lanelet_msgs::geometry::resolveStopLine({point(20, 0)}, reg).status, StopLineStatus::Missing);
  reg.ref_lines[0].way.points[0].x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(lanelet_msgs::geometry::resolveStopLine({point(20, 0), point(40, 0)}, reg).status, StopLineStatus::Missing);
}

TEST(StopLineGeometry, OneLineCrossingALoopingApproachTwiceIsAmbiguous)
{
  lanelet_msgs::msg::RegulatoryElement reg;
  auto reference = line(602, 38);
  reference.way.points = {point(38, -2), point(38, 12)};
  reg.ref_lines = {reference};
  EXPECT_EQ(
    lanelet_msgs::geometry::resolveStopLine({point(20, 0), point(40, 0), point(40, 10), point(20, 10)}, reg).status,
    StopLineStatus::Ambiguous);
}

TEST(StopLineLeaf, SelectedFutureApproachResolvesAndFailureRemovesOldPose)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<behaviour::GetStopLinePoseAction>("GetStopLinePose", rclcpp::get_logger("fixture"));
  auto board = BT::Blackboard::create();
  auto reg = std::make_shared<lanelet_msgs::msg::RegulatoryElement>();
  reg->ref_lines = {line(601, 38, 10), line(602, 38)};
  board->set("reg", reg);
  lanelet_msgs::msg::Lanelet upstream, approach;
  upstream.id = 101;
  upstream.centerline = {point(0, 0), point(20, 0)};
  approach.id = 102;
  approach.centerline = {point(20, 0), point(40, 0)};
  board->set("lanes", std::vector<lanelet_msgs::msg::Lanelet>{upstream, approach});
  auto tree = factory.createTreeFromText(
    R"(
    <root BTCPP_format="4"><BehaviorTree ID="test">
      <GetStopLinePose reg_elem="{reg}" approach_lanelet_id="102" search_lanelets="{lanes}"
        map_frame="map" pose="{pose}" error_message="{error}" />
    </BehaviorTree></root>)",
    board);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
  auto pose = board->get<geometry_msgs::msg::PoseStamped::SharedPtr>("pose");
  ASSERT_TRUE(pose);
  EXPECT_DOUBLE_EQ(pose->pose.position.x, 38);
  EXPECT_DOUBLE_EQ(pose->pose.position.y, 0);
  reg->ref_lines.clear();
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
  EXPECT_FALSE(board->get<geometry_msgs::msg::PoseStamped::SharedPtr>("pose"));
  EXPECT_EQ(board->get<std::string>("error"), "stop_line_missing_for_selected_approach");
}
}  // namespace
