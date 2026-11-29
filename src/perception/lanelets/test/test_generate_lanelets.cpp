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

#include <cstddef>
#include <vector>

#include "lanelets/generate_lanelets.hpp"

namespace wato::perception::lanelets
{
namespace
{

using semvecnet::postprocessing::Polyline;

constexpr int kDivider = 0;
constexpr int kBoundary = 2;
constexpr int kCenterline = 3;

// A straight line in the model frame (x right, y forward), `x_right` meters to the side.
Polyline straightLine(int label, float x_right, bool forward = true)
{
  Polyline line{};
  line.label = label;
  for (std::size_t i = 0; i < line.points.size(); ++i) {
    const auto y = static_cast<float>(forward ? i : line.points.size() - 1 - i);
    line.points[i] = {x_right, y};
  }
  return line;
}

// Ego at (100, 200) in the map, heading along +y.
const Matrix4 kEgoToMap{0, -1, 0, 100, 1, 0, 0, 200, 0, 0, 1, 0, 0, 0, 0, 1};

TEST(GenerateLanelets, UsesNearestEdgeOnEachSideInTheMapFrame)
{
  const std::vector<Polyline> polylines{
    straightLine(kCenterline, 0.0f),
    straightLine(kBoundary, -3.0f),  // Left, but farther than the divider.
    straightLine(kDivider, -2.0f, false),  // Left, ordered against the driving direction.
    straightLine(kBoundary, 1.5f)};  // Right.

  const auto lanelets = generateLanelets(polylines, kEgoToMap);

  ASSERT_EQ(lanelets.size(), 1u);
  const auto msg = LaneletsCore::toLaneletMsg(lanelets.front());
  const double start_y = 200.0 + LaneletsCore::kModelOriginForwardOffset;
  // Heading +y puts the left side of the lane at smaller map x.
  EXPECT_NEAR(msg.left_boundary.front().x, 98.0, 1e-4);
  EXPECT_NEAR(msg.left_boundary.front().y, start_y, 1e-4);
  EXPECT_NEAR(msg.right_boundary.front().x, 101.5, 1e-4);
  EXPECT_NEAR(msg.centerline.front().x, 100.0, 1e-4);
  EXPECT_NEAR(msg.centerline.back().y, start_y + 19.0, 1e-4);
}

TEST(GenerateLanelets, SkipsCenterlineWithoutEdgesOnBothSides)
{
  const std::vector<Polyline> polylines{straightLine(kCenterline, 0.0f), straightLine(kBoundary, -2.0f)};
  EXPECT_TRUE(generateLanelets(polylines, kEgoToMap).empty());
}

TEST(GenerateLanelets, IgnoresEdgesOutsideTheLaneWidthLimits)
{
  const std::vector<Polyline> polylines{
    straightLine(kCenterline, 0.0f), straightLine(kBoundary, -2.0f), straightLine(kBoundary, 5.0f)};
  EXPECT_TRUE(generateLanelets(polylines, kEgoToMap).empty());
}

TEST(GenerateLanelets, IgnoresPedestrianCrossings)
{
  const std::vector<Polyline> polylines{
    straightLine(kCenterline, 0.0f), straightLine(kBoundary, -2.0f), straightLine(1, 2.0f)};
  EXPECT_TRUE(generateLanelets(polylines, kEgoToMap).empty());
}

}  // namespace
}  // namespace wato::perception::lanelets
