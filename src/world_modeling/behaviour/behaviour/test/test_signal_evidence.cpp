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
#include <limits>
#include <string>
#include <vector>

#include "behaviour/intersection/signal_evidence.hpp"

namespace behaviour::intersection
{
namespace
{
using Decision = behaviour_msgs::msg::IntersectionDecision;
using Object = world_model_msgs::msg::WorldObject;
constexpr int64_t kNow = 10000000000;

Object signal(int64_t way, const std::string & colour)
{
  Object object;
  object.detection.id = std::to_string(way);
  object.detection.header.stamp.sec = 10;
  object.detection.header.frame_id = "sensor";
  object.detection.results.resize(2);
  object.detection.results[0].hypothesis.class_id = "traffic_light";
  object.detection.results[1].hypothesis.class_id = colour;
  object.detection.results[1].hypothesis.score = 1.0;
  object.matched_way_id = way;
  object.regulatory_element.id = 214;
  auto & association = object.signal_association;
  association.status = association.MATCHED;
  association.way_id = way;
  association.regulatory_id = 214;
  association.source_header = object.detection.header;
  association.source_to_map.header.frame_id = "map";
  association.source_to_map.header.stamp = object.detection.header.stamp;
  association.source_to_map.child_frame_id = "sensor";
  association.source_to_map.transform.rotation.w = 1.0;
  return object;
}

Decision evaluate(const std::vector<Object> & objects)
{
  return signalEvidence(214, {401, 402}, objects, kNow, "map");
}

TEST(SignalEvidence, EgoRedAndCrossGreenNeverReduceToFirstGreen)
{
  auto objects = std::vector<Object>{signal(401, "green"), signal(402, "red")};
  EXPECT_EQ(evaluate(objects).reason, Decision::SIGNAL_CONFLICT);
  EXPECT_TRUE(evaluate(objects).hold);
  std::reverse(objects.begin(), objects.end());
  EXPECT_EQ(evaluate(objects).reason, Decision::SIGNAL_CONFLICT);
  const auto ego = signalEvidence(214, {402}, objects, kNow, "map");
  EXPECT_EQ(ego.reason, Decision::SIGNAL_RED);
  EXPECT_TRUE(ego.hold);
  EXPECT_EQ(ego.detection_ids, std::vector<std::string>{"402"});
}

TEST(SignalEvidence, RepublishingOldGreenDoesNotRefreshItsSourceTime)
{
  auto old = signal(402, "green");
  old.header.stamp.sec = 10;  // Fresh object container from the old publisher.
  old.detection.header.stamp.sec = 1;
  old.signal_association.source_header = old.detection.header;
  const auto result = evaluate({old});
  EXPECT_EQ(result.reason, Decision::SIGNAL_STALE);
  EXPECT_TRUE(result.hold);
  EXPECT_EQ(result.observation_stamps[0].sec, 1);
  old.detection.header.stamp.sec = 11;
  old.signal_association.source_header = old.detection.header;
  EXPECT_EQ(evaluate({old}).reason, Decision::SIGNAL_STALE);
  old.detection.header.stamp.sec = 0;
  old.signal_association.source_header = old.detection.header;
  EXPECT_EQ(evaluate({old}).reason, Decision::SIGNAL_STALE);
}

TEST(SignalEvidence, KnownHeadWithoutColourDiffersFromMissingObservation)
{
  EXPECT_EQ(evaluate({}).reason, Decision::SIGNAL_MISSING);
  auto unknown = signal(402, "unknown");
  EXPECT_EQ(evaluate({unknown}).reason, Decision::SIGNAL_COLOUR_MISSING);
  unknown.detection.results.resize(1);
  EXPECT_EQ(evaluate({unknown}).reason, Decision::SIGNAL_COLOUR_MISSING);
  EXPECT_TRUE(evaluate({unknown, signal(401, "green")}).hold);
}

TEST(SignalEvidence, OnlyFreshValidatedColourCanPermitThisMovement)
{
  EXPECT_FALSE(evaluate({signal(402, "GREEN")}).hold);
  EXPECT_EQ(evaluate({signal(402, "red")}).reason, Decision::SIGNAL_RED);
  EXPECT_EQ(evaluate({signal(402, "amber")}).reason, Decision::SIGNAL_YELLOW);
  EXPECT_TRUE(evaluate({signal(402, "amber")}).hold);
  auto green = signal(402, "green");
  green.detection.results[1].hypothesis.score = 0;
  EXPECT_TRUE(evaluate({green}).hold);
  green.detection.results[1].hypothesis.score = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(evaluate({green}).hold);
  EXPECT_EQ(signalEvidence(214, {}, {signal(402, "green")}, kNow, "map").reason, Decision::SIGNAL_ASSOCIATION_INVALID);
}

TEST(SignalEvidence, InvalidOrUnvalidatedAssociationsCannotRelease)
{
  auto green = signal(402, "green");
  green.signal_association.status = green.signal_association.AMBIGUOUS;
  EXPECT_EQ(evaluate({green}).reason, Decision::SIGNAL_ASSOCIATION_INVALID);
  green.signal_association.way_id = green.matched_way_id = 0;
  green.signal_association.regulatory_id = green.regulatory_element.id = 0;
  EXPECT_EQ(evaluate({green}).reason, Decision::SIGNAL_ASSOCIATION_INVALID);
  green = signal(402, "green");
  green.signal_association.source_header.stamp.sec = 9;
  EXPECT_EQ(evaluate({green}).reason, Decision::SIGNAL_ASSOCIATION_INVALID);
  green = signal(402, "green");
  green.signal_association.source_to_map.header.frame_id = "wrong_map";
  EXPECT_TRUE(evaluate({green}).hold);
  green = signal(402, "green");
  green.signal_association.source_to_map.child_frame_id = "wrong_sensor";
  EXPECT_TRUE(evaluate({green}).hold);
}

TEST(SignalEvidence, OldSiblingHeadAndContradictoryDetectionsRemainBlockers)
{
  auto stale = signal(401, "green");
  stale.detection.header.stamp.sec = 9;
  stale.signal_association.source_header = stale.detection.header;
  EXPECT_EQ(evaluate({stale, signal(402, "green")}).reason, Decision::SIGNAL_STALE);
  auto duplicate = signal(402, "red");
  duplicate.detection.id = "second-observer";
  EXPECT_EQ(evaluate({duplicate, signal(402, "green")}).reason, Decision::SIGNAL_CONFLICT);
  auto cross = signal(999, "green");
  cross.regulatory_element.id = cross.signal_association.regulatory_id = 999;
  EXPECT_EQ(evaluate({cross}).reason, Decision::SIGNAL_MISSING);
}

TEST(SignalEvidence, AmbiguousGoverningCandidateCannotBeMaskedByAnotherGreen)
{
  auto uncertain = signal(402, "red");
  uncertain.signal_association.status = uncertain.signal_association.AMBIGUOUS;
  uncertain.signal_association.way_id = uncertain.matched_way_id = 0;
  uncertain.signal_association.regulatory_id = uncertain.regulatory_element.id = 0;
  uncertain.signal_association.candidate_way_id = 402;
  uncertain.signal_association.candidate_regulatory_id = 214;
  uncertain.signal_association.competing_way_id = 999;
  uncertain.signal_association.competing_regulatory_id = 215;
  const auto result = evaluate({signal(401, "green"), uncertain});
  EXPECT_EQ(result.reason, Decision::SIGNAL_ASSOCIATION_INVALID);
  ASSERT_EQ(result.signal_observations.size(), 2u);
  EXPECT_TRUE(result.signal_observations[1].governing);
  EXPECT_EQ(result.signal_observations[1].source_header, uncertain.detection.header);
  EXPECT_EQ(result.signal_observations[1].source_to_map, uncertain.signal_association.source_to_map);
  EXPECT_EQ(result.signal_observations[1].candidate_way_id, 402);
  EXPECT_TRUE(result.hold);
}

}  // namespace
}  // namespace behaviour::intersection
