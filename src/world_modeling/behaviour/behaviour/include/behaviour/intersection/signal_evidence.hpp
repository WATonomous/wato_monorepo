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

#ifndef BEHAVIOUR__INTERSECTION__SIGNAL_EVIDENCE_HPP_
#define BEHAVIOUR__INTERSECTION__SIGNAL_EVIDENCE_HPP_

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <set>
#include <string>
#include <vector>

#include "behaviour_msgs/msg/intersection_decision.hpp"
#include "world_model_msgs/msg/world_object.hpp"

namespace behaviour::intersection
{
// The caller resolves the governing movement and its mapped signal ways. This
// reduction answers only whether those ways have permissive evidence; it never
// treats an absent observation as an uncontrolled intersection.
inline behaviour_msgs::msg::IntersectionDecision signalEvidence(
  int64_t regulatory_id,
  const std::vector<int64_t> & governing_ways,
  const std::vector<world_model_msgs::msg::WorldObject> & objects,
  int64_t now_ns,
  const std::string & map_frame,
  size_t colour_index = 1,
  int64_t max_age_ns = 500000000)
{
  using Decision = behaviour_msgs::msg::IntersectionDecision;
  using Association = world_model_msgs::msg::SignalAssociation;
  Decision result;
  result.regulatory_id = regulatory_id;
  result.signal_way_ids = governing_ways;
  result.hold = true;
  result.reason = Decision::SIGNAL_MISSING;
  result.action = "Hold before stop line";
  result.waiting_for = "Fresh unambiguous signal evidence for the intended movement";
  bool relevant = false, invalid = false, stale = false, missing_colour = false, unmatched = false;
  std::set<std::string> colours;
  for (const auto & object : objects) {
    const auto & association = object.signal_association;
    if (association.status != Association::NOT_EVALUATED && association.status != Association::MATCHED)
      unmatched = true;
    const bool same_group = association.regulatory_id == regulatory_id || object.regulatory_element.id == regulatory_id;
    const int64_t way = association.way_id > 0 ? association.way_id : object.matched_way_id;
    const bool accepted_governing =
      same_group && std::find(governing_ways.begin(), governing_ways.end(), way) != governing_ways.end();
    const bool ambiguous_governing =
      association.status == Association::AMBIGUOUS &&
      ((association.candidate_regulatory_id == regulatory_id &&
        std::find(governing_ways.begin(), governing_ways.end(), association.candidate_way_id) !=
          governing_ways.end()) ||
       (association.competing_regulatory_id == regulatory_id &&
        std::find(governing_ways.begin(), governing_ways.end(), association.competing_way_id) != governing_ways.end()));
    const bool governing = accepted_governing || ambiguous_governing;
    if (!governing && association.status == Association::NOT_EVALUATED) continue;
    std::string colour;
    if (colour_index < object.detection.results.size()) {
      const auto & hypothesis = object.detection.results[colour_index].hypothesis;
      if (std::isfinite(hypothesis.score) && hypothesis.score > 0.5 && hypothesis.score <= 1.0)
        colour = hypothesis.class_id;
    }
    std::transform(colour.begin(), colour.end(), colour.begin(), [](unsigned char c) { return std::tolower(c); });
    if (colour == "amber") colour = "yellow";
    behaviour_msgs::msg::SignalObservation evidence;
    evidence.detection_id = object.detection.id;
    evidence.source_header = object.detection.header;
    evidence.source_to_map = association.source_to_map;
    evidence.map_position = association.map_position;
    evidence.association_status = association.status;
    evidence.way_id = association.way_id;
    evidence.regulatory_id = association.regulatory_id;
    evidence.candidate_way_id = association.candidate_way_id;
    evidence.candidate_regulatory_id = association.candidate_regulatory_id;
    evidence.competing_way_id = association.competing_way_id;
    evidence.competing_regulatory_id = association.competing_regulatory_id;
    evidence.distance_m = association.distance_m;
    evidence.competing_distance_m = association.competing_distance_m;
    evidence.colour = colour.empty() ? "unknown" : colour;
    evidence.governing = governing;
    result.signal_observations.push_back(evidence);
    if (!governing) continue;
    relevant = true;
    result.detection_ids.push_back(object.detection.id);
    result.observation_stamps.push_back(object.detection.header.stamp);
    result.observation_frames.push_back(object.detection.header.frame_id);
    result.observed_colours.push_back(evidence.colour);
    const auto & source = object.detection.header;
    const int64_t stamp = static_cast<int64_t>(source.stamp.sec) * 1000000000 + source.stamp.nanosec;
    if (
      source.stamp.sec < 0 || source.stamp.nanosec >= 1000000000 || stamp <= 0 || stamp > now_ns ||
      now_ns - stamp > max_age_ns)
      stale = true;
    if (
      association.status != Association::MATCHED || association.way_id != object.matched_way_id ||
      association.regulatory_id != regulatory_id || association.source_header != source ||
      association.source_to_map.header.frame_id != map_frame ||
      association.source_to_map.child_frame_id != source.frame_id || source.frame_id.empty() ||
      !std::isfinite(association.distance_m) || association.distance_m < 0)
      invalid = true;
    if (colour == "green" || colour == "red" || colour == "yellow")
      colours.insert(colour);
    else
      missing_colour = true;
  }
  if (map_frame.empty() || governing_ways.empty() || regulatory_id <= 0 || invalid || (!relevant && unmatched)) {
    result.reason = Decision::SIGNAL_ASSOCIATION_INVALID;
    result.explanation = "Signal association is missing, ambiguous or inconsistent with this movement";
  } else if (!relevant) {
    result.explanation = "No observation of the mapped governing signal";
  } else if (colours.size() > 1) {
    result.reason = Decision::SIGNAL_CONFLICT;
    result.explanation = "Governing signal observations disagree";
  } else if (stale) {
    result.reason = Decision::SIGNAL_STALE;
    result.explanation = "Governing signal source time is missing, future-dated or stale";
  } else if (missing_colour || colours.empty()) {
    result.reason = Decision::SIGNAL_COLOUR_MISSING;
    result.explanation = "Known governing signal has no reliable colour";
  } else if (colours.count("green")) {
    result.reason = Decision::SIGNAL_GREEN;
    result.explanation = "Fresh governing signal is green";
    result.waiting_for = "Remaining intersection right of way and pedestrian checks";
    result.action = "Signal permits intended movement";
    result.hold = false;
    result.evidence_valid = true;
  } else {
    result.reason = colours.count("red") ? Decision::SIGNAL_RED : Decision::SIGNAL_YELLOW;
    result.explanation = colours.count("red") ? "Governing signal is red" : "Governing signal is yellow";
    result.evidence_valid = true;
  }
  return result;
}
}  // namespace behaviour::intersection

#endif  // BEHAVIOUR__INTERSECTION__SIGNAL_EVIDENCE_HPP_
