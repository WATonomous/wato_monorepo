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

#ifndef WORLD_MODEL__PIPELINE__LANELET_ENRICHER_HPP_
#define WORLD_MODEL__PIPELINE__LANELET_ENRICHER_HPP_

#include <lanelet2_core/geometry/Lanelet.h>

#include <cmath>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "world_model/lanelet_handler.hpp"
#include "world_model/pipeline/entity_populator.hpp"
#include "world_model/types/entity_3d.hpp"

namespace world_model
{
// Prepare source-time transforms outside the entity-buffer write lock. Each
// callback owns its batch, so concurrent sensor frames cannot share a cached TF.
class LaneletEnricher
{
public:
  using Association = world_model_msgs::msg::SignalAssociation;

  struct TransformEvidence
  {
    vision_msgs::msg::Detection3D detection;
    std_msgs::msg::Header source;
    geometry_msgs::msg::TransformStamped transform;
    uint8_t status{Association::SOURCE_INVALID};
  };

  using PreparedBatch = std::unordered_map<std::string, TransformEvidence>;

  LaneletEnricher(
    const LaneletHandler * lanelet_handler,
    tf2_ros::Buffer * tf_buffer,
    const std::string & map_frame,
    double route_priority_threshold_m = 10.0,
    double heading_search_radius_m = 15.0,
    double signal_match_distance_m = 3.0,
    double signal_match_margin_m = 0.75)
  : lanelet_(lanelet_handler)
  , tf_buffer_(tf_buffer)
  , map_frame_(map_frame)
  , route_priority_threshold_m_(route_priority_threshold_m)
  , heading_search_radius_m_(heading_search_radius_m)
  , signal_match_distance_m_(signal_match_distance_m)
  , signal_match_margin_m_(signal_match_margin_m)
  {}

  PreparedBatch prepare(
    const std::vector<const world_model_msgs::msg::WorldObject *> & objects, const std_msgs::msg::Header & header) const
  {
    PreparedBatch batch;
    for (const auto * object : objects) {
      const auto detection = EntityPopulator::sourceDetection(*object, header);
      TransformEvidence evidence;
      evidence.detection = detection;
      evidence.source = detection.header;
      const auto & position = detection.bbox.center.position;
      const auto & q = detection.bbox.center.orientation;
      const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      if (
        detection.header.stamp.sec < 0 || detection.header.stamp.nanosec >= 1000000000 ||
        (detection.header.stamp.sec == 0 && detection.header.stamp.nanosec == 0) || detection.header.frame_id.empty() ||
        !std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z) ||
        !std::isfinite(norm) || std::abs(norm - 1.0) > 0.01)
      {
        batch[detection.id] = std::move(evidence);
        continue;
      }
      evidence.transform.header.frame_id = map_frame_;
      evidence.transform.header.stamp = detection.header.stamp;
      evidence.transform.child_frame_id = detection.header.frame_id;
      evidence.transform.transform.rotation.w = 1.0;
      if (detection.header.frame_id == map_frame_) {
        evidence.status = Association::MATCHED;
      } else {
        try {
          // A detection from the past must never use the latest moving ego TF.
          evidence.transform =
            tf_buffer_->lookupTransform(map_frame_, detection.header.frame_id, rclcpp::Time(detection.header.stamp));
          evidence.status = Association::MATCHED;
        } catch (const tf2::TransformException &) {
          evidence.status = Association::TF_UNAVAILABLE;
        }
      }
      batch[detection.id] = std::move(evidence);
    }
    return batch;
  }

  template <typename EntityT>
  void enrich(std::unordered_map<std::string, EntityT> & map, const PreparedBatch & batch) const
  {
    for (const auto & [id, evidence] : batch) {
      auto found = map.find(id);
      if (found == map.end() || found->second.empty() || found->second.detection() != evidence.detection) continue;
      auto & entity = found->second;
      // Every newly accepted sample supersedes old enrichment, including failures.
      entity.map_pose.reset();
      if (evidence.status == Association::MATCHED) {
        geometry_msgs::msg::PoseStamped source, target;
        source.header = entity.detection().header;
        source.pose = entity.pose();
        tf2::doTransform(source, target, evidence.transform);
        target.header.stamp = source.header.stamp;
        entity.map_pose = target;
      } else {
        entity.lanelet_id.reset();
      }
      enrich(entity, evidence);
    }
  }

private:
  void enrich(Unknown &, const TransformEvidence &) const
  {}

  void enrich(Human & entity, const TransformEvidence &) const
  {
    // A pedestrian's orientation does not identify their movement. Retain the
    // nearest mapped polygon only when it is within the local crossing area.
    if (!entity.map_pose) return;
    entity.lanelet_id.reset();
    auto lane = lanelet_->findNearestLanelet(entity.map_pose->pose.position);
    if (
      lane &&
      lanelet::geometry::distance2d(
        *lane, lanelet::BasicPoint2d(entity.map_pose->pose.position.x, entity.map_pose->pose.position.y)) <= 2.0)
      entity.lanelet_id = lane->id();
  }

  void enrich(TrafficLight & entity, const TransformEvidence & evidence) const
  {
    entity.way_id = entity.reg_elem_id = -1;
    Association result;
    result.status = evidence.status;
    if (!lanelet_->isMapLoaded())
      result.status = Association::MAP_MISSING;
    else if (entity.map_pose)
      result = lanelet_->associateTrafficLight(
        entity.map_pose->pose.position, signal_match_distance_m_, signal_match_margin_m_);
    result.source_header = evidence.source;
    result.source_to_map = evidence.transform;
    entity.association = result;
    if (result.status == Association::MATCHED) {
      entity.way_id = result.way_id;
      entity.reg_elem_id = result.regulatory_id;
    }
  }

  template <typename EntityT>
  void enrichTracked(EntityT & entity) const
  {
    if (!entity.map_pose) return;
    const auto & pose = entity.map_pose->pose;
    const auto & q = pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    entity.lanelet_id = lanelet_->findCurrentLaneletId(
      pose.position, yaw, route_priority_threshold_m_, heading_search_radius_m_, entity.lanelet_id, false);
  }

  void enrich(Car & entity, const TransformEvidence &) const
  {
    enrichTracked(entity);
  }

  void enrich(Bicycle & entity, const TransformEvidence &) const
  {
    enrichTracked(entity);
  }

  void enrich(Motorcycle & entity, const TransformEvidence &) const
  {
    enrichTracked(entity);
  }

  const LaneletHandler * lanelet_;
  tf2_ros::Buffer * tf_buffer_;
  std::string map_frame_;
  double route_priority_threshold_m_;
  double heading_search_radius_m_;
  double signal_match_distance_m_;
  double signal_match_margin_m_;
};
}  // namespace world_model

#endif  // WORLD_MODEL__PIPELINE__LANELET_ENRICHER_HPP_
