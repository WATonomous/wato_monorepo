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

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <catch2/catch_all.hpp>
#include <wato_test/wato_test.hpp>

#include "lanelet_msgs/stop_line_geometry.hpp"
#include "world_model/interfaces/publishers/world_objects_enriched_publisher.hpp"
#include "world_model/interfaces/services/get_world_objects_enriched_service.hpp"
#include "world_model/pipeline/entity_permanence.hpp"
#include "world_model/pipeline/entity_populator.hpp"
#include "world_model/pipeline/lanelet_enricher.hpp"
#include "world_model/world_object_snapshot.hpp"

namespace
{
using Association = world_model_msgs::msg::SignalAssociation;

class SignalFixture
{
public:
  world_model::LaneletHandler handler;
  std::shared_ptr<rclcpp::Clock> clock{std::make_shared<rclcpp::Clock>(RCL_ROS_TIME)};
  tf2_ros::Buffer transforms{clock};
  world_model::LaneletEnricher enricher{&handler, &transforms, "map"};
  world_model::EntityPopulator populator;
  std::unordered_map<std::string, world_model::TrafficLight> signals;
  world_model_msgs::msg::WorldObject object;
  std_msgs::msg::Header batch_header;

  SignalFixture()
  {
    world_model::MapConfig config;
    config.origin_lat = 45.5017;
    config.origin_lon = -73.5673;
    config.origin_alt = 298.0;
    REQUIRE(handler.loadMap(WORLD_MODEL_SIGNAL_OSM, config));
    object.detection.id = "ego-head";
    object.detection.header.frame_id = "map";
    object.detection.header.stamp.sec = 10;
    object.detection.bbox.center.position = head(214, 401);
    object.detection.bbox.center.orientation.w = 1.0;
    object.detection.results.resize(2);
    object.detection.results[0].hypothesis.class_id = "traffic_light";
    object.detection.results[1].hypothesis.class_id = "red";
    object.detection.results[1].hypothesis.score = 1.0;
    batch_header.frame_id = "misleading_batch_frame";
    batch_header.stamp.sec = 100;
  }

  geometry_msgs::msg::Point head(int64_t group, int64_t way)
  {
    const auto regulatory = handler.getRegulatoryElementMsg(group);
    REQUIRE(regulatory.has_value());
    for (const auto & refers : regulatory->refers) {
      if (refers.id == way) {
        REQUIRE(refers.points.size() >= 2);
        auto point = refers.points[0];
        point.x = (point.x + refers.points[1].x) / 2;
        point.y = (point.y + refers.points[1].y) / 2;
        point.z = (point.z + refers.points[1].z) / 2;
        return point;
      }
    }
    FAIL("Fixture head is missing");
    return geometry_msgs::msg::Point();
  }

  void ingest()
  {
    const std::vector<const world_model_msgs::msg::WorldObject *> objects{&object};
    const auto prepared = enricher.prepare(objects, batch_header);
    populator.populate(signals, objects, batch_header);
    enricher.enrich(signals, prepared);
  }
};
}  // namespace

TEST_CASE_METHOD(SignalFixture, "Map matching rejects distant and ambiguous signal heads", "[signal_evidence]")
{
  auto point = head(214, 401);
  auto match = handler.associateTrafficLight(point);
  REQUIRE(match.status == Association::MATCHED);
  CHECK(match.way_id == 401);
  CHECK(match.regulatory_id == 214);
  CHECK(match.distance_m == Catch::Approx(0).margin(1e-7));
  const auto second = head(214, 402);
  point.x = (point.x + second.x) / 2;
  point.y = (point.y + second.y) / 2;
  CHECK(handler.associateTrafficLight(point).status == Association::AMBIGUOUS);
  CHECK_FALSE(handler.findNearestTrafficLightMatch(point));
  point.x += 100;
  CHECK(handler.associateTrafficLight(point).status == Association::TOO_FAR);
  CHECK_FALSE(handler.findNearestTrafficLightMatch(point));
  point.x = std::numeric_limits<double>::quiet_NaN();
  CHECK(handler.associateTrafficLight(point).status == Association::SOURCE_INVALID);
}

TEST_CASE_METHOD(SignalFixture, "Matching uses whole 3D map geometry", "[signal_evidence]")
{
  auto point = head(215, 403);
  auto result = handler.associateTrafficLight(point);
  REQUIRE(result.status == Association::MATCHED);
  CHECK(result.way_id == 403);  // Its vertices are each more than 3 m away.
  point.z -= 8;
  CHECK(handler.associateTrafficLight(point).status == Association::TOO_FAR);
}

TEST_CASE_METHOD(SignalFixture, "Enrichment uses each detection frame and source-time TF", "[signal_evidence]")
{
  const auto mapped = object.detection.bbox.center.position;
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "sensor";
  transform.header.stamp.sec = 10;
  transform.transform.translation.x = mapped.x;
  transform.transform.translation.y = mapped.y;
  transform.transform.translation.z = mapped.z;
  transform.transform.rotation.w = 1.0;
  REQUIRE(transforms.setTransform(transform, "fixture"));
  transform.header.stamp.sec = 20;
  transform.transform.translation.x += 20;
  REQUIRE(transforms.setTransform(transform, "fixture"));
  object.detection.header.frame_id = "sensor";
  object.detection.bbox.center.position = geometry_msgs::msg::Point();
  ingest();
  const auto & signal = signals.at("ego-head");
  REQUIRE(signal.association.status == Association::MATCHED);
  CHECK(signal.way_id == 401);
  CHECK(signal.reg_elem_id == 214);
  CHECK(signal.association.source_header.stamp.sec == 10);
  CHECK(signal.association.source_header.frame_id == "sensor");
  CHECK(signal.association.source_to_map.header.stamp.sec == 10);
  CHECK(signal.association.map_position.x == Catch::Approx(mapped.x));

  // A missing newer TF must remove the old valid match, not retain it.
  object.detection.header.stamp.sec = 30;
  ingest();
  CHECK(signal.association.status == Association::TF_UNAVAILABLE);
  CHECK(signal.way_id == -1);
  CHECK(signal.reg_elem_id == -1);
  CHECK_FALSE(signal.map_pose);
}

TEST_CASE_METHOD(SignalFixture, "A transformed pose outside the map tolerance cannot associate", "[signal_evidence]")
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "wrong_sensor";
  transform.header.stamp.sec = 10;
  transform.transform.translation.x = 1000;
  transform.transform.rotation.w = 1.0;
  REQUIRE(transforms.setTransform(transform, "fixture", true));
  object.detection.header.frame_id = "wrong_sensor";
  ingest();
  CHECK(signals.at("ego-head").association.status == Association::TOO_FAR);
  CHECK(signals.at("ego-head").way_id == -1);
}

TEST_CASE_METHOD(SignalFixture, "Invalid source data does not inherit container freshness", "[signal_evidence]")
{
  object.detection.header.stamp.sec = 0;
  ingest();
  CHECK(signals.at("ego-head").association.status == Association::SOURCE_INVALID);
  CHECK(signals.at("ego-head").timestamp().nanoseconds() == 0);
  CHECK(signals.at("ego-head").way_id == -1);
  object.detection.header.stamp.sec = 11;
  object.detection.bbox.center.orientation.w = 0;
  ingest();
  CHECK(signals.at("ego-head").association.status == Association::SOURCE_INVALID);
}

TEST_CASE_METHOD(SignalFixture, "Late and repeated observations cannot replace a newer colour", "[signal_evidence]")
{
  ingest();
  object.detection.header.stamp.sec = 9;
  object.detection.results[1].hypothesis.class_id = "green";
  ingest();
  CHECK(signals.at("ego-head").state == world_model::TrafficLightState::RED);
  object.detection.header.stamp.sec = 10;
  ingest();
  CHECK(signals.at("ego-head").state == world_model::TrafficLightState::RED);
  object.detection.header.stamp.sec = 11;
  object.detection.results.resize(1);
  ingest();
  CHECK(signals.at("ego-head").state == world_model::TrafficLightState::UNKNOWN);
  world_model::EntityPermanence permanence(5, 2);
  permanence.apply(signals, rclcpp::Time(10, 0, RCL_ROS_TIME));
  CHECK(signals.empty());  // Future observations cannot persist through a clock rewind.
}

TEST_CASE_METHOD(SignalFixture, "Snapshots retain source timestamps and association diagnostics", "[signal_evidence]")
{
  ingest();
  world_model::WorldState state;
  state.buffer<world_model::TrafficLight>().upsert("ego-head", signals.at("ego-head"), [](auto &) {});
  world_model::WorldStateReader reader(&state);
  CHECK(reader.objectSourceStamp().sec == 0);  // Missing feed differs from observed empty.
  state.observeObjects(object.detection.header.stamp);
  const auto first = world_model::collectWorldObjects(reader, handler, 30);
  const auto again = world_model::collectWorldObjects(reader, handler, 30);
  REQUIRE(first.size() == 1);
  CHECK(first == again);
  CHECK(first[0].header.stamp.sec == 10);
  CHECK(first[0].detection.header.stamp.sec == 10);
  CHECK(first[0].signal_association.source_header.stamp.sec == 10);
  CHECK(first[0].signal_association.status == Association::MATCHED);
  CHECK(first[0].map_pose_valid);
  CHECK(first[0].regulatory_element.id == 214);
  CHECK(reader.objectSourceStamp().sec == 10);
}

TEST_CASE_METHOD(
  wato::test::TestExecutorFixture, "Object publisher and service preserve input-feed time", "[signal_evidence][ros]")
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("signal_snapshot_fixture");
  node->declare_parameter("map_frame", "map");
  world_model::WorldState state;
  world_model::LaneletHandler map;
  world_model::WorldObjectsEnrichedPublisher publisher(node.get(), &state, &map);
  world_model::GetWorldObjectsEnrichedService service(node.get(), &state, &map);
  auto observer = std::make_shared<rclcpp::Node>("signal_snapshot_observer");
  std::vector<world_model_msgs::msg::WorldObjectArray> received;
  auto subscription = observer->create_subscription<world_model_msgs::msg::WorldObjectArray>(
    "world_objects", 10, [&](world_model_msgs::msg::WorldObjectArray::ConstSharedPtr msg) {
      received.push_back(*msg);
    });
  auto client = observer->create_client<world_model_msgs::srv::GetWorldObjectsEnriched>("get_world_objects_enriched");
  add_node(node);
  add_node(observer);
  publisher.activate();
  auto wait = [&](auto predicate) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some();
      if (predicate()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  };
  REQUIRE(wait([&] { return !received.empty(); }));
  CHECK(received.back().header.stamp.sec == 0);  // No input feed exists yet.
  builtin_interfaces::msg::Time source;
  source.sec = 10;
  state.observeObjects(source);  // A genuinely observed empty scene.
  REQUIRE(wait([&] { return received.back().header.stamp.sec == 10; }));
  const auto count = received.size();
  REQUIRE(wait([&] { return received.size() > count + 1; }));
  CHECK(received.back().header.stamp.sec == 10);  // Timer ticks cannot refresh it.
  CHECK(received.back().objects.empty());
  REQUIRE(client->service_is_ready());
  auto response =
    client->async_send_request(std::make_shared<world_model_msgs::srv::GetWorldObjectsEnriched::Request>());
  REQUIRE(wait([&] { return response.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }));
  const auto reply = response.get();
  CHECK(reply->header == received.back().header);
  CHECK(reply->objects.empty());
  publisher.deactivate();
}

TEST_CASE_METHOD(
  SignalFixture, "Malformed source timestamps are rejected without changing stored evidence", "[signal_evidence]")
{
  ingest();
  object.detection.header.stamp.sec = -1;
  ingest();
  CHECK(signals.at("ego-head").timestamp().seconds() == 10);
  object.detection.header.stamp.sec = 10;
  object.detection.header.stamp.nanosec = 1000000000;
  ingest();
  CHECK(signals.at("ego-head").timestamp().seconds() == 10);
  world_model::WorldState state;
  state.observeObjects(object.detection.header.stamp);
  CHECK(state.objectSourceStamp().sec == 0);
}

TEST_CASE_METHOD(
  SignalFixture, "Vehicle and pedestrian lane context uses the source-time map pose", "[signal_evidence]")
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "sensor";
  transform.header.stamp.sec = 10;
  transform.transform.translation.x = 2;
  transform.transform.translation.y = -1.5;
  transform.transform.rotation.w = 1;
  REQUIRE(transforms.setTransform(transform, "fixture", true));
  object.detection.header.frame_id = "sensor";
  object.detection.bbox.center.position = geometry_msgs::msg::Point();
  const std::vector<const world_model_msgs::msg::WorldObject *> objects{&object};
  const auto prepared = enricher.prepare(objects, batch_header);
  std::unordered_map<std::string, world_model::Car> cars;
  std::unordered_map<std::string, world_model::Human> humans;
  populator.populate(cars, objects, batch_header);
  populator.populate(humans, objects, batch_header);
  enricher.enrich(cars, prepared);
  enricher.enrich(humans, prepared);
  REQUIRE(cars.at("ego-head").lanelet_id);
  CHECK(*cars.at("ego-head").lanelet_id == 100);
  REQUIRE(humans.at("ego-head").lanelet_id);
  CHECK(*humans.at("ego-head").lanelet_id == 100);
  world_model::WorldState state;
  state.buffer<world_model::Car>().upsert("car", cars.at("ego-head"), [](auto &) {});
  const auto snapshot = world_model::collectWorldObjects(world_model::WorldStateReader(&state), handler, 30);
  REQUIRE(snapshot.size() == 1);
  CHECK(snapshot[0].map_pose.pose.position.x == 2);
  CHECK(snapshot[0].map_pose.pose.position.y == -1.5);
  CHECK(snapshot[0].detection.bbox.center.position.x == 0);
  CHECK(snapshot[0].lanelet_ahead.current_lanelet_id == 100);
  CHECK(snapshot[0].lanelet_ahead.header.stamp.sec == 10);
}

TEST_CASE("Shared stop relations serialize only geometrically relevant lanelet associations", "[stop_line][map]")
{
  world_model::LaneletHandler map;
  world_model::MapConfig config;
  config.origin_lat = 45.5017;
  config.origin_lon = -73.5673;
  config.origin_alt = 298.0;
  REQUIRE(map.loadMap(WORLD_MODEL_STOP_OSM, config));
  for (const int64_t approach : {102, 202}) {
    const auto lane = map.getLaneletById(approach);
    REQUIRE(lane);
    const auto message = map.toLaneletMsg(*lane);
    REQUIRE(message.regulatory_elements.size() == 1);
    const auto & regulatory = message.regulatory_elements.front();
    REQUIRE(regulatory.ref_lines.size() == 2);
    for (const auto & reference : regulatory.ref_lines) {
      const int64_t expected = approach == 102 ? 602 : 601;
      if (reference.way.id == expected)
        CHECK(reference.lanelet_ids == std::vector<int64_t>{approach});
      else
        CHECK(reference.lanelet_ids.empty());
    }
    const auto target = lanelet_msgs::geometry::resolveStopLine(message.centerline, regulatory);
    REQUIRE(target.status == lanelet_msgs::geometry::StopLineStatus::Valid);
    REQUIRE(target.line);
    CHECK(target.line->id == (approach == 102 ? 602 : 601));
  }
}

TEST_CASE("World actors do not inherit the ego committed-route lane preference", "[actor_route_bias]")
{
  world_model::LaneletHandler map;
  world_model::MapConfig config;
  config.origin_lat = 45.5017;
  config.origin_lon = -73.5673;
  config.origin_alt = 298.0;
  REQUIRE(map.loadMap(WORLD_MODEL_STOP_OSM, config));
  REQUIRE(map.setActiveRoute(101, 102));
  const auto ego = map.toLaneletMsg(*map.getLaneletById(102));
  const auto other = map.toLaneletMsg(*map.getLaneletById(202));
  auto midpoint = [](const auto & lane) {
    auto point = lane.centerline.front();
    point.x = (point.x + lane.centerline.back().x) / 2;
    point.y = (point.y + lane.centerline.back().y) / 2;
    return point;
  };
  const auto on_ego = midpoint(ego);
  auto on_other = midpoint(other);
  const double dx = on_ego.x - on_other.x, dy = on_ego.y - on_other.y, size = std::hypot(dx, dy);
  on_other.x += 1.4 * dx / size;
  on_other.y += 1.4 * dy / size;
  world_model_msgs::msg::WorldObject object;
  object.detection.id = "other-approach-car";
  object.detection.header.frame_id = "map";
  object.detection.header.stamp.sec = 10;
  object.detection.bbox.center.position = on_other;
  const double yaw = std::atan2(
    other.centerline.back().y - other.centerline.front().y, other.centerline.back().x - other.centerline.front().x);
  object.detection.bbox.center.orientation.z = std::sin(yaw / 2);
  object.detection.bbox.center.orientation.w = std::cos(yaw / 2);
  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  tf2_ros::Buffer transforms(clock);
  world_model::LaneletEnricher enricher(&map, &transforms, "map");
  world_model::EntityPopulator populator;
  std::unordered_map<std::string, world_model::Car> cars;
  const std::vector<const world_model_msgs::msg::WorldObject *> input{&object};
  populator.populate(cars, input, object.detection.header);
  enricher.enrich(cars, enricher.prepare(input, object.detection.header));
  REQUIRE(cars.at(object.detection.id).lanelet_id);
  CHECK(*cars.at(object.detection.id).lanelet_id == 202);
  world_model::WorldState state;
  state.buffer<world_model::Car>().upsert(object.detection.id, cars.at(object.detection.id), [](auto &) {});
  const auto snapshot = world_model::collectWorldObjects(world_model::WorldStateReader(&state), map, 30);
  REQUIRE(snapshot.size() == 1);
  CHECK(snapshot[0].lanelet_ahead.current_lanelet_id == 202);
}

TEST_CASE("All-way stop serialization retains every yielding approach", "[all_way_stop]")
{
  world_model::LaneletHandler map;
  world_model::MapConfig config;
  config.origin_lat = 45.5017;
  config.origin_lon = -73.5673;
  config.origin_alt = 298.0;
  REQUIRE(map.loadMap(WORLD_MODEL_ALL_STOP_OSM, config));
  const auto lane = map.getLaneletById(102);
  REQUIRE(lane);
  const auto serialized = map.toLaneletMsg(*lane);
  REQUIRE(serialized.regulatory_elements.size() == 1);
  const auto & control = serialized.regulatory_elements.front();
  CHECK(control.subtype == "all_way_stop");
  CHECK_THAT(control.yield_lanelet_ids, Catch::Matchers::UnorderedEquals(std::vector<int64_t>{102, 202}));
  const auto selected = lanelet_msgs::geometry::resolveStopLine(serialized.centerline, control);
  REQUIRE(selected.status == lanelet_msgs::geometry::StopLineStatus::Valid);
  CHECK(selected.line->id == 602);
}
