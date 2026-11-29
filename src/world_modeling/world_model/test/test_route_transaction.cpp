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

#include <string>

#include <catch2/catch_all.hpp>

#include "world_model/lanelet_handler.hpp"

namespace
{
class RouteFixture
{
public:
  world_model::LaneletHandler handler;
  lanelet_msgs::srv::RouteControl::Request control;
  lanelet_msgs::srv::PrepareRoute::Request prepare;

  RouteFixture()
  {
    world_model::MapConfig config;
    config.origin_lat = 45.5017;
    config.origin_lon = -73.5673;
    config.origin_alt = 298.0;
    REQUIRE(handler.loadMap(WORLD_MODEL_TEST_OSM, config));
    control.operation = control.ACQUIRE;
    control.session = "backend-A";
    control.epoch = 1;
    control.request_id = 1;
    const auto owned = handler.controlRoute(control);
    REQUIRE(owned.success);
    prepare.session = control.session;
    prepare.epoch = control.epoch;
    prepare.request_id = control.request_id;
    prepare.base_revision = owned.route_revision;
  }

  lanelet_msgs::srv::CommitRoute::Request preview()
  {
    const auto response = handler.prepareRoute(prepare, 100, 100);
    REQUIRE(response.success);
    REQUIRE(response.candidate.lanelets.size() == 1);
    lanelet_msgs::srv::CommitRoute::Request commit;
    commit.session = prepare.session;
    commit.epoch = prepare.epoch;
    commit.request_id = prepare.request_id;
    commit.candidate_id = response.candidate.id;
    commit.base_revision = prepare.base_revision;
    return commit;
  }
};
}  // namespace

TEST_CASE("Route previews are immutable and do not activate a route", "[route_transaction]")
{
  RouteFixture fixture;
  const auto initial_revision = fixture.handler.routeRevision();
  const auto commit = fixture.preview();
  CHECK_FALSE(fixture.handler.hasActiveRoute());
  CHECK(fixture.handler.routeRevision() == initial_revision);
  auto repeated = fixture.handler.prepareRoute(fixture.prepare, 100, 100);
  CHECK(repeated.success);
  CHECK(repeated.candidate.id == commit.candidate_id);
  fixture.prepare.goal.x = 99;
  CHECK_FALSE(fixture.handler.prepareRoute(fixture.prepare, 100, 100).success);
}

TEST_CASE("Only the displayed candidate may commit and acknowledgment retries are idempotent", "[route_transaction]")
{
  RouteFixture fixture;
  auto commit = fixture.preview();
  const auto candidate_id = commit.candidate_id;
  commit.candidate_id = "another-candidate";
  CHECK_FALSE(fixture.handler.commitRoute(commit, 100).success);
  CHECK_FALSE(fixture.handler.hasActiveRoute());
  commit.candidate_id = candidate_id;
  const auto response = fixture.handler.commitRoute(commit, 100);
  REQUIRE(response.success);
  CHECK(fixture.handler.hasActiveRoute());
  CHECK(response.route_revision == fixture.prepare.base_revision + 1);
  const auto retried = fixture.handler.commitRoute(commit, 100);
  CHECK(retried.success);
  CHECK(retried.route_revision == response.route_revision);
}

TEST_CASE("An ego or route revision change invalidates the confirmed preview", "[route_transaction]")
{
  RouteFixture fixture;
  auto commit = fixture.preview();
  CHECK_FALSE(fixture.handler.commitRoute(commit, 101).success);
  CHECK_FALSE(fixture.handler.hasActiveRoute());
  ++commit.base_revision;
  CHECK_FALSE(fixture.handler.commitRoute(commit, 100).success);
}

TEST_CASE("Goal replacement and Stop fence late route operations without clearing a live route", "[route_transaction]")
{
  RouteFixture fixture;
  const auto old = fixture.preview();
  fixture.control.operation = fixture.control.INVALIDATE;
  ++fixture.control.request_id;
  REQUIRE(fixture.handler.controlRoute(fixture.control).success);
  CHECK_FALSE(fixture.handler.commitRoute(old, 100).success);
  CHECK_FALSE(fixture.handler.prepareRoute(fixture.prepare, 100, 100).success);
  fixture.prepare.request_id = fixture.control.request_id;
  auto current = fixture.preview();
  REQUIRE(fixture.handler.commitRoute(current, 100).success);
  const auto active_revision = fixture.handler.routeRevision();
  ++fixture.control.epoch;
  ++fixture.control.request_id;
  REQUIRE(fixture.handler.controlRoute(fixture.control).success);
  CHECK(fixture.handler.hasActiveRoute());
  CHECK(fixture.handler.routeRevision() == active_revision);
  CHECK_FALSE(fixture.handler.commitRoute(current, 100).success);
}

TEST_CASE("Restart retires the prior route owner while preserving its route until held cleanup", "[route_transaction]")
{
  RouteFixture fixture;
  const auto old = fixture.preview();
  REQUIRE(fixture.handler.commitRoute(old, 100).success);
  const auto old_acquire = fixture.control;
  fixture.control.session = "backend-B";
  REQUIRE(fixture.handler.controlRoute(fixture.control).success);
  CHECK(fixture.handler.hasActiveRoute());
  CHECK_FALSE(fixture.handler.controlRoute(old_acquire).success);
  CHECK_FALSE(fixture.handler.commitRoute(old, 100).success);
  fixture.control.operation = fixture.control.CLEAR;
  fixture.control.expected_revision = fixture.handler.routeRevision();
  CHECK(fixture.handler.controlRoute(fixture.control).success);
  CHECK_FALSE(fixture.handler.hasActiveRoute());
}

TEST_CASE("An old invalidation cannot roll back ownership and cleanup checks the revision", "[route_transaction]")
{
  RouteFixture fixture;
  auto old = fixture.control;
  fixture.control.operation = fixture.control.INVALIDATE;
  ++fixture.control.epoch;
  ++fixture.control.request_id;
  REQUIRE(fixture.handler.controlRoute(fixture.control).success);
  old.operation = old.INVALIDATE;
  CHECK_FALSE(fixture.handler.controlRoute(old).success);
  fixture.control.operation = fixture.control.CLEAR;
  fixture.control.expected_revision = fixture.handler.routeRevision() + 1;
  CHECK_FALSE(fixture.handler.controlRoute(fixture.control).success);
}
