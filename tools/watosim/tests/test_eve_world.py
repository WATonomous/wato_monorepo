# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""EVE map projection, routing topology and ROS graph contract."""

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from watosim import eve_world


def _tags(element):
    return {e.attrib["k"]: e.attrib["v"] for e in element.findall("tag")}


def _members(element):
    return {e.attrib["role"]: e.attrib["ref"] for e in element.findall("member")}


def _read_map(metadata):
    # Independent ECEF -> tangent-plane check against the intended LocalCartesian frame.
    from pyproj import Transformer

    osm = ET.parse(metadata["map_path"]).getroot()
    lat, lon, height = metadata["origin"]
    to_ecef = Transformer.from_crs(4979, 4978, always_xy=True)
    zero = np.asarray(to_ecef.transform(lon, lat, height))
    a, b = np.deg2rad([lon, lat])
    east = [-math.sin(a), math.cos(a), 0]
    north = [-math.cos(a) * math.sin(b), -math.sin(a) * math.sin(b), math.cos(b)]
    nodes = {}
    for n in osm.findall("node"):
        xyz = to_ecef.transform(
            float(n.attrib["lon"]), float(n.attrib["lat"]), float(_tags(n)["ele"])
        )
        nodes[n.attrib["id"]] = [east, north] @ (xyz - zero)
    ways = {
        way.attrib["id"]: [ref.attrib["ref"] for ref in way.findall("nd")]
        for way in osm.findall("way")
    }
    relations = {int(r.attrib["id"]): r for r in osm.findall("relation")}
    return nodes, ways, relations


def test_spawn_relative_map_has_connected_boundaries_and_real_speed(demo_tile, tmp_path):
    from watosim.drive import Lane, TileDrive

    sim = TileDrive(demo_tile, speed=5.5)
    x = sim.mapping.route[:, 0]
    sim.lane = Lane(np.column_stack([x, np.sin(x / 10)]))
    sim.spawn = sim.lane.pose(21.0, offset=0.3)
    info = eve_world.write_map(sim, tmp_path)
    assert info["signal_id"] is None
    assert info["spawn"] == [sim.spawn.x, sim.spawn.y, sim.spawn.yaw]
    nodes, ways, relations = _read_map(info)
    assert len(relations) > 2
    assert list(relations) == info["lanelet_ids"]
    previous = {}
    centers = []
    for lane in relations.values():
        tags = _tags(lane)
        assert tags["type"] == "lanelet" and tags["subtype"] == "road"
        assert "turn_direction" not in tags  # EVE treats it as an intersection.
        assert float(tags["speed_limit"]) / 3.6 == pytest.approx(5.5)
        points = {}
        for role, ref in _members(lane).items():
            ids = ways[ref]
            if role in previous:
                assert previous[role] == ids[0]
            previous[role] = ids[-1]
            points[role] = np.array([nodes[i] for i in ids])
        left, right = points["left"], points["right"]
        assert np.all(left[:, 1] > right[:, 1])
        assert np.allclose(np.linalg.norm(left - right, axis=1), sim.mapping.width, atol=1e-5)
        assert np.allclose((left + right) / 2, points["centerline"], atol=1e-5)
        centers.extend(points["centerline"])
    # Transform the exported map and goal back to the original nonlinear road.
    x0, y0, yaw = info["spawn"]
    c, s = math.cos(yaw), math.sin(yaw)
    points = np.vstack((centers, info["goal"])) @ [[c, s], [-s, c]] + [x0, y0]
    assert np.allclose(points[:, 1], sim.lane.spline(points[:, 0]), atol=1e-5)
    assert sim.spawn.x < points[-1, 0] < sim.finish


def test_static_stop_line_has_no_runtime_signal_or_actor_state(demo_tile, tmp_path):
    from watosim.drive import TileDrive

    sim = TileDrive(demo_tile, traffic="dynamic")
    info = eve_world.write_map(sim, tmp_path)
    original = Path(info["map_path"]).read_bytes()
    nodes, ways, relations = _read_map(info)
    signal = relations[info["signal_id"]]
    assert _tags(signal) == {"type": "regulatory_element", "subtype": "traffic_light"}
    lamp = _members(signal)
    assert len(ways[lamp["refers"]]) == 2
    stop = ways[lamp["ref_line"]]
    (approach,) = [r for r in relations.values() if "regulatory_element" in _members(r)]
    refs = _members(approach)
    assert int(refs["regulatory_element"]) == info["signal_id"]
    assert stop == [ways[refs["left"]][-1], ways[refs["right"]][-1]]
    assert nodes[stop[0]][0] == pytest.approx(sim.signal["stop_x"] - sim.spawn.x)
    sim.signal["phase"] = "green"
    sim.actors = None
    sim.vehicle = None
    assert eve_world.write_map(sim, tmp_path) == info
    assert Path(info["map_path"]).read_bytes() == original
    json.dumps(info, allow_nan=False)


def test_native_lanelet2_routing(demo_tile, tmp_path):
    ll = pytest.importorskip("lanelet2", reason="Optional EVE native Lanelet2 bindings")
    from watosim.drive import TileDrive

    info = eve_world.write_map(TileDrive(demo_tile, traffic="dynamic"), tmp_path)
    projector = ll.projection.LocalCartesianProjector(ll.io.Origin(*info["origin"]))
    road = ll.io.load(info["map_path"], projector)
    rules = ll.traffic_rules.create(
        ll.traffic_rules.Locations.Germany, ll.traffic_rules.Participants.Vehicle
    )
    graph = ll.routing.RoutingGraph(road, rules)
    ids = info["lanelet_ids"]
    route = graph.getRoute(road.laneletLayer[ids[0]], road.laneletLayer[ids[-1]])
    assert [lane.id for lane in route.shortestPath()] == ids


def test_native_world_nodes_and_routing(tmp_path, monkeypatch):
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    for package in ["behaviour", "world_modeling_bringup", "prediction"]:
        directory = tmp_path / "share" / package / "config"
        directory.mkdir(parents=True)
        filename = "world_model_sim.yaml" if package == "world_modeling_bringup" else "params.yaml"
        (directory / filename).touch()
    info = {"map_path": "/tmp/test/eve_lanelets.osm", "origin": [43.4, -80.5, 300]}
    specs = eve_world.world_nodes(info)
    assert [(pkg, exe, f"{ns}/{name}") for pkg, exe, name, ns, _ in specs] == [
        ("prediction", "prediction_node", "/world_modeling/prediction_node"),
        ("world_model", "world_model_node", "/world_modeling/world_model"),
        ("costmap", "costmap_node", "/world_modeling/costmap_node"),
        ("behaviour", "behaviour_node", "/world_modeling/behaviour_node"),
    ]
    settings = {}
    for pkg, _, _, _, args in specs:
        assert args[0] == "--params-file" and Path(args[1]).is_relative_to(tmp_path)
        settings[pkg] = {value.split(":=")[0]: value.split(":=")[1] for value in args[3::2]}
    assert specs[1][-1][1] == specs[2][-1][1]
    assert settings["world_model"]["projector_type"] == "local_cartesian"
    assert settings["world_model"]["alignment_mode"] == "fixed"
    assert settings["world_model"]["origin_alt"] == "300.0"
    assert settings["world_model"]["osm_map_path"] == info["map_path"]
    assert settings["prediction"]["tracks_3d"] == "/perception/detections_3D_tracked"
    assert settings["costmap"]["pointcloud"] == "/perception/non_ground_cloud"
    assert settings["costmap"]["world_objects"] == settings["world_model"]["world_objects"]
    bt = settings["behaviour"]
    assert bt["bt_tree_file"] == "main_tree.xml"
    assert bt["goal_point"] == "/goal_point"
    assert bt["ego/odom"] == bt["ego/odom_incremental"] == "/world_modeling/slam/odometry"
    assert bt["execute_behaviour"] == "/behaviour/execute_behaviour"
    for topic in ["route_ahead", "lane_context", "lanelet_ahead"]:
        assert bt[topic] == settings["world_model"][topic] == f"lanelet/{topic}"
