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
"""Build a local Lanelet2 corridor and launch the actual EVE world-model stack.

The only scenario inputs here are static road geometry, the optional fixed signal
installation, the speed setting and the initial spawn. EVE derives its route,
obstacles, traffic-light state and virtual walls from its own runtime interfaces.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from itertools import count
from pathlib import Path

import numpy as np


def _tags(element, **tags):
    for key, value in tags.items():
        ET.SubElement(element, "tag", k=key, v=value)


def _member(element, ref, role, kind="way"):
    ET.SubElement(element, "member", type=kind, ref=ref, role=role)


def _stations(start, end, fixture):
    """Share endpoints between successive lanelets and end an approach at its stop bar."""
    cuts = [start, end]
    if fixture is not None:
        stop = fixture["stop_x"]
        if not start < stop < end:
            raise ValueError("Signal stop line outside mapped corridor")
        cuts.insert(1, stop)
        if stop + 7 < end:
            cuts.insert(2, stop + 7)
    edges = [start]
    for a, b in zip(cuts[:-1], cuts[1:], strict=True):
        edges.extend(np.linspace(a, b, math.ceil((b - a) / 20) + 1)[1:])
    points = [start]
    indices = [0]
    for a, b in zip(edges[:-1], edges[1:], strict=True):
        points.extend(np.linspace(a, b, math.ceil(b - a) + 1)[1:])
        indices.append(len(points) - 1)
    return np.asarray(points), indices


def write_map(sim, directory: Path) -> dict:
    """Export the tile's forward lane in Eidos' initial, yaw-zero map frame.

    LocalCartesian is used as an invertible transport for the local coordinates.
    The origin is georeferenced but axes are aligned with spawn heading, so this
    is a simulation map and must not be used as a surveyed WGS84 road map.
    """
    from pyproj import Transformer
    from pyproj.enums import TransformDirection

    spawn = sim.spawn
    c, s = math.cos(spawn.yaw), math.sin(spawn.yaw)
    z0 = float(sim.terrain.height(spawn.x, spawn.y))
    origin = sim.mapping.gps(spawn.x, spawn.y, z0)
    projection = Transformer.from_pipeline(
        "+proj=pipeline +step +proj=unitconvert +xy_in=deg +xy_out=rad "
        "+step +proj=cart +ellps=WGS84 +step +proj=topocentric +ellps=WGS84 "
        f"+lat_0={origin[0]} +lon_0={origin[1]} +h_0={origin[2]}"
    )

    def local(x, y):
        dx, dy = x - spawn.x, y - spawn.y
        return c * dx + s * dy, c * dy - s * dx

    osm = ET.Element("osm", version="0.6", generator="WATOSim")
    identifiers = count(1)

    def nodes(x, y, z):
        lon, lat, ele = projection.transform(
            *local(x, y), z - z0, direction=TransformDirection.INVERSE
        )
        if not np.isfinite([lat, lon, ele]).all():
            raise ValueError("Lanelet geometry outside the terrain or projection")
        refs = []
        for a, b, h in zip(lat, lon, ele, strict=True):
            ref = str(next(identifiers))
            node = ET.SubElement(osm, "node", id=ref, lat=f"{a:.12f}", lon=f"{b:.12f}")
            _tags(node, ele=f"{h:.6f}")
            refs.append(ref)
        return refs

    def way(refs, **tags):
        ref = str(next(identifiers))
        line = ET.SubElement(osm, "way", id=ref)
        for node in refs:
            ET.SubElement(line, "nd", ref=node)
        _tags(line, **tags)
        return ref

    fixture = sim.traffic.world.fixture if sim.traffic.world is not None else None
    x, edges = _stations(sim.lane.start, sim.lane.end, fixture)
    y = sim.lane.spline(x)
    yaw = np.arctan(sim.lane.spline(x, 1))
    half = sim.mapping.width * 0.5
    lines = {}
    for role, offset in (("left", half), ("centerline", 0), ("right", -half)):
        u, v = x - offset * np.sin(yaw), y + offset * np.cos(yaw)
        lines[role] = nodes(u, v, sim.terrain.height(u, v))

    regulatory_id = None
    if fixture is not None:
        # Only the fixed installation goes on the map. Signal colors must be sensed.
        bar = int(np.searchsorted(x, fixture["stop_x"]))
        across = np.array([-0.18, 0.18])
        lamp = nodes(
            fixture["x"] - across * math.sin(fixture["yaw"]),
            fixture["y"] + across * math.cos(fixture["yaw"]),
            np.full(2, fixture["z"] + 3.2),
        )
        signal_line = way(lamp, type="traffic_light", subtype="red_yellow_green")
        stop_line = way([lines["left"][bar], lines["right"][bar]], type="stop_line")
        regulatory_id = str(next(identifiers))
        control = ET.Element("relation", id=regulatory_id)
        _member(control, signal_line, "refers")
        _member(control, stop_line, "ref_line")
        _tags(control, type="regulatory_element", subtype="traffic_light")

    lanelets = []
    for start, end in zip(edges[:-1], edges[1:], strict=True):
        lane = ET.Element("relation", id=str(next(identifiers)))
        for role, refs in lines.items():
            tags = {} if role == "centerline" else {"type": "line_thin", "subtype": "solid"}
            _member(lane, way(refs[start : end + 1], **tags), role)
        if regulatory_id is not None and end == bar:
            _member(lane, regulatory_id, "regulatory_element", "relation")
        _tags(
            lane,
            type="lanelet",
            subtype="road",
            location="urban",
            one_way="yes",
            speed_limit=f"{sim.speed * 3.6:.8g}",  # Lanelet2 defaults to km/h.
        )
        if regulatory_id is not None and start == bar:
            _tags(lane, turn_direction="straight")
        lanelets.append(lane)
    if regulatory_id is not None:
        osm.append(control)
    osm.extend(lanelets)
    directory.mkdir(parents=True, exist_ok=True)
    path = (directory / "eve_lanelets.osm").resolve()
    ET.indent(osm)
    ET.ElementTree(osm).write(path, encoding="utf-8", xml_declaration=True)
    goal = sim.lane.pose(sim.finish - 1.0)
    return {
        "map_path": str(path),
        "spawn": [spawn.x, spawn.y, spawn.yaw],
        "origin": list(origin),
        "goal": list(local(goal.x, goal.y)),
        "lanelet_ids": [int(lane.attrib["id"]) for lane in lanelets],
        "width_m": sim.mapping.width,
        "speed_limit_mps": sim.speed,
        "signal_id": int(regulatory_id) if regulatory_id is not None else None,
    }


def _config(package, filename="params.yaml"):
    """Use installed EVE parameters, with a source fallback for partial colcon builds."""
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if prefix:
            config = Path(prefix) / "share" / package / "config" / filename
            if config.is_file():
                return str(config)
    location = Path(__file__).resolve().parent / "../../../src/world_modeling" / package
    if package == "behaviour":
        location = location / package
    path = (location / "config" / filename).resolve()
    if not path.is_file():
        raise FileNotFoundError(f"Missing EVE {package} config: {path}")
    return str(path)


def world_nodes(metadata):
    """ROS process specifications. Only the first three nodes are lifecycle managed."""
    shared = _config("world_modeling_bringup", "world_model_sim.yaml")
    lat, lon, alt = metadata["origin"]

    def spec(package, executable, name, config, remaps, params=None):
        args = ["--params-file", config]
        for key, value in (params or {}).items():
            args.extend(["-p", f"{key}:={value}"])
        for source, target in remaps.items():
            args.extend(["-r", f"{source}:={target}"])
        return package, executable, name, "/world_modeling", args

    return [
        spec(
            "prediction",
            "prediction_node",
            "prediction_node",
            _config("prediction"),
            {
                "tracks_3d": "/perception/detections_3D_tracked",
                "ego_pose": "/localization/pose",
                "lanelet_ahead": "lanelet/lanelet_ahead",
            },
        ),
        spec(
            "world_model",
            "world_model_node",
            "world_model",
            shared,
            {
                "world_objects": "world_objects_enriched",
                "lane_context": "lanelet/lane_context",
                "map_visualization": "lanelet/map_visualization",
                "route_ahead": "lanelet/route_ahead",
                "lanelet_ahead": "lanelet/lanelet_ahead",
            },
            {
                "osm_map_path": metadata["map_path"],
                "projector_type": "local_cartesian",
                "alignment_mode": "fixed",
                "origin_lat": float(lat),
                "origin_lon": float(lon),
                "origin_alt": float(alt),
            },
        ),
        spec(
            "costmap",
            "costmap_node",
            "costmap_node",
            shared,
            {
                "world_objects": "world_objects_enriched",
                "pointcloud": "/perception/non_ground_cloud",
                "footprint": "costmap_footprint",
            },
        ),
        spec(
            "behaviour",
            "behaviour_node",
            "behaviour_node",
            _config("behaviour"),
            {
                "execute_behaviour": "/behaviour/execute_behaviour",
                "speed_behaviour": "/behaviour/speed_behaviour",
                "route_ahead": "lanelet/route_ahead",
                "lanelet_ahead": "lanelet/lanelet_ahead",
                "lane_context": "lanelet/lane_context",
                "world_objects": "world_objects_enriched",
                "goal_point": "/goal_point",
                "ego/odom": "/world_modeling/slam/odometry",
                "ego/odom_incremental": "/world_modeling/slam/odometry",
            },
            {"bt_tree_file": "main_tree.xml"},
        ),
    ]
