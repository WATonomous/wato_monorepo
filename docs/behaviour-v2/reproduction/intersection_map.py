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

"""Small controlled road/crossing in the production map projection."""

import xml.etree.ElementTree as ET
from pathlib import Path

from pyproj import Transformer

ORIGIN = (45.5017, -73.5673, 298.0)


class MapWriter:
    def __init__(self):
        self.root = ET.Element("osm", version="0.6")
        self.next_node = 10000
        self.next_way = 1000
        self.nodes = {}
        self.boundaries = {}
        self.forward = Transformer.from_crs(4326, 32618, always_xy=True)
        self.reverse = Transformer.from_crs(32618, 4326, always_xy=True)
        self.origin_e, self.origin_n = self.forward.transform(ORIGIN[1], ORIGIN[0])

    def node(self, point):
        key = tuple(round(value, 6) for value in point)
        if key in self.nodes:
            return self.nodes[key]
        value = self.next_node
        self.next_node += 1
        self.nodes[key] = value
        lon, lat = self.reverse.transform(
            self.origin_e + point[0], self.origin_n + point[1]
        )
        node = ET.SubElement(
            self.root, "node", id=str(value), lat=f"{lat:.12f}", lon=f"{lon:.12f}"
        )
        ET.SubElement(node, "tag", k="ele", v=str(ORIGIN[2] + point[2]))
        return value

    def way(self, points, way_id=None, **tags):
        key = (
            tuple(tuple(round(v, 6) for v in point) for point in points),
            tuple(sorted(tags.items())),
        )
        boundary = way_id is None and tags.get("type") == "line_thin"
        if boundary and key in self.boundaries:
            return self.boundaries[key]
        value = way_id or self.next_way
        if boundary:
            self.boundaries[key] = value
        self.next_way += 1
        way = ET.SubElement(self.root, "way", id=str(value))
        for point in points:
            ET.SubElement(way, "nd", ref=str(self.node(point)))
        for key, item in tags.items():
            ET.SubElement(way, "tag", k=key, v=str(item))
        return value

    def lane(
        self,
        lane_id,
        left,
        right,
        controls=(),
        intersection=False,
        boundary_subtype="solid",
    ):
        left_way = self.way(left, type="line_thin", subtype=boundary_subtype)
        right_way = self.way(right, type="line_thin", subtype=boundary_subtype)
        relation = ET.SubElement(self.root, "relation", id=str(lane_id))
        for way_id, role in [(left_way, "left"), (right_way, "right")]:
            ET.SubElement(relation, "member", type="way", ref=str(way_id), role=role)
        for control in controls:
            ET.SubElement(
                relation,
                "member",
                type="relation",
                ref=str(control),
                role="regulatory_element",
            )
        tags = {
            "type": "lanelet",
            "subtype": "road",
            "location": "urban",
            "one_way": "yes",
            "speed_limit": "18 km/h",
        }
        if intersection:
            tags["turn_direction"] = "straight"
        for key, item in tags.items():
            ET.SubElement(relation, "tag", k=key, v=item)

    def control(self, group, refers, stop_lines, subtype="traffic_light", **tags):
        relation = ET.SubElement(self.root, "relation", id=str(group))
        for way_id in refers:
            ET.SubElement(
                relation, "member", type="way", ref=str(way_id), role="refers"
            )
        for way_id in stop_lines:
            ET.SubElement(
                relation, "member", type="way", ref=str(way_id), role="ref_line"
            )
        for key, value in {
            "type": "regulatory_element",
            "subtype": subtype,
            **tags,
        }.items():
            ET.SubElement(relation, "tag", k=key, v=value)

    def save(self, path):
        ET.indent(self.root, space="  ")
        Path(path).write_text(ET.tostring(self.root, encoding="unicode") + "\n")


def controlled_map(path, stop_sign=False, yield_sign=False):
    writer = MapWriter()
    writer.way([(38, -1.5, 0), (38, 1.5, 0)], 602, type="stop_line")
    writer.way([(43.5, -3, 0), (46.5, -3, 0)], 603, type="stop_line")
    writer.way([(40, -3, 3.8), (40, -3, 4.2)], 402, type="traffic_light")
    writer.way([(43, 3.5, 3.8), (43, 3.5, 4.2)], 401, type="traffic_light")
    if yield_sign:
        writer.control(214, [], [602], "right_of_way")
        regulatory = writer.root.findall("relation")[-1]
        for lane_id, role in [(102, "yield"), (201, "right_of_way")]:
            ET.SubElement(
                regulatory, "member", type="relation", ref=str(lane_id), role=role
            )
    elif stop_sign:
        writer.way(
            [(37, -2.5, 1), (37, -2.5, 2)], 700, type="traffic_sign", subtype="de206"
        )
        writer.control(214, [700], [602], "traffic_sign", sign_type="stop")
    else:
        writer.control(214, [402], [602])
    writer.control(215, [401], [603])
    for lane_id, begin, end in [
        (101, 0, 20),
        (102, 20, 40),
        (103, 40, 55),
        (104, 55, 80),
    ]:
        writer.lane(
            lane_id,
            [(x, 1.5, 0) for x in range(begin, end + 1)],
            [(x, -1.5, 0) for x in range(begin, end + 1)],
            controls=[214] if lane_id == 102 else [],
            intersection=lane_id == 103,
        )
    writer.lane(
        201,
        [(43.5, y, 0) for y in range(-20, 21)],
        [(46.5, y, 0) for y in range(-20, 21)],
        controls=[215],
        intersection=True,
    )
    writer.save(path)


def manoeuvre_map(path, lane_change=False):
    writer = MapWriter()
    for lane_id, begin, end, y in [
        (101, 0, 80, 0),
        (201, 0, 80, -3.5),
        (202, 80, 160, -3.5),
    ] + ([] if lane_change else [(102, 80, 160, 0)]):
        writer.lane(
            lane_id,
            [(x, y + 1.75, 0) for x in range(begin, end + 1)],
            [(x, y - 1.75, 0) for x in range(begin, end + 1)],
            boundary_subtype="dashed",
        )
    writer.save(path)
