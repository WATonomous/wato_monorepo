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
"""ROS 2 adapters for the real WATO tracking component and main behaviour tree."""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import replace

import numpy as np

from .dynamics import stamp
from .eve_observer import ScanMap, lamp
from .types import Pose, Scan


def _point(x, y, z=0.0):
    from geometry_msgs.msg import Point

    return Point(x=float(x), y=float(y), z=float(z))


def _stamp(msg, ns):
    msg.header.frame_id = "map"
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
    return msg


def _box(centre, size, kind, ns, state=None):
    from vision_msgs.msg import Detection3D, ObjectHypothesisWithPose

    d = _stamp(Detection3D(), ns)
    d.bbox.center.position = _point(*centre)
    d.bbox.center.orientation.w = 1.0
    d.bbox.size.x, d.bbox.size.y, d.bbox.size.z = map(float, size)
    for name in [kind] if state is None else [kind, state]:
        h = ObjectHypothesisWithPose()
        h.hypothesis.class_id = name
        h.hypothesis.score = 0.9
        h.pose.pose = d.bbox.center
        d.results.append(h)
    return d


# WATO world_model_ring_road_sim.yaml. Each zone is in base_footprint metres.
# Circle args = radius, sector args = radius and the two bearings in degrees.
ZONES = {
    "front_near": (0.0, 0.0, "circle", 10.0),
    "overtake_front": (5.0, 0.0, "rectangle", 12.0, 3.5),
    "front_far": (15.0, 0.0, "circle", 20.0),
    "left_blind_spot": (-2.0, 2.0, "sector", 10.0, 110.0, 180.0),
    "right_blind_spot": (-2.0, -2.0, "sector", 10.0, 180.0, 250.0),
    "left_lane_change_corridor": (3.0, 3.0, "rectangle", 12.5, 4.0),
    "right_lane_change_corridor": (3.0, -3.0, "rectangle", 12.5, 4.0),
}


def zones_for(pose, x, y):
    """Map a fresh tracked centre from tile coordinates into named ego zones."""
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    dx, dy = x - pose.x, y - pose.y
    x, y = c * dx + s * dy, c * dy - s * dx
    inside = []
    for name, (cx, cy, shape, *dims) in ZONES.items():
        u, v = x - cx, y - cy
        if shape == "rectangle":
            hit = abs(u) <= dims[0] / 2 and abs(v) <= dims[1] / 2
        else:
            hit = math.hypot(u, v) <= dims[0]
            if shape == "sector":
                hit = hit and dims[1] <= math.degrees(math.atan2(v, u)) % 360 <= dims[2]
        if hit:
            inside.append(name)
    return inside


def area_message(objects, p, ns):
    from world_model_msgs.msg import AreaDefinition, AreaOccupancy, AreaOccupancyInfo

    result = _stamp(AreaOccupancy(), ns)
    result.header.frame_id = "base_footprint"
    entries = {}
    for name, (cx, cy, shape, *dims) in ZONES.items():
        area = AreaDefinition(name=name, center_x=cx, center_y=cy)
        if shape == "rectangle":
            area.area_type = area.TYPE_RECTANGLE
            area.length, area.width = dims
        else:
            area.area_type = area.TYPE_CIRCLE
            area.radius = dims[0]
            if shape == "sector":
                area.area_type = area.TYPE_PARTIAL_CIRCLE
                area.start_angle, area.end_angle = map(math.radians, dims[1:])
        entry = AreaOccupancyInfo(header=result.header, name=name, area=area)
        result.areas.append(entry)
        entries[name] = entry
    for obj in objects:
        pos = obj.detection.bbox.center.position
        for name in zones_for(p, pos.x, pos.y):
            entries[name].objects.append(obj)
            entries[name].is_occupied = True
    return result


class TileRoute:
    """A directed, single-lane graph with a goal service in tile coordinates."""

    def __init__(self, sim):
        from lanelet_msgs.msg import Lanelet, LaneletWay, RegulatoryElement, Way

        self.lane = sim.lane
        self.goal = sim.finish - 1.0
        self.end = self.goal + 1.0
        self.start = sim.lane.start
        self.light = None
        self.reg = None
        cuts = [self.start, self.end]
        if sim.signal:
            # Map fixture only. No phase, timers or actor metadata cross this boundary.
            self.light = {k: sim.signal[k] for k in ("x", "y", "z", "yaw", "stop_x", "stop_y")}
            x = self.light["stop_x"]
            if not self.start + 1 < x < self.end - 5:
                raise ValueError("Signal outside available map")
            cuts[1:1] = [x, x + 5.0]
        self.cuts = cuts
        self.parts = []
        for i, (a, b) in enumerate(zip(cuts[:-1], cuts[1:], strict=True)):
            segment = Lanelet(
                id=100 + i,
                lanelet_type="road",
                turn_direction="straight",
                speed_limit_mps=sim.speed,
                is_intersection=i == 1,
            )
            xx = np.linspace(a, b, math.ceil(b - a) + 1)
            for x in xx:
                y = self.lane.pose(x).y
                segment.left_boundary.append(_point(x, y + 1.75))
                segment.right_boundary.append(_point(x, y - 1.75))
                segment.centerline.append(_point(x, y))
                segment.centerline_curvature.append(0.0)
            if i < len(cuts) - 2:
                segment.successor_ids = [101 + i]
            if i == 0 and self.light:
                mark = Way(id=302, points=[segment.left_boundary[-1], segment.right_boundary[-1]])
                coord = _point(self.light["x"], self.light["y"], self.light["z"] + 3.2)
                self.reg = RegulatoryElement(
                    id=300,
                    subtype="traffic_light",
                    refers=[Way(id=301, points=[coord])],
                    ref_lines=[LaneletWay(way=mark, lanelet_ids=[segment.id])],
                )
                segment.regulatory_elements = [self.reg]
            self.parts.append(segment)
        self.current = 0
        self.ready = False

    def set_goal(self, point):
        x, y = point.x, point.y
        if not self.cuts[self.current] <= x <= self.end or not abs(y - self.lane.pose(x).y) < 1.8:
            return False
        self.final = min(len(self.parts) - 1, int(np.searchsorted(self.cuts[1:], x)))
        self.ready = True
        return True

    def context(self, p, ns):
        from lanelet_msgs.msg import CurrentLaneContext, LaneletAhead, RouteAhead

        i = self.current = min(len(self.parts) - 1, int(np.searchsorted(self.cuts[1:], p.x)))
        parts = self.parts[i : self.final + 1] if self.ready else []
        ahead = _stamp(RouteAhead(), ns)
        ahead.lanelets = parts
        ahead.ids = [x.id for x in parts]
        ahead.has_active_route = bool(parts)
        ahead.total_distance_m = max(0.0, self.end - p.x)
        ctx = _stamp(CurrentLaneContext(), ns)
        ctx.current_lanelet = self.parts[i]
        ctx.arc_length = max(0.0, p.x - self.cuts[i])
        ctx.distance_to_lanelet_end_m = max(0.0, self.cuts[i + 1] - p.x)
        ctx.distance_to_traffic_light_m = ctx.distance_to_stop_line_m = (
            ctx.distance_to_intersection_m
        ) = ctx.distance_to_lanelet_end_m if self.light and not i else -1.0
        ctx.distance_to_yield_m = -1.0
        ctx.lateral_offset = float(self.lane.error(p))
        ctx.heading_error = p.yaw - self.lane.pose(p.x).yaw
        ctx.upcoming_lanelet_ids = ahead.ids[1:]
        ctx.upcoming_lanelet_distances_m = [
            self.cuts[j] - p.x for j in range(i + 1, i + len(parts))
        ]
        near = _stamp(LaneletAhead(), ns)
        near.lanelets = self.parts
        near.current_lanelet_id = self.parts[i].id
        near.radius_m = 150.0
        return ctx, ahead, near


class Eve:
    def __init__(self, node):
        from behaviour_msgs.msg import ExecuteBehaviour, SpeedBehaviour
        from costmap_msgs.srv import DespawnWall, SpawnWall
        from geometry_msgs.msg import PointStamped
        from lanelet_msgs.msg import CurrentLaneContext, LaneletAhead, RouteAhead
        from lanelet_msgs.srv import GetShortestRoute, SetRoute
        from nav_msgs.msg import Odometry
        from std_srvs.srv import Trigger
        from vision_msgs.msg import Detection3DArray
        from world_model_msgs.msg import AreaOccupancy, WorldObjectArray

        self.pub = {
            k: node.create_publisher(t, "/" + k, 5)
            for k, t in (
                ("input_detections", Detection3DArray),
                ("world_modeling/world_objects_enriched", WorldObjectArray),
                ("world_modeling/area_occupancy", AreaOccupancy),
                ("lane_context", CurrentLaneContext),
                ("lanelet_ahead", LaneletAhead),
                ("route_ahead", RouteAhead),
                ("goal_point", PointStamped),
                ("ego/odom", Odometry),
                ("ego/odom_incremental", Odometry),
            )
        }
        node.create_subscription(ExecuteBehaviour, "/eve/decision", self.decision, 10)
        node.create_subscription(SpeedBehaviour, "/eve/speed", self.speed, 10)
        node.create_subscription(Detection3DArray, "/output_tracks", self.track, 10)
        for name, t, cb in [
            ("set_route", SetRoute, self.goal),
            ("get_shortest_route", GetShortestRoute, self.shortest),
            ("spawn_wall", SpawnWall, self.spawn),
            ("despawn_wall", DespawnWall, self.despawn),
            ("clear_walls", Trigger, self.clear),
        ]:
            node.create_service(t, "/world_modeling/" + name, cb)
        self.count = Counter()
        self.events = []
        self.last = {}
        self.walls = {}
        self.route = None
        self.tick = 0
        self.last_fix = self.last_cam = self.seg_ns = self.last_bt = self.last_tracks = -10000
        self.mode = "standby"
        self.preferred = []
        self.tracks = []
        self.light = "unknown"
        self.committed = False
        self.braking_for_light = False
        self.green_frames = 0
        self.goal_sent = -10000
        self.residual = []
        self.corrected = []
        self.dead = []
        self.raw = None

    def log(self, key, value):
        self.count[key] += 1
        if self.last.get(key) != value:
            self.last[key] = value
            self.events.append({"tick": self.tick, "channel": key, "value": value})

    def goal(self, req, res):
        self.count["route_requests"] += 1
        if self.route and self.route.set_goal(req.goal_point):
            res.success = True
            res.current_lanelet_id = self.route.parts[self.route.current].id
            res.goal_lanelet_id = self.route.parts[self.route.final].id
        else:
            res.error_message = "Goal not on this tile route"
        return res

    def shortest(self, req, res):
        if self.route and self.route.ready:
            res.lanelets = self.route.parts[self.route.current : self.route.final + 1]
            res.success = bool(res.lanelets)
            res.transitions = [0] * max(0, len(res.lanelets) - 1)
            res.total_length_m = (
                self.route.cuts[self.route.final + 1] - self.route.cuts[self.route.current]
            )
            self.count["routes_served"] += 1
        return res

    def spawn(self, req, res):
        self.count["spawn_wall"] += 1
        res.wall_id = self.count["spawn_wall"]
        self.walls[res.wall_id] = req.pose.pose.position.x
        res.success = True
        self.log("wall", True)
        return res

    def despawn(self, req, res):
        self.count["despawn_wall"] += 1
        res.success = self.walls.pop(req.wall_id, None) is not None
        self.log("wall", bool(self.walls))
        return res

    def clear(self, req, res):
        self.walls.clear()
        self.log("wall", False)
        res.success = True
        return res

    def decision(self, msg):
        self.mode = msg.behaviour
        self.preferred = list(msg.preferred_lanelet_ids)
        self.last_bt = self.tick
        self.log("behaviour", self.mode)

    def speed(self, msg):
        self.log("speed_behaviour", msg.speed_behaviour)

    def track(self, msg):
        self.last_tracks = self.tick
        self.tracks = msg.detections
        self.count["track_batches"] += 1
        self.count["tracked_boxes"] += len(msg.detections)

    def correct(self, sim, prior):
        from .dynamics import propagate

        self.tick = sim.tick
        if self.route is None:
            self.route = TileRoute(sim)
            self.matcher = ScanMap(sim.lidar.obstacles, sim.lidar.edge, sim.lidar.terrain.height)
            # Offset the known map spawn so correction is measurable.
            prior = Pose(prior.x + 0.24, prior.y - 0.18, prior.yaw + 0.006, prior.speed)
            self.raw = prior
        else:
            self.raw = propagate(self.raw, sim.imu, 1 / 60.0)
        if sim.last_scan.time_ns == stamp(sim.tick):
            result = self.matcher.register(prior, sim.last_scan.points)
            if result.accepted:
                prior = result.pose
                self.count["aligned_scans"] += 1
                self.residual.append(result.residual)
                self.last_fix = self.tick
            else:
                self.count["rejected_scans"] += 1
        # Ground truth used only for diagnostics after producing the estimate.
        actual = sim.vehicle.pose
        self.dead.append(math.hypot(actual.x - self.raw.x, actual.y - self.raw.y))
        self.corrected.append(math.hypot(actual.x - prior.x, actual.y - prior.y))
        return prior

    def observe(self, sim, images, segmented):
        from world_model_msgs.msg import WorldObject

        ns = stamp(self.tick)
        r = self.route
        p = sim.estimate
        if r.light and "front" in images:
            self.light = lamp(images["front"], p, self.matcher.height(p.x, p.y), r.light)
            self.green_frames = (
                (self.green_frames if self.tick - self.last_cam <= 12 else 0) + 1
                if self.light == "green"
                else 0
            )
            self.last_cam = self.tick
            self.log("camera", self.light)
        if segmented is not None and segmented[0] > self.seg_ns:
            self.seg_ns, q, xyz = segmented
            heights = sim.lidar.above_ground(q, Scan(self.seg_ns, xyz))
            boxes = self.matcher.boxes(q, xyz, heights)
            batch = _stamp(self.pub["input_detections"].msg_type(), self.seg_ns)
            batch.detections = [_box(c, s, k, self.seg_ns) for c, s, k in boxes]
            self.pub["input_detections"].publish(batch)
            self.count["clustered_scans"] += 1
            self.count["detected_boxes"] += len(boxes)
        if self.tick % 3:
            return
        ctx, ahead, near = r.context(p, ns)
        # This map has one regulated stop line. A signal that left the field
        # of view can cause a second wall request during a committed crossing.
        # Retire the tile's temporary walls only after that line is behind us.
        if self.committed and r.current > 0 and self.walls:
            self.count["walls_passed"] += len(self.walls)
            self.walls.clear()
            self.log("wall", False)
        for key, value in zip(
            ("lane_context", "route_ahead", "lanelet_ahead"), (ctx, ahead, near), strict=True
        ):
            self.pub[key].publish(value)
        for name in ("ego/odom", "ego/odom_incremental"):
            msg = _stamp(self.pub[name].msg_type(), ns)
            msg.child_frame_id = "base_footprint"
            msg.pose.pose.position = _point(p.x, p.y)
            msg.pose.pose.orientation.w = math.cos(p.yaw / 2)
            msg.pose.pose.orientation.z = math.sin(p.yaw / 2)
            msg.twist.twist.linear.x = p.speed
            self.pub[name].publish(msg)
        goal = self.pub["goal_point"]
        if (
            not self.count["routes_served"]
            and goal.get_subscription_count()
            and self.tick - self.goal_sent >= 60
        ):
            g = _stamp(goal.msg_type(), ns)
            g.point = _point(r.goal, r.lane.pose(r.goal).y)
            goal.publish(g)
            self.goal_sent = self.tick
            self.count["goals_sent"] += 1
        obj = self.pub["world_modeling/world_objects_enriched"]
        arr = _stamp(obj.msg_type(), ns)
        if self.tick - self.last_tracks <= 21:
            for det in self.tracks:
                o = _stamp(WorldObject(), ns)
                o.detection = det
                pos = det.bbox.center.position
                if abs(r.lane.pose(pos.x).y - pos.y) < 1.8:
                    j = min(len(r.parts) - 1, int(np.searchsorted(r.cuts[1:], pos.x)))
                    if r.start <= pos.x <= r.end:
                        o.lanelet_ahead.current_lanelet_id = r.parts[j].id
                arr.objects.append(o)
        if self.tick - self.last_tracks <= 21:
            occupancy = area_message(arr.objects, p, ns)
            self.pub["world_modeling/area_occupancy"].publish(occupancy)
            self.count["area_updates"] += 1
            for region in occupancy.areas:
                if region.is_occupied:
                    self.count["occupied_" + region.name] += 1
        if r.light and self.light != "unknown" and self.tick - self.last_cam <= 12:
            o = _stamp(WorldObject(), ns)
            o.regulatory_element = r.reg
            o.matched_way_id = 301
            o.detection = _box(
                [r.light["x"], r.light["y"], r.light["z"] + 3.2],
                [0.35, 0.55, 1.5],
                "traffic_light",
                ns,
                self.light,
            )
            arr.objects.append(o)
        obj.publish(arr)

    def gate(self, sim):
        p = sim.estimate
        reason = self.reason(p)
        if reason:
            self.log("hold", reason)
            sim.plan = replace(sim.plan, target_speed=0.0, reason=reason)
        elif self.last.get("hold"):
            self.log("hold", "")
        return not reason

    def reason(self, p):
        if self.tick - self.last_fix > 18:
            return "waiting for scan localization"
        if (
            not self.count["routes_served"]
            or self.tick - self.last_bt > 24
            or self.mode not in ("follow route", "follow lane", "lane_following")
        ):
            return "waiting for WATO behaviour"
        if self.tick - self.last_tracks > 21:
            return "waiting for WATO tracking"
        if self.route.light and not self.committed:
            distance = self.route.light["stop_x"] - p.x
            release = (
                self.light == "green"
                and self.green_frames >= 2
                and self.tick - self.last_cam <= 12
                and not self.walls
            )
            if release:
                self.braking_for_light = False
                if distance < 6.5:
                    self.committed = True
            elif self.braking_for_light or distance < 6.1 + 0.24 * p.speed + p.speed**2 / 10:
                # A decelerating vehicle's braking envelope shrinks. Keep the
                # stop latched until both fresh camera evidence and BT agree.
                self.braking_for_light = True
                return "WATO stop wall" if self.walls else "camera signal hold"
        return ""

    def report(self):
        def rms(a):
            return float(np.sqrt(np.mean(np.square(a)))) if a else None

        return {
            "counts": dict(self.count),
            "events": self.events,
            "open_walls": len(self.walls),
            "uncorrected_rmse_m": rms(self.dead),
            "map_matched_rmse_m": rms(self.corrected),
            "median_residual_m": float(np.median(self.residual)) if self.residual else None,
            "initial_bias_m": [0.24, -0.18],
            "initial_bias_rad": 0.006,
            "source": "lidar_map_camera_main_tree",
        }
