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
"""Browser-driven, full-circuit session with its own clock and vehicle.

The loop reuses the simulator's actuator, road and ray model. Camera registrations
are display-only and never affect sensing, speed selection, or contact testing.
"""

from __future__ import annotations

import math
import threading
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d

from .dynamics import TICK_HZ, WHEELBASE, Vehicle, stamp
from .lap_traffic import ReturnFollower, RingTraffic
from .ring_network import RingNetwork
from .ring_scan import RingScanner
from .ring_scenes import SceneSet
from .survey import directed_strips
from .survey_extension import lap_placements
from .types import Command


def _number(value, lo, hi):
    if type(value) not in (int, float) or not lo <= value <= hi:
        raise ValueError(f"Expected a number between {lo} and {hi}")
    return float(value)


class LapSession:
    """Single-user drive, independent of /step, loaded on first use."""

    def __init__(self, root):
        self.root = Path(root)
        self.lock = threading.Lock()
        self.road = self.map_data = self.scanner = self.vehicle = None
        self.start = 2433.83
        self.reverse = False
        self.conservative = False
        self.traffic = None

    def _prepare(self):
        if self.map_data is not None:
            return
        road = self.road = RingNetwork.load(self.root)
        station, d = road.project(road.stops.mean(axis=1))
        self.stop_s = station[abs(d) < road.width]
        if not len(self.stop_s):
            raise ValueError("Ring Road stop lines unavailable")
        windows = []
        if (self.root / "scenes.json").exists():
            for key, _label, folder, direction in directed_strips(self.root):
                scenes = SceneSet(folder)
                for matrix, scale, points in lap_placements(folder, scenes):
                    # Keep the map polyline in ascending station order. The
                    # camera and render clocks still follow the original pass.
                    points = points[::direction]
                    s, lat = road.project(points[:, :2])
                    if s[-1] <= s[0]:
                        raise ValueError(f"Direction disagrees with station order in {key}")
                    height = road.sample(s, np.clip(lat, -road.width, road.width))[:, 2]
                    # Keep the display close to the fitted vertical datum of each pass.
                    # The pose and measured road surface are unchanged.
                    dz = gaussian_filter1d(points[:, 2] - height, 8.0)
                    windows.append(
                        {
                            "tile": len(windows),
                            "strip": key,
                            "direction": direction,
                            "transform": matrix[:3].tolist(),
                            "scale": scale,
                            "track": np.column_stack((points[:, :2], dz, s)).round(4).tolist(),
                        }
                    )
        evidence = road.evidence.max(axis=1)
        self.map_data = {
            "length": road.length,
            "width": road.width,
            "rotation": road.utm_rotation.tolist(),
            "stops": sorted(self.stop_s.tolist()),
            "windows": windows,
            "measured": float(road.route.lengths[evidence >= 2].sum()),
            "sections": np.column_stack(
                (road.route.s[:-1], road.xy, road.left, road.z[:, [0, 4, 8, 12, 16]], evidence)
            )
            .round(5)
            .tolist(),
            # The range and contact backend uses all cells at full resolution.
            "scenery": road.obstacles[::4].astype(float).round(2).tolist(),
            "disputed": road.unconfirmed.astype(float).round(2).tolist(),
            "start": self.start,
            "hz": TICK_HZ,
        }

    def map(self):
        with self.lock:
            self._prepare()
            return self.map_data

    def _reset(self, start, reverse, conservative, traffic):
        r = self.road
        if self.scanner is None or conservative != self.conservative:
            self.scanner = RingScanner(r, include_unconfirmed=conservative)
        self.start = start % r.length
        self.reverse = reverse
        self.conservative = conservative
        self.direction = -1 if reverse else 1
        self.offset = -self.direction * r.width * 0.5
        self.vehicle = Vehicle(r.pose(self.start, reverse=reverse), full_stop=True)
        self.station, self.lateral = self.start, self.offset
        self.progress = 0.0
        self.tick = self.stopped = self.missed = self.dwell = 0
        ahead = (self.direction * (self.stop_s - self.start)) % r.length
        self.schedule = sorted(np.where(ahead < 2.06, ahead + r.length, ahead).tolist())
        self.stop = 0
        self.traffic = RingTraffic(r, self.start, self.direction, self.stop_s) if traffic else None
        self.actors = self.traffic.actors if traffic else []
        self.follower = ReturnFollower() if traffic else None
        self.contacts = self.scanner.contacts(self.vehicle.pose, self.actors)
        if traffic and not self.contacts:
            self._sense()
        self.mode = "auto"
        self.cloud_tick = -100

    def _sense(self):
        p = self.vehicle.pose
        self.scan = self.scanner.capture(p, stamp(self.tick), self.actors)
        self.follower.observe(
            self.tick, self.road, p, self.station, self.direction, self.progress, self.scan.points
        )

    @property
    def gap(self):
        return self.schedule[self.stop] - self.progress

    def _next_stop(self):
        self.schedule[self.stop] += self.road.length
        self.stop = (self.stop + 1) % len(self.schedule)
        self.dwell = 0

    def _plan(self, p):
        r = self.road
        target = r.sample(self.station + self.direction * (4 + p.speed * 0.33), self.offset)
        dx, dy = target[0] - p.x, target[1] - p.y
        beta = math.atan2(dy, dx) - p.yaw
        steer = math.atan2(2 * WHEELBASE * math.sin(beta), math.hypot(dx, dy))
        gap = self.gap - 2.5
        speed = min(7.5, max(0.0, math.sqrt(3.6 * max(0.0, gap)) - 0.68))
        target = 0 if gap < 0.23 else speed
        if self.follower:
            target = self.follower.target(p, target)
        return Command(target, steer)

    def _advance(self, ticks, mode, steer, throttle, brake):
        r = self.road
        for _ in range(ticks):
            if self.contacts:
                break
            p = self.vehicle.pose
            if self.tick % 3 == 0:
                if self.gap < 2.06:
                    self.missed += 1
                    self._next_stop()
                elif p.speed < 1e-6 and self.gap < 2.73:
                    self.dwell += 3
                    if self.dwell >= 45:
                        self.stopped += 1
                        self._next_stop()
                else:
                    self.dwell = 0
            if mode == "manual" or self.tick % 3 == 0 or self.mode != mode:
                if mode == "manual":
                    speed = 0 if brake else 12 * throttle if throttle else max(0, p.speed - 0.15)
                    command = Command(speed, steer * 0.54)
                else:
                    command = self._plan(p)
                self.vehicle.submit(command, stamp(self.tick))
            self.mode = mode
            self.vehicle.step()
            self.tick += 1
            p = self.vehicle.pose
            station, lat = r.project([p.x, p.y])
            ds = (float(station) - self.station + r.length / 2) % r.length - r.length / 2
            self.progress += self.direction * ds
            self.station, self.lateral = float(station), float(lat)
            if self.tick % 3 == 0 or abs(self.lateral) > r.width - 0.91:
                if self.traffic and self.tick % 3 == 0:
                    self.traffic.advance(self.station, self.lateral)
                self.contacts = self.scanner.contacts(p, self.actors)
                if self.traffic and self.tick % 6 == 0 and not self.contacts:
                    self._sense()

    def _state(self, cloud):
        r = self.road
        p = self.vehicle.pose
        i = int(np.searchsorted(r.route.s[1:], self.station, side="right")) % len(r.xy)
        j = np.argmin(abs(r.lateral - self.lateral))
        z = r.sample(self.station, np.clip(self.lateral, -r.width, r.width))[2]
        path = r.sample(self.station + self.direction * np.arange(31), self.offset)
        state = {
            "tick": self.tick,
            "x": p.x,
            "y": p.y,
            "z": float(z),
            "yaw": p.yaw,
            "speed": p.speed,
            "steering": self.vehicle.steering,
            "station": self.station,
            "lateral": self.lateral,
            "index": i,
            "progress": self.progress,
            "error": (self.lateral - self.offset) * self.direction,
            "completed": max(0, int(self.progress // r.length)),
            "next_stop": self.gap,
            "stopped": self.stopped,
            "missed": self.missed,
            "holding": bool(self.dwell),
            "contacts": self.contacts,
            "evidence": int(r.evidence[i, j]),
            "conservative": self.conservative,
            "reverse": self.reverse,
            "path": path.round(4).tolist(),
        }
        if self.traffic:
            state["actors"] = [a.copy() for a in self.actors]
            state["following"] = self.follower.report()
        if cloud and self.tick - self.cloud_tick >= 6 and not self.contacts:
            scan = self.scan if self.traffic else self.scanner.capture(p, stamp(self.tick))
            pts = scan.points[:, :3]
            mask = (pts[:, 0] > -9) & (pts[:, 0] < 35) & (abs(pts[:, 1]) < 17)
            pts = pts[mask]
            self.cloud_tick = self.tick - self.tick % 6 if self.traffic else self.tick
            state["cloud"] = (
                np.rint(pts[:: max(1, len(pts) // 2200)] * 10).astype(int).ravel().tolist()
            )
        state["scan_tick"] = self.cloud_tick
        return state

    def step(self, packet):
        if not isinstance(packet, dict):
            raise ValueError("Expected a Ring Road command object")
        with self.lock:
            self._prepare()
            mode = packet.get("mode", "auto")
            reverse = packet.get("reverse", self.reverse)
            conservative = packet.get("conservative", self.conservative)
            traffic = packet.get("traffic", self.traffic is not None)
            cloud = packet.get("cloud", False)
            ticks = packet.get("ticks", 0)
            reset = packet.get("reset", False)
            start = _number(packet.get("station", self.start), 0, self.road.length)
            if (
                type(ticks) is not int
                or not 0 <= ticks <= 60
                or mode not in ("auto", "manual")
                or not all(type(v) is bool for v in (reset, reverse, conservative, cloud, traffic))
            ):
                raise ValueError("Invalid Ring Road command")
            steer = _number(packet.get("steer", 0), -1, 1)
            throttle = _number(packet.get("throttle", 0), 0, 1)
            brake = _number(packet.get("brake", 0), 0, 1)
            if self.vehicle is None or reset:
                self._reset(start, reverse, conservative, traffic)
            elif any(k in packet for k in ("station", "reverse", "conservative", "traffic")):
                raise ValueError("Moving the start or changing direction requires reset")
            self._advance(ticks, mode, steer, throttle, brake)
            return self._state(cloud)
