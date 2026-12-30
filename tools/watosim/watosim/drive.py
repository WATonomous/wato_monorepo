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
"""Closed loop on a measured local road tile. The recording is never a motion source."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d

from .conditions import weather_at, weather_profile
from .dynamics import TICK_HZ, Vehicle, limit, stamp
from .types import Body, Command, Frame, Imu, Plan, Pose, Scan


def finite(x):
    x = float(x)
    if not math.isfinite(x):
        raise ValueError("Non-finite driver input")
    return x


def steer_to(p, path, wheelbase=2.57):
    """Pure pursuit in world coordinates from the current state estimate."""
    look = limit(2.4 + 0.54 * p.speed, 4.2, 8.0)
    rel = np.asarray(path) - [p.x, p.y]
    i = np.argmin(np.abs(np.linalg.norm(rel, axis=1) - look))
    dx, dy = rel[i]
    side = -math.sin(p.yaw) * dx + math.cos(p.yaw) * dy
    return limit(math.atan2(2 * wheelbase * side, max(dx * dx + dy * dy, 1.0)), -0.42, 0.42)


class Lane:
    def __init__(self, route):
        points = np.asarray(route, dtype=float)
        if len(points) < 4 or not np.isfinite(points).all() or np.any(np.diff(points[:, 0]) <= 0):
            raise ValueError("The tile needs an ordered, forward lane")
        x, y = points[:, :2].T
        xx = np.linspace(x[0], x[-1], max(10, int(np.ptp(x) * 4)))
        yy = np.interp(xx, x, y)
        self.spline = CubicSpline(xx, gaussian_filter1d(yy, 5.0, mode="nearest"))
        self.start = float(xx[0])
        self.end = float(xx[-1])

    def pose(self, x, offset=0.0, speed=0.0):
        return Pose(float(x), float(self.spline(x)) + offset, math.atan(self.spline(x, 1)), speed)

    def error(self, p):
        ref = self.pose(p.x)
        return (p.y - ref.y) * math.cos(ref.yaw)

    def path(self, p, offset=0.0):
        # Cubic Hermite blend into the reference lane or the requested lateral offset.
        blend = max(8.0, p.speed * 1.45)
        # Extrapolating the cubic beyond the last mapped point can curve off road.
        horizon = max(0.0, min(32.0, self.end - p.x))
        s = np.linspace(0.0, horizon, math.ceil(horizon) + 1)
        x = p.x + s
        u = np.minimum(s / blend, 1.0)
        bias = p.y - float(self.spline(p.x)) - offset
        slope = math.tan(limit(p.yaw, -0.85, 0.85)) - self.spline(p.x, 1)
        y = (
            self.spline(x)
            + offset
            + bias * (1.0 - u) ** 2 * (1.0 + 2.0 * u)
            + blend * slope * u * (1.0 - u) ** 2
        )
        return np.column_stack([x, y])


def corridor_distance(pose, points, heights, path):
    """First supported, elevated obstacle in the next 32 m of the planned corridor."""
    if len(points) == 0:
        return None
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    x = pose.x + points[:, 0] * c - points[:, 1] * s
    y = pose.y + points[:, 0] * s + points[:, 1] * c
    offset = y - np.interp(x, path[:, 0], path[:, 1])
    good = (
        (heights > 0.27)
        & (heights < 2.12)
        & (x > pose.x + 1.8)
        & (x < path[-1, 0])
        & (abs(offset) < 1.1)
    )
    d = x[good] - pose.x
    if len(d) < 3:
        return None
    # Three returns in a 1 m depth band reject isolated points.
    d.sort()
    ids = np.flatnonzero(d[2:] - d[:-2] < 1.0)
    return float(d[ids[0]]) if len(ids) else None


def _obstacle_distance(speed):
    return 4.6 + 0.22 * speed + speed**2 / 10.0


class TileDrive:
    def __init__(
        self,
        tile,
        *,
        physics="bicycle",
        speed=8.0,
        start=27.0,
        initial_speed=0.0,
        offset=0.0,
        barrier=None,
        traffic="off",
        forecast=False,
        seed=0,
        mesh_lidar=False,
        environment=None,
        sensors=None,
    ):
        from .tile_lidar import TileLidar
        from .tile_map import TileMap

        self.tile = Path(tile)
        self.mapping = TileMap(self.tile)
        self.lane = Lane(self.mapping.route)
        self.speed = finite(speed)
        self.physics = physics
        if not (0 < self.speed <= 13.0 and 0 <= initial_speed <= 13 and abs(offset) <= 2):
            raise ValueError("Speed or offset outside tile limits")
        self.finish = min(132.0, self.lane.end - 3)
        if not max(self.lane.start + 3.0, 15.0) <= start < self.finish - 4:
            raise ValueError("Start outside the usable lane")
        self.barrier = None
        if barrier is not None:
            from .terrain import Terrain

            if not start + 6.0 < barrier < self.finish:
                raise ValueError("Place the barrier farther ahead on this tile")
            b = self.lane.pose(barrier)
            surface = Terrain.load(self.tile / "terrain.npz")
            self.barrier = (b.x, b.y, float(surface.height(b.x, b.y)), 0.52, 2.45, 1.05)
        self.lidar = TileLidar(self.tile, barrier=self.barrier)
        self.lidar.mesh_actors = mesh_lidar
        self.terrain = self.lidar.terrain
        self.spawn = self.lane.pose(start, offset, initial_speed)
        from .conditions import sensors as validate_sensors

        if type(seed) is not int or not 0 <= seed <= 2**32 - 1:
            raise ValueError("Seed outside the unsigned 32 bit range")
        self.start_offset = offset
        self.weather_profile = weather_profile(environment)
        self.sensors = validate_sensors(sensors)
        self.seed = seed
        self.traffic_source = traffic
        self.forecast_enabled = forecast
        self.reset()

    @property
    def scan_period(self):
        return TICK_HZ // self.sensors["lidar_hz"]

    @property
    def camera_period(self):
        return TICK_HZ // self.sensors["camera_hz"]

    def config(self):
        return {
            "physics": self.physics,
            "start": self.spawn.x,
            "speed": self.speed,
            "initial_speed": self.spawn.speed,
            "offset": self.start_offset,
            "seed": self.seed,
            "traffic": self.traffic.world.spec if self.traffic.world else self.traffic_mode,
            "sensors": self.sensors,
            "environment": self.weather_profile,
            "forecast": self.forecast_enabled,
            "barrier": self.barrier[0] if self.barrier else None,
            "mesh_lidar": self.lidar.mesh_actors,
        }

    def reset(self, *, traffic=None):
        from .gap_control import GapControl
        from .tile_traffic import Traffic

        mode = self.traffic_source if traffic is None else traffic
        self.traffic = Traffic(self.lane, self.terrain, mode, seed=self.seed)
        self.traffic_source = mode
        self.traffic_mode = self.traffic.mode
        self.gaps = {False: GapControl(), True: GapControl()}
        self.forecast = None
        self.predictions = {}
        if self.forecast_enabled:
            from .tile_forecast import ForecastMetrics, TileForecast

            self.predictor = TileForecast(self.tile)
            self.metrics = ForecastMetrics()
        if self.physics == "chrono":
            from .chrono_vehicle import ChronoVehicle

            self.vehicle = ChronoVehicle(self.spawn, terrain=self.terrain)
        elif self.physics == "bicycle":
            self.vehicle = Vehicle(self.spawn, full_stop=True)
        else:
            raise ValueError("Unknown physics")
        self.tick = 0
        self.imu = Imu(0.0, 0.0)
        self.distance = 0.0
        self.finished = ""
        self.contacts = ()
        self.last_scan = None
        self.near = None
        self.stop = False
        self.stop_reason = ""
        self.cmd = Command(0.0, 0.0)
        self.override_count = 0
        self.interventions = 0
        self._last_control = "auto"
        self.plan = Plan((), 0.0, "starting")
        self.plan_line = self.lane.path(self.spawn)
        self.sample()

    def sample(self):
        self.environment = weather_at(self.weather_profile, self.tick)
        p = self.vehicle.pose
        self.estimate = Pose(p.x, p.y, p.yaw, p.speed)
        height = float(self.terrain.height(p.x, p.y))
        if not math.isfinite(height):
            raise RuntimeError("Outside measured surface")
        self.z = height
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        n = self.terrain.normal(p.x, p.y)
        grade = math.atan2(-n[0] * c - n[1] * s, n[2])
        bank = math.atan2(n[0] * s - n[1] * c, n[2])
        self.pitch = float(getattr(self.vehicle, "pitch", grade))
        self.roll = float(getattr(self.vehicle, "roll", bank))
        self.actors = self.traffic.at(self.tick / TICK_HZ, ego=p)
        self.signal = self.traffic.signal
        self.contacts = tuple(self.lidar.contacts(p, self.actors))
        if self.contacts:
            self.finished = "contact"
        if p.x >= self.finish or p.x <= self.lane.start + 1.0:
            self.finished = "end"
        if abs(self.lane.error(p)) > 6 or abs(p.yaw) > 1.1:
            self.finished = "coverage"
        if not self.terrain.observed(p.x, p.y):
            self.finished = "coverage"
        if self.tick % self.scan_period == 0:
            surfaces = self.actors
            if self.lidar.mesh_actors and self.signal:
                from .actor_render import signal_actors

                surfaces = [*self.actors, signal_actors(self.signal)[0]]
            from .conditions import measured

            self.last_scan = measured(
                self.lidar.capture(p, stamp(self.tick), surfaces),
                self.sensors,
                self.environment,
                self.seed,
                self.tick,
            )
            self.scan_pose = p
            self.scan_heights = self.lidar.above_ground(p, self.last_scan)
            if self.forecast_enabled:
                self.metrics.update(
                    self.predictions.pop(self.tick - 24, None),
                    self.last_scan,
                    p,
                    self.scan_heights,
                    moving=self.actors,
                )
                self.forecast = self.predictor.update(self.last_scan, p, self.scan_heights)
                if self.forecast is not None:
                    self.predictions[self.tick] = self.predictor.latest
        self.plan_line = self.lane.path(self.estimate)
        self.update_plan()

    def update_plan(self, offset=0.0, segmented=None):
        p = self.estimate
        self.plan_line = self.lane.path(p, offset)
        q, points, h = (
            (self.scan_pose, self.last_scan.points, self.scan_heights)
            if segmented is None
            else segmented[:3]
        )
        self.near = corridor_distance(q, points, h, self.plan_line)
        if self.near is not None:
            self.near = max(0.0, self.near + q.x - p.x)
        tracker = self.gaps[segmented is not None]
        ns = self.last_scan.time_ns if segmented is None else segmented[3]
        if self.finish - p.x < 2.0 + 0.42 * p.speed + p.speed**2 / 7.0:
            self.stop_reason = "end of tile"
        if self.stop_reason == "end of tile":
            # Keep the end stop latched as the braking distance drops toward zero.
            target, reason = 0.0, self.stop_reason
        elif not len(self.last_scan.points):
            # Empty non-ground output may be legitimate. An empty source scan
            # cannot establish clearance in either the raw or segmented stream.
            for gap in self.gaps.values():
                gap.empty = 0
                gap.confirmed_clear(self.last_scan.time_ns, False)
            target, reason = 0.0, "waiting for LiDAR"
        elif self.traffic_mode != "off":
            if ns > tracker.last_ns:
                tracker.observe_sides(ns, q, points, h, self.plan_line)
            tracker.observe(ns, None if self.near is None else p.x + self.near)
            target, reason = tracker.plan(p, self.near, self.speed)
            if not getattr(self, "measured_signals", False) and getattr(self, "signal", None):
                target, reason = self.traffic.obey_signal(p, target, reason)
            self.stop_reason = ""
        else:
            clear = tracker.confirmed_clear(
                ns, self.near is None or self.near > _obstacle_distance(max(p.speed, self.speed))
            )
            if self.near is not None and self.near < _obstacle_distance(p.speed):
                self.stop_reason = "obstacle"
            elif clear:
                self.stop_reason = ""
            target = 0.0 if self.stop_reason else self.speed
            reason = self.stop_reason or "follow lane"
        self.stop = bool(self.stop_reason)
        self.plan = Plan(tuple(map(tuple, self.plan_line)), target, reason)

    def control(
        self, mode="auto", steer=0.0, throttle=0.0, brake=0.0, target_offset=0.0, external=None
    ):
        p = self.estimate
        if target_offset:
            self.update_plan(target_offset)
        if external is not None:
            self.cmd = external
        elif mode == "auto":
            self.cmd = Command(
                self.plan.target_speed,
                steer_to(p, self.plan_line, 2.776 if self.physics == "chrono" else 2.57),
            )
        elif mode == "manual":
            steer = limit(finite(steer), -1.0, 1.0)
            throttle = limit(finite(throttle), 0.0, 1.0)
            brake = limit(finite(brake), 0.0, 1.0)
            if self._last_control == "auto":
                self.interventions += 1
            self.override_count += 1
            speed = limit(p.speed + (2.0 * throttle if throttle else -0.17), 0.0, 13.0)
            if brake:
                speed = max(0.0, p.speed - 3.0 * brake)
            self.cmd = Command(speed, steer * 0.50)
            self.plan = Plan(self.plan.path, speed, "manual brake" if brake else "manual")
        else:
            raise ValueError("Unknown driving mode")
        self._last_control = mode
        return self.cmd

    def advance(self):
        if self.finished:
            return
        p = self.vehicle.pose
        self.vehicle.submit(self.cmd, stamp(self.tick))
        from .chrono_vehicle import TerrainCoverageError

        try:
            self.imu = self.vehicle.step()
        except TerrainCoverageError:
            self.finished = "coverage"
            return
        q = self.vehicle.pose
        self.distance += math.hypot(p.x - q.x, p.y - q.y)
        self.tick += 1
        self.sample()

    def frame(self, images=None):
        scan = None
        if self.tick % self.scan_period == 0:
            pts = self.last_scan.points.copy()
            pts[:, 2] -= 2.11
            scan = Scan(self.last_scan.time_ns, pts)
        return Frame(
            self.tick,
            stamp(self.tick),
            self.vehicle.pose,
            tuple(
                Body(
                    a["id"],
                    a["kind"],
                    Pose(a["x"], a["y"], a["yaw"], math.hypot(a["vx"], a["vy"])),
                    a["length"],
                    a["width"],
                    a["height"],
                )
                for a in self.actors
            ),
            scan,
            self.imu,
            self.estimate,
            (),
            self.plan,
            self.cmd,
            images or {},
        )

    def state(self):
        p = self.vehicle.pose
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        fix = self.mapping.gps(p.x - 0.56 * c, p.y - 0.56 * s, self.z + 1.76)
        return {
            "tick": self.tick,
            "time_ns": stamp(self.tick),
            "x": p.x,
            "y": p.y,
            "z": self.z,
            "yaw": p.yaw,
            "pitch": self.pitch,
            "roll": self.roll,
            "speed": p.speed,
            "steering": self.vehicle.steering,
            "accel": self.imu.accel,
            "yaw_rate": self.imu.yaw_rate,
            "travel": self.distance,
            "fix": list(map(float, fix)),
            "error": self.lane.error(p),
            "obstacle": self.near,
            "contacts": self.contacts,
            "ended": self.finished,
            "reason": self.plan.reason,
            "target": self.plan.target_speed,
            "command": [self.cmd.speed, self.cmd.steer],
            "path": self.plan_line.tolist(),
            "barrier": self.barrier,
            "interventions": self.interventions,
            "actors": self.actors,
            "environment": self.environment,
            "signal": self.signal,
            "crossing_x": getattr(self.gaps[False], "entry_x", None),
            "traffic": self.traffic_mode,
            "forecast": self.forecast,
            "predicted_range": self.predictor.latest.path_distance(self.plan_line)
            if self.forecast is not None
            else None,
        }


def inputs(scenario, t):
    if scenario == "intervene" and 1.25 <= t < 2.25:
        return {"mode": "manual", "steer": 0.107 if t < 1.75 else -0.107, "throttle": 0.12}
    if scenario == "brake" and t >= 2.5:
        return {"mode": "manual", "brake": 1.0}
    if scenario == "turn" and t >= 1.5:
        return {"mode": "manual", "steer": -0.34, "throttle": 0.15}
    return {}


def record_drive(
    sim, out, seconds=12.0, scenario="auto", *, bag=False, bridge=None, images=None, imagine=False
):
    from contextlib import ExitStack

    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        raise ValueError("Choose a new drive output directory")
    if not 0.1 <= seconds <= 360:
        raise ValueError("Expected 0.1 to 360 seconds")
    ticks = round(seconds * TICK_HZ)
    branches = None
    if imagine:
        if images is None:
            raise ValueError("Branch forecasting requires a roof camera")
        from .imagine import BranchRecorder

        branches = BranchRecorder(sim, ticks)
    (out / "config.json").write_text(json.dumps(sim.config(), indent=2, allow_nan=False))
    sha = hashlib.sha256()
    samples = 0
    errors = []
    zero_time = None
    restarted = None
    stop_time = None
    min_object = None
    forecast_report = None
    with ExitStack() as stack:
        if bag:
            from .drive_ros import TileBag

            stream = stack.enter_context(TileBag(out / "drive.mcap"))
        trace = stack.enter_context((out / "states.jsonl").open("w"))
        for _ in range(ticks):
            if bridge:
                bridge.command(sim)
            else:
                sim.control(**inputs(scenario, sim.tick / TICK_HZ))
            cameras = images(sim) if images and sim.tick % sim.camera_period == 0 else {}
            if branches is not None and sim.tick % branches.period == 0:
                branches.update(sim, cameras)
            if bridge:
                bridge.publish(sim, cameras)
            if bag:
                stream.write(sim, cameras)
            state = sim.state()
            if bridge and getattr(bridge, "feedback", None):
                pose = sim.estimate
                state["localization"] = {
                    "x": pose.x,
                    "y": pose.y,
                    "yaw": pose.yaw,
                    "speed": pose.speed,
                }
            if zero_time is not None and restarted is None and state["speed"] > 0.1:
                restarted = sim.tick / TICK_HZ
            if (
                state["target"] == 0.0
                and state["reason"] != "waiting for segmentation"
                and stop_time is None
            ):
                stop_time = sim.tick / TICK_HZ
            if (
                stop_time is not None
                and zero_time is None
                and state["speed"] == 0
                and state["travel"] > 0
            ):
                zero_time = sim.tick / TICK_HZ
            if sim.tick % sim.scan_period == 0:
                points = sim.last_scan.points
                sha.update(points.tobytes())
                samples += 1
                if sim.forecast_enabled:
                    # The final integration step may sample beyond the log window.
                    forecast_report = sim.metrics.report()
                state["scan_sha256"] = hashlib.sha256(points.tobytes()).hexdigest()
                if sim.near is not None:
                    min_object = sim.near if min_object is None else min(sim.near, min_object)
            errors.append(state["error"])
            trace.write(json.dumps(state, separators=(",", ":"), allow_nan=False) + "\n")
            if sim.finished:
                break
            sim.advance()
    if (
        stop_time is not None
        and zero_time is None
        and sim.distance > 0
        and sim.vehicle.pose.speed == 0
    ):
        zero_time = sim.tick / TICK_HZ
    report = {
        "physics": sim.physics,
        "scenario": scenario,
        "ticks": len(errors),
        "scans": samples,
        "scan_sha256": sha.hexdigest(),
        "travel_m": sim.distance,
        "speed_mps": sim.vehicle.pose.speed,
        "last_error_m": sim.lane.error(sim.vehicle.pose),
        "max_error_m": max(map(abs, errors)),
        "contacts": sim.contacts,
        "end": sim.finished,
        "interventions": sim.interventions,
        "first_stop_s": stop_time,
        "first_zero_speed_s": zero_time,
        "full_stop_dynamics": sim.physics == "bicycle",
        "completed_stop": zero_time is not None,
        "first_restart_s": restarted,
        "seed": sim.seed,
        "actor_lidar": "mesh" if sim.lidar.mesh_actors else "box",
        "nearest_obstacle_m": min_object,
        "barrier": sim.barrier,
    }
    if sim.traffic_mode != "off":
        report["traffic"] = sim.traffic_mode
        if sim.traffic.world is not None:
            (out / "scene.json").write_text(
                json.dumps(sim.traffic.world.spec, indent=2, allow_nan=False)
            )
        report["resumes"] = sim.gaps[bool(bridge and bridge.segmenter is not None)].resumes
    if sim.forecast_enabled:
        report["forecast"] = forecast_report
    if branches is not None:
        report["imagination"] = branches.save(out)
    if bridge:
        report["wato"] = bridge.report()
    (out / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    return report
