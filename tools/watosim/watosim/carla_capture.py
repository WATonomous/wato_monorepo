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
"""Headless CARLA Ring Road probe. Standalone client uses only carla and stdlib.

Run against a private disposable CARLA process. This replaces its current world.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import queue
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

XODR_SHA256 = "452e6a4bdab5661ec87db1cd6e107ad8d7972d7805dd1ebee7d05d9d90b62a8e"
FPS = 60
DURATION = 6
START = 32.0
RIG = {
    "channels": "32",
    "range": "65",
    "rotation_frequency": "15",
    "points_per_second": "864000",
    "upper_fov": "15",
    "lower_fov": "-25",
    "dropoff_general_rate": "0",
    "dropoff_intensity_limit": "0.8",
    "dropoff_zero_intensity": "0.1",
    "noise_stddev": "0",
    "atmosphere_attenuation_rate": "0.004",
}
SCENARIO = {
    "xodr_sha256": XODR_SHA256,
    "road": 3,
    "lane": -1,
    "station": START,
    "hz": FPS,
    "duration_s": DURATION,
    "rig": RIG,
    "lidar_height": 2.11,
    "wall_height": 1.0,
    "extra_width": 0.0,
    "actors": [],
    "seed": 0,
}
COMMANDS = [(4.0 if i < 210 else 0.0, 0.0) for i in range(DURATION * FPS + 1)]


def register(path):
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() != XODR_SHA256:
        raise ValueError("Expected WATonomous Ring Road OpenDRIVE at 744553a")
    road = ET.fromstring(raw).find('road[@id="3"]')
    line = road.find("planView/geometry")
    angle = float(line.get("hdg"))
    x, y = float(line.get("x")), float(line.get("y"))
    width = float(road.find("lanes/laneSection/right/lane/width").get("a"))
    c, s = math.cos(angle), math.sin(angle)
    return (
        (x + START * c + width * s / 2, y + START * s - width * c / 2, angle),
        float(line.get("length")),
        width,
    )


def capture(host, port, path, out, preferred=None):
    import carla

    origin, _, _ = register(path)
    client = carla.Client(host, port)
    client.set_timeout(90.0)
    server_version = client.get_server_version()
    client_version = client.get_client_version()
    print("server", server_version, "client", client_version, flush=True)
    if not all(v.startswith("0.10.0") for v in (server_version, client_version)):
        raise ValueError("Expected CARLA 0.10.0")
    param = carla.OpendriveGenerationParameters()
    param.vertex_distance = 1.0
    param.max_road_length = 500.0
    param.wall_height = SCENARIO["wall_height"]
    param.additional_width = SCENARIO["extra_width"]
    param.smooth_junctions = False
    print("Loading Ring Road OpenDRIVE", flush=True)
    world = client.generate_opendrive_world(path.read_text(), param)
    original = world.get_settings()
    ego = sensor = None
    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 1 / FPS
        settings.no_rendering_mode = True
        settings.substepping = True
        settings.max_substep_delta_time = 0.005
        settings.max_substeps = 6
        world.apply_settings(settings)
        road_map = world.get_map()
        spawn = road_map.get_waypoint_xodr(3, -1, START).transform
        print("spawn", spawn, flush=True)
        if math.hypot(spawn.location.x - origin[0], -spawn.location.y - origin[1]) > 0.10:
            raise ValueError("Map and OpenDRIVE spawn differ")
        spawn.location.z += 0.45
        bp = world.get_blueprint_library()
        names = sorted(
            b.id
            for b in bp.filter("vehicle.*")
            if b.has_attribute("number_of_wheels") and int(b.get_attribute("number_of_wheels")) == 4
        )
        print("available vehicles", names, flush=True)
        model = preferred or "vehicle.lincoln.mkz"
        if model not in names:
            raise ValueError(f"Required vehicle is unavailable: {model}")
        ego = world.spawn_actor(bp.find(model), spawn)
        ego.apply_control(carla.VehicleControl(brake=1.0))
        for _ in range(120):
            world.tick()
        laser = bp.find("sensor.lidar.ray_cast")
        for name, value in RIG.items():
            laser.set_attribute(name, value)
        sensor = world.spawn_actor(laser, carla.Transform(carla.Location(z=2.11)), attach_to=ego)
        sweeps = queue.Queue()
        sensor.listen(sweeps.put)
        print("vehicle", model, "ready", ego.get_transform(), flush=True)
        rows = []
        out.mkdir(parents=True, exist_ok=True)
        with (out / "returns.bin").open("wb") as raw:
            # Four successive quarter turns per scan, stamped at the start of
            # the rotation. Three extra ticks finish the final captured scan.
            for i in range(len(COMMANDS) + 3):
                frame = world.tick()
                snap = world.get_snapshot()
                laser_frame = sweeps.get(timeout=15)
                if frame != snap.frame or frame != laser_frame.frame:
                    raise ValueError(f"Unsynchronized frame {i}")
                data = laser_frame.raw_data
                if len(data) % 16:
                    raise ValueError("Unexpected LiDAR record")
                raw.write(struct.pack("<IdI", frame, laser_frame.timestamp, len(data)))
                raw.write(data)
                if i >= len(COMMANDS):
                    continue
                actor = snap.find(ego.id)
                t = actor.get_transform()
                v = actor.get_velocity()
                speed, steer = COMMANDS[i]
                ego.apply_ackermann_control(carla.VehicleAckermannControl(speed=speed, steer=steer))
                rows.append(
                    {
                        "frame": frame,
                        "seconds": snap.timestamp.elapsed_seconds,
                        "pose": [
                            t.location.x,
                            -t.location.y,
                            t.location.z,
                            -math.radians(t.rotation.yaw),
                        ],
                        "velocity": [v.x, -v.y, v.z],
                        "command": [speed, steer],
                    }
                )
                if i % FPS == 0:
                    print(
                        "tick",
                        i,
                        "height",
                        round(t.location.z, 3),
                        "m/s",
                        round(math.hypot(v.x, v.y), 3),
                        flush=True,
                    )
        report = {
            "producer": "carla-python-api",
            "collector_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            "fixed_delta_seconds": world.get_settings().fixed_delta_seconds,
            "spawn_opendrive": list(origin),
            "server": server_version,
            "client": client_version,
            "vehicle": model,
            "world": road_map.name,
            "scenario": SCENARIO,
            "rows": rows,
            "returns_sha256": hashlib.sha256((out / "returns.bin").read_bytes()).hexdigest(),
        }
        (out / "capture.json").write_text(json.dumps(report, allow_nan=False, indent=2))
    finally:
        if sensor is not None:
            sensor.stop()
            sensor.destroy()
        if ego is not None:
            ego.destroy()
        world.apply_settings(original)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("xodr", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--vehicle")
    args = parser.parse_args()
    capture(args.host, args.port, args.xodr, args.output, args.vehicle)


if __name__ == "__main__":
    main()
