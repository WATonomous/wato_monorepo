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
"""Reproduce the WATO OpenDRIVE straight-line probe and compare a CARLA capture."""

from __future__ import annotations

import argparse
import csv
import json
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from .carla_capture import COMMANDS, DURATION, FPS, SCENARIO, START, XODR_SHA256, register
from .dynamics import Vehicle, stamp
from .parity import TOPICS, compare
from .record import sha, write_json
from .ros import RosBag, _header, _observations
from .sensing import rotation
from .types import Command, Imu, Pose, Scan


class Ribbon:
    """Local OpenDRIVE station frame, flat lane strips with edge walls.

    Only the first line of road 3 supports ego queries. All road strips
    participate in ray casting. No buildings or traffic are introduced.
    """

    def __init__(self, path):
        self.origin, self.length, width = register(path)
        self.width = width / 2
        self.obstacles = np.empty((0, 3))
        ox, oy, angle = self.origin
        verts = []
        faces = []
        for line in ET.parse(path).findall("road/planView/geometry"):
            x, y, yaw, length = (float(line.get(key)) for key in ("x", "y", "hdg", "length"))
            if line.find("line") is None:
                raise ValueError("Expected line segments")
            offset = [x - ox, y - oy] @ rotation(angle)
            wall = SCENARIO["wall_height"]
            idx = len(verts)
            for end in (0, length):
                for lateral, z in ((0, wall), (0, 0), (-width, 0), (-width, wall)):
                    u, v = offset + [end, lateral] @ rotation(yaw - angle).T
                    verts.append((u, v, z))
            for n in range(idx, idx + 3):
                faces.extend([(n, n + 1, n + 5), (n, n + 5, n + 4)])
        self.xyz, self.faces = np.array(verts), np.array(faces)

    def triangles(self):
        return self.xyz, self.faces

    def project(self, xy):
        x, y = xy
        if not 0 <= x + START <= self.length:
            raise ValueError("Outside the registered straight")
        return x, y

    def sample(self, s, d):
        return s, d, 0.0


def _rays(samples):
    az, el = np.meshgrid(
        np.arange(samples) * math.tau / samples, np.deg2rad(np.linspace(-25, 15, 32))
    )
    return np.column_stack(
        [a.ravel() for a in (np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el))]
    ).astype("f4")


def simulate(path):
    from .ring_scan import RingScanner

    scanner = RingScanner(Ribbon(path))
    # Match WATO's specified 1800 samples per azimuth turn. Preserve the
    # standard Embree intersection path and actuator implementation.
    scanner.rays = _rays(1800)
    vehicle = Vehicle(Pose(0.0, 0.0, 0.0), full_stop=True)
    for i, (target, steer) in enumerate(COMMANDS):
        p = vehicle.pose
        if scanner.contacts(p):
            raise ValueError("WATOSim ego left the probe lane")
        scan = None
        if i % 4 == 0:
            scan = scanner.capture(p, stamp(i))
            scan.points[:, 2] -= 2.11
        yield stamp(i), p, 0.0, (p.speed, 0.0, 0.0), scan
        if i + 1 < len(COMMANDS):
            vehicle.submit(Command(target, steer), stamp(i))
            vehicle.step()


def observations(root):
    """Require the actual native capture and synchronous quarter-turn packets."""
    data = json.loads((root / "capture.json").read_text())
    raw = root / "returns.bin"
    if (
        data.get("producer") != "carla-python-api"
        or data.get("scenario") != SCENARIO
        or data.get("collector_sha256") != sha(Path(__file__).with_name("carla_capture.py"))
        or not math.isclose(data["fixed_delta_seconds"], 1 / FPS, abs_tol=1e-7)
        or not data.get("vehicle")
        or not data["server"].startswith("0.10.0")
        or not data["client"].startswith("0.10.0")
        or sha(raw) != data["returns_sha256"]
        or len(data["rows"]) != len(COMMANDS)
    ):
        raise ValueError("CARLA capture provenance or packet digest mismatch")
    first = data["rows"][0]
    with raw.open("rb") as stream:
        for i, row in enumerate(data["rows"]):
            elapsed = row["seconds"] - first["seconds"]
            if (
                row["frame"] != first["frame"] + i
                or abs(elapsed - i / FPS) > 1e-4
                or tuple(row["command"]) != COMMANDS[i]
            ):
                raise ValueError("Unexpected CARLA sequence, timing or command")
            x, y, z, yaw = row["pose"]
            vx, vy, vz = row["velocity"]
            if not np.isfinite([x, y, z, yaw, vx, vy, vz, elapsed]).all() or abs(z) > 2:
                raise ValueError("CARLA vehicle off the mapped surface")
            scan = None
            if i % 4 == 0:
                parts = []
                for j in range(4):
                    frame, sec, n = struct.unpack("<IdI", stream.read(16))
                    if (
                        frame != row["frame"] + j
                        or not math.isfinite(sec)
                        or abs(sec - row["seconds"] - j / FPS) > 1e-4
                        or n % 16
                        or n > 16 * 57600
                    ):
                        raise ValueError("Unsynchronized LiDAR block")
                    packet = stream.read(n)
                    if len(packet) != n:
                        raise ValueError("Truncated CARLA packet")
                    parts.append(np.frombuffer(packet, "<f4").reshape(-1, 4))
                    if j == 0:
                        scan_ns = round(sec * 1e9)
                cloud = np.concatenate(parts)
                cloud[:, 1] *= -1
                scan = Scan(scan_ns, cloud)
            yield (
                round(row["seconds"] * 1e9),
                Pose(x, y, yaw, math.hypot(vx, vy)),
                z,
                (vx, vy, vz),
                scan,
            )
        if stream.read(1):
            raise ValueError("Excess LiDAR packets")


def encode(source, root, rows, origin, samples):
    """Write observed samples with the bridge's names and header conventions."""
    root.mkdir(parents=True, exist_ok=True)
    target = root / f"{source}.mcap"
    topics = TOPICS[source]
    bag = RosBag(target)
    positions = []
    speeds = []
    returns = []
    first = None
    try:
        for i, (ns, pose, z, velocity, scan) in enumerate(rows):
            if i == 0:
                first = ns
            positions.append([pose.x, pose.y])
            speeds.append(pose.speed)
            xy = np.array([pose.x, pose.y]) @ rotation(origin[2]).T + origin[:2]
            samples.append((ns - first, *xy, pose.speed))
            frame = SimpleNamespace(
                tick=i, time_ns=ns, estimate=pose, imu=Imu(0.0, 0.0), scan=scan, images={}
            )
            if scan is not None:
                returns.append(len(scan.points))
            for _, name, msg in _observations(frame, False, True):
                if name == "rosgraph_msgs/Clock":
                    role = "clock"
                elif name == "nav_msgs/Odometry":
                    role = "odom"
                    if source == "carla":
                        # Model a 50 Hz publisher sampling a 60 Hz world.
                        if i % 6 == 5:
                            continue
                        msg["header"]["frame_id"] = "odom"
                    msg["pose"]["pose"]["position"]["z"] = z
                    msg["twist"]["twist"]["linear"] = dict(zip("xyz", velocity, strict=True))
                elif name == "sensor_msgs/PointCloud2":
                    role = "lidar"
                else:
                    continue
                bag._append(frame, topics[role], name, msg)
            speed, steer = COMMANDS[i]
            bag._append(
                frame,
                topics["command"],
                "ackermann_msgs/AckermannDriveStamped",
                {
                    "header": _header(ns, "base_footprint"),
                    "drive": {"speed": speed, "steering_angle": steer},
                },
            )
    finally:
        bag.close()
    # Preserve dynamics diagnostics even when a sensor delivers zero returns.
    # The comparator rejects every empty sweep before any pass is possible.
    if len(positions) != len(COMMANDS) or len(returns) != 91:
        raise ValueError("Incomplete drive or missing sweep")
    cfg = {
        "mcap": target.name,
        "source": source,
        "sha256": sha(target),
        "map": "ringroad_carla.xodr/" + XODR_SHA256,
        "scenario_sha256": sha(root / "scenario.json"),
        "controller_sha256": sha(root / "commands.json"),
        "duration_s": DURATION,
        "camera_hz": 0,
        "seed": 0,
        "start_ns": first,
        "to_map": list(origin),
    }
    write_json(root / f"{source}.json", cfg)
    distances = np.linalg.norm(np.diff(positions, axis=0), axis=1)
    return {
        "samples": len(positions),
        "scans": len(returns),
        "median_returns": float(np.median(returns)),
        "empty_scans": returns.count(0),
        "start": positions[0],
        "end": positions[-1],
        "travel_m": float(distances.sum()),
        "initial_speed_mps": speeds[0],
        "peak_speed_mps": max(speeds),
        "brake_entry_speed_mps": speeds[210],
        "braking_distance_m": float(distances[210:].sum()),
        "final_speed_mps": speeds[-1],
    }


def _aligned(root, reference, trial):
    """Diagnostic only. Never substitute frame alignment for the timestamp gate."""
    positions = []
    speeds = []
    with (root / "matched_ticks.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "tick",
                "request_mps",
                "steer_rad",
                "carla_ns",
                "carla_x_m",
                "carla_y_m",
                "carla_mps",
                "watosim_ns",
                "watosim_x_m",
                "watosim_y_m",
                "watosim_mps",
                "position_error_m",
                "speed_error_mps",
            ]
        )
        for i, (a, b) in enumerate(zip(reference, trial, strict=True)):
            positions.append(math.hypot(a[1] - b[1], a[2] - b[2]))
            speeds.append(abs(a[3] - b[3]))
            writer.writerow([i, *COMMANDS[i], *a, *b, positions[-1], speeds[-1]])
    return {
        "samples": len(reference),
        "peak_position_m": max(positions),
        "peak_speed_mps": max(speeds),
        "brake_request_skew_ns": reference[210][0] - trial[210][0],
        "final_stamp_skew_ns": reference[-1][0] - trial[-1][0],
        "csv_sha256": sha(root / "matched_ticks.csv"),
    }


def run(path, root, capture=None):
    root.mkdir(parents=True, exist_ok=True)
    # A rerun that terminates during integration must never inherit a pass.
    write_json(
        root / "probe.json", {"passed": False, "status": "incomplete", "reasons": ["Probe started"]}
    )
    origin, _, _ = register(path)
    write_json(root / "scenario.json", SCENARIO)
    write_json(root / "commands.json", COMMANDS)
    trial, reference = [], []
    candidate = encode("watosim", root, simulate(path), origin, trial)
    write_json(root / "candidate_metrics.json", candidate)
    if capture is None:
        report = {
            "passed": False,
            "status": "incomplete",
            "reasons": ["No CARLA capture supplied"],
            "candidate": candidate,
        }
    else:
        baseline = encode("carla", root, observations(capture), (0.0, 0.0, 0.0), reference)
        report = compare(root / "carla.json", root / "watosim.json")
        provenance = json.loads((capture / "capture.json").read_text())
        provenance.pop("rows")
        if not np.allclose(provenance["spawn_opendrive"], origin, atol=1e-8, rtol=0):
            raise ValueError("CARLA registration does not match the reference map")
        for source, summary in [("carla", baseline), ("watosim", candidate)]:
            if summary["empty_scans"]:
                report["status"] = "invalid"
                report["passed"] = False
                report["reasons"].append(source + " empty LiDAR scan")
            if (
                summary["initial_speed_mps"] > 0.1
                or summary["brake_entry_speed_mps"] < 1.0
                or summary["final_speed_mps"] > 0.1
            ):
                report["passed"] = False
                if report["status"] == "passed":
                    report["status"] = "failed"
                report["reasons"].append(source + " failed start, movement or stop criterion")
        report.update(
            {
                "capture": provenance,
                "same_tick_diagnostic": _aligned(root, reference, trial),
                "capture_sha256": sha(capture / "capture.json"),
                "source": "Direct simulator APIs, exported to ROS 2 MCAP offline",
                "metrics": {"carla": baseline, "watosim": candidate},
            }
        )
    write_json(root / "probe.json", report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("xodr", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--capture", type=Path)
    args = parser.parse_args()
    try:
        report = run(args.xodr, args.output, args.capture)
    except (OSError, ValueError, TypeError, KeyError, IndexError, struct.error) as exc:
        report = {"passed": False, "status": "invalid", "reasons": [str(exc)]}
        args.output.mkdir(parents=True, exist_ok=True)
        write_json(args.output / "probe.json", report)
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report["passed"] else 1 if report["status"] == "failed" else 2


if __name__ == "__main__":
    raise SystemExit(main())
