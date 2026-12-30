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
"""Reintegrate recorded EVE inputs against a fresh tile and validate every sensor tick."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
from contextlib import ExitStack
from pathlib import Path

from .drive import TileDrive
from .dynamics import TICK_HZ, stamp
from .types import Command


def _compare(expected, observed, where):
    """Compare raw physics without rounding away time, identity or contact changes."""
    if isinstance(expected, dict):
        if not isinstance(observed, dict) or set(expected) != set(observed):
            raise ValueError(f"{where} fields differ")
        for key, value in expected.items():
            _compare(value, observed[key], f"{where}.{key}")
        return
    if isinstance(expected, list | tuple):
        if not isinstance(observed, list | tuple) or len(expected) != len(observed):
            raise ValueError(f"{where} length differs")
        for i, (a, b) in enumerate(zip(expected, observed, strict=True)):
            _compare(a, b, f"{where}[{i}]")
        return
    if isinstance(expected, float):
        if (
            type(observed) in (int, float)
            and math.isfinite(observed)
            and math.isclose(expected, observed, abs_tol=1.0e-8, rel_tol=0.0)
        ):
            return
    elif type(expected) is type(observed) and expected == observed:
        return
    raise ValueError(f"{where} mismatch, simulated {expected!r}, saved {observed!r}")


def _inputs(trace, config, stack):
    report = None
    if isinstance(trace, str | Path):
        path = Path(trace)
        if path.is_dir():
            if (path / "report.json").exists():
                report = json.loads((path / "report.json").read_text())
            path = path / "states.jsonl"
        if path.suffix == ".json":
            trace = json.loads(path.read_text())
        else:
            if config is None:
                config = path.with_name("config.json")
            trace = stack.enter_context(path.open())
    if isinstance(trace, dict):
        if type(trace.get("version")) is not int or trace["version"] != 1:
            raise ValueError("Expected drive bundle version 1")
        if config is None:
            config = trace.get("config")
        trace = trace.get("states")
    if isinstance(config, str | Path):
        config = json.loads(Path(config).read_text())
    if not isinstance(config, dict) or trace is None:
        raise ValueError("Supply a drive config and state history")
    return trace, config, report


def _command(row, where):
    values = row.get("command")
    if (
        not isinstance(values, tuple | list)
        or len(values) != 2
        or not all(type(n) in (int, float) and math.isfinite(n) for n in values)
    ):
        raise ValueError(f"{where} needs a finite speed and steering command")
    return Command(*values)


def replay(tile, trace, config=None):
    """Accept a drive folder, NDJSON path, bundle, or state iterable with config.

    Sensor schedule comes from the new simulation. A missing digest at any
    capture, or a digest on an unscheduled tick, fails validation.
    """
    with ExitStack() as stack:
        trace, config, report = _inputs(trace, config, stack)
        sim = TileDrive(tile, **config)
        commands = hashlib.sha256()
        lidar = hashlib.sha256()
        ticks = scans = actor_poses = 0
        max_position_error = 0.0
        for i, record in enumerate(trace):
            where = f"tick {i}"
            if i > 360 * TICK_HZ or sim.tick != i:
                raise ValueError(f"{where} past the end of the simulation")
            if i == 360 * TICK_HZ and not sim.finished:
                sim.finished = "timeout"
            row = json.loads(record) if isinstance(record, str | bytes) else record
            if not isinstance(row, dict):
                raise ValueError(f"{where} needs a state object")
            _compare(i, row.get("tick"), where + ".tick")
            _compare(stamp(i), row.get("time_ns"), where + ".time_ns")
            p = sim.vehicle.pose
            current = {
                "x": p.x,
                "y": p.y,
                "z": sim.z,
                "yaw": p.yaw,
                "pitch": sim.pitch,
                "roll": sim.roll,
                "speed": p.speed,
                "steering": sim.vehicle.steering,
                "accel": sim.imu.accel,
                "yaw_rate": sim.imu.yaw_rate,
                "travel": sim.distance,
                "actors": sim.actors,
                "contacts": sim.contacts,
                "ended": sim.finished,
                "signal": sim.signal,
                "environment": sim.environment,
                "barrier": sim.barrier,
            }
            for field, value in current.items():
                if field not in row:
                    raise ValueError(f"{where} missing {field}")
                _compare(value, row[field], f"{where}.{field}")
            max_position_error = max(max_position_error, math.hypot(p.x - row["x"], p.y - row["y"]))
            actor_poses += len(sim.actors)
            if sim.last_scan.time_ns == stamp(i):
                data = sim.last_scan.points.tobytes()
                _compare(
                    hashlib.sha256(data).hexdigest(), row.get("scan_sha256"), where + ".scan_sha256"
                )
                lidar.update(data)
                scans += 1
            elif "scan_sha256" in row:
                raise ValueError(f"{where} unexpected scan_sha256")
            command = _command(row, where)
            commands.update(struct.pack("<qdd", i, command.speed, command.steer))
            sim.control(external=command)
            sim.advance()
            ticks += 1
        if not ticks:
            raise ValueError("Empty drive trace")
        result = {
            "ticks": ticks,
            "scans": scans,
            "scan_sha256": lidar.hexdigest(),
            "travel_m": sim.distance,
            "speed_mps": sim.vehicle.pose.speed,
            "end": sim.finished,
            "contacts": list(sim.contacts),
        }
        if report is not None:
            for field, value in result.items():
                _compare(value, report.get(field), f"report.{field}")
        return {
            **result,
            "verified": True,
            "physics": sim.physics,
            "actor_poses": actor_poses,
            "max_position_error_m": max_position_error,
            "command_sha256": commands.hexdigest(),
            "config_sha256": hashlib.sha256(
                json.dumps(config, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()
            ).hexdigest(),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tile", type=Path)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--config", type=Path)
    args = parser.parse_args()
    try:
        result = replay(args.tile, args.trace, args.config)
    except (TypeError, ValueError, RuntimeError, OSError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
