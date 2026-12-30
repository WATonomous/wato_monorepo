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
"""Record a portable run descriptor, control inputs and privileged evaluation data."""

import hashlib
import json
from dataclasses import asdict
from pathlib import Path

from . import __version__
from .route import Route
from .scenario import Scenario, make_actor
from .types import Body, Command, Pose


def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for data in iter(lambda: stream.read(1 << 20), b""):
            h.update(data)
    return h.hexdigest()


def write_json(path, values):
    Path(path).write_text(json.dumps(values, indent=2, allow_nan=False) + "\n")


def manifest(s, options, policy, weights=None):
    sim = {
        "version": __version__,
        "name": s.name,
        "seed": s.seed,
        "duration": s.duration,
        "origin": s.origin,
        "points": s.route.points,
        "loop": s.route.loop,
        "ego": asdict(s.ego),
        "cruise": s.cruise,
        "actors": [asdict(a) for a in s.actors],
        "traffic": s.traffic,
        "delay_ticks": s.delay_ticks,
        "policy": policy,
        "dropout": options.dropout,
        "rates_hz": {"world": 60, "lidar": 15, "control": 20, "actuator": 50, "trajectory": 30},
        "cameras": options.cameras,
        "physics": options.physics,
        "renderer": options.renderer,
        "lidar": options.lidar,
        "fps": options.fps,
        "resolution": options.size,
    }
    for name, path in (
        ("splat_anchor", options.splat_anchor),
        ("splat", options.splats),
        ("model", weights),
        ("native", options.native),
    ):
        if path:
            sim[name + "_sha256"] = sha(path)
    return sim


def trace_row(f, sim):
    return {
        "tick": f.tick,
        "time_ns": f.time_ns,
        "pose": asdict(f.ego),
        "actors": {b.id: asdict(b.pose) for b in f.bodies},
        "estimate": asdict(f.estimate),
        "command": asdict(f.command),
        "submitted": sim.submitted,
        "latched": asdict(sim.vehicle.active),
        "expired": sim.vehicle.expired,
        "target": f.plan.target_speed,
        "decision": f.plan.reason,
        "tracks": [asdict(track) for track in f.tracks],
        "scan_ns": f.scan.time_ns if f.scan else None,
    }


def load_replay(folder):
    data = json.loads((folder / "manifest.json").read_text())
    if data["version"] not in {"0.1.0", __version__}:
        raise ValueError("Incompatible simulation version")
    actors = []
    for a in data["actors"]:
        b = a["body"]
        b["pose"] = Pose(**b["pose"])
        actors.append(make_actor(Body(**b), a["start"], a["stop"], a))
    s = Scenario(
        data["name"],
        data["seed"],
        data["duration"],
        Route(data["points"], data["loop"]),
        tuple(data["origin"]),
        Pose(**data["ego"]),
        data["cruise"],
        tuple(actors),
        data["traffic"],
        data["delay_ticks"],
    )
    cmds = {}
    count = 0
    with (folder / "trace.jsonl").open() as f:
        for line in f:
            row = json.loads(line)
            if row["tick"] != count:
                raise ValueError("Out-of-order trace")
            if row["submitted"]:
                cmds[count] = Command(**row["command"])
            count += 1
    if count != round(60 * s.duration) + 1:
        raise ValueError("Truncated trace")
    return s, data["dropout"], cmds.get
