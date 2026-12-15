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
"""Build decimetre LiDAR previews for the bundled ROS traces, offline."""

from __future__ import annotations

import gzip
import hashlib
import json
import zlib
from pathlib import Path

import numpy as np

SCENES = ("junction", "merge", "cycle")


def _digest(config, history):
    return hashlib.sha256(config + b"\0" + history).hexdigest()


def load_preview(root, config, history):
    """Keep the precomputed data bound to exactly one bundled trace and config."""
    path = root / "lidar-preview.json.gz"
    if not path.is_file():
        return b"null"
    try:
        with gzip.open(path, "rb") as stream:
            result = stream.read(12_000_000)
        if len(result) >= 12_000_000:
            return b"null"
        data = json.loads(result)
        if not isinstance(data, dict) or data.get("source") != _digest(config, history):
            return b"null"
        if (
            data.get("period") != 6
            or not isinstance(data.get("scans"), list)
            or len(data["scans"]) != (len(history.splitlines()) + 5) // 6
        ):
            return b"null"
        return result
    except (OSError, EOFError, ValueError, zlib.error, RecursionError):
        return b"null"


def build(tile, scene, *, group="stack20"):
    if group not in ("stack20", "eve21") or scene not in SCENES:
        raise ValueError("Expected a bundled ROS drive")
    from .drive import TileDrive
    from .play import snapshot
    from .replay_drive import _command, _compare

    root = Path(tile).parent / "reports" / group / scene
    config = (root / "config.json").read_bytes()
    trace = (root / "states.jsonl").read_bytes()
    options = json.loads(config)
    options["forecast"] = False
    sim = TileDrive(tile, **options)
    if sim.scan_period != 6:
        raise ValueError("Expected 10 Hz roof scans")
    clouds = []
    for tick, line in enumerate(trace.splitlines()):
        row = json.loads(line)
        if row["tick"] != tick or sim.tick != tick:
            raise ValueError("Non-contiguous trace")
        pose = sim.vehicle.pose
        _compare([pose.x, pose.y, pose.yaw], [row["x"], row["y"], row["yaw"]], f"tick {tick}")
        if tick % 6 == 0:
            _compare(sim.actors, row["actors"], f"tick {tick} actors")
            values = snapshot(sim, True)["cloud"]
            if not values or len(values) % 3 or np.max(np.abs(values)) >= 32768:
                raise ValueError("Unexpected display scan")
            clouds.append(values)
        sim.control(external=_command(row, f"tick {tick}"))
        sim.advance()
    data = {"source": _digest(config, trace), "period": 6, "scans": clouds}
    result = gzip.compress(
        json.dumps(data, separators=(",", ":")).encode(), compresslevel=6, mtime=0
    )
    (root / "lidar-preview.json.gz").write_bytes(result)
    return scene, len(clouds), sum(len(c) // 3 for c in clouds), len(result)


if __name__ == "__main__":
    for scene in SCENES:
        print(*build(Path("ring-road"), scene), flush=True)
