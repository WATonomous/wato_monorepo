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
"""Bundle matched 60 Hz queue traces into an offline comparison viewer."""

from __future__ import annotations

import argparse
import gzip
import json
from pathlib import Path

from watosim.sweeps import _digest
from watosim.traffic_batch import NAMES
from watosim.validation import separation


def compact(s):
    actors = {a["id"]: a for a in s["actors"]}
    p = s["x"], s["y"], s["yaw"]
    poses = []
    for name in NAMES:
        if name == "eve":
            poses.append([*p, 4.12, 1.82])
        elif name in actors:
            a = actors[name]
            poses.append([a[k] for k in ("x", "y", "yaw", "length", "width")])
        else:
            poses.append(None)
    gap = min((separation(*p, 2.06, 0.91, a) for a in actors.values()), default=999.0)
    return [
        round(s["speed"] * 3.6, 3),
        round(gap, 4),
        [[round(z, 4) for z in a] if a else None for a in poses],
    ]


def bundle(folder):
    report = json.loads((folder / "summary.json").read_text())
    if not report["confirmed"]:
        raise ValueError("No full confirmations")
    selected = {r["id"]: r for r in report["selection"]}
    for r in selected.values():
        r["traffic"] = json.loads((folder / r["scene"]).read_text())
        r["runs"] = []
    for r in report["confirmed"]:
        path = folder / r["trace"]
        if _digest(path) != r["trace_sha256"]:
            raise ValueError("Mismatched trace hash")
        with gzip.open(path, "rt") as stream:
            frames = [compact(json.loads(line)) for line in stream]
        selected[r["id"]]["runs"].append({**r, "frames": frames})
    return {
        "count": report["config"]["count"],
        "rollouts": report["rollouts"],
        "contacts": sum("contact" in r["issues"] for r in report["confirmed"]),
        "cases": list(selected.values()),
        "names": NAMES,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checks", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    data = json.dumps(bundle(args.checks), separators=(",", ":"), allow_nan=False).replace(
        "<", "\\u003c"
    )
    template = Path(__file__).with_suffix(".html").read_text()
    args.out.write_text(template.replace("__TRAFFIC__", data))


if __name__ == "__main__":
    main()
