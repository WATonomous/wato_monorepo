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
"""Build a portable viewer for the recorded advisor comparison and aggregate reports."""

import argparse
import base64
import json
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parents[1]


def generate(folder):
    run = folder / "demo"
    with (
        np.load(run / "futures.npz") as f,
        np.load(run / "alternate.npz") as alt,
        np.load(run / "tile_targets.npz") as t,
    ):
        times = f["time_ns"] * 1e-9
        np.testing.assert_array_equal(f["time_ns"], alt["time_ns"])
        np.testing.assert_array_equal(f["time_ns"], t["time_ns"])
        maps = {
            "truth": t["hits"],
            str(alt["model"]): np.unpackbits(alt["hits"], axis=-1),
            "history": np.unpackbits(alt["point_latest"], axis=-1),
        }
        primary = json.loads((run / "imagination.json").read_text())["model"]
        maps[primary] = f["scores"] >= 0.5
        records = []
        for i in np.ndindex(maps["truth"].shape[:3]):
            records.append({k: np.flatnonzero(img[i]).tolist() for k, img in maps.items()})
    summary = {}
    for name, label in (
        ("measured", "EVE · Part 4 roof"),
        ("corners", "EVE · Part 4 mirrors"),
        ("separate", "EVE · Part 3 roof"),
        ("simulated", "Simulator"),
    ):
        file = folder / (name + ".json")
        if not file.exists():
            continue
        data = json.loads(file.read_text())
        sets = {label + f" / {data['anchors']} anchors": data}
        if len(data["cases"]) > 1:
            sets.update(data["cases"])
        for key, group in sets.items():
            summary[key] = {
                title: group["methods"][k]
                for title, k in [
                    ("Current field", "field"),
                    ("Candidate", "candidate"),
                    ("Warped history", "grid_union_tuned"),
                    ("Latest points", "point_latest_tuned"),
                    ("All past points", "point_union_tuned"),
                    ("Point support", "point_support_tuned"),
                    ("Expert alone", "evidence"),
                ]
            }
    html = Path(__file__).with_suffix(".html").read_text()
    logo = base64.b64encode((BASE / "watosim/web/wato-mark.png").read_bytes()).decode()
    html = html.replace("MARK", logo).replace(
        "SAMPLES", json.dumps([times.tolist(), records, summary], separators=(",", ":"))
    )
    (folder / "inspector.html").write_text(html)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=BASE / "reports/evidence")
    generate(**vars(parser.parse_args()))
