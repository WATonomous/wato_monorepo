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
"""Build a self-contained error and flow viewer from a frozen evaluation package."""

import argparse
import base64
import json
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parents[1]


def build(folder):
    rows = []
    report = json.loads((folder / "metrics.json").read_text())
    with np.load(folder / "reactive.npz") as d:
        p, y, r, u, f = (d[k] for k in ("p", "y", "rigid", "u", "flow"))
        for i, h in np.ndindex(p.shape[:2]):
            ix = np.flatnonzero(p[i, h].max(axis=0) >= 0.5)
            vf, vl = f[i, h].astype(float).reshape(2, -1)[:, ix]
            angle = u[i, h, 2]
            c, s = np.cos(angle), np.sin(angle)
            vectors = np.column_stack((ix, vf * c + vl * s, vl * c - vf * s)).round(3).tolist()
            rows.append(
                {
                    "p": np.flatnonzero(p[i, h] >= 0.5).tolist(),
                    "y": np.flatnonzero(y[i, h]).tolist(),
                    "r": np.flatnonzero(r[i, h] >= 0.5).tolist(),
                    "flow": vectors,
                }
            )
    metrics = [
        [name]
        + [
            report[split]["models"][model]["f1"][-1]
            for model in ["field", "prior", "rigid", "rigid_matched", "union_matched"]
        ]
        for name, split in (
            ("Simulated Ring Road", "simulated_pooled"),
            ("Recorded EVE", "real_held_out"),
            ("Synthetic road", "synthetic_held_out"),
        )
    ]
    html = Path(__file__).with_suffix(".html").read_text()
    logo = base64.b64encode((BASE / "watosim/web/wato-mark.png").read_bytes()).decode()
    html = html.replace("LOGO_DATA", logo).replace(
        "FIELD_DATA", json.dumps([rows, metrics], separators=(",", ":"))
    )
    (folder / "inspector.html").write_text(html)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=BASE / "reports/field")
    build(**vars(parser.parse_args()))
