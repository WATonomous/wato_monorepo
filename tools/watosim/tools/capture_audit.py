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
"""Compare measured height and directional camera support on a closed road."""

import argparse
import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def complement(length, covered):
    """Uncovered circuits, joining the last and first gaps across station zero."""
    if length <= 0 or not math.isfinite(length):
        raise ValueError("Invalid circuit length")
    last = 0.0
    gaps = []
    for lo, hi in covered:
        if not last <= lo < hi <= length + 1.0e-6:
            raise ValueError("Expected ordered, nonoverlapping, bounded intervals")
        if lo > last + 1.0e-6:
            gaps.append([last, lo])
        last = hi
    if length > last + 1.0e-6:
        gaps.append([last, length])
    if len(gaps) > 1 and gaps[0][0] == 0 and gaps[-1][1] == length:
        first = gaps.pop(0)
        gaps[-1][1] = length + first[1]
    return sorted(
        [
            {
                "start_m": a,
                "end_m": b if b <= length else b - length,
                "wraps": b > length,
                "span_m": b - a,
            }
            for a, b in gaps
        ],
        key=lambda x: -x["span_m"],
    )


def record(length, segments):
    missing = complement(length, segments)
    covered = sum(hi - lo for lo, hi in segments)
    if not math.isclose(length, covered + sum(g["span_m"] for g in missing), abs_tol=1.0e-5):
        raise ValueError("Circuit did not close")
    return {
        "covered_m": covered,
        "fraction": covered / length,
        "intervals_m": segments,
        "gaps": missing,
    }


def analyse(tile, stations):
    with np.load(tile / "ring.npz", allow_pickle=False) as data:
        xy = data["xy"] @ data["utm_rotation"].T
        measured = data["evidence"].max(axis=1) >= 2
    xy[:, 1] *= -1
    xy -= xy.min(axis=0)
    xy = np.vstack([xy, xy[0]])
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    length = float(s[-1])
    if not math.isclose(length, stations["circuit_m"]):
        raise ValueError("Road and survey use different routes")
    cuts = np.flatnonzero(np.diff(np.r_[False, measured, False])).reshape(-1, 2)
    heights = [[float(s[i]), float(s[j])] for i, j in cuts]
    rows = {"height": record(length, heights), "either": record(length, stations["intervals_m"])}
    for name, info in stations["by_direction"].items():
        rows[name] = record(length, info["intervals_m"])
    shared = (
        rows["increasing"]["covered_m"]
        + rows["decreasing"]["covered_m"]
        - rows["either"]["covered_m"]
    )
    if shared < -1.0e-5:
        raise ValueError("Combined view length exceeds the sum")
    return {"circuit_m": length, "shared_view_m": max(0.0, shared), **rows}, xy, s


def diagram(audit, xy, s):
    out = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1240" height="682" viewBox="0 0 1240 682" role="img" aria-labelledby="t d">',
        '<title id="t">Ring Road coverage by direction</title>',
        '<desc id="d">Three maps of one loop. Grey areas lack the indicated evidence. Station labels are metres from the circuit origin.</desc>',
        "<style>text{font-family:'Styrene A','StyreneA',Inter,Helvetica,Arial,sans-serif;fill:#F6F8FA}.sub{fill:#BCCEE0}.num{font-variant-numeric:tabular-nums}</style>",
        '<rect width="1240" height="682" fill="#10151c" rx="12"/>',
    ]

    def label(x, y, text, size=16, attrs=""):
        out.append(f'<text x="{x}" y="{y}" font-size="{size}" {attrs}>{text}</text>')

    label(36, 42, "Ring Road", 28, 'font-weight="700"')
    label(
        212,
        41,
        f"{audit['circuit_m']:,.2f} m circuit   /   Measured surface and reconstructed views",
        19,
        'class="sub"',
    )
    label(1200, 40, "N ↑", 16, 'text-anchor="end"')
    out.append('<path d="M36 65H1204M36 592H1204M420 86V569M820 86V569" stroke="#323d4c"/>')
    panels = [
        ("height", "Direct LiDAR height", "#4A7EB3"),
        ("increasing", "Gaussian views  /  forward", "#ffd260"),
        ("decreasing", "Gaussian views  /  reverse", "#bca2ff"),
    ]
    for i, (key, name, color) in enumerate(panels):
        x = 36 + 400 * i
        data = audit[key]
        label(x, 104, name, 19, 'font-weight="600"')
        label(
            x,
            138,
            f"{data['covered_m']:,.2f} m    {data['fraction']:.2%}",
            23,
            f'style="fill:{color}" class="num"',
        )
        pts = xy * 0.383 + np.array([x + 33.0, 183.0])

        def point(station, pts=pts):
            return np.array([np.interp(station, s, q) for q in pts.T])

        def curve(points, ink, weight):
            coords = " ".join(f"{a:.1f},{b:.1f}" for a, b in points)
            out.append(
                f'<polyline points="{coords}" stroke="{ink}" stroke-width="{weight}" fill="none" stroke-linecap="butt" stroke-linejoin="round"/>'
            )

        curve(pts[::3].tolist() + [pts[-1]], "#465260", 12)
        for lo, hi in data["intervals_m"]:
            a, b = np.searchsorted(s, [lo, hi])
            curve([point(lo), *pts[a:b:2], point(hi)], color, 10)
        if key != "height":
            for station in (764, 1670, 2200):
                center = point(station)
                delta = point(station + 7) - point(station - 7)
                unit = delta / np.linalg.norm(delta) * (1 if key == "increasing" else -1)
                across = np.asarray([-unit[1], unit[0]])
                curve(
                    [
                        center - 4 * unit + 4 * across,
                        center + 1.5 * unit,
                        center - 4 * unit - 4 * across,
                    ],
                    "#10151c",
                    2.7,
                )
        for m, (dx, dy) in zip(
            (0, 500, 1000, 1500, 2000, 2500),
            ((14, 9), (-26, 19), (-36, 22), (-34, -12), (0, -17), (-33, -9)),
            strict=True,
        ):
            px, py = point(m)
            out.append(
                f'<circle cx="{px:.1f}" cy="{py:.1f}" r="4" fill="#f3f6f9" stroke="#0e131b" stroke-width="2"/>'
            )
            label(
                round(px) + dx,
                round(py) + dy,
                f"{m}",
                13,
                'class="num" stroke="#10151c" stroke-width="4" paint-order="stroke"',
            )
        if data["gaps"]:
            size = data["gaps"][0]["span_m"]
            label(x, 575, f"Longest gap   {size:,.1f} m", 15, 'class="sub num"')
    label(
        36,
        628,
        f"{audit['either']['covered_m']:,.2f} m ({audit['either']['fraction']:.2%}) with a reconstructed view in at least one direction",
        20,
        'font-weight="600"',
    )
    label(
        36,
        657,
        "Grey marks missing coverage. Labels show metres along the divider. A fitted camera path supports only nearby poses and headings.",
        16,
        'class="sub"',
    )
    out.append("</svg>")
    return "\n".join(out) + "\n"


def generate(root, output):
    stations = json.loads((root / "reports/extension/stations.json").read_text())
    audit, xy, s = analyse(root / "ring-road", stations)
    output.mkdir(parents=True, exist_ok=True)
    (output / "gaps.json").write_text(json.dumps(audit, indent=2, allow_nan=False) + "\n")
    (output / "coverage.svg").write_text(diagram(audit, xy, s))
    return audit


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "reports/recordings")
    opt = parser.parse_args()
    result = generate(ROOT, opt.out)
    print({k: round(r["covered_m"], 2) for k, r in result.items() if isinstance(r, dict)})
