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
"""Build the portable integration report from recorded v2.1 runs and score files."""

import argparse
import base64
import hashlib
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
TARGET = REPORTS / "integration"
HZ = 60


def load(path):
    return json.loads(path.read_bytes())


def drive(folder, title):
    """Use the audited state log for time series and the ROS adapter for transitions."""
    audit = load(folder / "audit.json")
    replay = load(folder / "replay.json")
    for name in ("config.json", "report.json", "states.jsonl"):
        digest = hashlib.sha256((folder / name).read_bytes()).hexdigest()
        if digest != audit["input_sha256"][name]:
            raise ValueError(f"Input changed since audit: {folder / name}")
    report = load(folder / "report.json")
    if report["traffic"] != folder.name:
        raise ValueError(f"Scenario and folder disagree in {folder}")
    eve = report["wato"]["eve"]
    stack = report["wato"]["stack"]
    events = list(eve["events"])
    points = []
    signal = None
    signal_at_tick = []
    obstacles = []
    moving = False
    traffic = {}
    with (folder / "states.jsonl").open() as states:
        for tick, line in enumerate(states):
            row = json.loads(line)
            if row["tick"] != tick or abs(row["time_ns"] - tick * 1e9 / HZ) > 1:
                raise ValueError(f"Missing or misaligned sample at tick {tick} in {folder}")
            phase = (row["signal"] or {}).get("phase")
            signal_at_tick.append(phase)
            # Scenario actor state is a reference overlay, independent of the tracker.
            current = {a["id"]: a["behavior"] for a in row["actors"]}
            if current != traffic:
                changes = [f"{k} · {v}" for k, v in current.items() if traffic.get(k) != v]
                changes.extend(f"{k} · left scene" for k in traffic if k not in current)
                state = " · ".join(f"{k} {v}" for k, v in current.items() if v != "cruise") or (
                    "Cruising" if current else "No actors"
                )
                events.append(
                    {
                        "tick": tick,
                        "channel": "traffic",
                        "value": state,
                        "detail": " / ".join(changes),
                    }
                )
                traffic = current
            if row["obstacle"] is not None:
                obstacles.append((row["obstacle"], tick))
            if not moving and row["speed"] > 0.1:
                events.append({"tick": tick, "channel": "motion", "value": "Moving above 0.1 m/s"})
                moving = True
            if phase != signal:
                events.append({"tick": tick, "channel": "signal", "value": phase})
                signal = phase
            # The state and the command describe the start of this interval.
            points.append(
                [round(row[key], 4) for key in ("speed", "travel")] + [round(row["command"][0], 4)]
            )
    if not len(points) == report["ticks"] == audit["ticks"] == replay["ticks"]:
        raise ValueError(f"Run lengths differ in {folder}")
    if not report["scan_sha256"] == replay["scan_sha256"] == audit["lidar"]["scan_sha256"]:
        raise ValueError(f"LiDAR digests differ in {folder}")
    for key, event in [("first_zero_speed_s", "First stop"), ("first_restart_s", "Restart")]:
        if report[key] is not None:
            events.append({"tick": round(report[key] * HZ), "channel": "motion", "value": event})
    if obstacles:
        distance, when = min(obstacles)
        events.append(
            {
                "tick": when,
                "channel": "scan",
                "value": f"Nearest obstacle in path · {distance:.2f} m",
            }
        )
    peak = max(range(len(points)), key=lambda i: points[i][0])
    events.append(
        {"tick": peak, "channel": "motion", "value": f"Peak speed · {points[peak][0]:.2f} m/s"}
    )
    # Compare at each camera transition. A held estimate between frames is not a new observation.
    mismatch = next(
        (
            e["tick"]
            for e in events
            if e["channel"] == "camera"
            and e["value"] in ("red", "green", "yellow")
            and e["value"] != signal_at_tick[e["tick"]]
        ),
        None,
    )
    return {
        "name": title,
        "mismatch": mismatch,
        "points": points,
        "events": sorted(events, key=lambda x: (x["tick"], x["channel"] != "traffic")),
        "travel": report["travel_m"],
        "contacts": len(report["contacts"]),
        "interventions": report["interventions"],
        "camera": audit["camera"]["decoded_jpegs"],
        "scans": audit["lidar"]["matched_scans"],
        "raw": eve["uncorrected_rmse_m"],
        "matched": eve["map_matched_rmse_m"],
        "aligned": eve["counts"].get("aligned_scans", 0),
        "tracks": eve["counts"].get("track_batches", 0),
        "plans": stack["counts"].get("trajectory_core_calls", 0),
        "walls": eve["open_walls"],
        "controller": report["wato"]["controller"].upper(),
        "audit": audit["status"],
        "replay": replay["verified"],
        "speed": report["speed_mps"],
    }


def survey_coverage(extension):
    """Keep station support independent of the observer's smoothed camera travel."""
    stations = load(extension / "stations.json")
    edits = load(extension / "sections.json")
    sections = stations["sections"]
    length = stations["circuit_m"]
    directional = "by_direction" in stations

    def direction(row):
        value = row.get("direction", None if directional else 1)
        if type(value) is not int or value not in (-1, 1) or (value < 0 and not directional):
            raise ValueError("Invalid survey direction")
        return value

    def validate(record, paths):
        source = [w["station_m"] for path in paths for w in path["windows"]]
        union = []
        for start, end in sorted(source):
            if not 0 <= start < end <= length:
                raise ValueError("Invalid window station range")
            if union and start <= union[-1][1]:
                union[-1][1] = max(end, union[-1][1])
            else:
                union.append([start, end])
        if union != record["intervals_m"]:
            raise ValueError("Invalid or overlapping survey intervals")
        span = sum(end - start for start, end in union)
        if (
            not math.isclose(span, record["station_span_m"])
            or not math.isclose(span / length, record["station_fraction"])
            or not math.isclose(
                sum(s["camera_track_m"] for s in paths), record["camera_track_sum_m"]
            )
            or len(source) != record["windows"]
        ):
            raise ValueError("Inconsistent survey coverage")

    headings = {s["key"]: direction(s) for s in sections}
    if len(headings) != len(sections) or headings.get("main") != 1 or length <= 0:
        raise ValueError("Invalid survey paths")
    validate(stations, sections)
    if directional:
        groups = stations["by_direction"]
        if not isinstance(groups, dict) or set(groups) != {"increasing", "decreasing"}:
            raise ValueError("Missing survey direction totals")
        for name, heading in (("increasing", 1), ("decreasing", -1)):
            validate(groups[name], [s for s in sections if headings[s["key"]] == heading])
    # Additional survey paths can be available before a new video edit.
    starts = {}
    for item in edits["sections"]:
        key = item["key"]
        if key in starts or direction(item) != headings.get(key):
            raise ValueError("Survey video direction mismatch")
        starts[key] = item["first_frame"] / edits["fps"]
    return stations, starts


def transfer_summary(folder):
    """Use the frozen scorer and pool hit counts only from the four transfer clips."""
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))  # Allow running the tool from a source checkout.
    from watosim.evidence_transfer import merge, metrics, read

    reports = read(folder)
    selected = range(4)
    if not set(selected).issubset(reports):
        raise ValueError("Incomplete transfer set. Expected recording parts 0 through 3")
    groups = [reports[i]["groups"] for i in selected]
    total = merge([g["all"] for g in groups])
    moving = merge([g[k] for g in groups for k in ("slow", "faster")])
    disjoint = merge([g["disjoint"] for g in groups])

    def summarize(group):
        def f1(method):
            return float(metrics(group, method)["pooled_f1"]) if group["anchors"] else None

        return {
            "anchors": group["anchors"],
            "candidate": f1("candidate"),
            "field": f1("field"),
            "latest": f1("point_latest_tuned"),
            "union": f1("point_union_tuned"),
        }

    return {
        "grids": total["anchors"] * len(total["hits"]),
        "all": summarize(total),
        "moving": summarize(moving),
        "disjoint": summarize(disjoint),
        "clips": [{"part": i, **summarize(groups[i]["all"])} for i in selected],
    }


def comparisons(reports):
    parity = load(reports / "parity21/probe.json")
    runs = load(reports / "parity21/repeats.json")["runs"]
    movie = load(reports / "extension/drive.json")
    coverage, starts = survey_coverage(reports / "extension")
    scores = []
    for name, label in [
        ("measured", "Roof · part 4"),
        ("corners", "EVE corners"),
        ("separate", "Roof · part 3"),
        ("simulated", "Simulated"),
    ]:
        path = reports / "evidence" / f"{name}.json"
        if name == "separate" and not path.exists():
            continue
        row = load(path)
        scores.append(
            [
                label,
                row["anchors"],
                row["methods"]["field"]["pooled_f1"],
                row["methods"]["candidate"]["pooled_f1"],
                row["passes"],
            ]
        )
    return {
        "errors": parity["errors"],
        "failed": sum(r["status"] == "failed" for r in runs),
        "trials": len(runs),
        "end": [parity["metrics"][k]["final_speed_mps"] for k in ("carla", "watosim")],
        "seconds": parity["capture"]["scenario"]["duration_s"],
        "scores": scores,
        "transfer": transfer_summary(reports / "evidence/transfer"),
        "path": movie["camera_track_m"],
        "coverage": coverage,
        "starts": starts,
    }


def generate(reports=REPORTS, out=TARGET / "index.html"):
    drives = [
        drive(reports / "eve21" / key, title)
        for key, title in [("junction", "Junction"), ("merge", "Merge"), ("cycle", "Cyclist")]
    ]
    data = json.dumps(
        dict(hz=HZ, runs=drives, **comparisons(reports)), separators=(",", ":"), allow_nan=False
    )
    html = (TARGET / "template.html").read_text()
    logo = base64.b64encode((ROOT / "watosim/web/wato-mark.png").read_bytes()).decode()
    photo = base64.b64encode((reports / "extension/survey.jpg").read_bytes()).decode()
    html = html.replace("__SURVEY__", photo)
    out.write_text(html.replace("__LOGO__", logo).replace("__DATA__", data.replace("<", r"\u003c")))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--reports", type=Path, default=REPORTS)
    cli.add_argument("--out", type=Path, default=TARGET / "index.html")
    generate(**vars(cli.parse_args()))
