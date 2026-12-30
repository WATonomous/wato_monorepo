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
"""Verify the evidence bundled with the research build. No network access."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from html import escape
from pathlib import Path

from mcap.reader import make_reader

SOURCE = Path(__file__).resolve().parents[1]
SCENES = {"junction": 960, "merge": 780, "cycle": 780}


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def _observer(root, road, load, file):
    """Verify the installed paths, projected support and packaged renders offline."""

    def require(ok, message):
        if not ok:
            raise ValueError(message)

    def source(path):
        path = Path("ring-road") / path
        if ".." in path.parts or not (root / path).resolve().is_relative_to(
            (root / "ring-road").resolve()
        ):
            raise ValueError("Invalid observer path")
        return path.as_posix()

    extension = "reports/extension/"
    stations = load(extension + "stations.json")
    directional = "by_direction" in stations

    def direction(item, *, registry=False):
        # Pre-direction manifests contained only increasing-station recordings.
        value = item.get("direction", 1 if registry or not directional else None)
        require(
            type(value) is int and value in (-1, 1) and (directional or value == 1),
            "Missing or invalid observer direction",
        )
        return value

    fps = stations["fps"]
    length = road["length_m"]
    require(
        fps > 0 and length > 0 and math.isclose(length, stations["circuit_m"]),
        "Circuit or timing mismatch",
    )
    main = load(extension + "drive.json")
    compilation = load(extension + "sections.json")
    for name, info in (("drive", main), ("sections", compilation)):
        path = extension + name + ".mp4"
        require(
            info["frames"] == info["decoded_frames"] > 0
            and info["fps"] == fps
            and math.isclose(info["duration_s"], info["frames"] / fps)
            and info["movie_bytes"] == (root / path).stat().st_size
            and info["movie_sha256"] == file(path),
            f"Video or frame metadata mismatch for {name}.mp4",
        )

    # Segment hashes refer to intermediate encodes. Only the joined MP4 is shipped.
    renders = {"main": main}
    cursor = 0
    for part in compilation["sections"]:
        key = part["key"]
        require(key not in renders and part["first_frame"] == cursor, "Duplicate or misaligned cut")
        renders[key] = part["render"]
        cursor += part["render"]["frames"]
    registry = load("ring-road/scenes.json")
    extras = [s["path"] for s in registry.get("strips", [])]
    motion = load(extension + "strip-motion.json")
    require(
        cursor == compilation["frames"]
        and set(extras) == set(motion) == set(renders) - {"main"}
        and len(extras) + 1 == len(renders) == len(stations["sections"])
        and set(renders) == {s["key"] for s in stations["sections"]},
        "Section list or frame count mismatch",
    )
    headings = {s["path"]: direction(s, registry=True) for s in registry.get("strips", [])}
    headings["main"] = 1
    for part in compilation["sections"]:
        require(direction(part) == headings[part["key"]], "Video direction disagrees with registry")
    motion["main"] = load(extension + "motion.json")
    models = {}
    for section in stations["sections"]:
        key = section["key"]
        require(direction(section) == headings[key], f"Station direction mismatch for {key}")
        folder = Path("." if key == "main" else key)
        scenes = registry if key == "main" else load(source(folder / "scenes.json"))
        windows = section["windows"]
        count = section["frames"]
        require(
            count > 0
            and section["camera_track_m"] > 0
            and windows
            and all(0 < w["frames"] <= count for w in windows)
            and sum(w["frames"] for w in windows) >= count,
            f"Invalid camera path for {key}",
        )
        for info in (renders[key], motion[key]):
            require(
                info["frames"] == count
                and info["fps"] == fps
                and math.isclose(info["duration_s"], count / fps)
                and math.isclose(info["camera_track_m"], section["camera_track_m"])
                and info["scene_frame_counts"] == [w["frames"] for w in windows],
                f"Camera motion or frame mismatch for {key}",
            )
        for row, window, expected in zip(
            scenes["scenes"], windows, renders[key]["scene_sha256"], strict=True
        ):
            tile = folder / row["path"]
            path = source(tile / "scene.ply")
            require(
                path not in models and file(path) == expected, f"Duplicate or altered model {path}"
            )
            models[path] = expected, headings[key]
            file(source(tile / "path.npz"))
            lo, hi = window["station_m"]
            require(0 <= lo < hi <= length, f"Invalid circuit interval for {key}")
    for tile in load(extension + "training.json")["windows"]:
        path = source(Path(tile["path"]) / "scene.ply")
        require(
            path in models and (tile["sha256"], direction(tile)) == models[path],
            f"Training digest mismatch for {path}",
        )

    def projected(record, paths, label):
        # Adjacent and overlapping windows count once even across opposing views.
        intervals = [w["station_m"] for s in paths for w in s["windows"]]
        union = []
        for lo, hi in sorted(intervals):
            if union and lo <= union[-1][1]:
                union[-1][1] = max(hi, union[-1][1])
            else:
                union.append([lo, hi])
        span = sum(hi - lo for lo, hi in union)
        require(
            record["windows"] == len(intervals)
            and union == record["intervals_m"]
            and math.isclose(record["station_span_m"], span)
            and math.isclose(record["station_fraction"], span / length)
            and math.isclose(record["camera_track_sum_m"], sum(s["camera_track_m"] for s in paths)),
            f"Projected intervals or camera distance totals differ from {label} windows",
        )
        return span

    extra = sum(motion[key]["camera_track_m"] for key in extras)
    require(
        math.isclose(compilation["camera_track_sum_m"], extra), "Section video distance mismatch"
    )
    sections = stations["sections"]
    span = projected(stations, sections, "source")
    spans = {"increasing": span, "decreasing": 0.0}
    if directional:
        breakdown = stations["by_direction"]
        require(
            isinstance(breakdown, dict) and breakdown.keys() == spans.keys(),
            "Missing direction totals",
        )
        for name, sign in (("increasing", 1), ("decreasing", -1)):
            paths = [s for s in sections if headings[s["key"]] == sign]
            spans[name] = projected(breakdown[name], paths, name)
    overlap = max(0.0, sum(spans.values()) - span)
    summary = (
        f"{len(renders)} paths · {len(models)} Gaussian models · {cursor + main['frames']:,} video frames. "
        "The main ride, compilation, scene hashes and projected intervals match."
    )
    limits = (
        f"Projected union across {len(renders)} paths covers {span:,.2f} m of {length:,.2f} m "
        f"({span / length:.2%}). Views toward increasing stations cover {spans['increasing']:,.2f} m "
        f"({spans['increasing'] / length:.2%}), views toward decreasing stations cover {spans['decreasing']:,.2f} m "
        f"({spans['decreasing'] / length:.2%}) and {overlap:,.2f} m have views in both directions. "
        f"The continuous main drive covers {main['camera_track_m']:.2f} m. "
        "Rendering depends on camera position and heading."
    )
    return summary, limits


def _recordings(load, file):
    """Connect the transfer receipts to the evaluation, geometry and station summary."""
    transfer = load("reports/recordings/transfer.json")
    receivers = load("reports/recordings/receiver.json")
    parts = transfer["parts"]
    ids = list(range(4))
    if not (
        transfer["parts_verified"] == len(parts) == len(receivers) == 4
        and [p["part"] for p in parts] == ids
        and [p["part"] for p in receivers] == ids
        and len({p["sha256"] for p in parts}) == 4
        and sum(p["bytes"] for p in parts) == transfer["bytes_verified"]
    ):
        raise ValueError("Incomplete recording inventory")
    frozen = file("reports/evidence/frozen.json")
    road = load("ring-road/ring.json")
    geometry = load("reports/ring/registration.json")
    if (
        file("ring-road/ring.npz") != geometry["candidate_sha256"]
        or file("reports/ring/inspector.html") != geometry["inspector_sha256"]
    ):
        raise ValueError("Installed mesh differs from registration review")
    used = {r["sha256"] for r in road["recordings"]}
    direct = road["coverage_m"]["extra_roof"] + road["coverage_m"]["visual_tile"]
    gaps = load("reports/recordings/gaps.json")
    survey = load("reports/extension/stations.json")
    for station, value in (
        ("height", direct),
        ("either", survey["station_span_m"]),
        ("increasing", survey["by_direction"]["increasing"]["station_span_m"]),
        ("decreasing", survey["by_direction"]["decreasing"]["station_span_m"]),
    ):
        section = gaps[station]
        if not (
            math.isclose(value, section["covered_m"], abs_tol=1e-5)
            and math.isclose(
                value + sum(r["span_m"] for r in section["gaps"]), road["length_m"], abs_tol=1e-5
            )
        ):
            raise ValueError("Coverage audit differs from survey or mesh")
    anchors = 0
    totals = {
        name: [0, 0] for name in ("candidate", "field", "point_latest_tuned", "point_union_tuned")
    }
    for n, row in enumerate(parts):
        clip = load(f"reports/evidence/transfer/part{n}.json")
        if not (
            row["file"] == f"may_30_ring_road_test_5_{n}.mcap"
            and row["bytes"] > 0
            and row["local_download_removed"] is True
            and len(row["sha256"]) == 64
            and all(c in "0123456789abcdef" for c in row["sha256"])
            and row["sha256"] == receivers[n]["source_sha256"] == clip["source_sha256"]
            and clip["part"] == n
            and clip["frozen_sha256"] == frozen
            and not clip.get("exploratory_offset_s")
            and clip["groups"]["all"]["anchors"]
            == sum(v["windows"] for v in clip["intervals"].values())
            > 0
            and (row["sha256"] in used) == (str(n) in geometry["recordings"])
        ):
            raise ValueError(f"Recording evidence differs for part {n}")
        batch = clip["groups"]["all"]
        anchors += batch["anchors"]
        for method, counts in totals.items():
            for (tp, predicted), hits in zip(batch["methods"][method], batch["hits"], strict=True):
                if not 0 <= tp <= min(predicted, hits):
                    raise ValueError(f"Bad forecast counts for part {n}")
                counts[0] += 2 * tp
                counts[1] += predicted + hits
    file("reports/evidence/transfer/results.md")
    file("reports/recordings/coverage.svg")
    reel = load("reports/extension/part1.json")
    (segment,) = reel["sections"]
    matches = [
        s for s in load("reports/extension/sections.json")["sections"] if s["key"] == segment["key"]
    ]
    if not (
        len(matches) == 1
        and matches[0]["render"] == segment["render"]
        and segment["key"] == "arcstart"
        and segment["first_frame"] == 0
        and reel["frames"] == reel["decoded_frames"] == segment["render"]["frames"]
        and reel["movie_sha256"] == file("reports/extension/part1.mp4")
        and 0 < reel["movie_bytes"] < 20_000_000
    ):
        raise ValueError("Part 1 video differs from the source section")
    support = load("reports/extension/support.json")
    if support["window_count"] != survey["windows"] or not math.isclose(
        support["circuit_m"], road["length_m"]
    ):
        raise ValueError("Lap overlay and installed survey differ")
    pooled = {k: a / max(1, b) for k, (a, b) in totals.items()}
    return pooled, (
        f"{transfer['bytes_verified'] / 1e9:.2f} GB across four receipts · {anchors:,} forecast anchors. "
        "The receiver and evaluation reports match the source digests. The original MCAPs remain on WATO Drive."
    )


def verify(root):
    checks = []
    files = {}

    def load(name):
        path = root / name
        files[name] = digest(path)
        return json.loads(path.read_text())

    def check(test, name, summary):
        checks.append({"name": name, "pass": bool(test), "summary": summary})

    def file(name):
        files[name] = digest(root / name)
        return files[name]

    live = load("reports/live/live-check.json")
    acts = live["commands"]
    n = len(live["decoded"])
    check(
        n == 13
        and min(live["decoded"].values()) > 0
        and acts[2]["tick"] == 1
        and acts[3]["running"]
        and not acts[4]["running"]
        and acts[-1]["tick"] == 0
        and not any(a["camera_error"] for a in acts)
        and (root / "reports/live/received.jpg").stat().st_size == live["jpeg_bytes"],
        "Live Foxglove connection",
        f"{n} decoded topics · {live['lidar_points']:,} points in the first scan · {len(acts)} service calls",
    )
    laps = load("reports/qualification/circuit.json")
    check(
        len(laps) == 2
        and {x["reverse"] for x in laps} == {True, False}
        and all(
            x["ok"]
            and x["actor_count"] == 8
            and x["stopped"] == 8
            and x["completed"] == 1
            and not x["missed"]
            and not x["contacts"]
            and x["following"]["scans"] == 1 + x["tick"] // 6
            for x in laps
        ),
        "Traffic on the circuit",
        f"Two directions · {sum(x['stopped'] for x in laps)} stops · {sum(x['following']['scans'] for x in laps):,} scans · ideal pose",
    )
    report = load("reports/synthesis/appearance.json")
    rgb = report["appearance_check"]
    safety = load("reports/synthesis/combined/checks.json")
    check(
        file("ring-road/appearance.npz") == report["weights_sha256"]
        and file("ring-road/scene.ply") == report["scene_sha256"]
        and rgb["refined"][1] < rgb["baseline"][1]
        and safety["matching_state_trace"]
        and safety["matching_scan_hash"]
        and file("reports/synthesis/combined/states.jsonl") == safety["state_sha256"],
        "CPU camera",
        f"Mean RGB error fell from {rgb['baseline'][1]:.2f} to {rgb['refined'][1]:.2f} on ten same-drive views. Controls and scans matched.",
    )
    gpu = load("reports/accelerator/cuda.json")
    metal = load("reports/sweeps/benchmark.json")
    check(
        gpu["device"] == "cuda"
        and metal["device"] == "mps"
        and gpu["rollouts"] == metal["rollouts"] == 196608
        and gpu["overlap_flag_mismatches"] == metal["overlap_flag_mismatches"] == 0
        and gpu["cpu_one_shard"]["config"]["model_sha256"]
        == metal["cpu_one_shard"]["config"]["model_sha256"],
        "Reduced traffic model",
        f"{gpu['rollouts']:,} rollouts · {gpu['device_rollouts_per_s']:,.0f}/s on A6000 · each GPU matched its CPU overlap flags",
    )
    triage = load("reports/triage/summary.json")
    audit = triage["fresh"]["checks"]
    check(
        audit["runs"] == 96
        and audit["contacts"] > 0
        and audit["paired_margin"]["caught"] == audit["contacts"]
        and audit["margin"]["missed"] > 0
        and triage["model_sha256"] == gpu["cpu_one_shard"]["config"]["model_sha256"],
        "Selection for detailed replay",
        f"{audit['contacts']} contacts in {audit['runs']} stratified checks. Overlap caught {audit['overlap']['caught']}, a 1.5 m margin caught {audit['margin']['caught']}, paired review caught {audit['paired_margin']['caught']}.",
    )
    rig = load("reports/eve_rig/validation.json")
    file("reports/eve_rig/drive.mcap")
    with (root / "reports/eve_rig/drive.mcap").open("rb") as f:
        active = {}
        for _schema, ch, msg in make_reader(f, validate_crcs=True).iter_messages():
            active.setdefault(ch.topic, []).append(msg.log_time)
    frame_times = [t for t in active.values() if len(t) == 12]
    check(
        len(active) == 15
        and sum(map(len, active.values())) == rig["export"]["messages"] == 169
        and len(frame_times) == 14
        and len({tuple(t) for t in frame_times}) == 1
        and len(set(frame_times[0])) == 12,
        "EVE rig recording",
        f"{len(active)} channels · three cameras and three scanners · 12 synchronized samples with coverage masks",
    )
    for key, ticks in SCENES.items():
        base = f"reports/stack20/{key}/"
        drive = load(base + "report.json")
        proof = load(base + "replay.json")
        bag = load(base + "audit.json")
        ros = drive["wato"]
        good = (
            proof["verified"]
            and proof["scan_sha256"] == drive["scan_sha256"]
            and proof["ticks"] == drive["ticks"] == ticks == bag["ticks"]
            and bag["status"] == "pass"
            and not drive["contacts"]
            and not ros["expiry_start_ticks"]
            and ros["command_publishers"] == ["mpc_controller_node"]
            and ros["segmentation"]["segmented_scans"] == ticks // 6
            and ros["stack"]["counts"]["trajectory_core_calls"] > 0
            and bag["input_sha256"]["states.jsonl"] == file(base + "states.jsonl")
            and bag["input_sha256"]["report.json"] == files[base + "report.json"]
            and (
                key != "junction"
                or (drive["completed_stop"] and drive["first_restart_s"] is not None)
            )
        )
        check(
            good,
            "WATO ROS 2 · " + key,
            f"{drive['travel_m']:.2f} m · {ticks / 60:g} s · {bag['messages']:,} messages · {proof['scans']} scans · {len(drive['contacts'])} contacts",
        )
    gpu_run = load("reports/accelerator/imagined/report.json")
    replay = load("reports/accelerator/imagined/replay.json")
    trial = gpu_run["imagination"]
    model = load("reports/field/metrics.json")
    check(
        replay["verified"]
        and replay["scan_sha256"] == gpu_run["scan_sha256"]
        and not trial["actuation_enabled"]
        and trial["branches"] == 4 * trial["forecasts"]
        and trial["checkpoint_sha256"] == model["checkpoint_sha256"] == file("ring-road/field.npz"),
        "Advisory forecasts",
        f"{trial['branches']} policy branches at {trial['sample_hz']} Hz · {trial['forecast_ms_median']:.1f} ms median forecast · no actuation",
    )
    alt = load("reports/stack20/alternate.json")
    same = load("reports/stack20/native.json")
    mm = 1000 * alt["symmetric_nearest_median_p95_p99_max_m"][-1]
    check(
        same["same_hash"] == same["scans"] == alt["scans"] == 160
        and alt["max_xy_error_m"] == alt["max_count_delta"] == 0
        and mm < 1,
        "Replay portability",
        f"Same-runtime scans matched exactly. Other runtime matched {alt['same_hash']}/160 hashes. Maximum nearest-point difference was {mm:.4f} mm.",
    )
    data = load("ring-road/ring.json")
    cov = data["coverage_m"]
    proportion = (cov["extra_roof"] + cov["visual_tile"]) / data["length_m"]
    try:
        summary, limits = _observer(root, data, load, file)
    except (OSError, ValueError, KeyError, IndexError, TypeError) as exc:
        check(False, "Gaussian observer integrity", f"Invalid observer evidence. {exc}")
        limits = "Camera path coverage could not be verified."
    else:
        check(True, "Gaussian observer integrity", summary)
    for scene in SCENES:
        base = f"reports/eve21/{scene}/"
        result = load(base + "report.json")
        replay = load(base + "replay.json")
        audit = load(base + "audit.json")
        ros = result["wato"]
        eve = ros["eve"]
        counts = eve["counts"]
        ok = (
            all(
                file(base + name) == audit["input_sha256"][name]
                for name in ("report.json", "states.jsonl", "config.json")
            )
            and replay["verified"]
            and replay["scan_sha256"] == result["scan_sha256"]
            and replay["ticks"] == result["ticks"] == audit["ticks"] == 1080
            and counts["aligned_scans"] == replay["scans"] == 180
            and counts["routes_served"] >= 1
            and counts["tracked_boxes"] > 0
            and ros["command_publishers"] == ["mpc_controller_node"]
            and ros["stack"]["odom_publishers"] == ["eidos_transform_node"]
            and result["travel_m"] > 40
            and not result["contacts"]
        )
        if scene == "junction":
            greens = [
                e["tick"] / 60
                for e in eve["events"]
                if e["channel"] == "camera" and e["value"] == "green"
            ]
            ok = (
                ok
                and bool(greens)
                and result["first_zero_speed_s"] < greens[0] < result["first_restart_s"]
                and counts["despawn_wall"] > 0
                and not eve["open_walls"]
            )
        check(
            ok,
            f"EVE feedback · {scene}",
            f"{result['travel_m']:.1f} m driven · {counts['aligned_scans']} scans aligned · Eidos position RMSE {ros['stack']['position_rmse_m']:.3f} m · command replay verified against saved scans",
        )
    capture = load("reports/parity21/probe.json")
    trials = load("reports/parity21/repeats.json")["runs"]
    same_tick = capture["same_tick_diagnostic"]
    pair = [load(f"reports/parity21/{key}.json") for key in ("carla", "watosim")]
    check(
        all(
            d["sha256"] == file("reports/parity21/" + key + ".mcap")
            and d == capture[key]["manifest"]
            for key, d in zip(("carla", "watosim"), pair, strict=True)
        )
        and all(
            pair[0][k] == pair[1][k]
            for k in ("map", "scenario_sha256", "controller_sha256", "seed", "duration_s")
        )
        and same_tick["csv_sha256"] == file("reports/parity21/matched_ticks.csv")
        and len(trials) == 3,
        "Comparison input integrity",
        "Both MCAP hashes, the command source, map and aligned rows are checked. The vehicle comparison failed.",
    )
    tests = [
        load(f"reports/evidence/{name}.json")
        for name in ("measured", "separate", "corners", "simulated")
    ]
    scores, recording_summary = _recordings(load, file)
    check(
        all(0 < score <= 1 for score in scores.values()), "Recording provenance", recording_summary
    )
    check(
        len({test["frozen_sha256"] for test in tests}) == 1
        and all(
            test["grids"] == 3 * test["anchors"] * branches
            and test["grids"] == sum(case["grids"] for case in test["cases"].values())
            for test, branches in zip(tests, (1, 1, 1, 4), strict=True)
        ),
        "Frozen model evaluation",
        f"{sum(test['grids'] for test in tests):,} target grids across four evaluations of one frozen configuration. The data include overlapping views from the same drive.",
    )
    sensor = rig["same_drive"]
    blockers = [
        (
            "Full road capture",
            f"{limits} Direct height samples cover {proportion:.2%} of the circuit by length.",
        ),
        (
            "Camera and LiDAR fidelity",
            f"Front camera PSNR drops from {sensor['registered']['masked_psnr_db']:.1f} to {sensor['path']['masked_psnr_db']:.1f} dB at nominal poses. Side scanners cover {sensor['lidar_ne']['paired_fraction']:.0%} and {sensor['lidar_nw']['paired_fraction']:.0%} of measured rays.",
        ),
        (
            "Measured forecast quality",
            f"Across parts 0–3, pooled F1 was {scores['candidate']:.4f} for the candidate, "
            f"{scores['field']:.4f} for the existing field, {scores['point_latest_tuned']:.4f} "
            f"for the latest points and {scores['point_union_tuned']:.4f} for point union. "
            "The candidate remains advisory.",
        ),
        (
            "Complete autonomy",
            "The EVE runs use the main behaviour tree with a one-lane tile graph, a mapped signal and clustered LiDAR boxes. Production perception, localization and route planning still need wider validation.",
        ),
        (
            "Vehicle response against CARLA",
            f"{sum(t['status'] == 'failed' for t in trials)} of {len(trials)} braking comparisons failed. The peak same-tick differences are {same_tick['peak_position_m']:.3f} m and {same_tick['peak_speed_mps']:.3f} m/s.",
        ),
    ]
    return {
        "research_checks_pass": all(c["pass"] for c in checks),
        "retirement_ready": False,
        "checks": checks,
        "open_work": [{"name": k, "summary": v} for k, v in blockers],
        "inputs": files,
    }


def render(result):
    def section(rows):
        def row(r):
            status = "Open" if "pass" not in r else ("Pass" if r["pass"] else "Fail")
            return f'<article><b class="{status}">{status}</b><strong>{escape(r["name"])}</strong><p>{escape(r["summary"])}</p></article>'

        return "".join(map(row, rows))

    template = Path(__file__).with_name("qualification.html").read_text()
    count = sum(c["pass"] for c in result["checks"])
    return (
        template.replace("__COUNT__", f"{count} of {len(result['checks'])}")
        .replace("__ROWS__", section(result["checks"]))
        .replace("__OPEN__", section(result["open_work"]))
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path)
    p.add_argument(
        "--require-parity",
        action="store_true",
        help="Fail until matched evidence and integration work are complete",
    )
    a = p.parse_args()
    try:
        r = verify(SOURCE)
        if a.out:
            a.out.mkdir(exist_ok=True, parents=True)
            (a.out / "checks.json").write_text(json.dumps(r, indent=2, allow_nan=False) + "\n")
            (a.out / "index.html").write_text(render(r))
        for c in r["checks"]:
            print("PASS" if c["pass"] else "FAIL", c["name"])
        print("CARLA retirement blocked. See the open work in the report.")
        return int(not r["research_checks_pass"] or a.require_parity and not r["retirement_ready"])
    except (OSError, ValueError, IndexError, KeyError, TypeError) as e:
        print(f"Invalid qualification evidence. {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
