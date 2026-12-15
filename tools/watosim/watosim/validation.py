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
"""Parallel Ring Road screening and full LiDAR confirmation.

Use python -m watosim.validation --help. The fast tier ray-tests moving
volumes only. Always inspect the matching full-tile replay of a finding.
"""

from __future__ import annotations

import argparse
import gzip
import hashlib
import json
import math
import os
import random
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path

import numpy as np

from .drive import Lane, TileDrive, corridor_distance
from .dynamics import TICK_HZ, Vehicle, limit, stamp
from .gap_control import GapControl
from .reactive import PRESETS, ReactiveTraffic, preset
from .terrain import Terrain
from .tile_map import TileMap
from .types import Command

# 0.25 degree lateral spacing, single horizontal sheet at bumper height.
_TAN = np.tan(np.deg2rad(np.linspace(-30.0, 30.0, 241)))


def scan(ego, actors, path, control=None, time_ns=None):
    """Nearest oriented-rectangle surfaces followed by the normal corridor filter."""
    c, s = math.cos(ego.yaw), math.sin(ego.yaw)
    closest = np.full(len(_TAN), np.inf)
    for a in actors:
        dx, dy = a["x"] - ego.x, a["y"] - ego.y
        x, y = dx * c + dy * s, dy * c - dx * s
        left, wide = a["length"] * 0.5, a["width"] * 0.5
        if x < -left - wide or x > 33 + left + wide or abs(y) > max(x, 0) * 0.58 + left + wide:
            continue
        rel = a["yaw"] - ego.yaw
        u, v = math.cos(rel), math.sin(rel)
        rx, ry = u + v * _TAN, -v + u * _TAN
        sx, sy = x * u + y * v, y * u - x * v
        # Parallel rays are handled explicitly, including rays on a box edge.
        with np.errstate(divide="ignore", invalid="ignore"):
            t0, t1 = (sx - left) / rx, (sx + left) / rx
            t2, t3 = (sy - wide) / ry, (sy + wide) / ry
        lo, hi = np.minimum(t0, t1), np.maximum(t0, t1)
        low, high = np.minimum(t2, t3), np.maximum(t2, t3)
        for begin, end, direction, center, extent in (
            (lo, hi, rx, sx, left),
            (low, high, ry, sy, wide),
        ):
            mask = abs(direction) < 1e-10
            begin[mask] = -np.inf if abs(center) <= extent else np.inf
            end[mask] = np.inf
        enter, leave = np.maximum(lo, low), np.minimum(hi, high)
        use = (leave >= enter) & (enter > 0) & (enter < closest)
        closest[use] = enter[use]
    hit = np.isfinite(closest)
    points = np.column_stack((closest[hit], closest[hit] * _TAN[hit]))
    heights = np.ones(len(points))
    if control is not None:
        control.observe_sides(time_ns, ego, points, heights, path)
    return corridor_distance(ego, points, heights, path)


def separation(x, y, yaw, half_length, half_width, a):
    """Largest projected separation on any of four planar box axes."""
    dx, dy = a["x"] - x, a["y"] - y
    c, s = math.cos(yaw), math.sin(yaw)
    u, v = math.cos(a["yaw"]), math.sin(a["yaw"])
    forward, side = abs(c * u + s * v), abs(c * v - s * u)
    length, width = a["length"] * 0.5, a["width"] * 0.5
    return max(
        abs(c * dx + s * dy) - half_length - length * forward - width * side,
        abs(c * dy - s * dx) - half_width - width * forward - length * side,
        abs(u * dx + v * dy) - length - half_length * forward - half_width * side,
        abs(u * dy - v * dx) - width - half_width * forward - half_length * side,
    )


class Score:
    def __init__(self):
        self.issues = set()
        self.closest = math.inf
        self.peak = 0.0
        self.stops = self.stuck = self.ticks = 0
        self.prev_x = self.start = self.contact_s = None
        self.pending = False
        self.stopped = False

    def observe(self, p, actors, signal, reason, target, near, accel, contacts=()):
        if self.ticks == 0:
            self.start = p.x
        self.peak = max(self.peak, -accel)
        gap = math.inf
        for i, a in enumerate(actors):
            gap = min(gap, separation(p.x, p.y, p.yaw, 2.06, 0.91, a))
            for j in range(i):
                b = actors[j]
                if (
                    separation(b["x"], b["y"], b["yaw"], b["length"] * 0.5, b["width"] * 0.5, a)
                    <= 0
                ):
                    self.issues.add("actor_overlap")
        self.closest = min(self.closest, gap)
        if (gap <= 0 or contacts) and self.contact_s is None:
            self.issues.add("contact")
            self.contact_s = round(self.ticks / TICK_HZ, 4)
        if signal and self.prev_x is not None:
            if signal["phase"] == "red" and self.prev_x + 2.06 < signal["stop_x"] <= p.x + 2.06:
                self.issues.add("red_light")
        if reason == "yielding":
            self.pending = True
        if self.pending and p.speed <= 0.005:
            self.pending = False
        if self.pending and target > 0:
            self.issues.add("rolling_yield")
            self.pending = False
        if p.speed <= 0.005 and not self.stopped and self.ticks and reason != "end of tile":
            self.stops += 1
        self.stopped = p.speed <= 0.005
        if (
            self.stopped
            and near is None
            and reason != "end of tile"
            and (not signal or signal["phase"] == "green")
        ):
            self.stuck += 1
        else:
            self.stuck = 0
        if self.stuck >= 4 * TICK_HZ:
            self.issues.add("deadlock")
        self.prev_x = p.x
        self.ticks += 1

    def summary(self, case):
        return {
            **case,
            "issues": sorted(self.issues),
            "ticks": self.ticks,
            "contact_s": self.contact_s,
            "travel": round(self.prev_x - self.start, 3),
            "peak_decel": round(self.peak, 3),
            "stops": self.stops,
            "clearance": round(self.closest, 4) if math.isfinite(self.closest) else None,
        }


def generate(index, seed=0, seconds=14):
    """One random stream per trial. Task scheduling cannot affect draws."""
    trial_seed = (seed + index * 2654435761) % 2**32
    rng = random.Random(trial_seed)
    standard = index < len(PRESETS)
    return {
        "id": index,
        "mode": PRESETS[index % len(PRESETS)],
        "seed": trial_seed,
        "speed": 8.0 if standard else round(rng.uniform(5.0, 11.5), 3),
        "initial_speed": 0.0 if standard else round(rng.uniform(0.0, 10.5), 3),
        "seconds": seconds,
    }


@lru_cache(maxsize=1)
def _road(tile):
    lane = Lane(TileMap(tile).route)
    terrain = Terrain.load(Path(tile) / "terrain.npz")
    return lane, terrain


def screen(tile, case):
    lane, terrain = _road(tile)
    sim = ReactiveTraffic(lane, terrain, preset(case["mode"], case["seed"]))
    plant = Vehicle(lane.pose(27.0, speed=case["initial_speed"]), full_stop=True)
    control = GapControl()
    report = Score()
    terminal = False
    finish = min(132.0, lane.end - 3)
    obstacle = None
    for tick in range(round(case["seconds"] * TICK_HZ)):
        p = plant.pose
        actors = sim.at(tick / TICK_HZ, p)
        if tick % 6 == 0:
            near = scan(p, actors, lane.path(p), control, stamp(tick))
            obstacle = None if near is None else p.x + near
            control.observe(stamp(tick), obstacle)
        near = max(0.0, obstacle - p.x) if obstacle is not None else None
        terminal = terminal or finish - p.x < 2 + 0.42 * p.speed + p.speed * p.speed / 7.0
        if terminal:
            speed, reason = 0.0, "end of tile"
        else:
            speed, reason = control.plan(p, near, case["speed"])
            speed, reason = sim.obey_signal(p, speed, reason)
        report.observe(p, actors, sim.signal, reason, speed, near, plant.accel)
        if report.contact_s is not None or p.x >= finish:
            break
        look = limit(2.4 + 0.54 * p.speed, 4.2, 8.0)
        dy = sim.road.lane(p.x + look)[0] - p.y
        side = dy * math.cos(p.yaw) - look * math.sin(p.yaw)
        steer = limit(math.atan2(2 * 2.57 * side, dy * dy + look * look), -0.42, 0.42)
        plant.submit(Command(speed, steer), stamp(tick))
        plant.step()
    return report.summary(case)


def _worker(pair):
    return screen(*pair)


def confirm(tile, case, trace):
    """Run production TileDrive. Save a compact trace for independent inspection."""
    sim = TileDrive(
        tile,
        traffic=case["mode"],
        seed=case["seed"],
        initial_speed=case["initial_speed"],
        speed=case["speed"],
    )
    report = Score()
    digest = hashlib.sha256()
    with (
        Path(trace).open("xb") as f,
        gzip.GzipFile(filename="", mode="wb", fileobj=f, mtime=0) as stream,
    ):
        for _ in range(round(case["seconds"] * TICK_HZ)):
            cmd = sim.control()
            p = sim.vehicle.pose
            report.observe(
                p,
                sim.actors,
                sim.signal,
                sim.plan.reason,
                cmd.speed,
                sim.near,
                sim.imu.accel,
                sim.contacts,
            )
            row = {
                "tick": sim.tick,
                "x": p.x,
                "y": p.y,
                "yaw": p.yaw,
                "speed": p.speed,
                "reason": sim.plan.reason,
                "command": [cmd.speed, cmd.steer],
                "actors": sim.actors,
                "obstacle": sim.near,
                "signal": sim.signal,
                "contacts": sim.contacts,
            }
            if sim.tick % 6 == 0:
                points = sim.last_scan.points.tobytes()
                digest.update(points)
                row["scan_sha256"] = hashlib.sha256(points).hexdigest()
            stream.write((json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n").encode())
            if sim.finished:
                break
            sim.advance()
    return {**report.summary(case), "trace": Path(trace).name, "scan_sha256": digest.hexdigest()}


def _metrics(rows):
    counts = Counter(issue for row in rows for issue in row["issues"])
    gaps = [r["clearance"] for r in rows if r["clearance"] is not None]
    return {
        "contacts": counts["contact"],
        "rule_violations": counts["red_light"],
        "missed_stops": counts["rolling_yield"],
        "deadlocks": counts["deadlock"],
        "actor_overlaps": counts["actor_overlap"],
        "stops": sum(r["stops"] for r in rows),
        "max_decel": max((r["peak_decel"] for r in rows), default=None),
        "minimum_clearance": min(gaps, default=None),
    }


def _totals(rows):
    n = sum(bool(r["issues"]) for r in rows)
    return {"count": len(rows), "passed": len(rows) - n, "failed": n}


_CONFIG = ("id", "mode", "seed", "speed", "initial_speed", "seconds")


def compare(rows, baseline):
    """Flag newly observed issues in a paired deterministic comparison."""
    prior = {r["id"]: r for r in baseline}
    if len(prior) != len(baseline) or len(rows) != len(prior):
        raise ValueError("Different baseline case counts or duplicate IDs")
    regressions = []
    for row in rows:
        old = prior.get(row["id"])
        if not old or any(old[k] != row[k] for k in _CONFIG):
            raise ValueError(f"Mismatched baseline case {row['id']}")
        if set(row["issues"]) - set(old["issues"]):
            regressions.append(row["id"])
    return regressions


def _dump(data, dst):
    dst.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def _jsonl(path):
    with path.open() as source:
        return [json.loads(line) for line in source]


def _pick(rows, extra):
    # Nominal run of each family, then one of each distinct issue and the
    # remaining findings with smallest separation. Preserve reproducibility.
    chosen = {}
    for row in rows:
        chosen.setdefault((row["mode"], "nominal"), row)
    failures = [r for r in rows if r["issues"]]
    failures.sort(key=lambda r: (math.inf if r["clearance"] is None else r["clearance"], r["id"]))
    for row in failures:
        for issue in row["issues"]:
            chosen.setdefault((row["mode"], issue), row)
    selected = {r["id"]: r for r in [*chosen.values(), *failures]}
    nominal = len({r["mode"] for r in rows})
    return list(selected.values())[: nominal + extra]


def validate_suite(
    *,
    tile,
    out,
    count,
    seed=0,
    seconds=14.0,
    workers=3,
    extra=5,
    fast_only=False,
    baseline=None,
    replay=None,
    case_id=None,
):
    """Screen cases, optionally confirm with full LiDAR, and emit a reproducible report."""
    if not (
        1 <= count <= 1_000_000
        and 1 <= workers <= 64
        and 1 <= seconds <= 360
        and 0 <= extra <= 1000
        and 0 <= seed <= 2**32 - 1
    ):
        raise ValueError("Invalid count, workers, duration, confirmation count or seed")
    out = Path(out)
    tile = Path(tile).resolve()
    if out.exists() and any(out.iterdir()):
        raise ValueError("Choose an unused output folder")
    if replay is not None:
        if case_id is None:
            raise ValueError("--replay requires --case")
        source = [r for r in _jsonl(Path(replay) / "cases.jsonl") if r["id"] == case_id]
        if len(source) != 1:
            raise ValueError("Case ID missing or ambiguous")
        cases = [{k: source[0][k] for k in _CONFIG}]
        # Verify the same materialized scene will be used on replay.
        scene = preset(cases[0]["mode"], cases[0]["seed"])
        if scene != source[0]["scene"]:
            raise ValueError("Scene generator differs from saved manifest")
    else:
        if case_id is not None:
            raise ValueError("--case requires --replay")
        cases = [generate(i, seed, seconds) for i in range(count)]
    workers = min(workers, len(cases))
    out.mkdir(exist_ok=True, parents=True)
    started = time.monotonic()
    rows = []

    def collect(results):
        with (out / "cases.jsonl").open("x") as stream:
            for row in results:
                full = {**row, "scene": preset(row["mode"], row["seed"])}
                stream.write(json.dumps(full, allow_nan=False, separators=(",", ":")) + "\n")
                rows.append(row)
                if len(rows) % 100 == 0 or len(rows) == len(cases):
                    stream.flush()
                    failed = sum(bool(r["issues"]) for r in rows)
                    print(
                        f"Screened {len(rows)}/{len(cases)} · {failed} flagged · "
                        f"{len(rows) / (time.monotonic() - started):.1f} cases/s",
                        flush=True,
                    )

    if workers == 1:
        collect(screen(tile, c) for c in cases)
    else:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            collect(pool.map(_worker, ((tile, c) for c in cases), chunksize=8))
    elapsed = time.monotonic() - started
    reference = _jsonl(Path(baseline) / "cases.jsonl") if baseline else []
    regressions = compare(rows, reference) if baseline else []
    examples = _pick(rows, extra)
    if baseline:
        # Replay previously failing inputs even if this screen no longer flags them.
        previous = {r["id"] for r in _pick(reference, extra)}
        examples.extend(r for r in rows if r["id"] in previous and r not in examples)
        for r in reference:
            if r["scene"] != preset(r["mode"], r["seed"]):
                raise ValueError(f"Baseline scene drift in case {r['id']}")
    checked = []
    if not fast_only:
        for row in examples:
            case = {key: row[key] for key in _CONFIG}
            case_no = row["id"]
            q = confirm(tile, case, out / f"trace-{case_no}.jsonl.gz")
            checked.append(q)
            print(f"Full scan {case_no} {q['mode']} · {q['issues'] or 'clear'}", flush=True)
    if baseline and checked:
        prior = json.loads((Path(baseline) / "summary.json").read_text())["confirmed"]
        both = {r["id"] for r in prior} & {r["id"] for r in checked}
        observed = compare(
            [r for r in checked if r["id"] in both], [r for r in prior if r["id"] in both]
        )
        regressions = sorted(set(regressions + observed))
    summary = {
        **_totals(rows),
        "workers": workers,
        "elapsed_s": round(elapsed, 3),
        "rate_hz": round(len(rows) / elapsed, 3),
        "seed": seed if not replay else None,
        "simulated_s": round(sum(r["ticks"] for r in rows) / TICK_HZ, 3),
        "metrics": _metrics(rows),
        "modes": {m: _totals([r for r in rows if r["mode"] == m]) for m in PRESETS},
        "examples": examples,
        "confirmed": checked,
        "full_metrics": _metrics(checked),
        "regressions": regressions,
        "compared": baseline is not None,
        "total_s": round(time.monotonic() - started, 3),
        "manifest_sha256": hashlib.sha256((out / "cases.jsonl").read_bytes()).hexdigest(),
    }
    _dump(summary, out / "summary.json")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tile", type=Path, default=Path("ring-road"))
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--count", type=int, default=2000)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--seconds", type=float, default=14.0)
    parser.add_argument("--workers", type=int, default=min(os.cpu_count() or 1, 4))
    parser.add_argument(
        "--extra", type=int, default=5, help="Additional failing cases for confirmation"
    )
    parser.add_argument("--fast-only", action="store_true")
    parser.add_argument("--baseline", type=Path, help="Prior report directory with matched cases")
    parser.add_argument("--replay", type=Path, help="Replay one case from this report directory")
    parser.add_argument("--case", type=int, dest="case_id")
    parser.add_argument(
        "--fail-on-issue", action="store_true", help="Also fail on any screen or full finding"
    )
    options = vars(parser.parse_args())
    strict = options.pop("fail_on_issue")
    try:
        result = validate_suite(**options)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    print(
        json.dumps(
            {k: result[k] for k in ("count", "passed", "failed", "metrics", "regressions")},
            indent=2,
        )
    )
    failed = result["failed"] or any(r["issues"] for r in result["confirmed"])
    return int(bool(result["regressions"] or (strict and failed)))


if __name__ == "__main__":
    raise SystemExit(main())
