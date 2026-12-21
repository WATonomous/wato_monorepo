#!/usr/bin/env python3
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
"""Check the eidos factor regression rule on the runs of the suite (tools/eidos_regression/suite.py).

    check.py [--suite bags/eidos_regression/suite.json] [--prefix reg_ --prefix abl_]
             [--tolerance live_median=0.2,final_ate_rmse=0.2] [--json out.json]

The rule: adding a factor plugin must not make the graph worse by more than the run-to-run noise.
For every edge (configuration A, A + one plugin) of the suite, and every checked metric m:

    m(A + plugin) <= m(A) + tolerance(m)

Edges and their verdicts:
  PASS   every checked metric holds the rule
  FAIL   a metric got worse by more than its tolerance, or the run with the plugin crashed (no saved
         map), or it did not cover the drive (eidos hung or died part way)
  SKIP   a run was not made (shown, does not fail the check)
A crashed or incomplete base run cannot be compared: adding the plugin passes if its own run is whole.

A configuration's run is the first <runs-dir>/<prefix><name> with a saved map, over the prefixes in
the order given, so new runs (reg_) can stand in front of older ones (abl_, the Nov 2026 ablation).
Exit status 1 if any edge fails.
"""

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
MONO = HERE.parents[1]
sys.path.insert(0, str(HERE.parent))

import eidos_visual_eval as ev  # noqa: E402

DEFAULT_TOLERANCE = {
    "live_median": 0.2,
    "final_ate_rmse": 0.2,
}  # m; twin runs, Nov 2026
COMPLETE_FRACTION = 0.95  # of the longest drive any run covered
SHOWN = ["live_p95", "live_max", "drift_1000m_pct", "stale_max"]


def parse_tolerance(text):
    out = {}
    for part in text.split(","):
        name, value = part.split("=")
        out[name.strip()] = float(value)
    return out


def find_run(runs_dir: Path, prefixes, name):
    """(run dir, status): status ok | crashed (dir without a map) | missing."""
    crashed = None
    for prefix in prefixes:
        path = runs_dir / f"{prefix}{name}"
        if (path / "map.map").exists() and (path / "out").exists():
            return path, "ok"
        if path.exists() and crashed is None:
            crashed = path
    return (crashed, "crashed") if crashed else (None, "missing")


def score(path: Path, windows):
    run = ev.Run(path)
    run.calibrate()
    return ev.ablation_metrics(run, windows)


def fmt(v, f="%.2f"):
    return "-" if v is None or v != v else f % v


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--suite", type=Path, default=MONO / "bags" / "eidos_regression" / "suite.json"
    )
    parser.add_argument(
        "--runs-dir", type=Path, default=MONO / "bags" / "eidos_visual_eval"
    )
    parser.add_argument(
        "--prefix",
        action="append",
        help="run name prefixes, in order (default: reg_, abl_)",
    )
    parser.add_argument(
        "--tolerance", type=parse_tolerance, default=dict(DEFAULT_TOLERANCE)
    )
    parser.add_argument("--json", type=Path, help="write the metrics and verdicts here")
    args = parser.parse_args(argv)
    prefixes = args.prefix or ["reg_", "abl_"]

    suite = json.loads(args.suite.read_text())
    a, b = (float(v) for v in suite["outage_window"].split(":"))
    windows = [(a, b)]
    key = f"outage_{a:.0f}_{b:.0f}"

    # ---- score every configuration's run ----
    metrics, where, status = {}, {}, {}
    for c in suite["configs"]:
        path, st = find_run(args.runs_dir, prefixes, c["name"])
        where[c["name"]] = path.name if path else "-"
        status[c["name"]] = st
        if st == "ok":
            m = score(path, windows)
            if m is None:
                status[c["name"]] = "crashed"
            else:
                metrics[c["name"]] = m
    longest = max((m["driven_m"] for m in metrics.values()), default=0.0)
    for name, m in metrics.items():
        if m["driven_m"] < COMPLETE_FRACTION * longest:
            status[name] = "incomplete"

    print(
        f"Runs ({args.runs_dir}, prefixes {', '.join(prefixes)}); errors in m against the INS"
    )
    ev.table(
        "Configurations",
        [
            "config",
            "run",
            "status",
            "km",
            "live median",
            "final ATE",
            "live p95 / max",
            "1 km drift %",
            f"outage {a:.0f}-{b:.0f} s: states / max gap s / stale max",
            "LISO re-acq / own cam kf",
        ],
        [
            [
                c["name"],
                where[c["name"]],
                status[c["name"]],
                fmt(metrics.get(c["name"], {}).get("driven_m", float("nan")) / 1000.0),
                fmt(metrics.get(c["name"], {}).get("live_median")),
                fmt(metrics.get(c["name"], {}).get("final_ate_rmse")),
                fmt(metrics.get(c["name"], {}).get("live_p95"))
                + " / "
                + fmt(metrics.get(c["name"], {}).get("live_max")),
                fmt(metrics.get(c["name"], {}).get("drift_1000m_pct")),
                (
                    f"{metrics[c['name']].get(key + '_states', '-')} / "
                    + fmt(metrics[c["name"]].get(key + "_max_gap_s"), "%.1f")
                    + " / "
                    + fmt(metrics[c["name"]].get(key + "_stale_max"))
                )
                if c["name"] in metrics and c.get("outage")
                else "",
                (
                    f"{metrics[c['name']].get('reacquisitions', '-')} / {metrics[c['name']].get('camera_own_keyframes', '-')}"
                )
                if c["name"] in metrics
                else "",
            ]
            for c in suite["configs"]
        ],
    )

    # ---- the rule, edge by edge ----
    verdicts = []
    for base, with_plugin, plugin in suite["edges"]:
        sb, sw = status[base], status[with_plugin]
        notes, failed = [], []
        if sw == "missing" or sb == "missing":
            verdict = "SKIP"
            notes.append(
                "not run: "
                + ", ".join(
                    n for n, s in ((base, sb), (with_plugin, sw)) if s == "missing"
                )
            )
        elif sw in ("crashed", "incomplete"):
            verdict = "FAIL"
            failed.append(f"{with_plugin} {sw}")
        elif sb in ("crashed", "incomplete"):
            verdict = "PASS"
            notes.append(f"base {sb}")
        else:
            mb, mw = metrics[base], metrics[with_plugin]
            for name, tol in args.tolerance.items():
                if mb.get(name) is None or mw.get(name) is None:
                    continue
                delta = mw[name] - mb[name]
                text = f"{name} {mb[name]:.2f} -> {mw[name]:.2f} ({delta:+.2f})"
                (failed if delta > tol else notes).append(text)
            verdict = "FAIL" if failed else "PASS"
        verdicts.append(
            {
                "base": base,
                "with": with_plugin,
                "plugin": plugin,
                "verdict": verdict,
                "failed": failed,
                "notes": notes,
            }
        )
    ev.table(
        "Rule: adding a factor plugin must not raise "
        + ", ".join(f"{n} by more than {t:.2f} m" for n, t in args.tolerance.items()),
        ["without", "+ plugin", "with", "verdict", "detail"],
        [
            [
                v["base"],
                v["plugin"],
                v["with"],
                v["verdict"],
                "; ".join(v["failed"] + v["notes"]),
            ]
            for v in verdicts
        ],
    )

    rows = []
    for default, variant, option in suite.get("variants", []):
        if status.get(default) == "ok" and status.get(variant) == "ok":
            md, mv = metrics[default], metrics[variant]
            rows.append(
                [default, option, variant]
                + [
                    f"{fmt(md.get(n))} -> {fmt(mv.get(n))}"
                    for n in list(args.tolerance) + ["live_max", key + "_stale_max"]
                ]
            )
    if rows:
        ev.table(
            "Plugin options (reported, not checked)",
            ["default", "option", "run"]
            + list(args.tolerance)
            + ["live_max", "outage stale max"],
            rows,
        )

    counts = {
        k: sum(v["verdict"] == k for v in verdicts) for k in ("PASS", "FAIL", "SKIP")
    }
    print(
        f"\n{counts['PASS']} passed, {counts['FAIL']} failed, {counts['SKIP']} skipped (not run)"
    )
    if args.json:
        args.json.write_text(
            json.dumps(
                {
                    "tolerance": args.tolerance,
                    "runs": where,
                    "status": status,
                    "metrics": {
                        n: {k: v for k, v in m.items() if not k.endswith("_series")}
                        for n, m in metrics.items()
                    },
                    "edges": verdicts,
                },
                indent=1,
            )
        )
        print(f"wrote {args.json}")
    return 1 if counts["FAIL"] else 0


if __name__ == "__main__":
    sys.exit(main())
