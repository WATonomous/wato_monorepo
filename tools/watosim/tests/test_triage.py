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
"""The margin is an independent decision on existing screen outputs."""

import json
from pathlib import Path

import numpy as np
import pytest

from watosim.triage import (
    BRANCHES,
    MARGIN_M,
    PER_STRATUM,
    STRATA,
    clearance,
    comparison,
    records,
    sample,
    strata,
    workload,
)


def test_worst_adjacent_gap_and_inclusive_thresholds():
    measurements = np.full((4, 3, 8), 10.0)
    measurements[:, :, 4:] = -1
    measurements[:, 1, 3] = [0.0, MARGIN_M, 2 * MARGIN_M, 2 * MARGIN_M + 0.01]
    untouched = measurements.copy()
    gaps = clearance(measurements)
    np.testing.assert_array_equal(strata(gaps), [0, 1, 2, 3])
    np.testing.assert_array_equal(untouched, measurements)
    n = workload(gaps)
    assert n["overlap"] == {"flags": 1, "queues": 1, "paired_runs": 3}
    assert n["margin"] == {"flags": 2, "queues": 2, "paired_runs": 6}
    measurements[1, 2, 0] = np.nan
    with pytest.raises(ValueError):
        clearance(measurements)


def test_stratified_draw_is_seeded_and_rejects_missing_controls():
    gaps = np.repeat(np.tile(np.arange(4)[:, None], (1, 3)), 10, axis=0).astype(float)
    gaps[gaps == 3] = 4.0
    a = sample(gaps, 7043)
    assert a == sample(gaps, 7043)
    assert a != sample(gaps, 9931)
    assert len(set(a)) == PER_STRATUM * len(STRATA)
    for name in STRATA:
        assert sum(x == name for _, x in a) == PER_STRATUM
    with pytest.raises(ValueError):
        sample(gaps[:30], 7043)


def test_margin_can_miss_contacts_and_raise_false_flags():
    rows = [
        {"gap_m": 1.0, "queue_gap_m": -1.0, "hit": True},
        {"gap_m": -1.0, "queue_gap_m": -1.0, "hit": False},
        {"gap_m": 2.0, "queue_gap_m": -1.0, "hit": True},
    ]
    out = comparison(rows)
    assert out["contacts"] == 2
    assert out["overlap"]["missed"] == 2
    assert out["margin"] == {"flags": 2, "caught": 1, "missed": 1, "flagged_clear": 1}
    assert out["paired_margin"]["missed"] == 0


def test_incomplete_confirmations_fail_closed():
    cfg = {"seed": 3, "count": 1, "seconds": 8}
    row = {
        "id": 0,
        "end": "duration",
        "issues": [],
        "ticks": 480,
        "contact_s": None,
        "contact_labels": [],
        "scan_sha256": "",
        "trace_sha256": "",
    }
    gaps = np.ones((1, 3))
    checks = {
        "config": cfg,
        "selection": [{"id": 0, "reason": "control"}],
        "confirmed": [dict(row, branch=b) for b in reversed(BRANCHES)],
    }
    rows = records(cfg, gaps, checks)
    assert [r["branch"] for r in rows] == list(BRANCHES)
    checks["confirmed"][0]["ticks"] = 120
    with pytest.raises(ValueError, match="Incomplete"):
        records(cfg, gaps, checks)
    checks["confirmed"].pop(0)
    with pytest.raises(ValueError, match="Missing"):
        records(cfg, gaps, checks)


def test_bundled_report_is_consistent():
    path = Path(__file__).resolve().parents[1] / "reports/triage/summary.json"
    if not path.is_file():
        pytest.skip("Source checkout without campaign output")
    report = json.loads(path.read_text())
    for label, n in (("reference", 18), ("fresh", 96)):
        group = report[label]
        assert group["checks"] == comparison(group["rows"])
        assert group["checks"]["runs"] == n
        assert group["checks"]["margin"]["missed"] <= group["checks"]["overlap"]["missed"]
    assert set(report["seeds"]) == {r["seed"] for r in report["fresh"]["rows"]}
