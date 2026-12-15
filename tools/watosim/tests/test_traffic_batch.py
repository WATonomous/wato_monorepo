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
"""Reproducible intervention, model and traffic-screen contracts."""

import gzip
import hashlib
import json

import numpy as np
import pytest

from watosim.sweeps import _full, combine, mine, run_shard, summarize
from watosim.traffic_batch import (
    BRANCHES,
    generate,
    load_model,
    residual,
    rollout,
    scene,
)


def test_gap_velocity_and_trend_have_the_training_units(tmp_path):
    weights, _ = load_model()
    h = np.array([15.0, 14.2, 13.85, 13.1, 12.65, 12.1])
    slope = np.polyfit(np.arange(-1, 0.1, 0.2), h, 1)[0]
    recent = (h[-1] - h[-3]) / 0.4
    prediction = np.dot([1, slope, recent - slope], weights)
    assert residual(h, weights) == pytest.approx(2 * (recent - prediction))
    bad = tmp_path / "model.json"
    bad.write_text('{"schema":"watosim.gap_response.v1","coefficients":[1, 2, 1e100]}')
    with pytest.raises(ValueError):
        load_model(bad)


def test_matched_speed_intervention_keeps_initial_actors_and_start_speed():
    p = generate(602, 491)
    baseline, slow, rules = [scene(p, b, 491) for b in BRANCHES]
    assert baseline == rules
    assert slow["speed"] == pytest.approx(baseline["speed"] * 0.65)
    assert slow["traffic"] == baseline["traffic"]
    assert slow["initial_speed"] == baseline["initial_speed"]
    assert len(slow["traffic"]["actors"]) == 4
    assert p != generate(602, 492)


def test_policy_ablation_and_first_overlap():
    pytest.importorskip("torch")
    cases = [generate(602, 491), generate(0, 0), generate(5035, 491)]
    weights, _ = load_model()
    result = rollout(cases, 4, weights)
    assert result.shape == (3, 3, 8)
    # Only reducing cruise causes the early rear overlap in the first queue.
    assert result[0, 1, 0] < 0 < result[0, 0, 0]
    assert 0 < result[0, 1, 4] < 1.5
    assert result[1, 0, 7] != result[1, 2, 7]
    assert result[2, 0, 1] < 0
    # Constant gap-rate predictions change no follower accelerations.
    neutral = rollout(cases, 4, (0.0, 1.0, 1.0))
    np.testing.assert_allclose(neutral[:, 0], neutral[:, 2], atol=2e-5)
    np.testing.assert_array_equal(neutral[:, 2], result[:, 2])
    assert mine(result, 1) == [(0, "lower cruise changed overlap")]


def test_shards_reorder_and_validate_inputs(tmp_path):
    pytest.importorskip("torch")
    folders = [tmp_path / f"part{i}" for i in range(2)]
    args = {"seed": 83, "count": 15, "seconds": 2.0, "device": "cpu"}
    for rank, folder in enumerate(folders):
        run_shard(out=folder, **args, rank=rank, shards=2, batch=5)
    run_shard(out=tmp_path / "single", **args, batch=9)
    _, params, values, _ = combine(folders[::-1])
    _, inputs, ref, _ = combine([tmp_path / "single"])
    np.testing.assert_array_equal(params, inputs)
    np.testing.assert_allclose(values, ref, atol=1e-5)
    with pytest.raises(ValueError, match="Incomplete shard set"):
        combine(folders[:1])
    with pytest.raises(ValueError, match="duplicate rank"):
        combine(folders[:1] * 2)
    with pytest.raises(ValueError, match="unused"):
        run_shard(out=folders[0], **args)
    with (folders[0] / "cases.npz").open("ab") as f:
        f.write(b"wrong")
    with pytest.raises(ValueError, match="checksum"):
        combine(folders)


def test_campaign_checks_matched_baseline_and_rejects_seed_change(tmp_path):
    pytest.importorskip("torch")
    src = tmp_path / "part"
    args = {"count": 610, "seconds": 1.5, "device": "cpu"}
    run_shard(out=src, seed=491, **args)
    baseline = tmp_path / "base"
    b = summarize(shards=[src], out=baseline)
    assert 602 in b["flagged_ids"]["lower_cruise"]
    b["flagged_ids"]["lower_cruise"].remove(602)
    (baseline / "summary.json").write_text(json.dumps(b))
    r = summarize(shards=[src], out=tmp_path / "pair", baseline=baseline)
    assert r["regressions"] == [{"stage": "screen", "branch": "lower_cruise", "id": 602}]
    other = tmp_path / "different"
    run_shard(out=other, seed=490, **args)
    with pytest.raises(ValueError, match="Incompatible baseline"):
        summarize(shards=[other], out=tmp_path / "invalid", baseline=baseline)


def test_tile_promotion_writes_sensor_and_input_trace(demo_tile, tmp_path):
    pytest.importorskip("scipy")
    pytest.importorskip("embreex")
    weights, _ = load_model()
    f = tmp_path / "trace.gz"
    report = _full((0, "learned", demo_tile, generate(0, 0), 0, 1.5, weights, f))
    assert report["learned_updates"] > 0
    assert report["trace_sha256"] == hashlib.sha256(f.read_bytes()).hexdigest()
    with gzip.open(f, "rt") as stream:
        data = [json.loads(line) for line in stream]
    assert [s["tick"] for s in data] == list(range(90))
    assert len([s for s in data if "scan_sha256" in s]) == report["scans"] == 15
