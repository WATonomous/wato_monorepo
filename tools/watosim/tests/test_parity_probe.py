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
"""The probe cannot certify a local candidate or an unverified CARLA bundle."""

import json
import math
from pathlib import Path

import numpy as np
import pytest

from watosim.carla_capture import COMMANDS, SCENARIO, register
from watosim.parity import _manifest, _read, _summarize
from watosim.parity_probe import Ribbon, observations, run
from watosim.record import sha

XODR = Path(__file__).resolve().parents[1] / "tools/parity/ringroad_carla.xodr"


def test_map_binding_and_independent_registration(tmp_path):
    (x, y, yaw), length, width = register(XODR)
    assert (x, y, yaw) == pytest.approx((218.1184714, -325.5736365, -1.920200297))
    assert length == pytest.approx(84.495477) and width == 3.7
    vertices, triangles = Ribbon(XODR).triangles()
    assert len(triangles) == 176 * 6
    assert np.isfinite(vertices).all()
    # The nominal vehicle origin starts at lane centre, with no fitted correction.
    assert np.min(np.linalg.norm(vertices[:, :2] - [-32, 1.85], axis=1)) < 1e-6
    changed = tmp_path / "other.xodr"
    changed.write_bytes(XODR.read_bytes() + b" ")
    with pytest.raises(ValueError, match="OpenDRIVE"):
        register(changed)


def test_no_baseline_stays_incomplete(tmp_path):
    pytest.importorskip("scipy")
    pytest.importorskip("embreex")
    report = run(XODR, tmp_path)
    assert report["status"] == "incomplete" and not report["passed"]
    assert not (tmp_path / "carla.json").exists()
    assert report["candidate"]["braking_distance_m"] == pytest.approx(1.912334, abs=0.001)
    assert report["candidate"]["final_speed_mps"] == 0
    cfg, topics, path = _manifest(tmp_path / "watosim.json", "watosim")
    samples = _read(cfg, topics, path)
    reasons = []
    stats = _summarize(cfg, topics, samples, reasons)
    assert reasons == []
    assert stats["streams"]["lidar"]["count"] == 91
    np.testing.assert_array_equal(samples["command"][:, 1:], COMMANDS)
    assert math.isclose(stats["streams"]["odom"]["path_m"], 12.181, abs_tol=0.001)
    assert cfg["controller_sha256"] == sha(tmp_path / "commands.json")


def test_empty_or_falsely_labelled_baseline_fails(tmp_path):
    raw = tmp_path / "returns.bin"
    raw.write_bytes(b"")
    path = tmp_path / "capture.json"
    path.write_text(
        json.dumps({"producer": "watosim", "scenario": SCENARIO, "returns_sha256": sha(raw)})
    )
    with pytest.raises(ValueError, match="provenance"):
        list(observations(tmp_path))
