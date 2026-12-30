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
"""Reapply inputs. Mutating recorded output must be detectable."""

import json
from copy import deepcopy
from pathlib import Path

import pytest

pytest.importorskip("scipy")
pytest.importorskip("embreex")

from watosim import replay_drive
from watosim.drive import TileDrive, record_drive
from watosim.play import step


@pytest.fixture(scope="module")
def drive(demo_tile, tmp_path_factory):
    directory = tmp_path_factory.mktemp("replay")
    cfg = {"traffic": "reactive", "seed": 29, "initial_speed": 5.0}
    sim = TileDrive(demo_tile, **cfg)
    record_drive(sim, directory, seconds=0.6)
    if not (directory / "config.json").exists():
        (directory / "config.json").write_text(json.dumps(cfg))
    records = [json.loads(line) for line in (directory / "states.jsonl").read_text().splitlines()]
    return sim, cfg, directory, records


def test_reintegrate_drive_report(demo_tile, drive):
    _, _, directory, _ = drive
    result = replay_drive.replay(demo_tile, directory)
    assert result["verified"] and result["ticks"] == 36
    assert result["scans"] == 6 and result["actor_poses"] == 108
    assert result["max_position_error_m"] == 0.0
    report = json.loads((directory / "report.json").read_text())
    assert result["scan_sha256"] == report["scan_sha256"]


def test_mixed_manual_browser_trace_and_bundle(demo_tile, drive, tmp_path):
    sim, cfg, _, _ = drive
    sim.reset()
    trace = []
    for i in range(4):
        step(
            sim,
            {"ticks": 7, "steer": 0.2, "throttle": 0.25, "mode": "manual" if i < 3 else "auto"},
            trace,
        )
    rows = [json.loads(line) for line in trace]
    path = tmp_path / "drive.json"
    path.write_text(json.dumps({"version": 1, "config": cfg, "states": rows}))
    assert replay_drive.replay(demo_tile, path)["ticks"] == 28


def test_mismatches_report_the_first_field(demo_tile, drive, monkeypatch):
    sim, cfg, _, records = drive

    def reset(tile, **settings):
        sim.reset()
        return sim

    monkeypatch.setattr(replay_drive, "TileDrive", reset)
    for field, bad in [
        ("tick", 11),
        ("speed", float("nan")),
        ("contacts", ["debris"]),
        ("command", [1, float("inf")]),
        ("scan_sha256", "incorrect"),
    ]:
        rows = deepcopy(records)
        rows[0][field] = bad
        with pytest.raises(ValueError, match=f"tick 0.*{field}"):
            replay_drive.replay(demo_tile, rows, cfg)
    rows = deepcopy(records)
    rows[2]["actors"][0]["x"] += 0.05
    with pytest.raises(ValueError, match="tick 2.actors"):
        replay_drive.replay(demo_tile, rows, cfg)
    rows = deepcopy(records)
    rows[1]["scan_sha256"] = "unexpected"
    with pytest.raises(ValueError, match="tick 1.*scan_sha256"):
        replay_drive.replay(demo_tile, rows, cfg)
    rows = deepcopy(records)
    rows[0]["command"] = [0.0, 0.25]
    with pytest.raises(ValueError, match="tick 1"):
        replay_drive.replay(demo_tile, rows, cfg)


def test_empty_trace_and_unknown_bundle(demo_tile, drive, monkeypatch):
    sim, cfg, _, _ = drive

    def reset(tile, **settings):
        sim.reset()
        return sim

    monkeypatch.setattr(replay_drive, "TileDrive", reset)
    sim.reset()
    with pytest.raises(ValueError, match="Empty"):
        replay_drive.replay(demo_tile, [], cfg)
    with pytest.raises(ValueError, match="version"):
        replay_drive.replay(demo_tile, {"version": 2, "states": [], "config": cfg})


@pytest.mark.parametrize(
    "lidar_hz,camera_hz,dropout", [(15, 15, 0.0), (5, 20, 0.1), (20, 5, 0.2), (10, None, 1.0)]
)
def test_cadence_audit(drive, tmp_path, lidar_hz, camera_hz, dropout):
    import runpy

    import numpy as np

    from watosim.conditions import sensors

    sim = drive[0]
    sim.sensors = sensors(
        {"lidar_hz": lidar_hz, "camera_hz": camera_hz or 10, "dropout": dropout, "range_m": 38}
    )
    sim.reset()

    def image(world):
        y, x = np.indices((512, 640))
        return {"front": np.stack([x + world.tick, y, x + y], axis=-1).astype("u1")}

    record_drive(sim, tmp_path, 0.35, bag=True, images=image if camera_hz else None)
    audit = runpy.run_path(str(Path(__file__).resolve().parents[1] / "tools" / "check_drive.py"))[
        "audit"
    ]
    result = audit(tmp_path)
    assert result["lidar"]["hz"] == lidar_hz
    assert result["lidar"]["matched_scans"] == len(range(0, 21, 60 // lidar_hz))
    if camera_hz:
        assert result["camera"]["decoded_jpegs"] == len(range(0, 21, 60 // camera_hz))
    else:
        assert result["camera"] is None and result["lidar"]["points"] == 0
    sim.sensors = sensors(None)
    sim.reset()
