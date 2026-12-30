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
"""Local viewer contract and interactive state-trace regression tests."""

import json
import threading
from http.client import HTTPConnection

import numpy as np
import pytest

from watosim.drive_render import read_states
from watosim.play import server, step


@pytest.fixture
def drive(demo_tile):
    pytest.importorskip("scipy")
    pytest.importorskip("embreex")
    from watosim.drive import TileDrive

    return TileDrive(demo_tile, initial_speed=6.0, barrier=97.0)


def test_no_input_no_motion_and_reset(drive):
    stream = []
    assert step(drive, {"ticks": 0, "mode": "manual"}, stream)["tick"] == 0
    assert not stream and drive.interventions == 0
    for _ in range(4):
        state = step(
            drive,
            {"ticks": 6, "mode": "manual", "steer": 0.4, "throttle": 0.8, "cloud": True},
            stream,
        )
    assert state["travel"] > 2 and state["steering"] > 0
    assert state["interventions"] == 1 and len(state["cloud"]) > 1200
    assert len(stream) == 24 and "scan_sha256" in json.loads(stream[18])
    state = step(drive, {"reset": True}, stream)
    assert not stream and state["x"] == 27 and state["travel"] == 0
    assert state["interventions"] == 0


@pytest.mark.parametrize(
    "bad", [{"ticks": -1}, {"ticks": 11}, {"ticks": 1.5}, {"steer": float("nan")}, {"mode": "bad"}]
)
def test_invalid_tick_does_not_change_state(drive, bad):
    before = drive.state()
    with pytest.raises(ValueError):
        step(drive, bad)
    assert drive.state() == before


def test_failed_scene_sample_preserves_the_running_scene(drive, monkeypatch):
    trace = []
    before = step(drive, {"ticks": 3, "cloud": True}, trace)
    config = drive.config()
    original = drive.last_scan
    with monkeypatch.context() as patch:

        def fail(self):
            assert self.traffic_source == "junction" and self.last_scan is None
            raise RuntimeError("Outside measured surface")

        patch.setattr(type(drive), "sample", fail)
        with pytest.raises(RuntimeError, match="Outside measured surface"):
            step(
                drive,
                {
                    "reset": True,
                    "traffic": "junction",
                    "mesh_lidar": True,
                    "environment": {"rain": 0.5},
                    "sensors": {"lidar_hz": 20},
                },
                trace,
            )
    assert drive.config() == config and drive.last_scan is original
    assert step(drive, {"cloud": True}, trace) == before
    assert len(trace) == 3
    assert step(drive, {"reset": True}, trace)["traffic"] == "off"
    assert not trace


def test_terminal_contact_is_recorded_once_and_replays(demo_tile):
    from watosim.drive import TileDrive
    from watosim.replay_drive import replay

    sim = TileDrive(demo_tile, initial_speed=8, barrier=35)
    trace = []
    for _ in range(10):
        state = step(sim, {"ticks": 10, "mode": "manual", "throttle": 1}, trace)
        if state["ended"]:
            break
    assert state["ended"] == "contact" and state["contacts"]
    step(sim, {"ticks": 10}, trace)
    assert len(trace) == state["tick"] + 1
    assert json.loads(trace[-1])["contacts"] == list(state["contacts"])
    report = replay(demo_tile, trace, sim.config())
    assert report["verified"] and report["end"] == "contact"


def test_local_scene_and_trace(drive, tmp_path, monkeypatch):
    with server(drive, 0) as http:
        task = threading.Thread(target=http.serve_forever, daemon=True)
        task.start()

        def call(path, body=None, headers=None):
            with_conn = HTTPConnection(*http.server_address, timeout=10)
            try:
                with_conn.request("GET" if body is None else "POST", path, body, headers or {})
                response = with_conn.getresponse()
                return response.status, response.read()
            finally:
                with_conn.close()

        try:
            assert call("/meta", headers={"Host": "unrelated.local"})[0] == 403
            assert call("/step", b"{}", {"Origin": "https://unrelated.local"})[0] == 403
            assert call("/step", b"{}")[0] == 415
            assert call("/../pyproject.toml")[0] == 404
            meta = json.loads(call("/meta")[1])
            assert meta["count"] > 0
            raw = call("/scene")[1]
            assert len(raw) == ((meta["count"] + 1023) // 1024) * 3072 * 16
            data = np.frombuffer(raw, dtype="<f4").reshape(-1, 12)
            assert not data[meta["count"] :].any() and np.isfinite(data).all()
            assert np.array_equal(
                np.frombuffer(call("/terrain")[1], dtype="<f4"), drive.terrain.z.T.ravel()
            )
            assert call("/confidence")[1].startswith(b"\x89PNG")
            for _ in range(3):
                code, row = call("/step", b'{"ticks":10}', {"Content-Type": "application/json"})
                assert code == 200
            assert json.loads(row)["tick"] == 30
            log = tmp_path / "states.jsonl"
            log.write_bytes(call("/states.jsonl")[1])
            records = read_states(log)
            assert len(records) == 30 and records[-1]["x"] > records[0]["x"]
            assert len([r for r in records if "scan_sha256" in r]) == 5

            def fail():
                raise RuntimeError("Outside measured surface")

            monkeypatch.setattr(drive, "advance", fail)
            code, row = call("/step", b'{"ticks":1}', {"Content-Type": "application/json"})
            assert code == 500 and json.loads(row) == {"error": "Outside measured surface"}
            assert call("/states.jsonl")[1] == log.read_bytes()
        finally:
            http.shutdown()
            task.join(timeout=2)
