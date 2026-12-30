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
"""Admission of measured EVE feedback, independent of the ROS executor."""

import json
import math
from types import SimpleNamespace

import pytest

from watosim.eve_loop import EXPIRY_MS, MPC, STOP, Gate, in_map, in_tile
from watosim.eve_run import drive, run
from watosim.types import Command, Pose

T = 3_000_000_000


def ready():
    gate = Gate()
    gate.publishers = [MPC]
    gate.route = True
    gate.mode = "follow route"
    gate.observe("liso", T - 100_000_000, T)
    for key in EXPIRY_MS:
        if key != "command":
            gate.observe(key, T, T)
    gate.receive(T, T, 4.5, -0.12)
    return gate


@pytest.mark.parametrize("key", EXPIRY_MS)
def test_missing_and_expired_inputs_hold(key):
    gate = ready()
    assert gate.command(T) == (Command(4.5, -0.12), "")
    gate.stamps[key] = T - EXPIRY_MS[key] * 1_000_000 - 1
    assert gate.command(T) == (STOP, key)
    del gate.stamps[key]
    assert gate.command(T) == (STOP, key)


@pytest.mark.parametrize("v,s", [(14.0, 0), (-1, 0), (math.nan, 0), (0, math.inf), (1, 0.66)])
def test_invalid_command_invalidates_previous_solution(v, s):
    gate = ready()
    gate.receive(T, T, v, s)
    assert gate.command(T) == (STOP, "command")
    assert gate.motion == 0


def test_reject_out_of_order_future_and_untrusted_commands():
    gate = ready()
    gate.receive(T - 1, T, 10, 0)
    assert gate.command(T)[0] == Command(4.5, -0.12)
    gate.receive(T + 1, T, 10, 0)
    assert gate.command(T) == (STOP, "command")
    gate = ready()
    for publishers in ([], ["/other"], [MPC, MPC], [MPC, "/other"]):
        gate.publishers = publishers
        assert gate.command(T) == (STOP, "controller identity")
    gate.publishers = [MPC]
    gate.route = False
    assert gate.command(T) == (STOP, "route")
    gate.route = True
    gate.mode = "standby"
    assert gate.command(T) == (STOP, "behaviour hold")


def test_simulation_frame_round_trip():
    spawn = Pose(21.3, -56, math.pi / 3)
    a = Pose(11, -1, 0.4, 3.2)
    b = in_tile(spawn, a)
    assert in_map(spawn, b.x, b.y) == pytest.approx([a.x, a.y])
    assert b.yaw == pytest.approx(spawn.yaw + a.yaw)
    assert b.speed == a.speed


def test_launch_refuses_nonisolated_graph(monkeypatch):
    monkeypatch.setenv("WATOSIM_ISOLATED_TEST", "1")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setattr("socket.if_nameindex", lambda: [(1, "lo"), (2, "eth0")])
    with pytest.raises(SystemExit, match="network none"):
        run(SimpleNamespace())


@pytest.mark.parametrize("mismatch", [False, True])
def test_drive_report_includes_replay_outcome(demo_tile, tmp_path, mismatch):
    from watosim.drive import TileDrive

    sim = TileDrive(demo_tile, initial_speed=4.0)
    config = sim.config()
    if mismatch:
        config["initial_speed"] = 0.0
    (tmp_path / "config.json").write_text(json.dumps(config))
    loop = SimpleNamespace(
        sim=sim,
        gate=ready(),
        t=T,
        camera=None,
        pose=None,
        path=[],
        stats={},
        publish=lambda index: None,
        spin=lambda timeout: None,
        endpoints=lambda topic: [MPC],
        diagnostics=lambda: {"controller": "mpc"},
    )
    passed = drive(loop, SimpleNamespace(seconds=1), tmp_path)
    report = json.loads((tmp_path / "report.json").read_text())
    assert report["controller"] == "mpc" and report["ticks"] == 60
    assert passed is report["passed"] is report["replay_verified"] is (not mismatch)
    if mismatch:
        assert "tick 0.speed mismatch" in report["failures"][0]
    else:
        assert json.loads((tmp_path / "replay.json").read_text())["verified"]


def test_sensor_warmup_has_distinct_reproducible_exposures():
    import numpy as np

    from watosim.eve_loop import sensor_scan
    from watosim.types import Scan

    points = np.tile(np.array([10, 0, 2.11, 0.4], dtype=np.float32), (1000, 1))
    scan = Scan(0, points.copy())
    a = sensor_scan(scan, 0, T)
    b = sensor_scan(scan, 0, T + 100_000_000)
    np.testing.assert_array_equal(scan.points, points)
    np.testing.assert_array_equal(a, sensor_scan(scan, 0, T))
    np.testing.assert_array_equal(a[:, 1:], points[:, 1:])
    assert 0.009 < (a[:, 0] - points[:, 0]).std() < 0.011
    assert not np.array_equal(a, b)


def test_only_selected_eve_controller_can_move():
    gate = Gate("pure-pursuit")
    assert gate.authority == "/action/pure_pursuit_node"
    gate.publishers = [MPC]
    assert gate.command(T) == (STOP, "controller identity")
    gate.publishers = [gate.authority]
    assert gate.command(T) == (STOP, "lidar localization")
    with pytest.raises(KeyError):
        Gate("untrusted")
