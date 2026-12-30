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
"""ROS-independent checks. Use the Docker targets to test the real lifecycle nodes."""

from math import pi

import numpy as np
import pytest

from watosim.types import Plan, Pose
from watosim.wato_bridge import _require_isolation, dropout_drive, trajectory_points


def test_controller_frames_and_last_heading():
    plan = Plan(((5.0, 4.0), (5.0, 7.0), (4.0, 7.0)), 3.0, "cruise")
    pose = Pose(5.0, 4.0, pi / 2)
    np.testing.assert_allclose(
        list(trajectory_points(plan, pose, "base_footprint")),
        [(0, 0, 0, 3), (3, 0, pi / 2, 3), (3, 1, pi / 2, 3)],
        atol=1e-12,
    )
    np.testing.assert_allclose(
        list(trajectory_points(plan, pose, "map")),
        [(5, 4, pi / 2, 3), (5, 7, pi, 3), (4, 7, pi, 3)],
    )
    with pytest.raises(ValueError):
        list(trajectory_points(plan, pose, "unknown"))


def test_dropout_uses_the_sensor_planner_and_no_internal_actuation():
    sim = dropout_drive()
    plans = {}
    scans = 0
    for frame in sim.frames(lambda _: None):
        assert not sim.submitted and frame.estimate.speed == 0
        scans += frame.scan is not None
        if frame.tick % 2 == 0:
            plans[frame.tick] = frame.plan
    assert scans > 30
    assert plans[0].target_speed == 0
    assert plans[120].target_speed > 0
    assert plans[192].reason == "cruise"  # Last valid scan still fresh at 3.2 s.
    assert plans[216].reason == "no_fresh_scan"
    points = list(trajectory_points(plans[216], frame.estimate, "base_footprint"))
    assert points[4][0] > 0 and points[4][1] < 0  # Route ahead and right.
    assert all(p[3] == 0 for p in points)


def test_loopback_opt_in_only(monkeypatch):
    monkeypatch.setattr("socket.if_nameindex", lambda: [(1, "lo")])
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.delenv("WATOSIM_ISOLATED_TEST", raising=False)
    with pytest.raises(SystemExit):
        _require_isolation()
    monkeypatch.setenv("WATOSIM_ISOLATED_TEST", "1")
    _require_isolation()
    monkeypatch.setattr("socket.if_nameindex", lambda: [(1, "lo"), (2, "eth0")])
    with pytest.raises(SystemExit):
        _require_isolation()


def test_ros_policy_checks_isolation_before_creating_a_run(monkeypatch, tmp_path):
    from watosim.cli import run

    monkeypatch.delenv("WATOSIM_ISOLATED_TEST", raising=False)
    with pytest.raises(SystemExit, match="--network none"):
        run(None, None, tmp_path / "run", policy="ros")
    assert not (tmp_path / "run").exists()


def _xyz_cloud(ns, points):
    from types import SimpleNamespace

    data = np.asarray(points, dtype="<f4").reshape(-1, 3)
    sec, nanosec = divmod(ns, 10**9)
    stamp = SimpleNamespace(sec=sec, nanosec=nanosec)
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="lidar_cc", stamp=stamp),
        fields=[
            SimpleNamespace(name=name, offset=i * 4, datatype=7)
            for i, name in enumerate(("x", "y", "z"))
        ],
        width=len(data),
        height=1,
        point_step=12,
        is_bigendian=False,
        data=data.tobytes(),
    )


def test_patchwork_requires_timestamp_matched_nonground_before_planning():
    sim = dropout_drive(patchwork=True)
    frames = sim.frames(lambda _: None)
    for _ in range(11):
        frame = next(frames)
    # The raw clouds, including a parked van, cannot advance this planning world.
    assert frame.plan.reason == "no_fresh_scan"
    assert sim.world.last is None and not sim.world.objects
    stamp = max(sim.world.poses)
    capture = sim.world.poses[stamp]
    points = [[8, -4, 0], [8, -4.1, -0.5], [8, -4.2, -0.5]]
    cloud = _xyz_cloud(stamp, points)
    sim.world.nonground(_xyz_cloud(stamp + 1, points))
    assert sim.world.last is None
    sim.world.nonground(cloud)
    assert sim.world.sensor_pose == capture and sim.world.objects
    assert sim.world.counts["non_ground_points"] == 3
    sim.world.nonground(cloud)  # Duplicated observation must not refresh perception.
    assert sim.world.counts["unmatched_scans"] == 2
    assert sim.world.counts["segmented_scans"] == 1
    next(frames)
    assert next(frames).plan.target_speed > 0
    for _ in range(24):
        frame = next(frames)
    assert frame.plan.reason == "no_fresh_scan"


def test_patchwork_validates_wato_xyz_wire_format():
    sim = dropout_drive(patchwork=True)
    frame = next(frame for frame in sim.frames() if frame.scan is not None)
    cloud = _xyz_cloud(frame.scan.time_ns, [[1.0, 2.0, -1.0]])
    cloud.point_step = 16
    with pytest.raises(ValueError, match="PointCloud2"):
        sim.world.nonground(cloud)


def test_eidos_source_uses_the_integrated_estimate():
    from types import SimpleNamespace

    from watosim.wato_bridge import _publish_estimate

    def msg_type():
        return SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace()),
            pose=SimpleNamespace(
                pose=SimpleNamespace(position=SimpleNamespace(), orientation=SimpleNamespace())
            ),
            twist=SimpleNamespace(
                twist=SimpleNamespace(linear=SimpleNamespace(), angular=SimpleNamespace())
            ),
        )

    sent = []
    publisher = SimpleNamespace(msg_type=msg_type, publish=sent.append)
    _publish_estimate(publisher, Pose(1.25, -2.5, pi, 2.2), -0.1, 1_500_000_000)
    (msg,) = sent
    assert msg.header.frame_id == "map" and msg.child_frame_id == "base_footprint"
    assert msg.header.stamp.sec == 1 and msg.header.stamp.nanosec == 500_000_000
    assert msg.pose.pose.position.x == 1.25 and msg.pose.pose.position.y == -2.5
    assert msg.pose.pose.orientation.z == 1 and abs(msg.pose.pose.orientation.w) < 1e-8
    assert msg.twist.twist.linear.x == 2.2 and msg.twist.twist.angular.z == -0.1


def test_saved_run_round_trips_standard_inputs_and_preserves_hold_ticks(tmp_path):
    import json

    from watosim.cli import execute, parser
    from watosim.types import Command
    from watosim.wato_bridge import _arguments, _saved_run, _scenario_drive

    out = tmp_path / "recording"
    args = _arguments(
        [
            "--scenario",
            "ringroad-crossing",
            "--duration",
            "0.5",
            "--seed",
            "43",
            "--controller",
            "mpc",
            "--eidos",
            "--views",
            "front,chase",
            "--grids",
            "--out",
            str(out),
        ]
    )
    sim = _scenario_drive(args)
    assert sim.options.dropout is None and sim.scenario.seed == 43
    assert len(sim.scenario.actors) == 2

    # Check serialization independently of ROS, using sparse commands to
    # distinguish an actual input from a held value during replay.
    with _saved_run(args, sim) as record:
        for frame in sim.frames(lambda tick: Command(3.0, -0.1) if tick % 3 == 0 else None):
            record(frame)
    rows = [json.loads(row) for row in (out / "trace.jsonl").read_text().splitlines()]
    assert [row["tick"] for row in rows if row["submitted"]] == list(range(0, 31, 3))
    assert len(list((out / "images").glob("*/chase.png"))) == 3
    assert set(json.loads((out / "rig.json").read_text())) == {"front"}
    with np.load(next((out / "grids").glob("*.npz"))) as grid:
        assert grid["delivery_ns"] > grid["capture_ns"]
        assert grid["observed"].shape == grid["projected"].shape == (160, 160)
    meta = json.loads((out / "manifest.json").read_text())
    assert meta["wato"] == {"controller": "mpc", "patchwork": False, "eidos": True}
    assert meta["policy"] == "ros"
    replay = execute(parser().parse_args(["replay", str(out), "--out", str(tmp_path / "replay")]))
    assert replay["passed"]
    with pytest.raises(ValueError, match="contains data"), _saved_run(args, sim):
        pass


def test_saved_patchwork_grids_use_segmented_capture_timestamp(tmp_path):
    from watosim.wato_bridge import _arguments, _saved_run, _scenario_drive

    args = _arguments(
        [
            "--scenario",
            "empty",
            "--duration",
            "0.2",
            "--patchwork",
            "--grids",
            "--out",
            str(tmp_path),
        ]
    )
    sim = _scenario_drive(args)
    first_capture = None
    with _saved_run(args, sim) as record:
        for frame in sim.frames(lambda _: None):
            record(frame)
            if first_capture is None and frame.scan is not None:
                first_capture = frame.scan.time_ns
                sim.world.nonground(_xyz_cloud(first_capture, []))
    (saved,) = (tmp_path / "grids").glob("*.npz")
    with np.load(saved) as grid:
        assert grid["capture_ns"] == first_capture == 0
        assert grid["delivery_ns"] > first_capture


def test_mpc_nominal_speed_ramp_preserves_stops_and_limits():
    route = ((0.0, 0.0), (3.0, 4.0), (20.0, 4.0))
    cruise = Plan(route, 6.0, "cruise")
    pose = Pose(0.0, 0.0, 0.0)
    default = list(trajectory_points(cruise, pose, "map"))
    ramp = list(trajectory_points(cruise, pose, "map", ramp=True))
    assert [p[3] for p in default] == [6.0] * 3
    assert [p[:3] for p in ramp] == [p[:3] for p in default]
    assert [p[3] for p in ramp] == pytest.approx([2.0, (0.25**2 + 10) ** 0.5, 6.0])
    for target in (0.0, 1.0):
        plan = Plan(route, target, "yield")
        assert all(v == target for *_, v in trajectory_points(plan, pose, "map", ramp=True))
