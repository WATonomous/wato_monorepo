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
"""Closed-loop and ROS 2 recording checks against the generated road tile."""

import json
import math
from collections import defaultdict
from io import BytesIO

import numpy as np
import pytest
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from PIL import Image

from watosim.dynamics import TICK_HZ, stamp
from watosim.ros import COMMAND_TOPIC
from watosim.types import Command


def _drive(demo_tile, **kwargs):
    pytest.importorskip("scipy")
    pytest.importorskip("embreex")
    from watosim.drive import TileDrive

    return TileDrive(demo_tile, **kwargs)


def test_lane_plan_and_control_authority(demo_tile):
    sim = _drive(demo_tile, initial_speed=5.0, offset=0.8)
    pose = sim.vehicle.pose
    x, y = np.asarray(sim.plan.path).T
    assert np.all(np.diff(x) > 0)
    assert (x[0], y[0]) == pytest.approx((pose.x, pose.y))
    assert y[-1] == pytest.approx(sim.lane.pose(x[-1]).y)
    assert sim.control().steer < 0
    sim.control(target_offset=-0.5)
    assert sim.plan.path[-1][1] == pytest.approx(sim.lane.pose(x[-1]).y - 0.5)

    # One continuous takeover, with brake taking precedence over throttle.
    cmd = sim.control("manual", steer=1.5, throttle=1.0, brake=1.0)
    assert 0 < cmd.steer <= 0.5
    assert cmd.speed < pose.speed
    assert sim.control("manual", steer=-1.0, throttle=1.0).speed > pose.speed
    assert sim.interventions == 1
    sim.control()
    sim.control("manual")
    assert sim.interventions == 2
    with pytest.raises(ValueError):
        sim.control("manual", steer=math.nan)
    sim.reset()
    assert sim.tick == sim.interventions == 0
    assert sim.vehicle.pose == pose
    assert sim.plan.target_speed == sim.speed


def test_recovery_from_one_metre_offset_vs_straight_steering(demo_tile):
    sim = _drive(demo_tile, initial_speed=8.0, offset=1.0)

    def run(external):
        sim.reset()
        for _ in range(3 * TICK_HZ):
            sim.control(external=external)
            sim.advance()
        assert not sim.contacts and not sim.finished
        assert sim.distance == pytest.approx(24, abs=0.05)
        return abs(sim.lane.error(sim.vehicle.pose))

    assert run(Command(8.0, 0.0)) == pytest.approx(1.0)
    assert run(None) < 0.10


def test_lidar_triggers_stop_before_barrier(demo_tile):
    sim = _drive(demo_tile, initial_speed=8.0, barrier=48)
    assert sim.near == pytest.approx(20.74, abs=0.1)
    assert sim.control().speed == 8
    first_stop = None
    for i in range(4 * TICK_HZ):
        cmd = sim.control()
        if first_stop is None and cmd.speed == 0:
            first_stop = i / TICK_HZ
            assert sim.plan.reason == "obstacle"
            assert sim.near < 14
        if first_stop is not None:
            assert cmd.speed == 0
        sim.advance()
    assert first_stop == pytest.approx(1.0, abs=0.15)
    assert sim.vehicle.pose.speed < 0.02
    assert 38 < sim.vehicle.pose.x < 45
    assert not sim.finished and not sim.contacts


def test_lidar_dropout_stops_even_with_traffic_off(demo_tile):
    sim = _drive(demo_tile, initial_speed=8.0, barrier=48, sensors={"dropout": 1.0})
    for _ in range(3 * TICK_HZ):
        assert sim.control().speed == 0 and sim.plan.reason == "waiting for LiDAR"
        sim.advance()
    assert sim.vehicle.pose.speed == 0 and not sim.contacts


def test_outside_surface_preserves_serializable_state(demo_tile, monkeypatch):
    sim = _drive(demo_tile)
    last_height = sim.z
    monkeypatch.setattr(sim.terrain, "height", lambda x, y: math.nan)
    with pytest.raises(RuntimeError, match="Outside measured surface"):
        sim.sample()
    assert sim.z == last_height
    json.dumps(sim.state(), allow_nan=False)


def test_end_of_tile_requests_stop_on_empty_road(demo_tile):
    sim = _drive(demo_tile, initial_speed=8.0, start=110)
    assert sim.control().speed > 0
    for _ in range(2 * TICK_HZ):
        if sim.control().speed == 0:
            break
        sim.advance()
    assert sim.plan.reason == "end of tile"
    assert sim.plan.target_speed == 0
    assert sim.vehicle.pose.x < sim.finish
    for _ in range(3 * TICK_HZ):
        assert sim.plan.path[-1][0] <= sim.lane.end + 1e-9
        assert sim.control().speed == 0
        sim.advance()
    assert sim.plan.reason == "end of tile"
    assert sim.vehicle.pose.speed < 0.02
    assert sim.near is None
    assert not sim.finished and not sim.contacts


def test_recording_sensor_payloads_and_clock(demo_tile, tmp_path):
    sim = _drive(demo_tile, initial_speed=5.0, offset=0.8)
    from watosim.drive import record_drive

    # Distinct colours catch a channel swap or a leaked external observer.
    front = np.full((96, 120, 3), [180, 35, 55], dtype=np.uint8)
    initial_scan = sim.last_scan.points.copy()
    report = record_drive(
        sim,
        tmp_path,
        seconds=0.2,
        bag=True,
        images=lambda _: {"front": front, "chase": 255 - front},
    )
    states = [json.loads(line) for line in (tmp_path / "states.jsonl").read_text().splitlines()]
    assert report["ticks"] == len(states) == 12
    assert report["scans"] == 2
    topics = defaultdict(dict)
    with (tmp_path / "drive.mcap").open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()], validate_crcs=True)
        assert reader.get_header().profile == "ros2"
        for row in reader.iter_decoded_messages():
            ns = row.message.log_time
            msg = row.decoded_message
            assert row.message.publish_time == ns
            if hasattr(msg, "header"):
                assert msg.header.stamp.nanosec == ns
            assert ns not in topics[row.channel.topic]
            topics[row.channel.topic][ns] = msg
        assert sum(map(len, topics.values())) == reader.get_summary().statistics.message_count
    stamps = [stamp(i) for i in range(len(states))]
    for topic in [
        COMMAND_TOPIC,
        "/clock",
        "/tf",
        "/novatel/oem7/imu/data",
        "/world_modeling/slam/odometry",
    ]:
        assert sorted(topics[topic]) == stamps
    assert sorted(topics["/wheel/odometry"]) == stamps[::3]
    for topic in [
        "/novatel/oem7/fix",
        "/lidar_cc/velodyne_points",
        "/camera_pano_nn/camera_info",
        "/camera_pano_nn/image_rect_compressed",
    ]:
        assert sorted(topics[topic]) == stamps[::6]
    assert all("chase" not in topic for topic in topics)

    mounts = {t.child_frame_id: t.transform.translation for t in topics["/tf_static"][0].transforms}
    assert mounts["lidar_cc"].z == pytest.approx(2.11)
    assert (mounts["gnss"].x, mounts["gnss"].z) == pytest.approx((-0.56, 1.76))
    cloud = topics["/lidar_cc/velodyne_points"][0]
    points = np.frombuffer(bytes(cloud.data), "<f4").reshape(-1, 4)
    initial_scan[:, 2] -= 2.11
    np.testing.assert_allclose(points, initial_scan, atol=1e-6)

    state = states[6]
    ns = state["time_ns"]
    assert ns == topics["/clock"][ns].clock.nanosec == 100_000_000
    cmd = topics[COMMAND_TOPIC][ns].drive
    assert (cmd.speed, cmd.steering_angle) == pytest.approx(state["command"])
    assert cmd.steering_angle < 0
    fix = topics["/novatel/oem7/fix"][ns]
    assert fix.header.frame_id == "gnss"
    expected = sim.mapping.gps(
        state["x"] - 0.56 * math.cos(state["yaw"]),
        state["y"] - 0.56 * math.sin(state["yaw"]),
        state["z"] + 1.76,
    )
    np.testing.assert_allclose(
        [fix.latitude, fix.longitude, fix.altitude], expected, rtol=0, atol=1e-9
    )
    imu = topics["/novatel/oem7/imu/data"][ns]
    assert imu.angular_velocity.z == pytest.approx(state["yaw_rate"])
    assert imu.linear_acceleration.x == pytest.approx(state["accel"])
    assert imu.linear_acceleration.y == pytest.approx(state["speed"] * state["yaw_rate"])
    odom = topics["/world_modeling/slam/odometry"][ns]
    point = odom.pose.pose.position
    assert (point.x, point.y, point.z) == pytest.approx((state["x"], state["y"], state["z"]))
    assert topics["/tf"][ns].transforms[0].transform.translation.z == pytest.approx(point.z)
    assert topics["/wheel/odometry"][ns].twist.twist.linear.x == pytest.approx(state["speed"])
    info = topics["/camera_pano_nn/camera_info"][ns]
    image = topics["/camera_pano_nn/image_rect_compressed"][ns]
    assert info.header.frame_id == image.header.frame_id == "camera_pano_nn"
    assert (info.width, info.height) == (120, 96)
    assert info.k[0] == pytest.approx(766.2778 / 8)
    assert info.p[6] == pytest.approx(401.9297 / 8)
    np.testing.assert_allclose(np.asarray(Image.open(BytesIO(bytes(image.data)))), front, atol=3)


def test_bridge_expires_last_controller_command(demo_tile):
    from collections import Counter
    from types import SimpleNamespace

    from watosim.drive_ros import Bridge

    # Exercise the adapter without creating a DDS node.
    sim = _drive(demo_tile)
    bridge = Bridge.__new__(Bridge)
    bridge.last = -999
    bridge.expiry_starts = []
    bridge.count = Counter()
    bridge.segmenter = None
    motion = Command(5.0, 0.03)
    inputs = iter([None, motion] + [None] * 20)
    bridge.sensors = SimpleNamespace(command=lambda: next(inputs))
    bridge.command(sim)
    assert sim.cmd == Command(0.0, 0.0)
    sim.advance()
    bridge.command(sim)
    assert sim.cmd == motion
    for _ in range(17):
        sim.advance()
        bridge.command(sim)
    assert sim.cmd == Command(0.0, 0.0)
    assert bridge.count["moving_commands"] == 1
    assert bridge.count["expired_ticks"] == 2
    assert bridge.expiry_starts == [17]


def test_out_of_order_patchwork_scan_cannot_replace_newer_observation():
    from types import SimpleNamespace

    from watosim.drive_ros import Segmentation
    from watosim.types import Pose, Scan

    def message(ns):
        return SimpleNamespace(
            header=SimpleNamespace(frame_id="lidar_cc", stamp=SimpleNamespace(sec=0, nanosec=ns)),
            fields=[SimpleNamespace(name=k, offset=i * 4, datatype=7) for i, k in enumerate("xyz")],
            width=1,
            height=1,
            point_step=12,
            is_bigendian=False,
            data=np.array([8.0, 0.0, -1.0], dtype="<f4").tobytes(),
        )

    adapter = Segmentation()
    pose = Pose(28.0, 6.0, 0.0)
    for ns in (0, 100_000_000):
        adapter.observe(Scan(ns, np.empty((0, 4))), pose)
    adapter.nonground(message(100_000_000))
    adapter.nonground(message(0))
    ns, capture_pose, points = adapter.output
    assert ns == 100_000_000
    assert capture_pose == pose
    np.testing.assert_allclose(points, [[8.0, 0.0, 1.11]], atol=1e-6)
