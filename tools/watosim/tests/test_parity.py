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
"""Synthetic ROS 2 captures for the comparator. Neither simulator runs here."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from watosim.parity import TOPICS, compare, main
from watosim.record import sha
from watosim.ros import RosBag, _header, _observations
from watosim.types import Imu, Pose, Scan


def _write(
    root,
    source,
    *,
    speed=3.0,
    steer=0.01,
    lidar_hz=15,
    skip=None,
    gap=False,
    duplicate=False,
    remap=False,
    pulse=False,
    camera=False,
):
    cfg = {
        "source": source,
        "scenario_sha256": "a" * 64,
        "controller_sha256": "b" * 64,
        "map": "test",
        "seed": 4,
        "duration_s": 2,
        "camera_hz": 10 if camera else 0,
        "to_map": [0, 0, 0],
        "start_ns": 0,
        "mcap": source + ".mcap",
    }
    topics = TOPICS[source].copy()
    if remap:
        topics["command"] = "/alternative/drive"
        cfg["topics"] = {"command": topics["command"]}
    target = root / cfg["mcap"]
    carla = source == "carla"
    if carla:
        cfg["start_ns"] = 15_000_000_000
        cfg["to_map"] = [10.0, 0.0, 0.0]
    bag = RosBag(target)
    phase = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    xyz = np.column_stack([10 * np.cos(phase), 10 * np.sin(phase), np.zeros(72), np.ones(72)])
    for tick in range(601):
        t = cfg["start_ns"] + round(1e9 * tick / 300)
        pose = Pose(speed * tick / 300 - (10 if carla else 0), 0.0, 0.0, speed)
        scan = Scan(t, xyz) if tick % (300 // lidar_hz) == 0 else None
        frame = SimpleNamespace(
            time_ns=t, tick=tick, estimate=pose, imu=Imu(0.0, 0.0), scan=scan, images={}
        )
        events = []
        for _, name, msg in _observations(frame, False, True):
            if name == "rosgraph_msgs/Clock" and tick % 5 == 0:
                events.append(("clock", name, msg))
            if name == "nav_msgs/Odometry" and tick % (6 if carla else 5) == 0:
                if carla:
                    msg["header"]["frame_id"] = "odom"
                events.append(("odom", name, msg))
            if name == "sensor_msgs/PointCloud2" and not (gap and 220 < tick < 300):
                events.append(("lidar", name, msg))
        if camera and tick % 30 == 0:
            if carla:
                events.append(
                    (
                        "camera",
                        "sensor_msgs/Image",
                        {
                            "header": _header(t, "front_camera_optical"),
                            "width": 4,
                            "height": 3,
                            "encoding": "bgr8",
                            "step": 12,
                            "data": bytes(36),
                        },
                    )
                )
            else:
                from io import BytesIO

                from PIL import Image

                buf = BytesIO()
                Image.new("RGB", (4, 3)).save(buf, format="JPEG")
                events.append(
                    (
                        "camera",
                        "sensor_msgs/CompressedImage",
                        {
                            "header": _header(t, "camera_pano_nn"),
                            "format": "jpeg",
                            "data": buf.getvalue(),
                        },
                    )
                )
        if tick % 6 == 0:
            events.append(
                (
                    "command",
                    "ackermann_msgs/AckermannDriveStamped",
                    {
                        "header": _header(t, "base_footprint"),
                        "drive": {
                            "speed": speed,
                            "steering_angle": 0.6 if pulse and tick == 6 else steer,
                        },
                    },
                )
            )
        for key, name, msg in events:
            if key != skip:
                bag._append(frame, topics[key], name, msg)
                if duplicate and tick == 6 and key == "command":
                    bag._append(frame, topics[key], name, msg)
    bag.close()
    cfg["sha256"] = sha(target)
    path = root / (source + ".json")
    path.write_text(json.dumps(cfg))
    return path


def test_synthetic_match_registered_pose_and_explicit_topic_override(tmp_path, monkeypatch, capsys):
    a = _write(tmp_path, "carla")
    b = _write(tmp_path, "watosim", remap=True)
    result = compare(a, b)
    assert result["passed"], result
    assert result["samples_20hz"] == 41
    assert result["carla"]["streams"]["lidar"]["count"] == 31
    assert result["errors"]["position_m"]["peak"] < 1e-5
    out = tmp_path / "report.json"
    monkeypatch.setattr("sys.argv", ["parity", str(a), str(b), "--out", str(out)])
    assert main() == 0
    assert json.loads(out.read_text()) == json.loads(capsys.readouterr().out) == result


@pytest.mark.parametrize(
    ("change", "reason"),
    [
        ({"speed": 4.0}, "position_m"),
        ({"steer": 0.20}, "steering_rad"),
        ({"pulse": True}, "steering_rad"),
        ({"lidar_hz": 10}, "off nominal rate"),
        ({"gap": True}, "coverage gap"),
        ({"skip": "lidar"}, "missing or insufficient lidar"),
        ({"skip": "clock"}, "missing or insufficient clock"),
        ({"duplicate": True}, "nonmonotonic command"),
    ],
)
def test_parity_negative_stream_cases(tmp_path, change, reason):
    report = compare(_write(tmp_path, "carla"), _write(tmp_path, "watosim", **change))
    assert report["passed"] is False
    assert reason in str(report["reasons"])


def test_parity_integrity_config_and_camera_declaration(tmp_path):
    a = _write(tmp_path, "carla")
    b = _write(tmp_path, "watosim")
    cfg = json.loads(b.read_text())
    for key, value in [
        ("seed", 1),
        ("sha256", "0" * 64),
        ("unknown", True),
        ("duration_s", False),
        ("to_map", [0, 1, float("nan")]),
    ]:
        b.write_text(json.dumps(cfg | {key: value}))
        assert compare(a, b)["status"] == "invalid"
    for path, manifest in [(a, json.loads(a.read_text())), (b, cfg)]:
        path.write_text(json.dumps(manifest | {"camera_hz": 10}))
    assert "camera" in str(compare(a, b)["reasons"])


def test_parity_raw_and_compressed_camera(tmp_path, monkeypatch):
    from watosim.ros import _DEFS

    monkeypatch.setitem(
        _DEFS,
        "sensor_msgs/Image",
        "std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\nuint8 is_bigendian\nuint32 step\nuint8[] data",
    )
    report = compare(
        _write(tmp_path, "carla", camera=True), _write(tmp_path, "watosim", camera=True)
    )
    assert report["passed"], report
    assert report["carla"]["streams"]["camera"]["resolution"] == [4, 3]
