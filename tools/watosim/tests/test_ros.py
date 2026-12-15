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
"""Check the actual MCAP bytes, including timing across the capture/delivery boundary."""

from dataclasses import replace
from io import BytesIO
from math import pi
from types import SimpleNamespace

import numpy as np
import pytest
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from PIL import Image

from watosim.ros import CAMERAS, COMMAND_TOPIC, LiveRos, RosBag, _observations
from watosim.types import Body, Command, Frame, Imu, Plan, Pose, Scan


def _frame():
    truth = Pose(989.0, 800.0, pi, 18.0)
    return Frame(
        tick=40,
        time_ns=1_002_000_123,
        ego=truth,
        bodies=(Body("hidden", "cyclist", truth, 1.6, 0.5, 1.8),),
        scan=None,
        imu=Imu(-1.25, 0.08),
        estimate=Pose(7.0, 5.0, pi / 2, 4.3),
        tracks=(),
        plan=Plan((), 0.0, "test"),
        command=Command(3.5, -0.01),
        images={},
    )


def _read(tmp_path, *frames, publish_estimate=True):
    path = tmp_path / "test.mcap"
    bag = RosBag(str(path), publish_estimate=publish_estimate)
    try:
        for frame in frames:
            bag.write(frame)
    finally:
        bag.close()
    with path.open("rb") as fp:
        reader = make_reader(fp, decoder_factories=[DecoderFactory()], validate_crcs=True)
        assert reader.get_header().profile == "ros2"
        rows = list(reader.iter_decoded_messages())
        assert len(rows) == reader.get_summary().statistics.message_count
    topics = {}
    for row in rows:
        assert row.schema.encoding == "ros2msg"
        assert row.channel.message_encoding == "cdr"
        assert row.message.data[:4] == b"\x00\x01\x00\x00"
        topics.setdefault(row.channel.topic, []).append(row)
    return topics


def test_mcap_sensor_time_and_estimate(tmp_path):
    points = np.array([[1.0, -1.0, 0.35, 0.96], [2.0, 3.0, 0.0, 0.1]], dtype=">f4")
    frame = _frame()
    scan = Scan(994_000_123, points)
    topics = _read(
        tmp_path, replace(frame, tick=39, time_ns=scan.time_ns), replace(frame, scan=scan)
    )
    assert set(topics) == {
        "/clock",
        "/tf_static",
        "/tf",
        "/novatel/oem7/imu/data",
        "/world_modeling/slam/odometry",
        "/lidar_cc/velodyne_points",
        COMMAND_TOPIC,
    }
    assert len(topics["/tf_static"]) == 1
    assert len(topics["/clock"]) == 2
    now = topics["/clock"][-1].decoded_message.clock
    assert (now.sec, now.nanosec) == (1, 2_000_123)
    (row,) = topics["/lidar_cc/velodyne_points"]
    cloud = row.decoded_message
    assert row.schema.name == "sensor_msgs/msg/PointCloud2"
    assert row.message.log_time == row.message.publish_time == frame.time_ns
    assert cloud.header.stamp.nanosec == scan.time_ns
    assert cloud.header.frame_id == "lidar_cc"
    assert [(f.name, f.offset, f.datatype) for f in cloud.fields] == [
        ("x", 0, 7),
        ("y", 4, 7),
        ("z", 8, 7),
        ("intensity", 12, 7),
    ]
    assert (cloud.point_step, cloud.row_step, cloud.width, cloud.height) == (16, 32, 2, 1)
    np.testing.assert_array_equal(np.frombuffer(bytes(cloud.data), "<f4").reshape(-1, 4), points)
    imu = topics["/novatel/oem7/imu/data"][-1].decoded_message
    assert imu.angular_velocity.z == frame.imu.yaw_rate
    assert imu.linear_acceleration.x == frame.imu.accel
    assert imu.orientation_covariance[0] == 0.0
    assert imu.orientation.z == pytest.approx(2**-0.5)
    assert imu.orientation.w == pytest.approx(2**-0.5)
    odom = topics["/world_modeling/slam/odometry"][-1].decoded_message
    assert odom.pose.pose.position.x == frame.estimate.x
    assert odom.twist.twist.linear.x == frame.estimate.speed
    tf = topics["/tf"][-1].decoded_message.transforms[0]
    assert tf.transform.translation.x == frame.estimate.x
    assert tf.transform.rotation.z == pytest.approx(2**-0.5)
    drive = topics[COMMAND_TOPIC][-1].decoded_message.drive
    assert drive.speed == frame.command.speed
    assert drive.steering_angle == pytest.approx(frame.command.steer)


def test_camera_streams_and_optical_frames(tmp_path):
    from watosim.render import CameraRig

    rgb = np.full((18, 32, 3), [212, 18, 40], dtype=np.uint8)
    rig = CameraRig(width=32, height=18)
    frame = _frame()
    topics = _read(
        tmp_path,
        replace(frame, images={**dict.fromkeys(CAMERAS, rgb), "chase": rgb}),
        replace(frame, tick=41, time_ns=frame.time_ns + 10_000_000),
    )
    static = {
        t.child_frame_id: t.transform for t in topics["/tf_static"][0].decoded_message.transforms
    }
    assert static["lidar_cc"].translation.z == 1.9
    assert len([topic for topic in topics if topic.endswith("image_rect_compressed")]) == 6
    for view, name in CAMERAS.items():
        (image,) = topics[f"/{name}/image_rect_compressed"]
        (camera,) = topics[f"/{name}/camera_info"]
        info = camera.decoded_message
        jpeg = image.decoded_message
        assert info.header.frame_id == jpeg.header.frame_id == name
        assert info.header.stamp.nanosec == jpeg.header.stamp.nanosec == 2_000_123
        decoded = Image.open(BytesIO(bytes(jpeg.data)))
        assert decoded.size == (info.width, info.height) == (32, 18)
        np.testing.assert_allclose(np.asarray(decoded), rgb, atol=3)
        calibration = rig.calibration(view)
        np.testing.assert_allclose(np.reshape(info.k, (3, 3)), calibration["K"])
        assert (info.p[2], info.p[6]) == (15.5, 8.5)
        transform = np.array(calibration["T_body_from_camera"])
        t = static[name].translation
        np.testing.assert_allclose((t.x, t.y, t.z), transform[:3, 3])
        q = static[name].rotation
        # Project the camera's positive optical z axis into the vehicle frame.
        axis = np.array(
            [2 * (q.x * q.z + q.y * q.w), 2 * (q.y * q.z - q.x * q.w), 1 - 2 * (q.x**2 + q.y**2)]
        )
        np.testing.assert_allclose(axis, transform[:3, 2], atol=1e-9)


def test_external_localization_has_no_estimated_pose_or_command_echo(tmp_path):
    topics = _read(tmp_path, _frame(), publish_estimate=False)
    assert "/world_modeling/slam/odometry" not in topics
    assert "/tf" not in topics
    assert all(
        t.child_frame_id != "odom" for t in topics["/tf_static"][0].decoded_message.transforms
    )
    streams = {topic: data for topic, _, data in _observations(_frame(), True, False)}
    assert set(streams) == {"/tf_static", "/novatel/oem7/imu/data", "/clock"}
    assert "odom" not in [tf["child_frame_id"] for tf in streams["/tf_static"]["transforms"]]


def test_command_polling_does_not_replay_or_wait_on_sim_clock():
    # Exercise the live callback without importing ROS or creating a DDS domain.
    live = LiveRos.__new__(LiveRos)
    waits = []
    live._executor = SimpleNamespace(spin_once=lambda *, timeout_sec: waits.append(timeout_sec))
    live._closed = False
    live._timeout = 0.002
    live._receive(SimpleNamespace(drive=SimpleNamespace(speed=4.0, steering_angle=0.15)))
    assert live.command() == Command(4.0, 0.15)
    assert live.command() is None
    live._receive(SimpleNamespace(drive=SimpleNamespace(speed=np.nan, steering_angle=0.15)))
    assert live.command() is None
    assert waits == [0.002] * 3
    with pytest.raises(ValueError):
        LiveRos(timeout_sec=-1.0)
