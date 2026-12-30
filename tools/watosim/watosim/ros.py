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
"""Export the same observation stream to a ROS 2 MCAP or to a live ROS graph.

Simulation truth (Frame.ego and Frame.bodies) is deliberately outside this interface.
Only LiveRos needs a ROS installation.
"""

from __future__ import annotations

from io import BytesIO
from math import cos, isfinite, radians, sin, tan
from pathlib import Path

import numpy as np
from PIL import Image

from .types import Command, Frame

COMMAND_TOPIC = "/vehicle/command/ackermann"
CAMERAS = {
    "front": "camera_pano_nn",
    "front_left": "camera_pano_nw",
    "front_right": "camera_pano_ne",
    "rear": "camera_pano_ss",
    "rear_left": "camera_pano_sw",
    "rear_right": "camera_pano_se",
}

# ROS 2 field order is part of the CDR wire format. Embed dependencies in
# every ros2msg schema, so viewers can decode the file offline without ROS.
_DEFS = {
    "builtin_interfaces/Time": "int32 sec\nuint32 nanosec",
    "rosgraph_msgs/Clock": "builtin_interfaces/Time clock",
    "std_msgs/Header": "builtin_interfaces/Time stamp\nstring frame_id",
    "geometry_msgs/Vector3": "float64 x\nfloat64 y\nfloat64 z",
    "geometry_msgs/Point": "float64 x\nfloat64 y\nfloat64 z",
    "geometry_msgs/Quaternion": "float64 x\nfloat64 y\nfloat64 z\nfloat64 w",
    "geometry_msgs/Transform": "geometry_msgs/Vector3 translation\ngeometry_msgs/Quaternion rotation",
    "geometry_msgs/TransformStamped": (
        "std_msgs/Header header\nstring child_frame_id\ngeometry_msgs/Transform transform"
    ),
    "tf2_msgs/TFMessage": "geometry_msgs/TransformStamped[] transforms",
    "geometry_msgs/Pose": "geometry_msgs/Point position\ngeometry_msgs/Quaternion orientation",
    "geometry_msgs/Twist": "geometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular",
    "geometry_msgs/PoseWithCovariance": "geometry_msgs/Pose pose\nfloat64[36] covariance",
    "geometry_msgs/TwistWithCovariance": "geometry_msgs/Twist twist\nfloat64[36] covariance",
    "nav_msgs/Odometry": (
        "std_msgs/Header header\nstring child_frame_id\ngeometry_msgs/PoseWithCovariance pose\n"
        "geometry_msgs/TwistWithCovariance twist"
    ),
    "sensor_msgs/PointField": (
        "uint8 INT8=1\nuint8 UINT8=2\nuint8 INT16=3\nuint8 UINT16=4\nuint8 INT32=5\n"
        "uint8 UINT32=6\nuint8 FLOAT32=7\nuint8 FLOAT64=8\n"
        "string name\nuint32 offset\nuint8 datatype\nuint32 count"
    ),
    "sensor_msgs/PointCloud2": (
        "std_msgs/Header header\nuint32 height\nuint32 width\nsensor_msgs/PointField[] fields\n"
        "bool is_bigendian\nuint32 point_step\nuint32 row_step\nuint8[] data\nbool is_dense"
    ),
    "sensor_msgs/Imu": (
        "std_msgs/Header header\ngeometry_msgs/Quaternion orientation\nfloat64[9] orientation_covariance\n"
        "geometry_msgs/Vector3 angular_velocity\nfloat64[9] angular_velocity_covariance\n"
        "geometry_msgs/Vector3 linear_acceleration\nfloat64[9] linear_acceleration_covariance"
    ),
    "sensor_msgs/RegionOfInterest": (
        "uint32 x_offset\nuint32 y_offset\nuint32 height\nuint32 width\nbool do_rectify"
    ),
    "sensor_msgs/CameraInfo": (
        "std_msgs/Header header\nuint32 height\nuint32 width\nstring distortion_model\n"
        "float64[] d\nfloat64[9] k\nfloat64[9] r\nfloat64[12] p\nuint32 binning_x\n"
        "uint32 binning_y\nsensor_msgs/RegionOfInterest roi"
    ),
    "sensor_msgs/CompressedImage": "std_msgs/Header header\nstring format\nuint8[] data",
    "ackermann_msgs/AckermannDrive": (
        "float32 steering_angle\nfloat32 steering_angle_velocity\nfloat32 speed\n"
        "float32 acceleration\nfloat32 jerk"
    ),
    "ackermann_msgs/AckermannDriveStamped": "std_msgs/Header header\nackermann_msgs/AckermannDrive drive",
}


_DEFS.update(
    {
        "sensor_msgs/NavSatStatus": "int8 status\nuint16 service",
        "sensor_msgs/NavSatFix": "std_msgs/Header header\nsensor_msgs/NavSatStatus status\nfloat64 latitude\nfloat64 longitude\nfloat64 altitude\nfloat64[9] position_covariance\nuint8 position_covariance_type",
    }
)


def _definition(name):
    deps = [name]
    for dep in deps:
        for line in _DEFS[dep].splitlines():
            field = line.split()[0].split("[")[0]
            if "/" in field and field not in deps:
                deps.append(field)
    return (
        _DEFS[name] + "".join(f"\n{'=' * 80}\nMSG: {dep}\n{_DEFS[dep]}" for dep in deps[1:]) + "\n"
    )


def _ros_type(name):
    return name.replace("/", "/msg/")


def _stamp(ns):
    sec, nanosec = divmod(int(ns), 1_000_000_000)
    return {"sec": sec, "nanosec": nanosec}


def _header(ns, frame):
    return {"stamp": _stamp(ns), "frame_id": frame}


def _rotation(yaw=0.0, roll=0.0):
    # Rz(yaw) Rx(roll). Camera optical axes are right, down, forward.
    a, b = yaw / 2, roll / 2
    return {
        "x": cos(a) * sin(b),
        "y": sin(a) * sin(b),
        "z": sin(a) * cos(b),
        "w": cos(a) * cos(b),
    }


def _tf(ns, parent, child, xyz=(0.0, 0.0, 0.0), rotation=None):
    return {
        "header": _header(ns, parent),
        "child_frame_id": child,
        "transform": {
            "translation": dict(zip("xyz", xyz, strict=False)),
            "rotation": rotation or _rotation(),
        },
    }


def _mounts(ns, publish_estimate):
    from .dynamics import WHEELBASE
    from .render import CAMERA_MOUNTS
    from .sensing import HEIGHT

    transforms = [
        _tf(ns, "base_footprint", "base_link"),
        _tf(ns, "base_link", "lidar_cc", (0.0, 0.0, HEIGHT)),
        _tf(ns, "base_link", "imu_link"),
        _tf(ns, "base_link", "front_axle", (WHEELBASE / 2, 0.0, 0.0)),
        _tf(ns, "base_link", "rear_axle", (-WHEELBASE / 2, 0.0, 0.0)),
    ]
    if publish_estimate:
        transforms.append(_tf(ns, "map", "odom"))
    for view, name in CAMERAS.items():
        x, y, z, yaw, down = CAMERA_MOUNTS[view]
        q = _rotation(radians(yaw - 90), radians(-90 - down))
        transforms.append(_tf(ns, "base_link", name, (x, y, z), q))
    return transforms


def _camera_messages(frame):
    from .render import HORIZONTAL_FOV_DEG

    for view, rgb in frame.images.items():
        if view == "chase":  # The external observer is never a vehicle sensor.
            continue
        camera = CAMERAS[view]
        if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
            raise ValueError(f"{view} must be an H x W x 3 uint8 RGB image")
        h, w, _ = rgb.shape
        header = _header(frame.time_ns, camera)
        f = w / (2 * tan(radians(HORIZONTAL_FOV_DEG) / 2))
        cx, cy = (w - 1) / 2, (h - 1) / 2
        info = {
            "header": header,
            "width": w,
            "height": h,
            "distortion_model": "plumb_bob",
            "d": [0.0] * 5,
            "k": [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0],
            "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            "p": [f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
        }
        yield f"/{camera}/camera_info", "sensor_msgs/CameraInfo", info
        buf = BytesIO()
        Image.fromarray(rgb).save(buf, "JPEG", quality=92)
        yield (
            f"/{camera}/image_rect_compressed",
            "sensor_msgs/CompressedImage",
            {
                "header": header,
                "format": "rgb8; jpeg compressed bgr8",
                "data": buf.getvalue(),
            },
        )


def _observations(frame: Frame, first: bool, publish_estimate: bool):
    ns = frame.time_ns
    yield "/clock", "rosgraph_msgs/Clock", {"clock": _stamp(ns)}
    if first:
        yield (
            "/tf_static",
            "tf2_msgs/TFMessage",
            {"transforms": _mounts(ns, publish_estimate)},
        )
    if publish_estimate:
        p = frame.estimate
        transform = _tf(ns, "odom", "base_footprint", (p.x, p.y, 0.0), _rotation(p.yaw))
        yield "/tf", "tf2_msgs/TFMessage", {"transforms": [transform]}
        pose = {
            "position": {"x": p.x, "y": p.y, "z": 0.0},
            "orientation": _rotation(p.yaw),
        }
        twist = {"linear": {"x": p.speed}, "angular": {"z": frame.imu.yaw_rate}}
        yield (
            "/world_modeling/slam/odometry",
            "nav_msgs/Odometry",
            {
                "header": _header(ns, "map"),
                "child_frame_id": "base_footprint",
                "pose": {"pose": pose},
                "twist": {"twist": twist},
            },
        )
    yield (
        "/novatel/oem7/imu/data",
        "sensor_msgs/Imu",
        {
            "header": _header(ns, "imu_link"),
            # Simulate a level, attitude-reporting INS. Heading comes from
            # integrating the simulated gyro from the known initial heading.
            # The default ROS zero covariance denotes unknown uncertainty.
            "orientation": _rotation(frame.estimate.yaw),
            "orientation_covariance": [0.0] * 9,
            "angular_velocity": {"z": frame.imu.yaw_rate},
            "linear_acceleration": {"x": frame.imu.accel, "z": 9.80665},
        },
    )
    if frame.scan is not None:
        points = np.ascontiguousarray(frame.scan.points, dtype="<f4")
        if points.ndim != 2 or points.shape[1] != 4:
            raise ValueError("Scan points must be N x 4 (x, y, z, intensity)")
        fields = [
            {"name": k, "offset": 4 * i, "datatype": 7, "count": 1}
            for i, k in enumerate(("x", "y", "z", "intensity"))
        ]
        yield (
            "/lidar_cc/velodyne_points",
            "sensor_msgs/PointCloud2",
            {
                "header": _header(frame.scan.time_ns, "lidar_cc"),
                "height": 1,
                "width": len(points),
                "fields": fields,
                "is_bigendian": False,
                "point_step": 16,
                "row_step": points.nbytes,
                "data": points.tobytes(),
                "is_dense": bool(np.isfinite(points).all()),
            },
        )
    if frame.images:
        yield from _camera_messages(frame)


class RosBag:
    """One MCAP per episode. Pass every Frame, including ticks without camera or LiDAR data."""

    def __init__(self, path: str, *, publish_estimate: bool = True):
        self._publish_estimate = publish_estimate
        from mcap_ros2.writer import Writer

        dest = Path(path)
        dest.parent.mkdir(parents=True, exist_ok=True)
        self._writer = Writer(str(dest))
        self._schemas = {}
        self._first = True
        self._closed = False

    def _append(self, frame, topic, name, values):
        if name not in self._schemas:
            self._schemas[name] = self._writer.register_msgdef(_ros_type(name), _definition(name))
        self._writer.write_message(
            topic,
            self._schemas[name],
            values,
            log_time=frame.time_ns,
            publish_time=frame.time_ns,
            sequence=frame.tick,
        )

    def write(self, frame: Frame):
        if self._closed:
            raise ValueError("Recording is closed")
        for message in _observations(frame, self._first, self._publish_estimate):
            self._append(frame, *message)
        self._first = False
        self._append(
            frame,
            COMMAND_TOPIC,
            "ackermann_msgs/AckermannDriveStamped",
            {
                "header": _header(frame.time_ns, "base_footprint"),
                "drive": {
                    "speed": frame.command.speed,
                    "steering_angle": frame.command.steer,
                },
            },
        )

    def close(self):
        if not self._closed:
            self._writer.finish()
            self._closed = True


class LiveRos:
    """ROS 2 sensor publishers and a single command subscription in a private context."""

    def __init__(self, *, publish_estimate: bool = True, timeout_sec: float = 0.0):
        if not 0 <= timeout_sec <= 0.1:
            raise ValueError("ROS polling timeout must be between 0 and 0.1 wall seconds")
        try:
            from ackermann_msgs.msg import AckermannDriveStamped
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, QoSProfile
            from rosidl_runtime_py.set_message import set_message_fields
            from rosidl_runtime_py.utilities import get_message
        except ImportError as exc:
            raise RuntimeError(
                "LiveRos requires a sourced ROS 2 installation with rclpy, rosidl_runtime_py "
                "and ackermann_msgs. Use MCAP recording without ROS."
            ) from exc
        self._set_fields = set_message_fields
        self._get_message = get_message
        self._latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._context = Context()
        self._context.init(args=[])
        self._node = Node("watosim", context=self._context)
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        self._publishers = {}
        self._publish_estimate = publish_estimate
        self._timeout = timeout_sec
        self._first = True
        self._closed = False
        self._pending = None
        self._sub = self._node.create_subscription(
            AckermannDriveStamped, COMMAND_TOPIC, self._receive, 1
        )

    def _receive(self, msg):
        speed, steer = msg.drive.speed, msg.drive.steering_angle
        self._pending = Command(speed, steer) if isfinite(speed) and isfinite(steer) else None

    def command(self) -> Command | None:
        """Poll once in wall time. Consume each received command at most once."""
        if self._closed:
            raise ValueError("Live ROS bridge is closed")
        self._executor.spin_once(timeout_sec=self._timeout)
        cmd, self._pending = self._pending, None
        return cmd

    def write(self, frame: Frame):
        if self._closed:
            raise ValueError("Live ROS bridge is closed")
        self.publish_messages(_observations(frame, self._first, self._publish_estimate))

    def publish_messages(self, messages):
        if self._closed:
            raise ValueError("Live ROS bridge is closed")
        for topic, name, values in messages:
            if topic not in self._publishers:
                msg_type = self._get_message(_ros_type(name))
                qos = self._latched if topic == "/tf_static" else 5
                self._publishers[topic] = self._node.create_publisher(msg_type, topic, qos)
            publisher = self._publishers[topic]
            msg = publisher.msg_type()
            self._set_fields(msg, values)
            publisher.publish(msg)
        self._first = False

    def close(self):
        if not self._closed:
            self._executor.shutdown(timeout_sec=0.1)
            self._node.destroy_node()
            self._context.try_shutdown()
            self._closed = True
