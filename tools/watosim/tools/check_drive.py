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
"""Audit a Ring Road drive offline. After installing watosim use python tools/check_drive.py RUN.

Reads drive.mcap, report.json and states.jsonl. Writes JSON to stdout. No ROS,
CUDA, Chrono or tile required. Camera checks measure signal integrity only.
"""

import argparse
import hashlib
import json
import math
from collections import Counter
from io import BytesIO
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from PIL import Image

from watosim.conditions import sensors
from watosim.dynamics import TICK_HZ, Vehicle
from watosim.types import Command, Pose

CMD = "/vehicle/command/ackermann"
LIDAR = "/lidar_cc/velodyne_points"
RGB = "/camera_pano_nn/image_rect_compressed"
INFO = "/camera_pano_nn/camera_info"
FIX = "/novatel/oem7/fix"
IMU = "/novatel/oem7/imu/data"
ODOM = "/world_modeling/slam/odometry"
WHEEL = "/wheel/odometry"
# Simulation ticks per sample, expected frame and ROS schema.
CHANNELS = {
    "/clock": (1, None, "rosgraph_msgs/msg/Clock"),
    "/tf_static": (0, None, "tf2_msgs/msg/TFMessage"),
    "/tf": (1, None, "tf2_msgs/msg/TFMessage"),
    CMD: (1, "base_footprint", "ackermann_msgs/msg/AckermannDriveStamped"),
    ODOM: (1, "map", "nav_msgs/msg/Odometry"),
    WHEEL: (3, "odom", "nav_msgs/msg/Odometry"),
    IMU: (1, "imu_link", "sensor_msgs/msg/Imu"),
    LIDAR: (6, "lidar_cc", "sensor_msgs/msg/PointCloud2"),
    FIX: (6, "gnss", "sensor_msgs/msg/NavSatFix"),
    RGB: (6, "camera_pano_nn", "sensor_msgs/msg/CompressedImage"),
    INFO: (6, "camera_pano_nn", "sensor_msgs/msg/CameraInfo"),
}


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def xyz(v):
    return v.x, v.y, v.z


def close(actual, expected):
    if not np.allclose(actual, expected, rtol=0.0, atol=1e-9):
        raise ValueError(f"{actual} differs from {expected}")


def check_trace(states, report, scan_period=6):
    require(len(states) == report["ticks"] > 0, "tick count")
    s0 = states[0]
    car = (
        Vehicle(
            Pose(s0["x"], s0["y"], s0["yaw"], s0["speed"]),
            full_stop=report.get("full_stop_dynamics", report.get("full_stop", False)),
        )
        if report["physics"] == "bicycle"
        else None
    )
    travel = 0.0
    for i, s in enumerate(states):
        require((s["tick"], s["time_ns"]) == (i, i * 10**9 // 60), f"clock at tick {i}")
        require(s["barrier"] == report["barrier"], "barrier changed")
        require(("scan_sha256" in s) == (i % scan_period == 0), "scan cadence")
        if i:
            prev = states[i - 1]
            travel += math.hypot(s["x"] - prev["x"], s["y"] - prev["y"])
            close([s["accel"], s["yaw_rate"]], [(s[k] - prev[k]) * 60 for k in ("speed", "yaw")])
        close(s["travel"], travel)
        if car:
            p = car.pose
            close(
                (p.x, p.y, p.yaw, p.speed, car.steering),
                [s[k] for k in ("x", "y", "yaw", "speed", "steering")],
            )
            if not s["ended"]:
                car.submit(Command(*s["command"]), s["time_ns"])
                car.step()
    stop = next(
        (
            s["tick"] / 60
            for s in states
            if s["target"] == 0 and s["reason"] != "waiting for segmentation"
        ),
        None,
    )
    near = min(
        (s["obstacle"] for s in states[::scan_period] if s["obstacle"] is not None), default=None
    )
    require((stop, near) == (report["first_stop_s"], report["nearest_obstacle_m"]), "stop or range")
    close(max(abs(s["error"]) for s in states), report["max_error_m"])
    require(
        (s["interventions"], s["contacts"], s["ended"])
        == (report["interventions"], report["contacts"], report["end"]),
        "terminal state",
    )
    # At the time limit the report describes the step after the final logged command.
    if car:
        travel += math.hypot(car.pose.x - s["x"], car.pose.y - s["y"])
        close([report["travel_m"], report["speed_mps"]], [travel, car.pose.speed])
    return {
        "physics": report["physics"],
        "ticks": len(states),
        "bicycle_replay": bool(car),
        "first_stop_s": stop,
        "nearest_obstacle_m": near,
        "contacts": report["contacts"],
        "max_error_m": report["max_error_m"],
        "travel_m": report["travel_m"],
        "final_speed_mps": report["speed_mps"],
        "report_minus_last_row_m": report["travel_m"] - s["travel"],
        "report_minus_last_row_mps": report["speed_mps"] - s["speed"],
    }


def check_scan(msg, state, digest, range_m=65.0, allow_empty=False):
    require(
        (msg.height, msg.point_step, msg.row_step, msg.is_bigendian)
        == (1, 16, 16 * msg.width, False),
        "cloud layout",
    )
    require(
        [(f.name, f.offset, f.datatype, f.count) for f in msg.fields]
        == [(k, 4 * i, 7, 1) for i, k in enumerate(("x", "y", "z", "intensity"))],
        "fields",
    )
    points = np.frombuffer(bytes(msg.data), "<f4").copy().reshape(msg.width, 4)
    require(
        (allow_empty or msg.width > 0) and msg.width <= 720 * 32 and np.isfinite(points).all(),
        "invalid cloud",
    )
    distance = np.linalg.norm(points[:, :3], axis=1)
    if len(distance):
        require(distance.min() > 0.119 and distance.max() < range_m + 0.001, "ray outside range")
    # Restore the original ground-relative float32 Z before checking the recorder hashes.
    points[:, 2] += np.float32(2.11)
    data = points.tobytes()
    require(hashlib.sha256(data).hexdigest() == state["scan_sha256"], "scan hash")
    digest.update(data)
    return msg.width


def check_message(topic, msg, state):
    source = state.get("localization", state) if topic in ("/tf", ODOM, WHEEL) else state
    pos = [source["x"], source["y"], state["z"]]
    yaw = source["yaw"] / 2
    quat = [0.0, 0.0, math.sin(yaw), math.cos(yaw)]
    if topic == "/clock":
        require(ns(msg.clock) == state["time_ns"], "clock")
    elif topic == "/tf_static":
        mounts = {t.child_frame_id: t for t in msg.transforms}
        for name, offset in {
            "lidar_cc": (0, 0, 2.11),
            "gnss": (-0.56, 0, 1.76),
            "camera_pano_nn": (0.241, 0, 1.977),
            "imu_link": (0, 0, 0),
        }.items():
            require(mounts[name].header.frame_id == "base_link", "mount parent")
            close(xyz(mounts[name].transform.translation), offset)
            q = mounts[name].transform.rotation
            close(
                (*xyz(q), q.w), (-0.5, 0.5, -0.5, 0.5) if name == "camera_pano_nn" else (0, 0, 0, 1)
            )
    elif topic == "/tf":
        (edge,) = msg.transforms
        require(
            (edge.header.frame_id, edge.child_frame_id) == ("odom", "base_footprint"),
            "dynamic frames",
        )
        close(xyz(edge.transform.translation), pos)
        q = edge.transform.rotation
        close((*xyz(q), q.w), quat)
    elif topic in (ODOM, WHEEL):
        require(msg.child_frame_id == "base_footprint", "odometry child")
        close(xyz(msg.pose.pose.position), pos)
        q = msg.pose.pose.orientation
        close((*xyz(q), q.w), quat)
        close(
            (msg.twist.twist.linear.x, msg.twist.twist.angular.z),
            (source["speed"], state["yaw_rate"]),
        )
    elif topic == IMU:
        close(
            xyz(msg.linear_acceleration),
            (state["accel"], state["speed"] * state["yaw_rate"], 9.80665),
        )
        close(xyz(msg.angular_velocity), (0, 0, state["yaw_rate"]))
        close((*xyz(msg.orientation), msg.orientation.w), quat)
    elif topic == FIX:
        close((msg.latitude, msg.longitude, msg.altitude), state["fix"])
    elif topic == INFO:
        require((msg.width, msg.height) == (640, 512), "intrinsic dimensions")
        k = np.array([[766.2778, 0, 483.9614], [0, 770.4855, 401.9297], [0, 0, 1.5]]) / 1.5
        close(msg.k, k.ravel())
        close(msg.p, np.column_stack((k, np.zeros(3))).ravel())


def audit(run):
    report = json.loads((run / "report.json").read_text())
    states = [json.loads(s) for s in (run / "states.jsonl").read_text().splitlines()]
    if report.get("wato", {}).get("stack"):
        require(all("localization" in s for s in states), "missing estimated pose in WATO trace")
        for s in states:
            require(
                all(math.isfinite(s["localization"][k]) for k in ("x", "y", "speed", "yaw")),
                "invalid estimate",
            )
    config_path = run / "config.json"
    cfg = json.loads(config_path.read_text()) if config_path.exists() else {}
    settings = sensors(cfg.get("sensors"))
    scan_period = TICK_HZ // settings["lidar_hz"]
    camera_period = TICK_HZ // settings["camera_hz"]
    channels = CHANNELS.copy()
    for topic, stride in ((LIDAR, scan_period), (RGB, camera_period), (INFO, camera_period)):
        channels[topic] = (stride, *CHANNELS[topic][1:])
    out = check_trace(states, report, scan_period)
    counts = Counter()
    digest = hashlib.sha256()
    sizes, frames = [], []
    jpegs = set()
    moving_duplicates = 0
    command_error = np.zeros(2)
    with (run / "drive.mcap").open("rb") as stream:
        reader = make_reader(stream, decoder_factories=[DecoderFactory()], validate_crcs=True)
        require(reader.get_header().profile == "ros2", "MCAP profile")
        for row in reader.iter_decoded_messages():
            topic = row.channel.topic
            require(topic in channels, f"Unexpected topic {topic}")
            stride, frame, schema = channels[topic]
            tick = counts[topic] * stride
            require(tick < len(states), f"Extra messages on {topic}")
            s = states[tick]
            counts[topic] += 1
            msg = row.decoded_message
            try:
                require(
                    (row.schema.name, row.schema.encoding, row.channel.message_encoding)
                    == (schema, "ros2msg", "cdr"),
                    "schema",
                )
                require(
                    row.message.publish_time == row.message.log_time == s["time_ns"], "timestamp"
                )
                if frame:
                    require(
                        msg.header.frame_id == frame and ns(msg.header.stamp) == s["time_ns"],
                        "header",
                    )
                if topic in ("/tf", "/tf_static"):
                    require(
                        all(ns(t.header.stamp) == s["time_ns"] for t in msg.transforms),
                        "transform stamp",
                    )
                if topic == CMD:
                    cmd = [msg.drive.speed, msg.drive.steering_angle]
                    require(np.array_equal(cmd, np.float32(s["command"])), "command mismatch")
                    command_error = np.maximum(
                        command_error, np.abs(np.subtract(cmd, s["command"]))
                    )
                elif topic == LIDAR:
                    sizes.append(
                        check_scan(msg, s, digest, settings["range_m"], settings["dropout"] > 0)
                    )
                elif topic == RGB:
                    data = bytes(msg.data)
                    with Image.open(BytesIO(data)) as image:
                        require(
                            (image.format, image.size, image.mode) == ("JPEG", (640, 512), "RGB"),
                            "camera payload",
                        )
                        luma = np.asarray(image.convert("L"))
                    require(luma.std() > 1, "flat image")
                    image_id = hashlib.sha256(data).digest()
                    moving_duplicates += int(s["speed"] > 0.5 and image_id in jpegs)
                    jpegs.add(image_id)
                    frames.append((luma.mean(), luma.std(), np.mean((luma <= 2) | (luma >= 253))))
                else:
                    check_message(topic, msg, s)
            except ValueError as exc:
                raise ValueError(f"{topic} at tick {tick} failed with {exc}") from exc
        require(reader.get_summary().statistics.message_count == counts.total(), "summary count")
    for topic, (stride, _, _) in channels.items():
        if topic in (RGB, INFO) and not counts[RGB] and not counts[INFO]:
            continue
        require(
            counts[topic] == (len(states[::stride]) if stride else 1),
            f"missing or duplicate {topic}",
        )
    for topic, count in report.get("wato", {}).get("observations", {}).items():
        if topic.startswith("/"):
            require(counts[topic] == count, f"WATO observations for {topic}")
    require(
        len(sizes) == report["scans"] and digest.hexdigest() == report["scan_sha256"],
        "scan aggregate",
    )
    seg = report.get("wato", {}).get("segmentation", {})
    if seg.get("ground_scans") == seg.get("segmented_scans") == len(sizes):
        require(seg["ground_points"] + seg["non_ground_points"] == sum(sizes), "segmentation total")
        out["segmentation_point_total_matched"] = True
    out.update(
        {
            "input_sha256": {
                f: sha256(run / f) for f in ("drive.mcap", "states.jsonl", "report.json")
            },
            "messages": counts.total(),
            "topic_counts": counts,
            "controller": report.get("wato", {}).get("controller", "internal"),
            "max_command_float32_error_mps_rad": command_error.tolist(),
            "lidar": {
                "points": sum(sizes),
                "per_scan_min_max": [min(sizes), max(sizes)],
                "matched_scans": len(sizes),
                "scan_sha256": digest.hexdigest(),
            },
            "camera": None,
        }
    )
    if config_path.exists():
        out["input_sha256"]["config.json"] = sha256(config_path)
        out["lidar"]["hz"] = settings["lidar_hz"]
    if frames:
        luma, contrast, clipped = np.asarray(frames).T
        out["camera"] = {
            "resolution": [640, 512],
            "decoded_jpegs": len(frames),
            "unique_jpegs": len(jpegs),
            "repeated_jpegs_above_0_5_mps": moving_duplicates,
            "mean_luma_min_max": [luma.min(), luma.max()],
            "min_luma_std": contrast.min(),
            "max_fraction_luma_outside_3_to_252": clipped.max(),
        }
        if config_path.exists():
            out["camera"]["hz"] = settings["camera_hz"]
    out["status"] = "pass"
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    print(json.dumps(audit(parser.parse_args().run), indent=2, allow_nan=False))
