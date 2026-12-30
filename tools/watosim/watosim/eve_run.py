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
"""Run EVE ROS processes against a simulated plant in an isolated Linux container."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import signal
import subprocess
import time
from collections import Counter
from contextlib import ExitStack, contextmanager
from functools import partial
from pathlib import Path

import numpy as np

from .drive import TileDrive
from .dynamics import TICK_HZ, stamp
from .eve_action import action_nodes
from .eve_graph import _box, _stamp
from .eve_localization import CLOUD, IMU, LISO, ODOM, ROOF, STATUS, localization_nodes
from .eve_loop import COMMAND, Gate, in_map, in_tile, sensor_scan
from .eve_observer import ScanMap
from .eve_world import world_nodes, write_map
from .types import Pose, Scan
from .wato_bridge import _require_isolation

GROUND = "/perception/non_ground_cloud"
TRACKS = "/perception/detections_3D_tracked"
BEV = "/perception/detections_3d_bev"
CLUSTERS = "/watosim/lidar_clusters"


def perception_nodes(detector):
    from ament_index_python.packages import get_package_share_directory

    config = (
        Path(get_package_share_directory("perception_bringup")) / "config/perception_bringup.yaml"
    )
    return [
        (
            "patchworkpp",
            "patchworkpp_node",
            "patchworkpp_node",
            "/perception",
            [
                "--params-file",
                str(config),
                "-p",
                "num_min_pts:=4",
                "-r",
                f"input_cloud:={ROOF}",
                "-r",
                "ground_cloud:=/perception/ground_cloud",
                "-r",
                f"non_ground_cloud:={GROUND}",
            ],
        ),
        (
            "tracking",
            "tracking",
            "tracking_node",
            "/perception",
            [
                "--params-file",
                str(config),
                "-p",
                "frame_rate:=10",
                "-p",
                "output_frame:=map",
                "-r",
                f"input_detections:={detector}",
                "-r",
                f"output_tracks:={TRACKS}",
            ],
        ),
    ]


@contextmanager
def process(spec, out):
    from ament_index_python.packages import get_package_prefix

    package, executable, name, space, args = spec
    binary = Path(get_package_prefix(package)) / "lib" / package / executable
    cmd = [
        str(binary),
        "--ros-args",
        "-r",
        f"__node:={name}",
        "-r",
        f"__ns:={space}",
        *args,
        "-p",
        "use_sim_time:=true",
    ]
    with (out / (name + ".log")).open("wb") as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()


def ns(msg):
    t = msg.header.stamp
    return t.sec * 10**9 + t.nanosec


def cloud_message(points, when):
    from sensor_msgs.msg import PointCloud2, PointField

    data = np.ascontiguousarray(points, dtype="<f4")
    if data.ndim != 2 or data.shape[1] != 4:
        raise ValueError("Expected packed xyzi")
    msg = PointCloud2(
        height=1,
        width=len(data),
        point_step=16,
        row_step=data.nbytes,
        is_dense=True,
        is_bigendian=False,
        data=data.tobytes(),
    )
    msg.header.frame_id = "base_footprint"
    msg.header.stamp = when
    msg.fields = [
        PointField(name=k, offset=i * 4, datatype=PointField.FLOAT32, count=1)
        for i, k in enumerate(("x", "y", "z", "intensity"))
    ]
    return msg


class Loop:
    def __init__(self, node, sim, metadata, model_dir, controller, recorder=None):
        from ackermann_msgs.msg import AckermannDriveStamped
        from behaviour_msgs.msg import ExecuteBehaviour
        from eidos_msgs.msg import SlamStatus
        from geometry_msgs.msg import PointStamped, TransformStamped
        from lanelet_msgs.msg import CurrentLaneContext, LaneletAhead, RouteAhead
        from nav_msgs.msg import OccupancyGrid, Odometry
        from nav_msgs.msg import Path as PathMsg
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Imu, PointCloud2
        from tf2_ros import StaticTransformBroadcaster
        from vision_msgs.msg import Detection3DArray
        from wato_trajectory_msgs.msg import ControllerStatus, Trajectory
        from world_model_msgs.msg import WorldObjectArray

        self.node, self.sim, self.metadata = node, sim, metadata
        self.gate = Gate(controller)
        self.controller = controller
        self.stats = Counter()
        self.modes = Counter()
        self.proc = {}
        self.recorder = recorder
        self.t = 0
        self.pose = None
        self.goal_at = -(10**10)
        self.poses = []
        self.path = []
        self.status = {}
        self.detector = BEV if model_dir else CLUSTERS
        self.clock = node.create_publisher(Clock, "/clock", 10)
        self.roof = node.create_publisher(PointCloud2, ROOF, 5)
        self.cloud = node.create_publisher(PointCloud2, CLOUD, 5)
        self.imu = node.create_publisher(Imu, IMU, 10)
        self.goal = node.create_publisher(PointStamped, "/goal_point", 1)
        self.camera = None
        self.static = StaticTransformBroadcaster(node)
        tf = []
        for parent, child, x, z in [
            ("map", "odom", 0.0, 0.0),
            ("base_footprint", "base_link", 0.0, 1.76),
            ("base_footprint", "rear_axle", -0.8629, 0.31235),
            ("base_footprint", "front_axle", 1.7038, 0.31235),
            ("base_footprint", "lidar_cc", 0.0, 2.11),
        ]:
            link = TransformStamped()
            link.header.frame_id = parent
            link.child_frame_id = child
            link.transform.translation.x = x
            link.transform.translation.z = z
            link.transform.rotation.w = 1.0
            tf.append(link)
        if model_dir:
            from .eve_bev import BevCameras

            self.camera = BevCameras(node, sim, model_dir)
            tf.extend(self.camera.static_transforms())
        else:
            self.boxes = node.create_publisher(Detection3DArray, CLUSTERS, 5)
            self.matcher = ScanMap(sim.lidar.obstacles, sim.lidar.edge, sim.terrain.height)
        self.static.sendTransform(tf)
        if recorder:
            from tf2_msgs.msg import TFMessage

            recorder.write("/tf_static", TFMessage(transforms=tf), 0)
            node.create_subscription(TFMessage, "/tf", lambda msg: self.record("/tf", msg), 100)
            self.recorded_map = -1
        topics = [
            ("segmentation", GROUND, PointCloud2),
            ("detections", self.detector, Detection3DArray),
            ("tracks", TRACKS, Detection3DArray),
            ("liso", LISO, Odometry),
            ("odometry", ODOM, Odometry),
            ("slam", STATUS, SlamStatus),
            ("predictions", "/world_modeling/world_object_seeds", WorldObjectArray),
            ("objects", "/world_modeling/world_objects_enriched", WorldObjectArray),
            ("route", "/world_modeling/lanelet/route_ahead", RouteAhead),
            ("context", "/world_modeling/lanelet/lane_context", CurrentLaneContext),
            ("lanelets", "/world_modeling/lanelet/lanelet_ahead", LaneletAhead),
            ("costmap", "/world_modeling/costmap", OccupancyGrid),
            ("behaviour", "/behaviour/execute_behaviour", ExecuteBehaviour),
            ("path", "/action/lattice_planning/path", PathMsg),
            ("trajectory", "/action/trajectory_planning/trajectory", Trajectory),
            ("solution", "/action/mpc/predicted_path", PathMsg)
            if controller == "mpc"
            else ("solution", "/action/controller_status", ControllerStatus),
            ("command", COMMAND, AckermannDriveStamped),
        ]
        self.topics = {k: topic for k, topic, _ in topics}
        for key, topic, cls in topics:
            # Several EVE nodes use wall timers. While eight images are being
            # rendered, keep only their most recent control and planning output.
            depth = (
                1
                if key
                in {"command", "solution", "path", "trajectory", "costmap", "objects", "odometry"}
                else 10
            )
            node.create_subscription(cls, topic, partial(self.receive, key), depth)

    def record(self, topic, msg):
        if self.recorder is not None:
            self.recorder.write(topic, msg, self.t)

    def receive(self, key, msg):
        if self.recorder:
            # Map grids are 1 MB each. Save at most two per simulated second.
            if key != "costmap" or self.t // 500_000_000 > self.recorded_map:
                self.record(self.topics[key], msg)
                if key == "costmap":
                    self.recorded_map = self.t // 500_000_000
        self.stats[key] += 1
        if key == "behaviour":
            self.modes[msg.behaviour] += 1
            self.gate.mode = msg.behaviour
            self.gate.observe(key, self.t, self.t)
            return
        if key == "slam":
            self.status = {
                "state": msg.state,
                "keyframes": msg.num_keyframes,
                "factors": msg.num_factors,
            }
            return
        t = ns(msg)
        if key == "command":
            self.gate.receive(t, self.t, msg.drive.speed, msg.drive.steering_angle)
            return
        valid = True
        if key == "odometry":
            a, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            v = msg.twist.twist.linear.x
            valid = (
                msg.header.frame_id == "odom"
                and msg.child_frame_id == "base_footprint"
                and math.isfinite(a.x + a.y + yaw + v)
            )
            if valid and t <= self.t and t >= self.gate.stamps.get(key, 0):
                self.pose = in_tile(self.sim.spawn, Pose(a.x, a.y, yaw, v))
                self.poses.append((t, self.pose))
                self.poses = self.poses[-80:]
        elif key == "route":
            self.gate.route = bool(msg.has_active_route and msg.ids)
        elif key in ("detections", "tracks"):
            self.stats[key + "_boxes"] += len(msg.detections)
        elif key == "context":
            valid = msg.current_lanelet.id in self.metadata["lanelet_ids"]
        elif key == "solution" and self.controller == "pure-pursuit":
            valid = not msg.disengaged and msg.reason == "ok"
        elif key in ("path", "solution"):
            valid = len(msg.poses) >= 2
            if key == "path" and valid and msg.header.frame_id == "map":
                self.path = []
                for pt in msg.poses:
                    a = pt.pose.position
                    p = in_tile(self.sim.spawn, Pose(a.x, a.y, 0))
                    self.path.append([p.x, p.y])
        elif key == "trajectory":
            valid = len(msg.points) >= 2
        elif key == "costmap":
            valid = len(msg.data) > 0
        elif key == "segmentation":
            valid = msg.width > 0 and msg.header.frame_id == "lidar_cc"
            if valid and self.camera is None and self.poses and 0 <= self.t - t <= 400_000_000:
                self.detect(msg, t)
        self.gate.observe(key, t, self.t, valid)

    def detect(self, msg, t):
        """LiDAR-only profile. No simulator actor IDs, poses or bounding boxes."""
        from vision_msgs.msg import Detection3DArray

        when, pose = min(self.poses, key=lambda item: abs(item[0] - t))
        if (
            abs(when - t) > 150_000_000
            or msg.is_bigendian
            or msg.point_step != 12
            or msg.height != 1
        ):
            return
        pts = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 3).copy()
        pts[:, 2] += 2.11
        heights = self.sim.lidar.above_ground(pose, Scan(t, pts))
        batch = _stamp(Detection3DArray(), t)
        for center, size, kind in self.matcher.boxes(pose, pts, heights):
            x, y = in_map(self.sim.spawn, *center[:2])
            z = center[2] - self.sim.terrain.height(pose.x, pose.y)
            batch.detections.append(_box((x, y, z), size, kind, t))
        self.boxes.publish(batch)

    def check(self):
        for name, proc in self.proc.items():
            if proc.poll() is not None:
                raise RuntimeError(f"{name} exited with {proc.returncode}, see its ROS log")

    def spin(self, seconds):
        import rclpy

        until = time.monotonic() + seconds
        while (left := until - time.monotonic()) > 0:
            rclpy.spin_once(self.node, timeout_sec=min(left, 0.01))
        self.check()

    def start(self, stack, specs, out):
        import rclpy
        from lifecycle_msgs.srv import ChangeState, GetState

        managed = []
        for spec in specs:
            pkg, _, name, space, _ = spec
            self.proc[name] = stack.enter_context(process(spec, out))
            if pkg not in {"patchworkpp", "behaviour", "bevfusion"}:
                prefix = f"{space}/{name}"
                client = self.node.create_client(ChangeState, prefix + "/change_state")
                state = self.node.create_client(GetState, prefix + "/get_state")
                managed.append((name, client, state))
        for name, client, state in managed:
            if not client.wait_for_service(timeout_sec=12.0) or not state.wait_for_service(
                timeout_sec=5.0
            ):
                self.check()
                raise RuntimeError(f"No lifecycle service on {name}")
            for transition, expected in ((1, 2), (3, 3)):
                request = ChangeState.Request()
                request.transition.id = transition
                future = client.call_async(request)
                rclpy.spin_until_future_complete(self.node, future, timeout_sec=3.0)
                self.check()
                if future.done() and future.result().success:
                    continue
                # Discovery can race the response endpoint. Check actual state
                # instead of replaying a possibly successful transition.
                actual = state.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self.node, actual, timeout_sec=5.0)
                if not actual.done() or actual.result().current_state.id != expected:
                    raise RuntimeError(f"{name} did not reach lifecycle state {expected}")
            self.node.destroy_client(client)
            self.node.destroy_client(state)
        self.check()

    def publish(self, index):
        from builtin_interfaces.msg import Time
        from geometry_msgs.msg import PointStamped
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Imu

        self.t = stamp(index)
        sec, nanosec = divmod(self.t, 10**9)
        now = Time(sec=sec, nanosec=nanosec)
        clock = Clock(clock=now)
        self.clock.publish(clock)
        self.record("/clock", clock)
        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = "base_footprint"
        imu.orientation.w = 1.0
        imu.angular_velocity.z = float(self.sim.imu.yaw_rate)
        imu.linear_acceleration.x = float(self.sim.imu.accel)
        imu.linear_acceleration.z = 9.80511
        self.imu.publish(imu)
        self.record(IMU, imu)
        if index % self.sim.scan_period == 0:
            if self.camera is not None:
                info, images = self.camera.publish(self.sim, now)
                if self.recorder:
                    for meta, image in zip(info.camera_infos, images.images, strict=True):
                        prefix = "/" + meta.header.frame_id
                        self.record(prefix + "/camera_info", meta)
                        self.record(prefix + "/image_rect_compressed", image)
            cloud = sensor_scan(self.sim.last_scan, self.sim.seed, self.t)
            self.cloud.publish(cloud_message(cloud, now))
            if self.camera is not None:
                # Drain callbacks between the two large point clouds while
                # holding the ROS clock at their shared exposure timestamp.
                self.spin(0.005)
            cloud[:, 2] -= 2.11
            roof = cloud_message(cloud, now)
            roof.header.frame_id = "lidar_cc"
            self.roof.publish(roof)
            self.record(ROOF, roof)
            self.stats["scans_sent"] += 1
        if (
            "context" in self.gate.stamps
            and self.gate.counts["liso"] >= 2
            and not self.gate.route
            and self.t - self.goal_at > 2 * 10**9
            and self.goal.get_subscription_count()
        ):
            goal = _stamp(PointStamped(), self.t)
            goal.point.x, goal.point.y = map(float, self.metadata["goal"])
            self.goal.publish(goal)
            self.record("/goal_point", goal)
            self.goal_at = self.t
            self.stats["goals"] += 1

    def finish_exposure(self):
        """Service DDS at a fixed clock before advancing the simulated plant.

        This bounds wall-clock waiting without relaxing any simulation-time
        expiry. A missing detector or controller still causes a zero command.
        """
        deadline = time.monotonic() + 0.25
        while time.monotonic() < deadline:
            if all(self.gate.stamps.get(k, 0) >= self.t for k in ("detections", "command")):
                return
            self.spin(0.003)
        self.stats["exposure_timeouts"] += 1

    def endpoints(self, key):
        return [
            f"{p.node_namespace.rstrip('/')}/{p.node_name}"
            for p in self.node.get_publishers_info_by_topic(self.topics[key])
        ]

    def diagnostics(self):
        return {
            "counts": dict(self.stats),
            "behaviours": dict(self.modes),
            "publishers": {key: self.endpoints(key) for key in self.topics},
            "accepted": dict(self.gate.counts),
            "rejected": dict(self.gate.rejected),
            "active_route": self.gate.route,
            "holds": dict(self.gate.reasons),
            "applied_ticks": self.gate.applied,
            "motion_ticks": self.gate.motion,
            "slam": self.status,
            "controller": self.controller,
            "detector": self.detector,
            "cameras": self.camera.report() if self.camera else None,
            "blocking": self.gate.reason(self.t),
        }


def dump(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def drive(loop, args, out):
    sim, gate = loop.sim, loop.gate
    errors = []
    scan_hash = hashlib.sha256()
    scans = ticks = 0
    failures = []
    wall_start = time.monotonic()
    started = False
    # A stationary sensor warmup leaves the scenario timeline at t=0.
    start_clock = 60
    with (out / "states.jsonl").open("w") as trace:
        for i in range(args.seconds * TICK_HZ + 8 * TICK_HZ):
            start = time.monotonic()
            index = start_clock + i
            loop.publish(index)
            loop.spin(max(0.002, 1 / TICK_HZ - time.monotonic() + start))
            if index % sim.scan_period == 0:
                if loop.camera is not None:
                    loop.finish_exposure()
                gate.publishers = loop.endpoints("command")
            if not started:
                if i % TICK_HZ == 0:
                    print("warmup", i // TICK_HZ, gate.reason(loop.t), dict(loop.stats), flush=True)
                if i >= 8 * TICK_HZ:
                    failures.append("startup timeout: " + gate.reason(loop.t))
                    break
                if gate.reason(loop.t) or index % sim.scan_period:
                    continue
                wall_start = time.monotonic()
                started = True
            cmd, reason = gate.command(loop.t)
            sim.control(external=cmd)
            state = sim.state()
            state.update(
                ros_time_ns=loop.t,
                target=cmd.speed,
                reason=reason or gate.mode,
                path=loop.path,
                command_stamp_ns=gate.stamps.get("command"),
                behaviour=gate.mode,
                command_source="hold" if reason else gate.authority.split("/")[-1],
            )
            if loop.pose is not None:
                p = loop.pose
                state["estimated_pose"] = [p.x, p.y, p.yaw, p.speed]
                errors.append(math.hypot(p.x - state["x"], p.y - state["y"]))
            if sim.tick % sim.scan_period == 0:
                data = sim.last_scan.points.tobytes()
                scan_hash.update(data)
                state["scan_sha256"] = hashlib.sha256(data).hexdigest()
                scans += 1
            trace.write(json.dumps(state, separators=(",", ":"), allow_nan=False) + "\n")
            ticks += 1
            sim.advance()
            if i % TICK_HZ == 0:
                print("drive", ticks, round(sim.distance, 3), cmd, reason, flush=True)
            if sim.finished or ticks >= args.seconds * TICK_HZ:
                break
    result = loop.diagnostics()
    if not gate.motion or sim.distance < 0.25:
        failures.append("no sustained motion")
    if sim.finished or sim.contacts:
        failures.append("plant stopped: " + sim.finished)
    if ticks != args.seconds * TICK_HZ:
        failures.append("incomplete drive")
    if gate.reasons:
        failures.append("interlock during drive")
    result.update(
        elapsed_wall_s=time.monotonic() - wall_start,
        ticks=ticks,
        scans=scans,
        scan_sha256=scan_hash.hexdigest(),
        travel_m=sim.distance,
        speed_mps=sim.vehicle.pose.speed,
        end=sim.finished,
        contacts=list(sim.contacts),
        position_rmse_m=math.sqrt(sum(x * x for x in errors) / len(errors)) if errors else None,
        replay_verified=False,
    )
    if ticks:
        from .replay_drive import replay

        try:
            check = replay(sim.tile, out / "states.jsonl")
        except (TypeError, ValueError, RuntimeError, OSError) as exc:
            failures.append(f"replay failed: {exc}")
        else:
            dump(out / "replay.json", check)
            result["replay_verified"] = check["verified"]
    result.update(passed=not failures, failures=failures)
    dump(out / "report.json", result)
    print(json.dumps(result), flush=True)
    return result["passed"]


def run(args):
    _require_isolation()
    import rclpy

    out = args.out
    out.mkdir(parents=True, exist_ok=False)
    sim = TileDrive(
        args.tile, traffic=args.traffic, mesh_lidar=True, speed=args.speed, barrier=args.barrier
    )
    dump(out / "config.json", sim.config())
    metadata = write_map(sim, out)
    dump(out / "map.json", metadata)
    rclpy.init()
    node = rclpy.create_node("watosim_sensor_bridge")
    try:
        with ExitStack() as stack:
            recorder = None
            if args.mcap:
                from .eve_capture import Recorder

                recorder = stack.enter_context(Recorder(out / "rosbag"))
            loop = Loop(node, sim, metadata, args.model_dir, args.controller, recorder)
            try:
                loop.start(stack, localization_nodes(metadata), out)
                loop.start(stack, perception_nodes(loop.detector), out)
                if args.model_dir:
                    from .eve_bev import bev_nodes

                    loop.start(stack, bev_nodes(args.model_dir), out)
                    deadline = time.monotonic() + args.engine_timeout
                    while (
                        not loop.endpoints("detections") or loop.roof.get_subscription_count() < 2
                    ):
                        loop.spin(0.25)
                        if time.monotonic() > deadline:
                            raise TimeoutError("BEVFusion startup timed out")
                loop.start(stack, action_nodes(args.controller), out)
                for index in range(1, 60):
                    loop.publish(index)
                    loop.spin(1 / TICK_HZ)
                if not loop.stats["odometry"]:
                    raise RuntimeError("Eidos Transform has no odometry")
                loop.start(stack, world_nodes(metadata), out)
                return drive(loop, args, out)
            except Exception:
                dump(out / "diagnostics.json", loop.diagnostics())
                raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("tile", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--controller", choices=("mpc", "pure-pursuit"), default="pure-pursuit")
    ap.add_argument("--traffic", default="off")
    ap.add_argument(
        "--model-dir", type=Path, help="BEVFusion ONNX directory. Omit for the LiDAR-only profile."
    )
    ap.add_argument(
        "--mcap",
        action="store_true",
        help="Record actual ROS messages to a Foxglove-compatible bag.",
    )
    ap.add_argument("--seconds", type=int, default=8)
    ap.add_argument("--speed", type=float, default=5.0)
    ap.add_argument("--barrier", type=float)
    ap.add_argument("--engine-timeout", type=int, default=900)
    args = ap.parse_args()
    if not 1 <= args.seconds <= 360:
        ap.error("Use 1 to 360 simulated seconds")
    return 0 if run(args) else 1


if __name__ == "__main__":
    raise SystemExit(main())
