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
"""Run an isolated ROS 2 loop with a compiled WATonomous controller.

The simulator publishes observations and its sensor-based plan. The WATO executable
is the sole source of Ackermann commands. See docs/integrations.md for ROS prerequisites.
"""

import argparse
import json
import os
import signal
import socket
import subprocess
import sys
import time
from collections import Counter
from contextlib import closing, contextmanager
from dataclasses import replace
from math import atan2, cos, hypot, sin, sqrt
from pathlib import Path

import numpy as np

from .dynamics import TICK_HZ
from .evaluation import Score
from .perception import LocalWorld
from .record import manifest, trace_row, write_json
from .render import VIEWS, CameraRig
from .ros import COMMAND_TOPIC, LiveRos
from .runtime import Options, Simulator
from .scenario import Actor, Scenario
from .types import Body, Plan, Pose, Scan

EIDOS = "eidos_transform_node"
DEAD_RECKONING = "/watosim/dead_reckoning"
ODOM = "/world_modeling/slam/odometry"
CLOUD = "/lidar_cc/velodyne_points"
IMU = "/novatel/oem7/imu/data"
IMAGE = "/camera_pano_nn/image_rect_compressed"
CONTROLLERS = {
    "pure-pursuit": ("ackermann_pure_pursuit", "pure_pursuit_node"),
    "mpc": ("mpc_controller", "mpc_controller_node"),
}


def _require_isolation():
    if (
        os.getenv("WATOSIM_ISOLATED_TEST") != "1"
        or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
        or {name for _, name in socket.if_nameindex()} != {"lo"}
    ):
        raise SystemExit("Use docker run --network none as described in docs/integrations.md")


def trajectory_points(plan: Plan, estimate: Pose, frame_id: str, *, ramp=False):
    """Yield (x, y, heading, speed) using only the plan and the estimated pose."""
    if frame_id not in ("map", "base_footprint") or len(plan.path) < 2:
        raise ValueError("Expected a map or base_footprint trajectory with at least two points")
    c, s = cos(estimate.yaw), sin(estimate.yaw)
    distance = 0.0
    for i, (x, y) in enumerate(plan.path):
        speed = plan.target_speed
        if ramp:
            # WATO MPC derives model timestep from max_speed. At restart the
            # target is a ceiling, not a realizable speed at every waypoint.
            # Use v^2 = v0^2 + 2as with nominal 1 m/s². Allow for odometry
            # latency and the solver's 0.5 s cap at 1 m point spacing.
            if i:
                px, py = plan.path[i - 1]
                distance += hypot(x - px, y - py)
            reachable = sqrt((estimate.speed + 0.25) ** 2 + 2 * distance)
            speed = min(speed, max(2.0, reachable))
        # The last point continues the final segment's heading.
        j = min(i, len(plan.path) - 2)
        a, b = plan.path[j : j + 2]
        heading = atan2(b[1] - a[1], b[0] - a[0])
        if frame_id == "base_footprint":
            dx, dy = x - estimate.x, y - estimate.y
            x, y = dx * c + dy * s, dy * c - dx * s
            heading -= estimate.yaw
        yield x, y, heading, speed


def _publish_plan(path_pub, behaviour_pub, plan, estimate, ns, frame_id, ramp, profile=None):
    from behaviour_msgs.msg import ExecuteBehaviour
    from wato_trajectory_msgs.msg import Trajectory, TrajectoryPoint

    path = Trajectory()
    path.header.frame_id = frame_id
    path.header.stamp.sec, path.header.stamp.nanosec = divmod(ns, 10**9)
    for index, (x, y, heading, speed) in enumerate(
        trajectory_points(plan, estimate, frame_id, ramp=ramp)
    ):
        if profile is not None:
            speed = float(profile[index])
        point = TrajectoryPoint()
        point.pose.position.x, point.pose.position.y = x, y
        q = point.pose.orientation
        q.z, q.w = sin(heading / 2), cos(heading / 2)
        point.max_speed = speed
        path.points.append(point)
    # Stop via the controller's explicit standby path. MPC constrains even its
    # initial state to the speed limit, so a zero limit mid-motion is infeasible.
    behaviour = ExecuteBehaviour()
    behaviour.behaviour = "standby" if plan.target_speed <= 0 else "lane_following"
    if behaviour.behaviour == "standby":
        behaviour_pub.publish(behaviour)
    path_pub.publish(path)
    if behaviour.behaviour != "standby":
        behaviour_pub.publish(behaviour)


def _transition(node, name, transition_id):
    import rclpy
    from lifecycle_msgs.srv import ChangeState

    service = node.create_client(ChangeState, f"/{name}/change_state")
    try:
        if not service.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"No lifecycle service for {name}")
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = service.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        if not future.done() or not future.result().success:
            raise RuntimeError(f"{name} rejected or timed out on transition {transition_id}")
    finally:
        node.destroy_client(service)


@contextmanager
def _executable(package, name, args):
    from ament_index_python.packages import get_package_prefix

    executable = Path(get_package_prefix(package)) / "lib" / package / name
    proc = subprocess.Popen(
        [str(executable), "--ros-args", "--log-level", "warn", "-p", "use_sim_time:=true", *args],
        stdout=sys.stderr,
    )
    try:
        yield
    finally:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


@contextmanager
def _lifecycle(node, package, name, params):
    from lifecycle_msgs.msg import Transition

    args = [arg for param in params for arg in ("-p", param)]
    with _executable(package, name, args):
        _transition(node, name, Transition.TRANSITION_CONFIGURE)
        _transition(node, name, Transition.TRANSITION_ACTIVATE)
        yield name
        _transition(node, name, Transition.TRANSITION_DEACTIVATE)
        _transition(node, name, Transition.TRANSITION_CLEANUP)


def _controller(node, controller):
    params = (
        f"odom_topic:={ODOM}",
        f"ackermann_topic:={COMMAND_TOPIC}",
        "idle_topic:=/action/is_idle",
        "invert_steering:=false",
        "standby_speed:=0.0",
    )
    return _lifecycle(node, *CONTROLLERS[controller], params)


def _publish_estimate(publisher, pose, yaw_rate, ns):
    """Expose a dead-reckoning input, with no simulator pose or actor references."""
    msg = publisher.msg_type()
    msg.header.frame_id = "map"
    msg.child_frame_id = "base_footprint"
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
    position, orientation = msg.pose.pose.position, msg.pose.pose.orientation
    position.x, position.y = pose.x, pose.y
    orientation.z, orientation.w = sin(pose.yaw / 2), cos(pose.yaw / 2)
    msg.twist.twist.linear.x = pose.speed
    msg.twist.twist.angular.z = yaw_rate
    publisher.publish(msg)


@contextmanager
def _localization(node, enabled):
    if not enabled:
        yield None
        return
    from nav_msgs.msg import Odometry

    # Local EKF uses body speed plus IMU heading and angular rate. The global
    # filter sees the integrated estimate in map coordinates. These measurements
    # share an IMU, so this is a wiring test, not independent localization.
    params = (
        f"topics.odom:={ODOM}",
        "odom_sources:=[forward_speed, imu_raw]",
        f"forward_speed.topic:={DEAD_RECKONING}",
        "forward_speed.twist_mask:=[false,false,false,true,false,false]",
        "imu_raw.type:=imu",
        f"imu_raw.topic:={IMU}",
        "map_sources:=[integrated]",
        f"integrated.topic:={DEAD_RECKONING}",
        "integrated.pose_mask:=[true,true,true,true,true,true]",
        "integrated.twist_mask:=[true,true,true,true,true,true]",
    )
    with _lifecycle(node, "eidos_transform", EIDOS, params):
        yield node.create_publisher(Odometry, DEAD_RECKONING, 5)


class PatchworkWorld(LocalWorld):
    """The planning world advances only when Patchwork++ returns a segmented scan."""

    def __init__(self):
        super().__init__()
        self.poses = {}
        self.counts = Counter()

    def observe(self, scan: Scan, capture_pose: Pose):
        # The simulator publishes raw points via LiveRos. Retain just the state
        # needed to place a later ROS result in the local map.
        self.poses[scan.time_ns] = capture_pose
        if len(self.poses) > 30:
            del self.poses[next(iter(self.poses))]

    def ground(self, msg):
        if msg.header.frame_id != "lidar_cc":
            raise ValueError("Unexpected ground cloud frame")
        self.counts["ground_scans"] += 1
        self.counts["ground_points"] += msg.width

    def nonground(self, msg):
        stamp = msg.header.stamp
        ns = stamp.sec * 10**9 + stamp.nanosec
        pose = self.poses.pop(ns, None)
        if pose is None or self.last is not None and ns * 1e-9 <= self.last:
            self.counts["unmatched_scans"] += 1
            return
        # WATO ground_removal_core.cpp writes packed, little-endian XYZ floats.
        if (
            msg.header.frame_id != "lidar_cc"
            or msg.height != 1
            or msg.point_step != 12
            or msg.is_bigendian
            or len(msg.data) != msg.width * 12
            or [(f.name, f.offset, f.datatype) for f in msg.fields]
            != [("x", 0, 7), ("y", 4, 7), ("z", 8, 7)]
        ):
            raise ValueError("Unexpected Patchwork++ PointCloud2 layout")
        points = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 3)
        super().observe(Scan(ns, points), pose)
        self.counts["segmented_scans"] += 1
        self.counts["non_ground_points"] += len(points)
        self.counts["scans_with_tracks"] += int(bool(self.objects))


@contextmanager
def _perception(node, world):
    if not isinstance(world, PatchworkWorld):
        yield
        return
    import rclpy
    from sensor_msgs.msg import PointCloud2

    node.create_subscription(PointCloud2, "/ground_cloud", world.ground, 5)
    node.create_subscription(PointCloud2, "/non_ground_cloud", world.nonground, 5)
    # Unlike the controllers, this executable configures and activates itself.
    args = ["-r", f"input_cloud:={CLOUD}", "-p", "verbose:=false", "-p", "num_min_pts:=4"]
    with _executable("patchworkpp", "patchworkpp_node", args):
        deadline = time.monotonic() + 10
        while not node.count_publishers("/non_ground_cloud"):
            if time.monotonic() > deadline:
                raise RuntimeError("Patchwork++ did not start publishing")
            rclpy.spin_once(node, timeout_sec=0.01)
        yield


def dropout_drive(*, patchwork=False) -> Simulator:
    scenario = Scenario.load("ringroad", duration=6.0)
    # Start from rest with a heading error so the first commands must steer.
    ego = replace(scenario.ego, speed=0.0, yaw=scenario.ego.yaw + 0.10)
    if patchwork:
        # Place a van outside the driving lane to exercise both output classes.
        van = Body("parked", "van", scenario.route.pose(16, -4), 5.2, 2.0, 2.6)
        scenario = replace(scenario, actors=(Actor(van, 0.0, scenario.duration),))
    sim = Simulator(
        replace(scenario, ego=ego, cruise=3.0),
        Options(cameras=("front",), dropout=(3.2, 6.1)),
    )

    if patchwork:
        sim.world = PatchworkWorld()
    return sim


def _scenario_drive(args):
    if args.scenario is None:
        return dropout_drive(patchwork=args.patchwork)
    scene = Scenario.load(args.scenario, seed=args.seed, duration=args.duration)
    views = args.views.split(",")
    if "all" in views:
        views = [*VIEWS, *(v for v in views if v != "all")]
    sim = Simulator(scene, Options(cameras=tuple(dict.fromkeys(views)), fps=args.fps))
    if args.patchwork:
        sim.world = PatchworkWorld()
    return sim


@contextmanager
def _saved_run(args, sim):
    """Use the same manifest, actuator trace, scores and replay protocol as the CLI."""
    if args.out is None:
        yield None
        return
    from .cli import newdir

    out = newdir(args.out)
    details = {"controller": args.controller, "patchwork": args.patchwork, "eidos": args.eidos}
    if args.mpc_ramp:
        details["mpc_ramp"] = True
    write_json(
        out / "manifest.json", {**manifest(sim.scenario, sim.options, "ros"), "wato": details}
    )
    if sim.rig:
        write_json(
            out / "rig.json",
            {v: sim.rig.calibration(v) for v in sim.options.cameras if v != "chase"},
        )
    if args.grids:
        (out / "grids").mkdir()
    score = Score(sim.scenario)
    last_grid = None
    with (out / "trace.jsonl").open("w") as trace:

        def record(frame):
            nonlocal last_grid
            score.add(frame)
            row = trace_row(frame, sim)
            trace.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
            if frame.images:
                CameraRig.save_png(frame.images, out / "images" / f"{frame.tick:06}")
            # With Patchwork++, the planning observation arrives after the raw
            # cloud. Save only the first tick using each processed observation.
            if args.grids and sim.world.last != last_grid:
                last_grid = sim.world.last
                t = frame.time_ns * 1e-9
                np.savez_compressed(
                    out / "grids" / f"{frame.tick:06}.npz",
                    capture_ns=round(last_grid * 1e9),
                    delivery_ns=frame.time_ns,
                    observed=sim.world.occupancy(frame.estimate, t),
                    projected=sim.world.occupancy(frame.estimate, t, future=0.4),
                )

        yield record
    write_json(
        out / "metrics.json", dict(score.result(), policy="ros", forecast_frames=0, wato=details)
    )


def _drive(node, args, name, bridge, sim, ekf_input, record):
    import rclpy
    from behaviour_msgs.msg import ExecuteBehaviour
    from nav_msgs.msg import Odometry, Path
    from sensor_msgs.msg import CompressedImage, Imu, PointCloud2
    from std_msgs.msg import Bool
    from wato_trajectory_msgs.msg import Trajectory

    controller = args.controller
    smoke = args.scenario is None
    received = Counter()

    def count(topic):
        def observe(_):
            received[topic] += 1

        return observe

    filtered_speeds = []

    def odom(msg):
        received[ODOM] += 1
        if msg.header.frame_id == "odom" and msg.child_frame_id == "base_footprint":
            filtered_speeds.append(msg.twist.twist.linear.x)

    node.create_subscription(Odometry, ODOM, odom, 5)
    if ekf_input is not None:
        from tf2_msgs.msg import TFMessage

        def tf(msg):
            for t in msg.transforms:
                received[f"{t.header.frame_id}->{t.child_frame_id}"] += 1

        node.create_subscription(TFMessage, "/tf", tf, 10)
    for topic, kind in (
        (CLOUD, PointCloud2),
        (IMU, Imu),
        (IMAGE, CompressedImage),
    ):
        node.create_subscription(kind, topic, count(topic), 5)

    def idle(msg):
        received["idle" if msg.data else "tracking"] += 1

    node.create_subscription(Bool, "/action/is_idle", idle, 5)
    frame_id = "map" if controller == "mpc" else "base_footprint"
    if controller == "mpc":

        def prediction(msg):
            if len(msg.poses) > 1 and msg.header.frame_id == "map":
                received["predictions"] += 1

        node.create_subscription(Path, "/predicted_path", prediction, 5)
    path_pub = node.create_publisher(Trajectory, "/trajectory", 5)
    behaviour_pub = node.create_publisher(ExecuteBehaviour, "/execute_behaviour", 5)
    deadline = time.monotonic() + 10
    while not (path_pub.get_subscription_count() and behaviour_pub.get_subscription_count()):
        if time.monotonic() > deadline:
            raise RuntimeError("Controller did not subscribe to trajectory and behaviour")
        rclpy.spin_once(node, timeout_sec=0.01)

    peak_speed = peak_steer = peak_yaw_change = 0.0
    drive = stop = timeouts = commands = 0
    latched = False
    brake_requested = brake_received = None
    start = time.monotonic()
    for frame in sim.frames(lambda _: bridge.command()):
        if ekf_input is not None:
            _publish_estimate(ekf_input, frame.estimate, frame.imu.yaw_rate, frame.time_ns)
        bridge.write(frame)
        if frame.tick % 2 == 0:
            _publish_plan(
                path_pub,
                behaviour_pub,
                frame.plan,
                frame.estimate,
                frame.time_ns,
                frame_id,
                args.mpc_ramp,
            )
        t = frame.tick / TICK_HZ
        if (
            brake_requested is None
            and frame.plan.target_speed == 0
            and (
                (smoke and t >= 3.2 and frame.plan.reason == "no_fresh_scan")
                or (not smoke and drive and frame.plan.reason != "initialising")
            )
        ):
            brake_requested = t
        if sim.submitted:
            commands += 1
            if frame.command.speed > 0.05:
                drive += 1
                peak_steer = max(peak_steer, abs(frame.command.steer))
            elif brake_requested is not None and t > brake_requested and frame.command.speed == 0.0:
                stop += 1
                if brake_received is None:
                    brake_received = t
        latched |= not sim.vehicle.expired
        if latched and sim.vehicle.expired:
            timeouts += 1
        peak_speed = max(peak_speed, frame.estimate.speed)
        peak_yaw_change = max(peak_yaw_change, abs(frame.estimate.yaw - sim.scenario.ego.yaw))
        if record:
            record(frame)
        # Both WATO nodes use wall timers even with use_sim_time enabled.
        deadline = start + (frame.tick + 1) / TICK_HZ
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.001)

    publishers = [p.node_name for p in node.get_publishers_info_by_topic(COMMAND_TOPIC)]
    # A scripted drive can start at speed, remain stationary or never brake.
    # Only the repeatable outage test has a prescribed motion response.
    expected = (ODOM, CLOUD, IMU, IMAGE) if "front" in sim.options.cameras else (ODOM, CLOUD, IMU)
    checks = {
        "sole_controller": publishers == [name],
        "observations": all(received[k] >= (5 if smoke else 1) for k in expected),
        "no_command_timeouts": timeouts == 0,
    }
    if smoke:
        checks.update(
            tracking=received["tracking"] >= 5 and drive >= 5,
            steering=peak_steer > 0.01 and peak_yaw_change > 0.005,
            accelerated=peak_speed > 1.0,
            braked_on_dropout=(
                brake_requested is not None
                and brake_requested > 3.2
                and brake_received is not None
                and brake_received - brake_requested < 0.5
                and stop >= 5
                and frame.estimate.speed < 0.15
            ),
        )
    else:
        checks["command_received"] = commands > 0
    if controller == "mpc" and (smoke or drive):
        checks["mpc_predicted_paths"] = received["predictions"] >= (5 if smoke else 1)
    if isinstance(sim.world, PatchworkWorld):
        stats = sim.world.counts
        received.update(stats)
        checks["segmentation"] = (
            stats["ground_scans"] >= (10 if smoke else 1)
            and stats["segmented_scans"] >= (10 if smoke else 1)
            and not stats["unmatched_scans"]
        )
        if smoke:
            checks["segmentation"] &= (
                stats["ground_points"] > 0
                and stats["non_ground_points"] > 0
                and stats["scans_with_tracks"] >= 5
            )
    localization = {}
    if ekf_input is not None:
        owners = {
            topic: [p.node_name for p in node.get_publishers_info_by_topic(topic)]
            for topic in (ODOM, "/tf")
        }
        checks["eidos"] = (
            all(sources == [EIDOS] for sources in owners.values())
            and received["map->odom"] >= (30 if smoke else 1)
            and received["odom->base_footprint"] >= (30 if smoke else 1)
            and len(filtered_speeds) >= (30 if smoke else 1)
            and (not smoke or (max(filtered_speeds) > 1.0 and abs(filtered_speeds[-1]) < 0.2))
        )
        localization = {
            "estimate_publishers": owners,
            "filtered_peak_mps": max(filtered_speeds, default=None),
            "filtered_final_mps": filtered_speeds[-1] if filtered_speeds else None,
        }
    return {
        **localization,
        "passed": all(checks.values()),
        "checks": checks,
        "controller": name,
        "scenario": sim.scenario.name,
        "dropout_test": smoke,
        "mpc_ramp": args.mpc_ramp,
        "commands_received": commands,
        "command_publishers": publishers,
        "received": received,
        "moving_commands": drive,
        "brake_commands": stop,
        "brake_requested_s": brake_requested,
        "brake_received_s": brake_received,
        "peak_speed_mps": peak_speed,
        "peak_abs_steering_rad": peak_steer,
        "peak_heading_change_rad": peak_yaw_change,
        "final_speed_mps": frame.estimate.speed,
        "timeout_ticks": timeouts,
    }


def _arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controller", choices=CONTROLLERS, default="pure-pursuit")
    parser.add_argument("--patchwork", action="store_true", help="Plan from WATO non-ground clouds")
    parser.add_argument("--eidos", action="store_true", help="Feed WATO EKF odometry to control")
    parser.add_argument(
        "--out", type=Path, help="Save a replayable run in a new or empty directory"
    )
    parser.add_argument("--scenario", help="Run a scripted scenario instead of the dropout test")
    parser.add_argument("--duration", type=float)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--views", default="front", help="Camera views, e.g. front,chase")
    parser.add_argument("--fps", type=int, default=5)
    parser.add_argument("--grids", action="store_true", help="Save planning occupancy grids")
    parser.add_argument(
        "--mpc-ramp",
        action="store_true",
        help="Use an acceleration-limited nominal speed profile for MPC",
    )
    args = parser.parse_args(argv)
    if args.mpc_ramp and args.controller != "mpc":
        parser.error("--mpc-ramp requires --controller mpc")
    if (args.scenario or args.grids) and args.out is None:
        parser.error("--scenario and --grids require --out")
    if args.scenario is None and (
        args.duration is not None or args.seed is not None or args.views != "front" or args.fps != 5
    ):
        parser.error("Specify --scenario to customize the drive")
    return args


def main():
    args = _arguments()
    _require_isolation()
    import rclpy

    rclpy.init(args=[])
    node = rclpy.create_node("watosim_planner")
    try:
        sim = _scenario_drive(args)
        with (
            _saved_run(args, sim) as record,
            closing(LiveRos(timeout_sec=0.001, publish_estimate=not args.eidos)) as bridge,
            _localization(node, args.eidos) as ekf_input,
            _perception(node, sim.world),
            _controller(node, args.controller) as name,
        ):
            result = _drive(node, args, name, bridge, sim, ekf_input, record)
        result["lifecycle"] = ["configure", "activate", "deactivate", "cleanup"]
        if args.out:
            write_json(args.out / "wato.json", result)
        print(json.dumps(result, indent=2, allow_nan=False))
        if not result["passed"]:
            raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
