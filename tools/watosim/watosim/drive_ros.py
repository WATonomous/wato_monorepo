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
"""ROS 2 and MCAP adapters for the local, metric tile. No observer imagery on sensor topics."""

from __future__ import annotations

import math
import time
from collections import Counter
from contextlib import ExitStack, closing, contextmanager

import numpy as np

from .dynamics import stamp
from .ros import COMMAND_TOPIC, LiveRos, RosBag, _header, _observations, _rotation, _tf
from .types import Command
from .wato_bridge import PatchworkWorld, _controller, _perception, _publish_plan, _require_isolation


def intrinsics(w, h):
    return np.array(
        [
            [766.2778 * w / 960, 0.0, 483.9614 * w / 960],
            [0.0, 770.4855 * h / 768, 401.9297 * h / 768],
            [0.0, 0.0, 1.0],
        ]
    )


def messages(sim, frame, first, *, localization=False):
    ns = frame.time_ns
    for topic, name, msg in _observations(frame, first, not localization):
        if topic == "/tf_static":
            links = msg["transforms"]
            for edge in links:
                child = edge["child_frame_id"]
                if child == "lidar_cc":
                    edge["transform"]["translation"]["z"] = 2.11
                if child == "camera_pano_nn":
                    edge.update(
                        _tf(
                            ns,
                            "base_link",
                            child,
                            (0.241, 0.0, 1.977),
                            _rotation(-math.pi / 2, -math.pi / 2),
                        )
                    )
            links.append(_tf(ns, "base_link", "gnss", (-0.56, 0.0, 1.76)))
        if topic == "/tf":
            msg["transforms"][0]["transform"]["translation"]["z"] = sim.z
        if name == "sensor_msgs/CameraInfo":
            k = intrinsics(msg["width"], msg["height"])
            msg["k"] = k.ravel().tolist()
            msg["p"] = np.column_stack([k, np.zeros(3)]).ravel().tolist()
        if name == "nav_msgs/Odometry":
            msg["pose"]["pose"]["position"]["z"] = sim.z
        if name == "sensor_msgs/Imu":
            # The simulated INS measures level yaw and body accelerations. Feeding
            # a filtered heading back to the same filter would create a feedback loop.
            msg["orientation"] = _rotation(frame.ego.yaw)
            msg["linear_acceleration"]["y"] = frame.imu.yaw_rate * frame.ego.speed
        yield topic, name, msg
        if name == "nav_msgs/Odometry" and frame.tick % 3 == 0:
            # Ideal differential wheel encoder rates in the vehicle reference frame.
            yield "/wheel/odometry", name, dict(msg, header=_header(ns, "odom"))
    if frame.tick % 6 == 0:
        fix = sim.state()["fix"]
        yield (
            "/novatel/oem7/fix",
            "sensor_msgs/NavSatFix",
            {
                "header": _header(ns, "gnss"),
                "status": {"status": 0, "service": 1},
                "latitude": fix[0],
                "longitude": fix[1],
                "altitude": fix[2],
                "position_covariance": [0.0] * 9,
                "position_covariance_type": 0,
            },
        )


class TileBag:
    def __init__(self, path):
        self.bag = RosBag(str(path))
        self.first = True

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.bag.close()

    def write(self, sim, images):
        frame = sim.frame(images)
        for row in messages(sim, frame, self.first):
            self.bag._append(frame, *row)
        self.first = False
        self.bag._append(
            frame,
            COMMAND_TOPIC,
            "ackermann_msgs/AckermannDriveStamped",
            {
                "header": _header(frame.time_ns, "base_footprint"),
                "drive": {"speed": frame.command.speed, "steering_angle": frame.command.steer},
            },
        )


class Segmentation(PatchworkWorld):
    def __init__(self):
        super().__init__()
        self.output = None

    def nonground(self, msg):
        stamp_msg = msg.header.stamp
        ns = stamp_msg.sec * 10**9 + stamp_msg.nanosec
        pose = self.poses.get(ns)
        previous = self.last
        super().nonground(msg)
        # A matched capture can still be stale if a newer result arrived first.
        if pose is not None and self.last != previous:
            xyz = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 3).copy()
            xyz[:, 2] += 2.11
            self.output = ns, pose, xyz


class Bridge:
    def __init__(self, node, sensors, controller, segmenter):
        import rclpy
        from behaviour_msgs.msg import ExecuteBehaviour
        from wato_trajectory_msgs.msg import Trajectory

        self.node = node
        self.sensors = sensors
        self.controller = controller
        self.segmenter = segmenter
        self.path = node.create_publisher(Trajectory, "/trajectory", 5)
        self.behaviour = node.create_publisher(ExecuteBehaviour, "/execute_behaviour", 5)
        deadline = time.monotonic() + 10.0
        while not (self.path.get_subscription_count() and self.behaviour.get_subscription_count()):
            if time.monotonic() > deadline:
                raise RuntimeError("Controller subscriptions missing")
            rclpy.spin_once(node, timeout_sec=0.01)
        self.expiry_starts = []
        self.last = -999
        self.pending = Command(0.0, 0.0)
        self.count = Counter()

    feedback = None
    eve = None

    def command(self, sim):
        if self.eve:
            sim.measured_signals = True
        if self.feedback:
            self.feedback.before(sim)
        if self.segmenter is not None:
            prev = self.segmenter.output
            if prev and stamp(sim.tick) - prev[0] < 350_000_000:
                _, pose, xyz = prev
                from .types import Scan

                heights = sim.lidar.above_ground(pose, Scan(prev[0], xyz))
                sim.stop_reason = getattr(self, "latched_reason", "")
                sim.stop = bool(sim.stop_reason)
                sim.update_plan(segmented=(pose, xyz, heights, prev[0]))
                self.latched_reason = sim.stop_reason
                self.count["segmented_plans"] += 1
            else:
                from dataclasses import replace

                sim.plan = replace(sim.plan, target_speed=0.0, reason="waiting for segmentation")
        allowed = not self.eve or self.eve.gate(sim)
        ready = not self.feedback or self.feedback.update(sim, self.segmenter.output)
        if not ready:
            from dataclasses import replace

            sim.plan = replace(sim.plan, target_speed=0.0, reason="waiting for segmentation")
        cmd = self.sensors.command()
        if cmd is not None:
            self.last = sim.tick
            self.pending = cmd
            self.count["moving_commands" if cmd.speed > 0.05 else "stop_commands"] += 1
        if sim.tick - self.last > 15:
            if self.last >= 0:
                self.count["expired_ticks"] += 1
                if sim.tick - self.last == 16:
                    self.expiry_starts.append(sim.tick)
            self.pending = Command(0.0, 0.0)
        if not ready or not allowed:
            self.pending = Command(0.0, 0.0)
        sim.control(external=self.pending)

    def publish(self, sim, images):
        import rclpy

        t = time.monotonic()
        frame = sim.frame(images)
        if self.segmenter and frame.scan is not None:
            self.segmenter.observe(frame.scan, frame.estimate)
        for topic, name, values in messages(
            sim, frame, sim.tick == 0, localization=bool(self.feedback)
        ):
            self.sensors.publish_messages([(topic, name, values)])
            self.count[topic] += 1
        if self.eve:
            self.eve.observe(sim, images, self.segmenter.output)
        if sim.tick % 2 == 0:
            _publish_plan(
                self.path,
                self.behaviour,
                sim.plan,
                sim.estimate,
                frame.time_ns,
                "map" if self.controller == "mpc" else "base_footprint",
                self.controller == "mpc",
                profile=self.feedback.profile if self.feedback else None,
            )
        while time.monotonic() < t + 0.013:
            rclpy.spin_once(self.node, timeout_sec=0.001)

    def report(self):
        return {
            "controller": self.controller,
            **({"eve": self.eve.report()} if self.eve else {}),
            "stack": self.feedback.report() if self.feedback else None,
            "observations": dict(self.count),
            "expiry_start_ticks": self.expiry_starts,
            "segmentation": dict(self.segmenter.counts) if self.segmenter else {},
            "command_publishers": [
                p.node_name for p in self.node.get_publishers_info_by_topic(COMMAND_TOPIC)
            ],
        }


@contextmanager
def isolated_bridge(controller, patchwork=False, *, stack_mode=False, eve=False):
    _require_isolation()
    import rclpy

    rclpy.init(args=[])
    node = rclpy.create_node("watosim_tile_planner")
    try:
        with ExitStack() as stack:
            sensors = stack.enter_context(closing(LiveRos(timeout_sec=0.001)))
            world = Segmentation() if patchwork else None
            stack.enter_context(_perception(node, world))
            if stack_mode:
                from .wato_bridge import _localization
                from .wato_pipeline import Feedback

                if not patchwork or controller != "mpc":
                    raise ValueError("The integrated stack needs Patchwork++ and MPC")
                feedback = Feedback(node, stack.enter_context(_localization(node, True)))
            stack.enter_context(_controller(node, controller))
            bridge = Bridge(node, sensors, controller, world)
            if stack_mode:
                bridge.feedback = feedback
            if eve:
                from .eve_graph import Eve
                from .wato_bridge import _executable, _lifecycle

                if not stack_mode:
                    raise ValueError("EVE requires the unified stack")
                bridge.eve = feedback.eve = Eve(node)
                stack.enter_context(
                    _lifecycle(
                        node, "tracking", "tracking", ["frame_rate:=10", "output_frame:=map"]
                    )
                )
                stack.enter_context(
                    _executable(
                        "behaviour",
                        "behaviour_node",
                        [
                            "-p",
                            "base_frame:=base_footprint",
                            "-p",
                            "bt.goal_reached_mode:=point",
                            "-p",
                            "service_timeout_ms:=3000",
                            "-p",
                            "wait_for_service_timeout_ms:=3000",
                            "-r",
                            "execute_behaviour:=/eve/decision",
                            "-r",
                            "speed_behaviour:=/eve/speed",
                            "-r",
                            "clear_walls:=/world_modeling/clear_walls",
                        ],
                    )
                )
                deadline = time.monotonic() + 25
                while not bridge.eve.pub["goal_point"].get_subscription_count():
                    if time.monotonic() > deadline:
                        raise RuntimeError("EVE behaviour node unavailable")
                    rclpy.spin_once(node, timeout_sec=0.02)
            yield bridge
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
