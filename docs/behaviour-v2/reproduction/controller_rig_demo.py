#!/usr/bin/env python3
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

"""Exercise the existing diagnostic launch with a bicycle model and offset odom.

No actuator or CARLA bridge is attached. The nonidentity map/odom transform also
checks that both real trajectory consumers honor the trajectory source frame.
"""

import argparse
import copy
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from behaviour_msgs.msg import ExecuteBehaviour, ExecutionAuthority, ExecutionFeedback
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from wato_trajectory_msgs.msg import Trajectory


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--controller", choices=["pure_pursuit", "mpc"], default="pure_pursuit"
    )
    parser.add_argument("--output", default="/tmp/eve-controller-rig")
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node("controller_rig_fixture")
    odometry = node.create_publisher(Odometry, "/rig_fixture/odom", 10)
    replay_trajectory = node.create_publisher(Trajectory, "/rig_fixture/trajectory", 10)
    replay_command = node.create_publisher(
        ExecuteBehaviour, "/rig_fixture/behaviour", 10
    )
    static = StaticTransformBroadcaster(node)
    dynamic = TransformBroadcaster(node)
    authority = [None]
    feedback = [None]
    commands = []
    trajectories = []
    behaviours = []
    qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    prefix = "/action/fake_planner/fake_planner_node"
    subscriptions = [
        node.create_subscription(
            ExecutionAuthority,
            prefix + "/execution_authority",
            lambda v: authority.__setitem__(0, v),
            qos,
        ),
        node.create_subscription(
            ExecutionFeedback,
            prefix + "/execution_feedback",
            lambda v: feedback.__setitem__(0, v),
            10,
        ),
        node.create_subscription(
            AckermannDriveStamped, "/rig_fixture/ackermann", commands.append, 10
        ),
        node.create_subscription(
            Trajectory, "/rig_fixture/trajectory", trajectories.append, 10
        ),
        node.create_subscription(
            ExecuteBehaviour, "/rig_fixture/behaviour", behaviours.append, 10
        ),
    ]
    transforms = []
    for parent, child, x, y, yaw in [
        ("map", "odom", 100, -50, 0.35),
        ("base_footprint", "rear_axle", 0, 0, 0),
        ("base_footprint", "front_axle", 2.5, 0, 0),
    ]:
        transform = TransformStamped()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.transform.translation.x = float(x)
        transform.transform.translation.y = float(y)
        transform.transform.rotation.z = math.sin(yaw / 2)
        transform.transform.rotation.w = math.cos(yaw / 2)
        transforms.append(transform)
    static.sendTransform(transforms)
    log = (output / "launch.log").open("w")
    process = subprocess.Popen(
        [
            "ros2",
            "launch",
            "fake_planner",
            "fake_planner.launch.yaml",
            f"controller:={args.controller}",
            "use_sim_time:=false",
            "odom_topic:=/rig_fixture/odom",
            "trajectory_topic:=/rig_fixture/trajectory",
            "behaviour_topic:=/rig_fixture/behaviour",
            "ackermann_topic:=/rig_fixture/ackermann",
            "frame_id:=odom",
            "standby_speed:=0.8",
            "pure_pursuit_config:=/repo/src/action/action_bringup/config/action_sim.yaml",
            "mpc_config:=/repo/src/action/action_bringup/config/action_sim.yaml",
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    x = y = yaw = speed = 0.0
    last = time.monotonic()
    pose_enabled = True
    records = []

    def spin():
        nonlocal x, y, yaw, speed, last
        current = time.monotonic()
        dt = min(0.05, current - last)
        last = current
        target = commands[-1].drive.speed if commands else 0
        steering = commands[-1].drive.steering_angle if commands else 0
        speed += max(-3 * dt, min(2 * dt, target - speed))
        yaw += speed * math.tan(steering) / 2.5 * dt
        x += speed * math.cos(yaw) * dt
        y += speed * math.sin(yaw) * dt
        message = Odometry()
        message.header.frame_id = "odom"
        message.child_frame_id = "base_footprint"
        message.header.stamp = node.get_clock().now().to_msg()
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.orientation.z = math.sin(yaw / 2)
        message.pose.pose.orientation.w = math.cos(yaw / 2)
        message.twist.twist.linear.x = speed
        if pose_enabled:
            odometry.publish(message)
        transform = TransformStamped()
        transform.header = message.header
        transform.child_frame_id = "base_footprint"
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation = message.pose.pose.orientation
        dynamic.sendTransform(transform)
        for _ in range(30):
            rclpy.spin_once(node, timeout_sec=0)
        assert process.poll() is None, f"Diagnostic launch exited: {process.returncode}"
        time.sleep(0.02)

    def wait(predicate, label, timeout=30):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            spin()
            if predicate():
                print(
                    json.dumps(
                        dict(
                            step=label,
                            x=x,
                            y=y,
                            speed=speed,
                            epoch=authority[0].epoch if authority[0] else None,
                            execution=feedback[0].reason if feedback[0] else None,
                        )
                    ),
                    flush=True,
                )
                return
        raise AssertionError(
            json.dumps(
                dict(
                    step=label,
                    x=x,
                    y=y,
                    speed=speed,
                    authority_hold=authority[0].hold if authority[0] else None,
                    execution=feedback[0].reason if feedback[0] else None,
                )
            )
        )

    def call(name):
        client = node.create_client(Trigger, prefix + "/" + name)
        wait(client.service_is_ready, "Service " + name)
        future = client.call_async(Trigger.Request())
        wait(future.done, "Request " + name)
        assert future.result().success, future.result().message

    try:
        wait(
            lambda: authority[0]
            and feedback[0]
            and authority[0].hold
            and feedback[0].ready
            and feedback[0].held,
            "Private initial hold handshake",
        )
        assert all(abs(c.drive.speed) < 1e-6 for c in commands)
        call("start_trajectory")
        wait(
            lambda: x > 15 and speed > 0.2 and trajectories[-1].valid,
            "Tagged slalom in nonidentity odom frame",
            50,
        )
        assert abs(y) < 2.5, (x, y)
        old_trajectory, old_command = (
            copy.deepcopy(trajectories[-1]),
            copy.deepcopy(behaviours[-1]),
        )
        assert (
            old_trajectory.header.frame_id == "odom"
            and old_trajectory.session.startswith("controller-rig-")
        )
        assert (
            old_trajectory.constraint_applied
            and old_trajectory.epoch == authority[0].epoch
        )
        records.append(
            dict(
                case="Existing launch and controller track offset-frame slalom",
                controller=args.controller,
                x=x,
                y=y,
            )
        )
        call("stop_trajectory")
        wait(
            lambda: speed < 0.03 and authority[0].hold and feedback[0].held,
            "Stop changes epoch and reaches standstill",
        )
        assert authority[0].epoch > old_trajectory.epoch
        deadline = time.monotonic() + 0.7
        while time.monotonic() < deadline:
            old_trajectory.header.stamp = node.get_clock().now().to_msg()
            old_command.header.stamp = old_trajectory.header.stamp
            replay_trajectory.publish(old_trajectory)
            replay_command.publish(old_command)
            spin()
            assert abs(commands[-1].drive.speed) < 1e-6
        records.append(
            dict(
                case="Freshly stamped old rig work cannot resume after Stop",
                epoch=authority[0].epoch,
            )
        )
        call("reset")
        call("start_trajectory")
        start = x
        wait(
            lambda: x > start + 2 and speed > 0.2,
            "Explicit reset/start releases new work",
        )
        active_epoch = authority[0].epoch
        pose_enabled = False
        wait(
            lambda: authority[0].epoch > active_epoch
            and authority[0].hold
            and speed < 0.03,
            "Dropped odometry invalidates released work",
        )
        pose_enabled = True
        resumed = node.get_clock().now().nanoseconds
        wait(
            lambda: feedback[0].held
            and feedback[0].epoch == authority[0].epoch
            and feedback[0].header.stamp.sec * 1000000000
            + feedback[0].header.stamp.nanosec
            > resumed + 600000000,
            "Fresh hold recovers without automatic release",
        )
        assert authority[0].hold
        call("start_trajectory")
        start = x
        wait(
            lambda: x > start + 1 and speed > 0.2,
            "New explicit start required after feed recovery",
        )
        call("stop_trajectory")
        wait(lambda: speed < 0.03, "Final hold")
        records.append(
            dict(
                case="Fresh-source watchdog and explicit rearm",
                epoch=authority[0].epoch,
            )
        )
        (output / "results.json").write_text(json.dumps(records, indent=2) + "\n")
        print(json.dumps(records, indent=2), flush=True)
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        log.close()
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
