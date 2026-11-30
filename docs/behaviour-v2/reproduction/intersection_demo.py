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

"""Moving, injected-observation regression through the existing ROS stack and UI.

The vehicle model is a small bicycle integrator, not CARLA. CARLA acceptance is a
separate run; this fixture isolates source freshness, rules and output fencing.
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
from behaviour_msgs.msg import (
    ExecuteBehaviour,
    IntersectionDecision,
    MissionState,
    AuthorizedPath,
)
from lattice_planning_msgs.msg import PathArray
from behaviour_msgs.srv import MissionCommand
from behaviour_ui.operator_ui import OperatorWindow
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid, Odometry
from PyQt5 import QtWidgets
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from vision_msgs.msg import ObjectHypothesisWithPose
from wato_trajectory_msgs.msg import Trajectory
from world_model_msgs.msg import WorldObject, WorldObjectArray, AreaOccupancy

from intersection_map import ORIGIN, controlled_map, manoeuvre_map


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--controller", choices=["pure_pursuit", "mpc"], default="pure_pursuit"
    )
    control = parser.add_mutually_exclusive_group()
    control.add_argument("--stop-sign", action="store_true")
    control.add_argument("--yield-sign", action="store_true")
    control.add_argument("--lane-change", action="store_true")
    control.add_argument("--overtake", action="store_true")
    parser.add_argument("--debug", action="store_true")
    parser.add_argument("--costmap-frame", choices=["map", "base_link"], default="map")
    parser.add_argument("--output", default="/tmp/eve-intersection-demo")
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    map_path = output / "controlled.osm"
    manoeuvre = args.lane_change or args.overtake
    if manoeuvre:
        manoeuvre_map(map_path, args.lane_change)
    else:
        controlled_map(map_path, args.stop_sign, args.yield_sign)
    application = QtWidgets.QApplication([])
    application.setQuitOnLastWindowClosed(False)
    rclpy.init()
    driver = Node("intersection_moving_fixture")
    view_node = Node("intersection_operator_fixture")
    view = OperatorWindow(view_node)
    view.show()
    tf = TransformBroadcaster(driver)
    odom_pub = driver.create_publisher(Odometry, "/intersection_fixture/odom", 10)
    costmap_pub = driver.create_publisher(
        OccupancyGrid, "/intersection_fixture/costmap", 10
    )
    objects_pub = driver.create_publisher(
        WorldObjectArray, "/world_modeling/world_object_seeds", 10
    )
    trajectory_replay = driver.create_publisher(
        Trajectory, "/intersection_fixture/trajectory", 10
    )
    command_replay = driver.create_publisher(
        ExecuteBehaviour, "/behaviour/execute_behaviour", 10
    )
    state = [None]
    areas_snapshot = [None]
    selected_paths, available_paths = [], []
    commands, trajectories, behaviours, processes, records = [], [], [], [], []
    qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    subscriptions = [
        driver.create_subscription(
            AuthorizedPath, "/behaviour/authorized_path", selected_paths.append, 10
        ),
        driver.create_subscription(
            PathArray, "/available_paths", available_paths.append, 10
        ),
        driver.create_subscription(
            AreaOccupancy,
            "/world_modeling/area_occupancy",
            lambda v: areas_snapshot.__setitem__(0, v),
            10,
        ),
        driver.create_subscription(
            MissionState,
            "/behaviour/state",
            lambda value: state.__setitem__(0, value),
            qos,
        ),
        driver.create_subscription(
            AckermannDriveStamped,
            "/intersection_fixture/ackermann",
            commands.append,
            10,
        ),
        driver.create_subscription(
            Trajectory, "/intersection_fixture/trajectory", trajectories.append, 10
        ),
        driver.create_subscription(
            ExecuteBehaviour, "/behaviour/execute_behaviour", behaviours.append, 10
        ),
    ]
    clear_service = driver.create_service(
        Trigger,
        "/world_modeling/clear_walls",
        lambda request, response: cleared(response),
    )
    x, y, yaw, speed = 3.0, 0.0, 0.0, 0.0
    colour = "green"
    actor_mode = "priority" if args.stop_sign or args.yield_sign else "none"
    previous_time = time.monotonic()
    integration = True

    def sample(stamp, identity, kind, px, py, pz=0, state_colour=None, age=0):
        value = WorldObject()
        value.header.frame_id = value.detection.header.frame_id = "map"
        value.header.stamp = value.detection.header.stamp = stamp
        if age:
            old = driver.get_clock().now().nanoseconds - int(age * 1e9)
            value.detection.header.stamp.sec = old // 1_000_000_000
            value.detection.header.stamp.nanosec = old % 1_000_000_000
        value.detection.id = identity
        value.detection.bbox.center.position.x = float(px)
        value.detection.bbox.center.position.y = float(py)
        value.detection.bbox.center.position.z = float(pz)
        value.detection.bbox.center.orientation.w = 1.0
        if kind == "vehicle":
            value.detection.bbox.center.orientation.z = math.sin(math.pi / 4)
            value.detection.bbox.center.orientation.w = math.cos(math.pi / 4)
        label = ObjectHypothesisWithPose()
        label.hypothesis.class_id, label.hypothesis.score = kind, 1.0
        value.detection.results.append(label)
        if state_colour is not None:
            label = ObjectHypothesisWithPose()
            label.hypothesis.class_id, label.hypothesis.score = state_colour, 1.0
            value.detection.results.append(label)
        return value

    def spin():
        nonlocal x, y, yaw, speed, previous_time
        current = time.monotonic()
        dt = min(0.05, current - previous_time)
        previous_time = current
        target = commands[-1].drive.speed if commands else 0
        steering = commands[-1].drive.steering_angle if commands else 0
        if integration:
            speed += max(-3 * dt, min(2 * dt, target - speed))
            yaw += speed * math.tan(steering) / 2.5 * dt
            x += speed * math.cos(yaw) * dt
            y += speed * math.sin(yaw) * dt
        stamp = driver.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id = "map", "base_link"
        odom.header.stamp = stamp
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = (
            math.sin(yaw / 2),
            math.cos(yaw / 2),
        )
        odom.twist.twist.linear.x = speed
        odom_pub.publish(odom)
        transforms = []
        for parent, child, px, py, angle in [
            ("map", "base_link", x, y, yaw),
            ("base_link", "rear_axle", 0, 0, 0),
            ("base_link", "front_axle", 2.5, 0, 0),
            ("map", "wrong_sensor", 1000, 0, 0),
        ]:
            transform = TransformStamped()
            transform.header.frame_id, transform.child_frame_id = parent, child
            transform.header.stamp = stamp
            transform.transform.translation.x, transform.transform.translation.y = (
                float(px),
                float(py),
            )
            transform.transform.rotation.z, transform.transform.rotation.w = (
                math.sin(angle / 2),
                math.cos(angle / 2),
            )
            transforms.append(transform)
        tf.sendTransform(transforms)
        grid = OccupancyGrid()
        grid.header = copy.deepcopy(odom.header)
        grid.header.frame_id = args.costmap_frame
        grid.info.resolution = 0.25
        grid.info.width, grid.info.height = 800 if manoeuvre else 400, 200
        grid.info.origin.position.x = grid.info.origin.position.y = -10.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * (grid.info.width * grid.info.height)
        if args.overtake:
            for gx in range(96, 104):  # x = 14..16 m, stopped vehicle on nominal lane.
                for gy in range(35, 45):
                    grid.data[gy * grid.info.width + gx] = 100
        costmap_pub.publish(grid)
        objects = WorldObjectArray()
        objects.header = odom.header
        if not manoeuvre and colour != "missing":
            head = sample(
                stamp,
                "ego-head",
                "traffic_light",
                40,
                -3,
                4,
                None
                if colour == "unknown"
                else "green"
                if colour == "conflict"
                else colour,
            )
            if colour in ["no_tf", "wrong_tf"]:
                head.detection.header.frame_id = (
                    "absent_sensor" if colour == "no_tf" else "wrong_sensor"
                )
                head.detection.results[1].hypothesis.class_id = "green"
            objects.objects.append(head)
            if colour == "conflict":
                objects.objects.append(
                    sample(stamp, "conflicting-head", "traffic_light", 40, -3, 4, "red")
                )
        if not manoeuvre:
            objects.objects.append(
                sample(stamp, "cross-head", "traffic_light", 43, 3.5, 4, "green")
            )
        elif args.overtake:
            obstacle = sample(stamp, "stopped-car", "vehicle", 15, 0)
            obstacle.detection.bbox.center.orientation.z = 0.0
            obstacle.detection.bbox.center.orientation.w = 1.0
            objects.objects.append(obstacle)
        if actor_mode == "priority":
            objects.objects.append(sample(stamp, "priority-car", "vehicle", 45, -8))
        if actor_mode == "pedestrian":
            objects.objects.append(sample(stamp, "pedestrian", "person", 45, 1))
        objects_pub.publish(objects)
        for _ in range(30):
            rclpy.spin_once(driver, timeout_sec=0)
        application.processEvents()
        for process, _ in processes:
            assert process.poll() is None, f"Process stopped: {process.args}"
        time.sleep(0.02)

    def wait(predicate, label, timeout=35):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            spin()
            if predicate():
                print(
                    json.dumps(
                        {
                            "step": label,
                            "x": x,
                            "front": x + 3.5 * math.cos(yaw),
                            "speed": speed,
                            "reason": state[0].decision.reason if state[0] else None,
                        }
                    ),
                    flush=True,
                )
                return
        details = {
            "last_intents": [
                (v.behaviour, list(v.preferred_lanelet_ids)) for v in behaviours[-5:]
            ],
            "areas": [
                dict(
                    name=a.name,
                    occupied=a.is_occupied,
                    source=a.header.stamp.sec,
                    objects=[
                        (o.detection.id, o.detection.results[0].hypothesis.class_id)
                        for o in a.objects
                    ],
                )
                for a in areas_snapshot[0].areas
            ]
            if areas_snapshot[0]
            else [],
            "step": label,
            "x": x,
            "y": y,
            "speed": speed,
            "last_commands": [v.drive.speed for v in commands[-5:]],
        }
        if state[0]:
            decision = state[0].decision
            details.update(
                phase=state[0].phase,
                reason=decision.reason,
                explanation=decision.explanation,
                planning=decision.planning_reason,
                execution=decision.execution_reason,
                applied=decision.constraint_applied,
            )
        from rosidl_runtime_py.convert import message_to_ordereddict

        for name, messages in [
            ("selected-path", selected_paths),
            ("available-paths", available_paths),
        ]:
            if messages:
                (output / f"failed-{name}.json").write_text(
                    json.dumps(message_to_ordereddict(messages[-1]), indent=2) + "\n"
                )
        if trajectories:
            (output / "failed-trajectory.json").write_text(
                json.dumps(message_to_ordereddict(trajectories[-1]), indent=2) + "\n"
            )
        raise AssertionError(json.dumps(details))

    def start(package, executable, name, *parameters, remaps=()):
        command = [
            "ros2",
            "run",
            package,
            executable,
            "--ros-args",
            "-r",
            f"__node:={name}",
        ]
        for parameter in parameters:
            command.extend(["-p", parameter])
        for remap in remaps:
            command.extend(["-r", remap])
        if args.debug and package == "behaviour":
            command.extend(["--log-level", "world_modeling.behaviour_node:=debug"])
        log = (output / f"{name}.log").open("w")
        process = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )
        processes.append((process, log))

    def transition(name, value):
        client = driver.create_client(ChangeState, f"/{name}/change_state")
        wait(client.service_is_ready, f"Lifecycle {name}")
        request = ChangeState.Request()
        request.transition.id = value
        future = client.call_async(request)
        wait(future.done, f"Transition {name} {value}")
        assert future.result().success

    def reason(value):
        return state[0] and state[0].decision.reason == value

    try:
        area_parameters = []
        if manoeuvre:
            area_parameters = [
                "area_occupancy_frame:=base_link",
                "occupancy_areas:=[left_lane_change_corridor,right_lane_change_corridor,overtake_front]",
            ]
            for name, cx, cy, length, width in [
                ("left_lane_change_corridor", 2.0, 3.5, 14.0, 2.5),
                ("right_lane_change_corridor", 2.0, -3.5, 14.0, 2.5),
                ("overtake_front", 8.0, 0.0, 16.0, 2.5),
            ]:
                for key, value in dict(
                    type="rectangle",
                    center_x=cx,
                    center_y=cy,
                    length=length,
                    width=width,
                ).items():
                    area_parameters.append(f"occupancy_area.{name}.{key}:={value}")
        start(
            "world_model",
            "world_model_node",
            "world_model",
            f"osm_map_path:={map_path}",
            f"origin_lat:={ORIGIN[0]}",
            f"origin_lon:={ORIGIN[1]}",
            f"origin_alt:={ORIGIN[2]}",
            "base_frame:=base_link",
            *area_parameters,
            remaps=[
                "__ns:=/world_modeling",
                "world_objects:=/world_modeling/world_objects_enriched",
            ],
        )
        controller_package = (
            "mpc_controller" if args.controller == "mpc" else "ackermann_pure_pursuit"
        )
        controller_name = (
            "mpc_controller_node" if args.controller == "mpc" else "pure_pursuit_node"
        )
        start(
            controller_package,
            controller_name,
            controller_name,
            "base_frame:=base_link",
            "bt_topic:=/behaviour/execute_behaviour",
            "trajectory_topic:=/intersection_fixture/trajectory",
            "odom_topic:=/intersection_fixture/odom",
            "ackermann_topic:=/intersection_fixture/ackermann",
            "standby_speed:=0.8",
        )
        start(
            "lattice_planning",
            "lattice_planning_node",
            "lattice_planning_node",
            "lanelet_ahead_topic:=/world_modeling/lanelet_ahead",
            "costmap_sub_topic:=/intersection_fixture/costmap",
            "odom_topic:=/intersection_fixture/odom",
            "bt_topic:=/behaviour/execute_behaviour",
        )
        start(
            "trajectory_planner",
            "trajectory_planner_node",
            "trajectory_planner_node",
            "traj_pub_topic:=/intersection_fixture/trajectory",
            "costmap_sub_topic:=/intersection_fixture/costmap",
            *(["stop_distance:=5.0"] if args.overtake else []),
            "lane_context_sub_topic:=/world_modeling/lane_context",
            "odom_sub_topic:=/intersection_fixture/odom",
            "bt_sub_topic:=/behaviour/execute_behaviour",
        )
        for name in [
            "world_modeling/world_model",
            controller_name,
            "lattice_planning_node",
            "trajectory_planner_node",
        ]:
            transition(name, 1)
            transition(name, 3)
        start(
            "behaviour",
            "behaviour_node",
            "behaviour_node",
            "bt.goal_reached_mode:=point",
            "bt.goal_reached_threshold_m:=0.5",
            remaps=[
                "__ns:=/world_modeling",
                "ego/odom:=/intersection_fixture/odom",
                "ego/odom_incremental:=/intersection_fixture/odom",
                "execute_behaviour:=/behaviour/execute_behaviour",
            ],
        )
        wait(
            lambda: state[0]
            and state[0].phase == MissionState.STANDBY
            and view.is_fresh(),
            "Reconciliation hold",
        )
        assert max(abs(value.drive.speed) for value in commands[-10:]) == 0
        view.select_goal(150 if manoeuvre else 75, -3.5 if args.lane_change else 0)
        wait(
            lambda: view.buttons[MissionCommand.Request.SUBMIT_GOAL].isEnabled(),
            "Submit available",
        )
        view.buttons[MissionCommand.Request.SUBMIT_GOAL].click()
        wait(
            lambda: view.state and view.state.phase == MissionState.ROUTE_READY,
            "Preview visible",
        )
        view.buttons[MissionCommand.Request.CONFIRM].click()
        wait(
            lambda: state[0].phase == MissionState.NAVIGATING and speed > 0.1,
            "Authorized moving approach",
        )
        if manoeuvre:
            wait(
                lambda: y < -2.8 and state[0].phase == MissionState.NAVIGATING,
                "Verified lane change or overtake divergence",
                70,
            )
            assert any(
                ("overtake" if args.overtake else "lane change") in command.behaviour
                for command in behaviours
            )
            view.grab().save(str(output / "changed-lane.png"))
            if args.overtake:
                wait(
                    lambda: x > 35
                    and abs(y) < 0.7
                    and state[0].phase == MissionState.NAVIGATING,
                    "Overtake returns to the committed route",
                    70,
                )
            else:
                wait(
                    lambda: x > 35 and abs(y + 3.5) < 0.7,
                    "Lane change continues on its route",
                )
            view.buttons[MissionCommand.Request.STOP].click()
            wait(lambda: state[0].phase == MissionState.STOPPED, "Manoeuvre Stop")
            records.append(
                dict(
                    case="Overtake" if args.overtake else "Lane change",
                    controller=args.controller,
                    x=x,
                    y=y,
                    phase=state[0].phase,
                )
            )
            (output / "results.json").write_text(json.dumps(records, indent=2) + "\n")
            print(json.dumps(records, indent=2), flush=True)
            return
        old_trajectory, old_command = None, None
        if not args.stop_sign and not args.yield_sign:
            wait(
                lambda: x > 12 and trajectories[-1].valid,
                "Capture permissive trajectory",
            )
            old_trajectory, old_command = (
                copy.deepcopy(trajectories[-1]),
                copy.deepcopy(behaviours[-1]),
            )
            assert old_trajectory.constraint_applied and any(
                p.max_speed > 0 for p in old_trajectory.points
            )
            colour = "red"
        wait(
            lambda: x > 25 and speed < 0.03 and state[0].decision.constraint_applied,
            "Applied stop before mapped line",
            60,
        )
        assert 35.0 <= x + 3.5 * math.cos(yaw) <= 38.3, (x, yaw)
        assert state[0].phase == MissionState.NAVIGATING
        assert (
            state[0].decision.stop_line_id == 602
            and state[0].decision.approach_lanelet_id == 102
        )
        view.grab().save(str(output / "held-at-line.png"))
        records.append(
            {
                "case": "Real stack stops at selected future line",
                "controller": args.controller,
                "stop_sign": args.stop_sign,
                "yield_sign": args.yield_sign,
                "ego_x": x,
                "front_x": x + 3.5 * math.cos(yaw),
                "line": 602,
                "generation": state[0].decision.constraint_generation,
            }
        )
        if old_trajectory:
            assert (
                old_trajectory.constraint_generation
                < state[0].decision.constraint_generation
            )
            end = time.monotonic() + 0.7
            while time.monotonic() < end:
                old_trajectory.header.stamp = driver.get_clock().now().to_msg()
                old_command.header.stamp = old_trajectory.header.stamp
                trajectory_replay.publish(old_trajectory)
                command_replay.publish(old_command)
                spin()
                assert abs(commands[-1].drive.speed) < 1e-6
            records.append(
                {
                    "case": "Freshly stamped permissive trajectory cannot override newer stop constraint",
                    "old_generation": old_trajectory.constraint_generation,
                    "current_generation": state[0].decision.constraint_generation,
                }
            )
            for mode, expected in [
                ("unknown", IntersectionDecision.SIGNAL_COLOUR_MISSING),
                ("conflict", IntersectionDecision.SIGNAL_CONFLICT),
                ("no_tf", IntersectionDecision.SIGNAL_ASSOCIATION_INVALID),
                ("wrong_tf", IntersectionDecision.SIGNAL_ASSOCIATION_INVALID),
            ]:
                colour = mode
                wait(lambda: reason(expected), f"Injected {mode} holds")
                assert abs(commands[-1].drive.speed) < 1e-6
                records.append(
                    {
                        "case": f"Injected {mode}",
                        "reason": expected,
                        "line": state[0].decision.stop_line_id,
                    }
                )
            colour = "red"
            wait(
                lambda: reason(IntersectionDecision.SIGNAL_RED),
                "Fresh ego red restored",
            )
            colour = "missing"
            wait(
                lambda: reason(IntersectionDecision.SIGNAL_STALE),
                "Dropped ego observation becomes stale",
            )
            assert abs(commands[-1].drive.speed) < 1e-6
            wait(
                lambda: view.state.decision.reason == IntersectionDecision.SIGNAL_STALE,
                "Stale reason reaches operator",
            )
            view.grab().save(str(output / "stale-signal.png"))
            records.append(
                {
                    "case": "Dropped governing signal remains constrained with fresh outer feed",
                    "reason": state[0].decision.reason,
                }
            )
        else:
            wait(
                lambda: reason(IntersectionDecision.RIGHT_OF_WAY),
                "Fresh right of way waits for priority traffic",
            )
            if args.stop_sign:
                assert state[0].decision.stop_dwell_s >= 1.0
            else:
                assert state[0].decision.stop_dwell_s == 0.0
            records.append(
                {
                    "case": "Priority car blocks after mandatory stop dwell or at a yield",
                    "blockers": list(state[0].decision.blocker_ids),
                }
            )
        colour, actor_mode = "green", "pedestrian"
        wait(
            lambda: reason(IntersectionDecision.PEDESTRIAN),
            "Pedestrian blocks permissive movement",
        )
        assert abs(commands[-1].drive.speed) < 1e-6
        actor_mode = "none"
        wait(lambda: speed > 0.2, "Fresh permission and clear crossing release")
        wait(lambda: reason(IntersectionDecision.ENTERED), "Geometric entry verified")
        colour = "missing"
        wait(
            lambda: x > 59 and reason(IntersectionDecision.NO_CONTROL),
            "Verified exit clears context",
            40,
        )
        assert state[0].decision.stop_line_id == 0 and not state[0].hold
        records.append(
            {
                "case": "Signal loss after verified entry does not add a target behind; exit clears context",
                "ego_x": x,
            }
        )
        wait(
            lambda: view.buttons[MissionCommand.Request.STOP].isEnabled(),
            "Stop available",
        )
        view.buttons[MissionCommand.Request.STOP].click()
        wait(
            lambda: state[0].phase == MissionState.STOPPED,
            "Operator Stop completes with fresh physical standstill",
        )
        records.append({"case": "Operator Stop", "ego_x": x, "speed": speed})
        (output / "results.json").write_text(json.dumps(records, indent=2) + "\n")
        print(json.dumps(records, indent=2), flush=True)
    finally:
        view.timer.stop()
        view.close()
        for process, log in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            log.close()
        driver.destroy_service(clear_service)
        for subscription in subscriptions:
            driver.destroy_subscription(subscription)
        view_node.destroy_node()
        driver.destroy_node()
        rclpy.shutdown()


def cleared(response):
    response.success = True
    return response


if __name__ == "__main__":
    main()
