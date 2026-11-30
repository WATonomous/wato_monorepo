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

"""Stationary ROS/Qt acceptance replay using the real world model, BT and controller.

Run in the Jazzy check container with QT_QPA_PLATFORM=offscreen. This is a
stationary fixture; it does not substitute for the requested CARLA driving run.
"""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from PyQt5 import QtWidgets
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from ackermann_msgs.msg import AckermannDriveStamped
from wato_trajectory_msgs.msg import Trajectory, ControllerStatus
from lifecycle_msgs.srv import ChangeState, GetState
from std_srvs.srv import Trigger
from costmap_msgs.srv import SpawnWall, DespawnWall
from lanelet_msgs.msg import RouteAhead
from lanelet_msgs.srv import PrepareRoute, CommitRoute
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from tf2_ros import TransformBroadcaster

from behaviour_msgs.msg import (
    MissionState,
    ExecuteBehaviour,
    AuthorizedPath,
    ExecutionAuthority,
    MissionEvent,
)
from behaviour_msgs.srv import MissionCommand
from behaviour_ui.operator_ui import OperatorWindow


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", default="/tmp/eve-operator-demo")
    parser.add_argument("--check-delayed-cleanup", action="store_true")
    parser.add_argument("--check-route-delays", action="store_true")
    parser.add_argument("--check-restarts", action="store_true")
    parser.add_argument(
        "--controller", choices=("pure_pursuit", "mpc"), default="pure_pursuit"
    )
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    root = Path(__file__).resolve().parents[3]
    application = QtWidgets.QApplication([])
    application.setQuitOnLastWindowClosed(False)
    rclpy.init()
    driver = Node("stationary_operator_fixture")
    odom_pub = driver.create_publisher(Odometry, "/eve_fixture/odom", 10)
    costmap_pub = driver.create_publisher(OccupancyGrid, "/eve_fixture/costmap", 10)
    trajectory_pub = driver.create_publisher(Trajectory, "/eve_fixture/trajectory", 10)
    replay_command_pub = driver.create_publisher(
        ExecuteBehaviour, "/behaviour/execute_behaviour", 10
    )
    route_loss_pub = driver.create_publisher(
        RouteAhead, "/world_modeling/route_ahead", 10
    )
    inject_route_loss = [False]

    def relay_route(message):
        if inject_route_loss[0]:
            message.has_active_route = False
        route_loss_pub.publish(message)

    route_relay_sub = driver.create_subscription(
        RouteAhead, "/eve_fixture/raw_route_ahead", relay_route, 10
    )
    proxy_group = ReentrantCallbackGroup()
    held_replies = {"prepare": [], "commit": []}
    hold_reply = {"prepare": False, "commit": False}
    proxy_services = []
    if args.check_route_delays:
        for kind, service_type in [("prepare", PrepareRoute), ("commit", CommitRoute)]:
            backend = driver.create_client(
                service_type, f"/eve_fixture/{kind}_route", callback_group=proxy_group
            )

            def proxy(kind, backend):
                async def callback(request, response):
                    result = await backend.call_async(request)
                    if hold_reply[kind]:
                        hold_reply[kind] = False
                        gate = Future()
                        held_replies[kind].append((result, gate))
                        await gate
                    return result

                return callback

            proxy_services.append(
                driver.create_service(
                    service_type,
                    f"/world_modeling/{kind}_route",
                    proxy(kind, backend),
                    callback_group=proxy_group,
                )
            )
    transform = TransformBroadcaster(driver)
    state = [None]
    windows = []
    processes = []
    launched = {}
    records = []
    ego_x = [3.0]
    ego_speed = [0.0]
    commands = []
    trajectories = []
    telemetry = {
        "commands": [],
        "paths": [],
        "authority": [],
        "status": [],
        "events": [],
    }
    telemetry_subs = [
        driver.create_subscription(
            MissionEvent,
            "/behaviour/events",
            lambda msg: telemetry["events"].append(msg),
            10,
        ),
        driver.create_subscription(
            ExecuteBehaviour,
            "/behaviour/execute_behaviour",
            lambda msg: telemetry["commands"].append(msg),
            10,
        ),
        driver.create_subscription(
            AuthorizedPath,
            "/behaviour/authorized_path",
            lambda msg: telemetry["paths"].append(msg),
            10,
        ),
        driver.create_subscription(
            ExecutionAuthority,
            "/behaviour/authority",
            lambda msg: telemetry["authority"].append(msg),
            10,
        ),
        driver.create_subscription(
            ControllerStatus,
            "/controller_status",
            lambda msg: telemetry["status"].append(msg),
            10,
        ),
    ]
    command_sub = driver.create_subscription(
        AckermannDriveStamped,
        "/eve_fixture/ackermann",
        lambda msg: commands.append(msg),
        10,
    )
    trajectory_sub = driver.create_subscription(
        Trajectory, "/eve_fixture/trajectory", lambda msg: trajectories.append(msg), 10
    )
    qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    state_sub = driver.create_subscription(
        MissionState, "/behaviour/state", lambda msg: state.__setitem__(0, msg), qos
    )
    clear_calls = [0]

    def clear(request, response):
        clear_calls[0] += 1
        return set_clear(response)

    clear_service = None
    if not args.check_delayed_cleanup:
        clear_service = driver.create_service(
            Trigger, "/world_modeling/clear_walls", clear
        )
    spawn_service = driver.create_service(
        SpawnWall, "/world_modeling/spawn_wall", set_spawn
    )
    despawn_service = driver.create_service(
        DespawnWall, "/world_modeling/despawn_wall", set_despawn
    )

    def spin():
        stamp = driver.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "map"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = ego_x[0]
        odom.pose.pose.position.y = -1.5
        odom.twist.twist.linear.x = ego_speed[0]
        odom.pose.pose.orientation.w = 1.0
        odom_pub.publish(odom)
        grid = OccupancyGrid()
        grid.header = odom.header
        grid.info.resolution = 0.25
        grid.info.width = grid.info.height = 160
        grid.info.origin.position.x = grid.info.origin.position.y = -10.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * (160 * 160)
        costmap_pub.publish(grid)
        transforms = []
        for parent, child, x, y in (
            ("map", "base_link", ego_x[0], -1.5),
            ("base_link", "rear_axle", 0.0, 0.0),
            ("base_link", "front_axle", 2.5, 0.0),
        ):
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = parent
            tf.child_frame_id = child
            tf.transform.translation.x, tf.transform.translation.y = x, y
            tf.transform.rotation.w = 1.0
            transforms.append(tf)
        transform.sendTransform(transforms)
        # Keep the simulated sensor/route feed independent of UI executor polling.
        for _ in range(25):
            rclpy.spin_once(driver, timeout_sec=0)
        application.processEvents()
        for process, _ in processes:
            if process.poll() is not None:
                raise AssertionError(f"Backend process stopped: {process.args}")
        time.sleep(0.025)

    def wait(predicate, message, timeout=25):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            spin()
            if predicate():
                print(
                    json.dumps(
                        dict(step=message, phase=state[0].phase if state[0] else None)
                    ),
                    flush=True,
                )
                return
        current = (
            None
            if state[0] is None
            else (
                state[0].phase,
                state[0].reason,
                state[0].command_reason,
                state[0].hold,
            )
        )
        info = {key: len(value) for key, value in telemetry.items()}
        info["trajectory_count"] = len(trajectories)
        info["commanded_speeds"] = [value.drive.speed for value in commands[-5:]]
        info["last_behaviours"] = [
            value.behaviour for value in telemetry["commands"][-5:]
        ]
        info["controller_reasons"] = [
            value.reason for value in telemetry["status"][-5:]
        ]
        info["controller_speeds"] = [
            value.commanded_speed for value in telemetry["status"][-5:]
        ]
        if trajectories:
            info["trajectory_xy"] = [
                [value.pose.position.x, value.pose.position.y]
                for value in trajectories[-1].points
            ]
            info["trajectory_speeds"] = [
                value.max_speed for value in trajectories[-1].points
            ]
            info["trajectory_epoch_sequence"] = [
                trajectories[-1].epoch,
                trajectories[-1].sequence,
            ]
        if telemetry["authority"]:
            info["authority_epoch_sequence"] = [
                telemetry["authority"][-1].epoch,
                telemetry["authority"][-1].sequence,
            ]
        print(json.dumps(info), flush=True)
        raise AssertionError(f"{message}; state={current}")

    def start(package, executable, name, *params, remaps=()):
        command = [
            "ros2",
            "run",
            package,
            executable,
            "--ros-args",
            "-r",
            f"__node:={name}",
        ]
        for parameter in params:
            command.extend(["-p", parameter])
        for remap in remaps:
            command.extend(["-r", remap])
        log = (output / f"{name}.log").open("w")
        process = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )
        processes.append((process, log))
        launched[name] = (process, log, command)
        return process

    def restart(name):
        process, log, command = launched[name]
        processes.remove((process, log))
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
        log.close()
        log = (output / f"{name}-restart.log").open("w")
        process = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )
        processes.append((process, log))
        launched[name] = (process, log, command)

    def transition(name, value):
        client = driver.create_client(ChangeState, f"/{name}/change_state")
        probe = driver.create_client(GetState, f"/{name}/get_state")
        wait(
            lambda: client.service_is_ready() and probe.service_is_ready(),
            f"Lifecycle service {name}",
        )
        request = ChangeState.Request()
        request.transition.id = value
        future = client.call_async(request)
        target = {1: 2, 3: 3}[value]
        query = [None, 0.0]

        def completed():
            if future.done():
                assert future.result().success, (
                    f"Lifecycle transition failed: {name} {value}"
                )
                return True
            # Discovery during process restart can lose a service reply after
            # the transition completed. Verify actual lifecycle state instead
            # of repeating a potentially applied transition.
            if query[0] is not None and query[0].done():
                if query[0].result().current_state.id == target:
                    return True
                query[0] = None
            if query[0] is None and time.monotonic() - query[1] > 0.25:
                query[:] = [probe.call_async(GetState.Request()), time.monotonic()]
            return False

        wait(completed, f"Lifecycle transition {name}")
        driver.destroy_client(client)
        driver.destroy_client(probe)

    def window():
        node = Node(f"operator_fixture_{len(windows)}")
        view = OperatorWindow(node)
        view.show()
        windows.append((node, view))
        wait(lambda: view.is_fresh(), "Operator connects to backend snapshot")
        return view

    def click(view, command):
        wait(
            lambda: view.buttons[command].isEnabled(),
            f"Operator command {command} enabled",
            timeout=5,
        )
        view.buttons[command].click()

    def submit(view, x):
        wait(
            lambda: view.is_fresh()
            and view.buttons[MissionCommand.Request.SUBMIT_GOAL].isEnabled(),
            "Operator sees state that accepts a new goal",
        )
        view.select_goal(x, -1.5)
        old = state[0].candidate_id
        click(view, MissionCommand.Request.SUBMIT_GOAL)
        wait(
            lambda: state[0].phase == MissionState.ROUTE_READY
            and state[0].candidate_id != old
            and bool(view.state.candidate_id)
            and view.state.candidate_id == state[0].candidate_id,
            "Candidate displayed",
        )
        assert state[0].candidate_path and state[0].hold
        return state[0].candidate_id

    try:
        start(
            "world_model",
            "world_model_node",
            "world_model",
            f"osm_map_path:={root / 'src/world_modeling/world_model/test/data/map_projection.osm'}",
            "base_frame:=base_link",
            "origin_lat:=45.5017",
            "origin_lon:=-73.5673",
            "origin_alt:=298.0",
            remaps=(
                "__ns:=/world_modeling",
                "route_ahead:=/eve_fixture/raw_route_ahead",
                *(
                    (
                        "prepare_route:=/eve_fixture/prepare_route",
                        "commit_route:=/eve_fixture/commit_route",
                    )
                    if args.check_route_delays
                    else ()
                ),
            ),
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
            "trajectory_topic:=/eve_fixture/trajectory",
            "odom_topic:=/eve_fixture/odom",
            "ackermann_topic:=/eve_fixture/ackermann",
        )
        start(
            "lattice_planning",
            "lattice_planning_node",
            "lattice_planning_node",
            "lanelet_ahead_topic:=/world_modeling/lanelet_ahead",
            "odom_topic:=/eve_fixture/odom",
            "bt_topic:=/behaviour/execute_behaviour",
        )
        start(
            "trajectory_planner",
            "trajectory_planner_node",
            "trajectory_planner_node",
            "traj_pub_topic:=/eve_fixture/trajectory",
            "costmap_sub_topic:=/eve_fixture/costmap",
            "lane_context_sub_topic:=/world_modeling/lane_context",
            "odom_sub_topic:=/eve_fixture/odom",
            "bt_sub_topic:=/behaviour/execute_behaviour",
        )
        transition("world_modeling/world_model", 1)
        transition("world_modeling/world_model", 3)
        transition(controller_name, 1)
        transition(controller_name, 3)
        transition("lattice_planning_node", 1)
        transition("lattice_planning_node", 3)
        transition("trajectory_planner_node", 1)
        transition("trajectory_planner_node", 3)
        start(
            "behaviour",
            "behaviour_node",
            "behaviour_node",
            "bt.goal_reached_mode:=point",
            "bt.goal_reached_threshold_m:=0.5",
            remaps=(
                "__ns:=/world_modeling",
                "ego/odom:=/eve_fixture/odom",
                "ego/odom_incremental:=/eve_fixture/odom",
                "execute_behaviour:=/behaviour/execute_behaviour",
            ),
        )
        if args.check_delayed_cleanup:
            wait(
                lambda: state[0] is not None
                and state[0].phase == MissionState.STOPPED
                and state[0].reason == "CLEANUP_FAILED",
                "Unavailable cleanup service times out held",
            )
            clear_service = driver.create_service(
                Trigger, "/world_modeling/clear_walls", clear
            )
            deadline = time.monotonic() + 0.8
            while time.monotonic() < deadline:
                spin()
            assert clear_calls[0] == 0, "Expired cleanup ran after service appeared"
            view = window()
            wait(
                lambda: view.buttons[MissionCommand.Request.RESET].isEnabled(),
                "Explicit Reset available after cleanup timeout",
            )
            click(view, MissionCommand.Request.RESET)
            wait(
                lambda: state[0].phase == MissionState.STANDBY,
                "Fresh Reset completes cleanup",
            )
            assert clear_calls[0] == 1
            records.append(
                {
                    "case": "Expired cleanup stays cancelled until explicit Reset",
                    "clear_calls": clear_calls[0],
                }
            )
        else:
            wait(
                lambda: state[0] is not None and state[0].phase == MissionState.STANDBY,
                "Restart hold and cleanup complete",
            )
        view = window()
        if args.check_route_delays:
            hold_reply["prepare"] = True
            view.select_goal(6.0, -1.5)
            click(view, MissionCommand.Request.SUBMIT_GOAL)
            wait(
                lambda: bool(held_replies["prepare"]),
                "A computed with its reply withheld",
            )
            late_a = held_replies["prepare"][-1][0].candidate.id
            ready_b = submit(view, 7.0)
            held_replies["prepare"][-1][1].set_result(True)
            until = time.monotonic() + 0.8
            while time.monotonic() < until:
                spin()
            assert (
                state[0].candidate_id == ready_b
                and view.state.candidate_id == ready_b
                and late_a != ready_b
            )
            records.append(
                dict(
                    case="Late real ROS prepare A cannot replace displayed B",
                    A=late_a,
                    B=ready_b,
                )
            )
            click(view, MissionCommand.Request.CANCEL_PREVIEW)
            wait(
                lambda: state[0].phase == MissionState.STANDBY
                and not state[0].candidate_id,
                "Cancel delayed-reply B",
            )
            hold_reply["commit"] = True
            submit(view, 7.0)
            click(view, MissionCommand.Request.CONFIRM)
            wait(
                lambda: bool(held_replies["commit"]),
                "Exact commit applied with acknowledgment withheld",
            )
            wait(
                lambda: state[0].phase == MissionState.STOPPED,
                "Lost acknowledgment establishes held Stop",
                timeout=20,
            )
            assert state[0].hold and state[0].reason == "COMMIT_UNCERTAIN"
            held_replies["commit"][-1][1].set_result(True)
            until = time.monotonic() + 0.8
            while time.monotonic() < until:
                spin()
            assert (
                state[0].phase == MissionState.STOPPED
                and max(abs(v.drive.speed) for v in commands[-10:]) == 0
            )
            records.append(
                dict(
                    case="Real commit acknowledgment loss and late acknowledgment stay held",
                    reason=state[0].reason,
                )
            )
            click(view, MissionCommand.Request.RESET)
            wait(
                lambda: state[0].phase == MissionState.STANDBY,
                "Reset after uncertain commit",
            )
        candidate_a = submit(view, 6.0)
        candidate_b = submit(view, 7.0)
        assert candidate_a != candidate_b
        assert view.state.pending_goal.x == 7.0
        for _ in range(8):
            spin()
        view.grab().save(str(output / "preview-B.png"))
        client = driver.create_client(MissionCommand, "/behaviour/command")
        request = MissionCommand.Request()
        request.command = request.CONFIRM
        request.command_id = "stale-A-confirm"
        request.session, request.epoch = state[0].session, state[0].epoch
        request.observed_state_stamp = state[0].header.stamp
        request.candidate_id = candidate_a
        reply = client.call_async(request)
        wait(reply.done, "Old candidate rejection")
        assert not reply.result().accepted
        records.append(
            {
                "case": "A replaced by B; stale A rejected",
                "A": candidate_a,
                "B": candidate_b,
            }
        )
        click(view, MissionCommand.Request.CANCEL_PREVIEW)
        wait(
            lambda: state[0].phase == MissionState.STANDBY
            and not state[0].candidate_id,
            "Preview cancellation",
        )
        records.append(
            {"case": "Cancel clears B preview", "candidate_id": state[0].candidate_id}
        )
        committed = submit(view, 7.0)
        click(view, MissionCommand.Request.CONFIRM)
        wait(
            lambda: state[0].phase == MissionState.NAVIGATING
            and bool(state[0].committed_path),
            "Confirmed route",
        )
        revision = state[0].route_revision
        wait(
            lambda: trajectories
            and trajectories[-1].route_revision == revision
            and any(msg.drive.speed > 0.05 for msg in commands[-20:]),
            "Authorized motion through the existing stack",
        )
        old_trajectory = trajectories[-1]
        assert old_trajectory.valid and old_trajectory.constraint_applied
        records.append(
            {
                "case": "Exact candidate committed",
                "candidate": committed,
                "revision": revision,
            }
        )
        records.append(
            {
                "case": f"BT to lattice to trajectory to {args.controller}",
                "revision": revision,
                "trajectory_epoch": old_trajectory.epoch,
                "maximum_commanded_speed": max(
                    msg.drive.speed for msg in commands[-20:]
                ),
            }
        )
        inject_route_loss[0] = True
        wait(
            lambda: any(
                event.phase == MissionState.REROUTING for event in telemetry["events"]
            ),
            "Verified route loss starts rerouting",
        )
        inject_route_loss[0] = False
        wait(
            lambda: state[0].phase == MissionState.NAVIGATING
            and state[0].route_revision > revision,
            "Replacement route commits at held handoff",
        )
        previous_revision, revision = revision, state[0].route_revision
        wait(
            lambda: trajectories[-1].route_revision == revision
            and trajectories[-1].valid
            and trajectories[-1].constraint_applied,
            "New revision reaches trajectory consumer",
        )
        old_trajectory = trajectories[-1]
        assert old_trajectory.valid and old_trajectory.constraint_applied
        records.append(
            {
                "case": "Verified route loss reroutes through safe handoff",
                "previous_revision": previous_revision,
                "replacement_revision": revision,
            }
        )
        commands.clear()
        view.close()
        view.timer.stop()
        windows[-1][0].destroy_node()
        windows[-1] = (None, view)
        until = time.monotonic() + 1.0
        while time.monotonic() < until:
            spin()
        assert (
            state[0].phase == MissionState.NAVIGATING
            and state[0].route_revision == revision
            and not state[0].hold
            and any(message.drive.speed > 0.01 for message in commands)
        )
        view = window()
        assert (
            view.state.phase == MissionState.NAVIGATING
            and view.state.route_revision == revision
        )
        wait(
            lambda: not view.state.hold and "Rerouting" in view.history.toPlainText(),
            "Reconnected UI receives current guidance and retained event history",
        )
        for _ in range(8):
            spin()
        view.grab().save(str(output / "reconnected.png"))
        records.append(
            {"case": "UI close and reconnect preserves mission", "revision": revision}
        )
        view.last_received -= 3.0
        view.update_buttons()
        assert not view.buttons[MissionCommand.Request.SUBMIT_GOAL].isEnabled()
        assert view.buttons[MissionCommand.Request.STOP].isEnabled()
        stale = MissionCommand.Request()
        stale.command = stale.SUBMIT_GOAL
        stale.command_id = "stale-operator-submit"
        stale.session, stale.epoch = state[0].session, state[0].epoch
        stale.observed_state_stamp = driver.get_clock().now().to_msg()
        stale.observed_state_stamp.sec -= 5
        stale.goal.header.frame_id = "map"
        stale.goal.point.x = 6.0
        stale.goal.point.y = -1.5
        rejected = client.call_async(stale)
        wait(rejected.done, "Backend rejects stale operator state")
        assert (
            not rejected.result().accepted
            and rejected.result().reason == "STALE_OPERATOR_STATE"
        )
        old_command = telemetry["commands"][-1]
        click(view, MissionCommand.Request.STOP)
        wait(
            lambda: state[0].phase == MissionState.STOPPED,
            "Controlled Stop and physical standstill",
        )
        commands.clear()
        for _ in range(30):
            # Rebasing source time isolates identity checks from simple age rejection.
            old_trajectory.header.stamp = driver.get_clock().now().to_msg()
            old_command.header.stamp = old_trajectory.header.stamp
            trajectory_pub.publish(old_trajectory)
            replay_command_pub.publish(old_command)
            spin()
        assert commands and all(abs(msg.drive.speed) < 1e-6 for msg in commands)
        records.append(
            {
                "case": "Freshly stamped old commands and trajectories cannot move after Stop",
                "old_epoch": old_trajectory.epoch,
                "current_epoch": state[0].epoch,
            }
        )
        wait(
            lambda: view.is_fresh() and view.state.phase == MissionState.STOPPED,
            "Terminal snapshot",
        )
        click(view, MissionCommand.Request.RESET)
        wait(
            lambda: state[0].phase == MissionState.STANDBY,
            "Explicit Reset after cleanup",
        )
        records.append(
            {"case": "Stale UI blocks ordinary commands; Stop and Reset complete"}
        )
        submit(view, 7.0)
        click(view, MissionCommand.Request.CONFIRM)
        click(view, MissionCommand.Request.STOP)
        wait(lambda: state[0].phase == MissionState.STOPPED, "Stop racing Confirm")
        until = time.monotonic() + 1.0
        while time.monotonic() < until:
            spin()
        assert state[0].phase == MissionState.STOPPED and state[0].hold
        records.append(
            {
                "case": "Stop racing Confirm cannot resume motion",
                "epoch": state[0].epoch,
            }
        )
        wait(
            lambda: view.is_fresh() and view.state.phase == MissionState.STOPPED,
            "Stop result reaches UI",
        )
        click(view, MissionCommand.Request.RESET)
        wait(lambda: state[0].phase == MissionState.STANDBY, "Reset race case")
        submit(view, 7.0)
        click(view, MissionCommand.Request.CONFIRM)
        wait(
            lambda: state[0].phase == MissionState.NAVIGATING, "Arrival mission starts"
        )
        arrival_revision = state[0].route_revision
        arrival_started = time.monotonic()
        # Move the injected pose with matching velocity, then provide fresh
        # zero-speed samples at the goal. No actuator is attached to this fixture.
        ego_speed[0] = 2.0
        while ego_x[0] < 7.0:
            ego_x[0] = min(7.0, ego_x[0] + 0.05)
            spin()
        ego_speed[0] = 0.0
        arrival_started = time.monotonic()
        wait(
            lambda: state[0].phase == MissionState.GOAL_REACHED,
            "BT arrival waits for fresh hold and standstill",
        )
        assert time.monotonic() - arrival_started >= 0.95
        assert (
            state[0].hold
            and state[0].route_revision == arrival_revision
            and state[0].has_destination
        )
        wait(
            lambda: view.state.phase == MissionState.GOAL_REACHED,
            "GoalReached reaches operator",
        )
        view.grab().save(str(output / "goal-reached.png"))
        click(view, MissionCommand.Request.RESET)
        wait(
            lambda: state[0].phase == MissionState.STANDBY,
            "Explicit Reset after GoalReached",
        )
        records.append(
            {
                "case": "BT arrival verifies standstill, retains route until explicit Reset",
                "arrival_revision": arrival_revision,
                "reset_revision": state[0].route_revision,
            }
        )
        if args.check_restarts:
            ego_x[0] = 3.0
            for _ in range(15):
                spin()
            submit(view, 7.0)
            click(view, MissionCommand.Request.CONFIRM)
            wait(
                lambda: state[0].phase == MissionState.NAVIGATING
                and any(v.drive.speed > 0 for v in commands[-5:]),
                "Navigate before backend restart",
            )
            old_session = state[0].session
            restart("behaviour_node")
            wait(
                lambda: state[0].session != old_session
                and state[0].phase == MissionState.STANDBY,
                "Restart reconciles new session and hold",
                timeout=30,
            )
            assert max(abs(v.drive.speed) for v in commands[-10:]) == 0
            records.append(
                dict(
                    case="Backend restart reconciles hold before fresh Standby",
                    old_session=old_session,
                    new_session=state[0].session,
                )
            )
            submit(view, 7.0)
            click(view, MissionCommand.Request.CONFIRM)
            wait(
                lambda: state[0].phase == MissionState.NAVIGATING,
                "Navigate before world model restart",
            )
            restart("world_model")
            transition("world_modeling/world_model", 1)
            transition("world_modeling/world_model", 3)
            wait(
                lambda: all(v.drive.speed == 0 for v in commands[-10:]),
                "World model restart holds motion",
            )
            click(view, MissionCommand.Request.STOP)
            wait(
                lambda: state[0].phase == MissionState.STOPPED,
                "Stop after world model restart",
            )
            click(view, MissionCommand.Request.RESET)
            wait(
                lambda: state[0].phase == MissionState.STANDBY,
                "Reset reconciles new world model",
            )
            records.append(
                dict(case="World model restart holds; Stop and explicit Reset recover")
            )
        (output / "results.json").write_text(json.dumps(records, indent=2) + "\n")
        print(json.dumps(records, indent=2), flush=True)
    finally:
        for node, view in windows:
            view.timer.stop()
            view.close()
            if node is not None:
                node.destroy_node()
        for process, log in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            log.close()
        if clear_service is not None:
            driver.destroy_service(clear_service)
        driver.destroy_service(spawn_service)
        driver.destroy_service(despawn_service)
        driver.destroy_subscription(state_sub)
        driver.destroy_subscription(command_sub)
        driver.destroy_subscription(trajectory_sub)
        driver.destroy_subscription(route_relay_sub)
        for subscription in telemetry_subs:
            driver.destroy_subscription(subscription)
        driver.destroy_node()
        rclpy.shutdown()


def set_clear(response):
    response.success = True
    response.message = "Stationary fixture has no virtual walls"
    return response


def set_spawn(request, response):
    response.success = True
    response.wall_id = 1
    return response


def set_despawn(request, response):
    response.success = True
    return response


if __name__ == "__main__":
    main()
