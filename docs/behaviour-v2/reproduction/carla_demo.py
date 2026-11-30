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

"""Drive the production stack and Qt client using the existing CARLA bridges.

The ROI Lanelet2 fixture is derived from live CARLA waypoints, lane widths,
stop waypoints and light boxes. It is deliberately a controlled map conversion,
not a claim about the unavailable field map or a general OpenDRIVE converter.
"""

import argparse
import json
import math
import os
import signal
import subprocess
import threading
import time
from pathlib import Path

import carla
import rclpy
from behaviour_msgs.msg import IntersectionDecision, MissionState
from behaviour_msgs.srv import MissionCommand
from behaviour_ui.operator_ui import OperatorWindow
from carla_control.ackermann_control_node import AckermannControlNode
from carla_localization.localization_node import LocalizationNode
from carla_perception.bbox_publisher_node import BBoxPublisherNode
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from PyQt5 import QtWidgets
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from vision_msgs.msg import Detection3DArray
from world_model_msgs.msg import WorldObject, WorldObjectArray

from intersection_map import MapWriter, ORIGIN


def ros_point(location):
    return (location.x, -location.y, location.z)


def walk(start, begin, end):
    first = start.previous(-begin)[0] if begin < 0 else start
    points = [first]
    for _ in range(end - begin):
        candidates = points[-1].next(1.0)
        assert candidates, "CARLA road ended before the fixture destination"
        points.append(
            min(
                candidates,
                key=lambda p: abs(
                    (p.transform.rotation.yaw - start.transform.rotation.yaw + 180)
                    % 360
                    - 180
                ),
            )
        )
    return points


def edges(points):
    left, right = [], []
    for waypoint in points:
        transform = waypoint.transform
        right_vector = transform.get_right_vector()
        location, half = transform.location, waypoint.lane_width / 2
        left.append(ros_point(location - half * right_vector))
        right.append(ros_point(location + half * right_vector))
    return left, right


def project(point, points):
    best, result, offset = float("inf"), 0.0, 0.0
    for a, b in zip(points, points[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length < 1e-6:
            continue
        t = max(
            0,
            min(
                1, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / (length * length)
            ),
        )
        distance = math.hypot(point[0] - a[0] - t * dx, point[1] - a[1] - t * dy)
        if distance < best:
            best, result = distance, offset + t * length
        offset += length
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--stop-sign", action="store_true")
    parser.add_argument(
        "--controller", choices=["pure_pursuit", "mpc"], default="pure_pursuit"
    )
    parser.add_argument("--output", default="/tmp/eve-carla-driving")
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    client = carla.Client(args.host, args.port)
    client.set_timeout(15)
    assert client.get_client_version() == client.get_server_version() == "0.10.0"
    world = client.get_world()
    assert world.get_map().name.endswith("Town10HD_Opt")
    original_settings = world.get_settings()
    assert not original_settings.synchronous_mode, "Another tick owner is active"
    lights = list(world.get_actors().filter("traffic.traffic_light*"))
    # Select by physical approach, not a restart-dependent actor ID.
    selected = next(
        a
        for a in lights
        if any(
            -30 < p.transform.location.x < -20
            and p.transform.location.y < -50
            and abs(p.transform.rotation.yaw - 180) < 2
            for p in a.get_stop_waypoints()
        )
    )
    stop = selected.get_stop_waypoints()[0]
    route = walk(stop, -38, 70)
    route_points = [ros_point(p.transform.location) for p in route]
    junction_indices = [i for i, p in enumerate(route) if p.is_junction]
    enter, exit_index = min(junction_indices), max(junction_indices) + 1
    assert 38 < enter < exit_index < len(route) - 10
    cross = next(
        a
        for a in selected.get_group_traffic_lights()
        if any(
            abs(
                math.cos(
                    math.radians(p.transform.rotation.yaw - stop.transform.rotation.yaw)
                )
            )
            < 0.2
            for p in a.get_stop_waypoints()
        )
    )
    cross_route = walk(cross.get_stop_waypoints()[0], -10, 35)
    writer = MapWriter()
    stop_edges = edges([stop])
    writer.way([stop_edges[0][0], stop_edges[1][0]], 602, type="stop_line")
    source_heads = []
    selected_ways = []
    for light in lights:
        refers = []
        for index, box in enumerate(light.get_light_boxes()):
            if box.extent.z < 0.15:
                continue
            point = ros_point(box.location)
            way = 100000 + light.id * 10 + index
            writer.way(
                [
                    (point[0], point[1], point[2] - box.extent.z),
                    (point[0], point[1], point[2] + box.extent.z),
                ],
                way,
                type="traffic_light",
            )
            refers.append(way)
            source_heads.append(dict(actor=light.id, box=index, way=way, point=point))
        group = 214 if light.id == selected.id else 200000 + light.id
        writer.control(group, refers, [602] if light.id == selected.id else [])
        if light.id == selected.id:
            selected_ways = refers
    if args.stop_sign:
        p = ros_point(stop.transform.location)
        writer.way(
            [(p[0], p[1] - 3, p[2] + 1), (p[0], p[1] - 3, p[2] + 2)],
            700,
            type="traffic_sign",
            subtype="de206",
        )
        writer.control(216, [700], [602], "traffic_sign", sign_type="stop")
    for identity, first, last in [
        (101, 0, 20),
        (102, 20, enter),
        (103, enter, exit_index),
        (104, exit_index, len(route) - 1),
    ]:
        writer.lane(
            identity,
            *edges(route[first : last + 1]),
            controls=[216 if args.stop_sign else 214] if identity == 102 else [],
            intersection=identity == 103,
        )
    writer.lane(201, *edges(cross_route), intersection=True)
    map_path = output / "carla-controlled.osm"
    writer.save(map_path)
    blueprint = world.get_blueprint_library().find("vehicle.lincoln.mkz")
    blueprint.set_attribute("role_name", "eve_v2_driving")
    spawn = route[3].transform
    spawn.location.z += 0.5
    vehicle = world.try_spawn_actor(blueprint, spawn)
    assert vehicle, "Controlled ego spawn occupied"
    vehicle.apply_control(carla.VehicleControl(brake=1))
    front_offset = vehicle.bounding_box.location.x + vehicle.bounding_box.extent.x
    vehicle_length = 2 * vehicle.bounding_box.extent.x
    original_signals = [(a, a.get_state(), a.is_frozen()) for a in lights]
    application = QtWidgets.QApplication([])
    application.setQuitOnLastWindowClosed(False)
    rclpy.init()
    driver = Node(
        "carla_intersection_fixture",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    view_node = Node(
        "carla_operator_fixture",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    view = OperatorWindow(view_node)
    view.show()
    clock_pub = driver.create_publisher(Clock, "/clock", 10)
    tf = TransformBroadcaster(driver)
    costmap_pub = driver.create_publisher(
        OccupancyGrid, "/intersection_fixture/costmap", 10
    )
    object_pub = driver.create_publisher(
        WorldObjectArray, "/world_modeling/world_object_seeds", 10
    )
    state, processes, records, source_samples, bridge_nodes, blockers = (
        [None],
        [],
        [],
        [],
        [],
        [],
    )
    qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    subscriptions = [
        driver.create_subscription(
            MissionState, "/behaviour/state", lambda v: state.__setitem__(0, v), qos
        )
    ]

    def observations(message):
        objects = WorldObjectArray()
        objects.header = message.header
        for detection in message.detections:
            obj = WorldObject()
            obj.header, obj.detection = detection.header, detection
            objects.objects.append(obj)
        object_pub.publish(objects)
        source_samples[:] = [message]

    subscriptions.append(
        driver.create_subscription(
            Detection3DArray, "tracked_detections_3d", observations, 10
        )
    )
    clear_service = driver.create_service(
        Trigger, "/world_modeling/clear_walls", lambda req, res: cleared(res)
    )
    if args.stop_sign:
        priority_spawn = cross_route[10].transform
        priority_spawn.location.z += 0.5
        blueprint.set_attribute("role_name", "eve_v2_priority")
        priority = world.try_spawn_actor(blueprint, priority_spawn)
        assert priority, "Priority traffic spawn occupied"
        priority.set_simulate_physics(False)
        blockers.append(priority)
    tick_stop = threading.Event()
    tick_errors = []

    def ticking():
        while not tick_stop.is_set():
            start = time.monotonic()
            try:
                world.tick(15)
                elapsed = world.get_snapshot().timestamp.elapsed_seconds
                clock = Clock()
                clock.clock.sec = int(elapsed)
                clock.clock.nanosec = int((elapsed - int(elapsed)) * 1e9)
                clock_pub.publish(clock)
            except Exception as error:
                tick_errors.append(str(error))
                return
            tick_stop.wait(max(0, 0.05 - (time.monotonic() - start)))

    tick_thread = None
    trace = (output / "motion.jsonl").open("w")
    last_trace = [0.0]

    def spin():
        assert not tick_errors, tick_errors
        for node in bridge_nodes + [driver]:
            for _ in range(6):
                rclpy.spin_once(node, timeout_sec=0)
        stamp = driver.get_clock().now().to_msg()
        transforms = []
        for child, offset in [("rear_axle", -1.4), ("front_axle", 1.45)]:
            transform = TransformStamped()
            transform.header.frame_id, transform.child_frame_id = "base_link", child
            transform.header.stamp = stamp
            transform.transform.translation.x = offset
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
        tf.sendTransform(transforms)
        grid = OccupancyGrid()
        grid.header.frame_id, grid.header.stamp = "map", stamp
        grid.info.resolution, grid.info.width, grid.info.height = 0.5, 400, 400
        grid.info.origin.position.x, grid.info.origin.position.y = -150.0, -100.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * (400 * 400)
        costmap_pub.publish(grid)
        application.processEvents()
        if time.monotonic() - last_trace[0] > 0.1:
            last_trace[0] = time.monotonic()
            physical = vehicle.get_control()
            command = bridge_nodes[1].last_command if len(bridge_nodes) > 1 else None
            decision = state[0].decision if state[0] else None
            trace.write(
                json.dumps(
                    dict(
                        sim=driver.get_clock().now().nanoseconds / 1e9,
                        **position(),
                        command_speed=command.speed if command else None,
                        command_steering=command.steering_angle if command else None,
                        brake=physical.brake,
                        throttle=physical.throttle,
                        reason=decision.reason if decision else None,
                        distance=decision.signed_distance_m if decision else None,
                        planning=decision.planning_reason if decision else None,
                        execution=decision.execution_reason if decision else None,
                    )
                )
                + "\n"
            )
            trace.flush()
        for process, _ in processes:
            assert process.poll() is None, process.args
        time.sleep(0.02)

    def position():
        transform = vehicle.get_transform()
        point = ros_point(transform.location)
        yaw = -math.radians(transform.rotation.yaw)
        front = (
            point[0] + front_offset * math.cos(yaw),
            point[1] + front_offset * math.sin(yaw),
        )
        return dict(
            ego=point,
            progress=project(point, route_points),
            front=project(front, route_points),
            speed=vehicle.get_velocity().length(),
        )

    def wait(predicate, label, timeout=70):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            spin()
            if predicate():
                print(json.dumps(dict(step=label, **position())), flush=True)
                return
        current = state[0]
        raise AssertionError(
            json.dumps(
                dict(
                    step=label,
                    **position(),
                    phase=current.phase if current else None,
                    command_reason=current.command_reason if current else None,
                    reason=current.decision.reason if current else None,
                    explanation=current.decision.explanation if current else None,
                    planning=current.decision.planning_reason if current else None,
                    execution=current.decision.execution_reason if current else None,
                )
            )
        )

    def start(package, executable, name, *params, remaps=()):
        command = [
            "ros2",
            "run",
            package,
            executable,
            "--ros-args",
            "-r",
            f"__node:={name}",
            "-p",
            "use_sim_time:=true",
        ]
        for parameter in params:
            command += ["-p", parameter]
        for remap in remaps:
            command += ["-r", remap]
        log = (output / f"{name}.log").open("w")
        processes.append(
            (
                subprocess.Popen(
                    command,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                ),
                log,
            )
        )

    def transition(name, value):
        service = driver.create_client(ChangeState, f"/{name}/change_state")
        wait(service.service_is_ready, f"Lifecycle {name}")
        request = ChangeState.Request()
        request.transition.id = value
        future = service.call_async(request)
        wait(future.done, f"Transition {name} {value}")
        assert future.result().success

    def reason(value):
        return state[0] and state[0].decision.reason == value

    try:
        for light in lights:
            light.freeze(True)
            light.set_state(carla.TrafficLightState.Green)
        selected.set_state(carla.TrafficLightState.Red)
        for cls, params in [
            (
                LocalizationNode,
                dict(base_frame="base_link", odom_topic="/intersection_fixture/odom"),
            ),
            (AckermannControlNode, {}),
            (BBoxPublisherNode, dict(frame_id="map", include_parked_vehicles=False)),
        ]:
            node = cls()
            node.set_parameters(
                [
                    Parameter(k, value=v)
                    for k, v in dict(
                        carla_host=args.host,
                        carla_port=args.port,
                        role_name="eve_v2_driving",
                        **params,
                    ).items()
                ]
            )
            if isinstance(node, AckermannControlNode):
                # This bridge's private command topic is its documented interface.
                from ackermann_msgs.msg import AckermannDriveStamped

                subscriptions.append(
                    driver.create_subscription(
                        AckermannDriveStamped,
                        "/intersection_fixture/ackermann",
                        node.command_callback,
                        10,
                    )
                )
            assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
            assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
            node.set_parameters([Parameter("use_sim_time", value=True)])
            bridge_nodes.append(node)
        settings = world.get_settings()
        settings.synchronous_mode, settings.fixed_delta_seconds = True, 0.05
        world.apply_settings(settings)
        tick_thread = threading.Thread(target=ticking, daemon=True)
        tick_thread.start()
        wait(
            lambda: driver.get_clock().now().nanoseconds > 0 and source_samples,
            "Bridges observing advancing CARLA frames",
        )
        start(
            "world_model",
            "world_model_node",
            "world_model",
            f"osm_map_path:={map_path}",
            f"origin_lat:={ORIGIN[0]}",
            f"origin_lon:={ORIGIN[1]}",
            f"origin_alt:={ORIGIN[2]}",
            "base_frame:=base_link",
            remaps=[
                "__ns:=/world_modeling",
                "world_objects:=/world_modeling/world_objects_enriched",
            ],
        )
        package = (
            "mpc_controller" if args.controller == "mpc" else "ackermann_pure_pursuit"
        )
        controller = (
            "mpc_controller_node" if args.controller == "mpc" else "pure_pursuit_node"
        )
        start(
            package,
            controller,
            controller,
            "base_frame:=base_link",
            "bt_topic:=/behaviour/execute_behaviour",
            "trajectory_topic:=/intersection_fixture/trajectory",
            "odom_topic:=/intersection_fixture/odom",
            "ackermann_topic:=/intersection_fixture/ackermann",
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
            "lane_context_sub_topic:=/world_modeling/lane_context",
            "odom_sub_topic:=/intersection_fixture/odom",
            "bt_sub_topic:=/behaviour/execute_behaviour",
            f"footprint_x_max:={front_offset}",
            f"footprint_x_min:={front_offset - vehicle_length}",
        )
        for name in [
            "world_modeling/world_model",
            controller,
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
            "bt.goal_reached_threshold_m:=.5",
            f"bt.front_offset_m:={front_offset}",
            f"bt.vehicle_length_m:={vehicle_length}",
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
            "Reconciled CARLA standstill",
        )
        goal = route_points[-3]
        view.select_goal(goal[0], goal[1])
        wait(
            lambda: view.buttons[MissionCommand.Request.SUBMIT_GOAL].isEnabled(),
            "Submit enabled",
        )
        view.buttons[MissionCommand.Request.SUBMIT_GOAL].click()
        wait(lambda: state[0].phase == MissionState.ROUTE_READY, "CARLA route preview")
        wait(
            lambda: view.buttons[MissionCommand.Request.CONFIRM].isEnabled()
            and view.state.candidate_id == state[0].candidate_id,
            "Exact candidate ready in operator window",
        )
        view.grab().save(str(output / "preview.png"))
        view.buttons[MissionCommand.Request.CONFIRM].click()
        wait(
            lambda: state[0].phase == MissionState.NAVIGATING
            and position()["speed"] > 0.1,
            "CARLA follows authorized route",
        )
        wait(
            lambda: position()["progress"] > 25
            and position()["speed"] < 0.08
            and state[0].decision.constraint_applied,
            "Physical CARLA stop before mapped line",
            100,
        )
        held = position()
        assert 35.0 <= held["front"] <= 38.35, held
        decision = state[0].decision
        assert decision.stop_line_id == 602 and decision.approach_lanelet_id == 102
        if not args.stop_sign:
            assert reason(IntersectionDecision.SIGNAL_RED)
            assert list(decision.signal_way_ids) == selected_ways
            governing = [e for e in decision.signal_observations if e.governing]
            assert governing and all(
                e.colour == "red" and e.association_status == 1 for e in governing
            )
            assert all(
                e.source_header.stamp.sec > 0
                and e.source_to_map.header.frame_id == "map"
                for e in governing
            )
            assert any(
                e.colour == "green" and not e.governing
                for e in decision.signal_observations
            )
        wait(
            lambda: view.state.decision.stop_line_id == 602
            and view.state.decision.constraint_applied,
            "Applied stop reaches operator window",
        )
        view.grab().save(str(output / "held-at-line.png"))
        from rosidl_runtime_py.convert import message_to_ordereddict

        (output / "held-decision.json").write_text(
            json.dumps(message_to_ordereddict(state[0].decision), indent=2) + "\n"
        )
        records.append(
            dict(
                case="Actual CARLA stop",
                controller=args.controller,
                stop_sign=args.stop_sign,
                selected_actor=selected.id,
                cross_actor=cross.id,
                line=602,
                **held,
            )
        )
        if args.stop_sign:
            wait(
                lambda: state[0].decision.stop_dwell_s >= 1
                and reason(IntersectionDecision.RIGHT_OF_WAY),
                "Fresh CARLA standstill dwell waits for actual priority actor",
            )
            assert state[0].decision.blocker_ids
            wait(
                lambda: view.state.decision.reason == IntersectionDecision.RIGHT_OF_WAY,
                "Priority blocker reaches operator window",
            )
            view.grab().save(str(output / "priority-blocked.png"))
            (output / "priority-decision.json").write_text(
                json.dumps(message_to_ordereddict(state[0].decision), indent=2) + "\n"
            )
            records.append(
                dict(
                    case="Fresh mandatory stop waits for physical priority traffic",
                    dwell_s=state[0].decision.stop_dwell_s,
                    blockers=list(state[0].decision.blocker_ids),
                )
            )
            priority.destroy()
        selected.set_state(carla.TrafficLightState.Green)
        wait(
            lambda: position()["speed"] > 0.3,
            "Fresh governing permission releases CARLA",
        )
        wait(
            lambda: reason(IntersectionDecision.ENTERED),
            "Physical line crossing observed",
        )
        entered = position()
        # A nonpermissive observation after entry must not install a line behind.
        selected.set_state(carla.TrafficLightState.Red)
        wait(
            lambda: position()["progress"] > exit_index + vehicle_length
            and reason(IntersectionDecision.NO_CONTROL),
            "CARLA exit clears old constraint",
            100,
        )
        assert state[0].decision.stop_line_id == 0 and not state[0].hold
        view.grab().save(str(output / "exit.png"))
        records.append(
            dict(
                case="Fresh release, verified entry and exit; changed signal behind does not relatch",
                entry=entered,
                exit=position(),
            )
        )
        view.buttons[MissionCommand.Request.STOP].click()
        wait(
            lambda: state[0].phase == MissionState.STOPPED,
            "Operator Stop reaches actual CARLA standstill",
        )
        assert position()["speed"] < 0.1
        records.append(dict(case="Operator Stop", **position()))
        record = dict(
            client=client.get_client_version(),
            server=client.get_server_version(),
            map=world.get_map().name,
            fixture="CARLA-derived controlled ROI; empty costmap; no external traffic manager",
            settings=dict(fixed_delta_seconds=0.05),
            front_offset=front_offset,
            vehicle_length=vehicle_length,
            source_heads=source_heads,
            tracking_ids=bridge_nodes[-1]._uuid_cache,
            results=records,
        )
        (output / "results.json").write_text(json.dumps(record, indent=2) + "\n")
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
        for node in reversed(bridge_nodes):
            node.trigger_deactivate()
            node.trigger_cleanup()
            node.destroy_node()
        tick_stop.set()
        if tick_thread:
            tick_thread.join(timeout=20)
        world.apply_settings(original_settings)
        for light, colour, frozen in original_signals:
            light.set_state(colour)
            light.freeze(frozen)
        for actor in blockers + [vehicle]:
            if actor.is_alive:
                actor.destroy()
        driver.destroy_service(clear_service)
        for subscription in subscriptions:
            driver.destroy_subscription(subscription)
        view_node.destroy_node()
        driver.destroy_node()
        trace.close()
        rclpy.shutdown()


def cleared(response):
    response.success = True
    return response


if __name__ == "__main__":
    main()
