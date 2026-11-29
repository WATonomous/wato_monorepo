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

"""Probe live CARLA colour/geometry through the existing bbox publisher.

This diagnoses the source boundary; it is not an intersection-driving acceptance
run. It owns one temporary stationary vehicle and restores changed signal state.
"""

import argparse
import importlib.util
import json
import time
from pathlib import Path

import carla
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter
from vision_msgs.msg import Detection3DArray

from carla_perception.bbox_publisher_node import BBoxPublisherNode


def position(location):
    return {"x": location.x, "y": location.y, "z": location.z}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--ready-timeout", type=float, default=240.0)
    parser.add_argument("--output", default="/tmp/eve-carla-probe.json")
    parser.add_argument(
        "--bbox-module",
        help="Archived production bbox module for the before-fix replay",
    )
    args = parser.parse_args()
    client = carla.Client(args.host, args.port)
    client.set_timeout(2)
    deadline = time.monotonic() + args.ready_timeout
    while True:
        try:
            server_version = client.get_server_version()
            break
        except RuntimeError:
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    f"CARLA at {args.host}:{args.port} did not become ready within {args.ready_timeout:g} s"
                )
            time.sleep(0.2)
    client.set_timeout(15)
    world = client.get_world()
    assert client.get_client_version() == server_version
    signals = sorted(
        world.get_actors().filter("traffic.traffic_light*"), key=lambda a: a.id
    )
    assert len(signals) >= 2, "CARLA map needs ego and cross traffic signals"
    selected = next(signal for signal in signals if signal.get_stop_waypoints())
    stop = selected.get_stop_waypoints()[0]
    upstream = stop.previous(20.0)
    assert upstream, "Selected stop has no upstream spawn waypoint"
    transform = upstream[0].transform
    transform.location.z += 1.0
    blueprint = world.get_blueprint_library().find("vehicle.lincoln.mkz")
    blueprint.set_attribute("role_name", "eve_intersection_probe")
    vehicle = world.try_spawn_actor(blueprint, transform)
    assert vehicle is not None, "Stationary probe spawn is occupied"
    vehicle.set_simulate_physics(False)
    original = [(signal, signal.get_state(), signal.is_frozen()) for signal in signals]
    rclpy.init()
    node_class = BBoxPublisherNode
    if args.bbox_module:
        spec = importlib.util.spec_from_file_location(
            "eve_bbox_reference", args.bbox_module
        )
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        node_class = module.BBoxPublisherNode
    node = node_class("eve_carla_bbox_probe")
    observer = Node("eve_carla_probe_observer")
    samples = []
    subscription = observer.create_subscription(
        Detection3DArray, "tracked_detections_3d", samples.append, 10
    )
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(observer)
    configured = activated = False
    try:
        for signal in signals:
            signal.freeze(True)
            signal.set_state(carla.TrafficLightState.Green)
        selected.set_state(carla.TrafficLightState.Red)
        node.set_parameters(
            [
                Parameter("carla_host", value=args.host),
                Parameter("carla_port", value=args.port),
                Parameter("role_name", value="eve_intersection_probe"),
                Parameter("frame_id", value="map"),
            ]
        )
        configured = node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert configured
        activated = node.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert activated
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if samples and any(
                len(d.results) > 1 and d.results[1].hypothesis.class_id == "red"
                for d in samples[-1].detections
            ):
                break
        assert samples, "Existing bbox publisher produced no source detections"
        message = samples[-1]
        evidence = []
        for detection in message.detections:
            if (
                detection.results
                and detection.results[0].hypothesis.class_id == "traffic_light"
            ):
                evidence.append(
                    {
                        "detection_id": detection.id,
                        "stamp_sec": detection.header.stamp.sec,
                        "stamp_nanosec": detection.header.stamp.nanosec,
                        "frame": detection.header.frame_id,
                        "map_position": position(detection.bbox.center.position),
                        "hypotheses": [
                            {
                                "class": item.hypothesis.class_id,
                                "score": item.hypothesis.score,
                            }
                            for item in detection.results
                        ],
                    }
                )
        colours = {
            item["hypotheses"][1]["class"]
            for item in evidence
            if len(item["hypotheses"]) > 1
        }
        assert {"red", "green"} <= colours, colours
        record = {
            "client_version": client.get_client_version(),
            "server_version": client.get_server_version(),
            "map": world.get_map().name,
            "purpose": "Source boundary diagnosis; no autonomy driving or operator acceptance claimed",
            "ego_actor_id": vehicle.id,
            "governing_actor_id": selected.id,
            "ego_carla_position": position(vehicle.get_location()),
            "stop_carla_position": position(stop.transform.location),
            "stop_road_id": stop.road_id,
            "stop_lane_id": stop.lane_id,
            "signals": [
                {
                    "actor_id": signal.id,
                    "state": str(signal.get_state()),
                    "light_boxes": [
                        {
                            "position": position(box.location),
                            "extent": position(box.extent),
                        }
                        for box in signal.get_light_boxes()
                    ],
                }
                for signal in signals
            ],
            "published_evidence": evidence,
            "detection_id_by_carla_box": dict(node._uuid_cache),
        }
        Path(args.output).write_text(json.dumps(record, indent=2) + "\n")
        print(
            json.dumps(
                {
                    "map": record["map"],
                    "client_version": record["client_version"],
                    "server_version": record["server_version"],
                    "signal_actors": len(signals),
                    "source_detections": len(evidence),
                    "colours": sorted(colours),
                    "output": args.output,
                }
            ),
            flush=True,
        )
        assert all(
            item["stamp_sec"] > 0 and item["frame"] == "map" for item in evidence
        ), (
            "Individual detections have missing source time/frame; see recorded published_evidence"
        )
    finally:
        if activated:
            node.trigger_deactivate()
        if configured:
            node.trigger_cleanup()
        observer.destroy_subscription(subscription)
        executor.remove_node(node)
        executor.remove_node(observer)
        executor.shutdown()
        node.destroy_node()
        observer.destroy_node()
        rclpy.shutdown()
        vehicle.destroy()
        for signal, state, frozen in original:
            signal.set_state(state)
            signal.freeze(frozen)


if __name__ == "__main__":
    main()
