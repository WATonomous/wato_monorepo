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
"""Source headers and source-time TF for the CARLA observation boundary."""

from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.parameter import Parameter
from rclpy.time import Time

from carla_perception import bbox_publisher_node


@pytest.fixture
def node(monkeypatch):
    rclpy.init()
    colours = SimpleNamespace(Red=1, Yellow=2, Green=3, Off=4, Unknown=5)
    monkeypatch.setattr(
        bbox_publisher_node, "carla", SimpleNamespace(TrafficLightState=colours)
    )
    instance = bbox_publisher_node.BBoxPublisherNode("test_bbox_source_evidence")
    instance.set_parameters(
        [
            Parameter("use_sim_time", value=True),
            Parameter("include_parked_vehicles", value=False),
        ]
    )
    instance.get_clock().set_ros_time_override(Time(seconds=5))
    try:
        yield instance
    finally:
        instance.destroy_node()
        rclpy.shutdown()


def test_light_head_carries_source_header_and_target_frame(node):
    node.set_parameters([Parameter("frame_id", value="base_link")])

    def vector(x, y, z):
        return SimpleNamespace(x=x, y=y, z=z)

    box = SimpleNamespace(
        location=vector(10, 2, 4),
        extent=vector(0.2, 0.2, 0.6),
        rotation=SimpleNamespace(roll=0, pitch=0, yaw=0),
    )
    transform = TransformStamped()
    transform.header.frame_id = "base_link"
    transform.child_frame_id = "map"
    transform.header.stamp = Time(seconds=5).to_msg()
    transform.transform.translation.x = 3
    transform.transform.rotation.w = 1
    detection = node._create_detection_3d_from_light_box(
        box,
        "traffic.traffic_light",
        Time(seconds=5).to_msg(),
        transform,
        light_state=1,
        track_id="head-214",
    )
    assert detection is not None
    assert detection.id == "head-214"
    assert detection.header.stamp.sec == 5
    assert detection.header.frame_id == "base_link"
    assert detection.bbox.center.position.x == 13
    assert detection.bbox.center.position.y == -2
    assert detection.results[1].hypothesis.class_id == "red"


def prepare_callback(node):
    node.world = MagicMock()
    node.world.get_snapshot.return_value.frame = 10
    node.world.get_actors.return_value.filter.return_value = []
    node.ego_vehicle = MagicMock()
    node.detections_3d_publisher = MagicMock()
    node.tracked_detections_3d_publisher = MagicMock()
    node.tf_buffer = MagicMock()
    transform = TransformStamped()
    transform.header.frame_id = "base_link"
    transform.child_frame_id = "map"
    transform.transform.rotation.w = 1
    node.tf_buffer.lookup_transform.return_value = transform


def test_callback_requests_tf_at_observation_source_time(node):
    prepare_callback(node)
    node.set_parameters([Parameter("frame_id", value="base_link")])
    node.publish_timer_callback()
    args = node.tf_buffer.lookup_transform.call_args.args
    assert args[0:2] == ("base_link", "map")
    assert args[2].nanoseconds == 5_000_000_000
    message = node.tracked_detections_3d_publisher.publish.call_args.args[0]
    assert message.header.stamp.sec == 5


def test_a_paused_carla_frame_cannot_manufacture_new_observations(node):
    prepare_callback(node)
    node.publish_timer_callback()
    node.get_clock().set_ros_time_override(Time(seconds=6))
    node.publish_timer_callback()
    assert node.tracked_detections_3d_publisher.publish.call_count == 1
    first = node.tracked_detections_3d_publisher.publish.call_args.args[0]
    assert first.header.stamp.sec == 5
    node.world.get_snapshot.return_value.frame = 11
    node.get_clock().set_ros_time_override(Time(seconds=7))
    node.publish_timer_callback()
    assert node.tracked_detections_3d_publisher.publish.call_count == 2
    assert (
        node.tracked_detections_3d_publisher.publish.call_args.args[0].header.stamp.sec
        == 7
    )
