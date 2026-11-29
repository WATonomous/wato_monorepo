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
"""Exercise the existing bridge without requiring a simulator or client wheel."""

import importlib
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped


@pytest.fixture
def bridge(monkeypatch):
    fake = SimpleNamespace(
        VehicleControl=lambda: SimpleNamespace(),
        VehicleAckermannControl=lambda: SimpleNamespace(),
        command=SimpleNamespace(
            ApplyVehicleControl=lambda actor, control: (actor, control)
        ),
    )
    monkeypatch.setitem(sys.modules, "carla", fake)
    module = importlib.import_module("carla_control.ackermann_control_node")
    monkeypatch.setattr(module, "carla", fake)
    own_context = not rclpy.ok()
    if own_context:
        rclpy.init()
    node = module.AckermannControlNode("control_contract_test")
    node.ego_vehicle = MagicMock(id=42)
    node.carla_client = MagicMock()
    node.carla_client.apply_batch_sync.return_value = [SimpleNamespace(error="")]
    yield node
    node.destroy_node()
    if own_context:
        rclpy.shutdown()


def test_positive_command_converts_steering_to_carla(bridge):
    command = AckermannDriveStamped()
    command.drive.speed = 2.0
    command.drive.steering_angle = 0.25
    bridge.command_callback(command)
    bridge.control_timer_callback()
    sent = bridge.ego_vehicle.apply_ackermann_control.call_args.args[0]
    assert sent.speed == 2.0
    assert sent.steer == -0.25


def test_hold_always_bypasses_the_vehicle_sticky_control_cache(bridge):
    command = AckermannDriveStamped()
    bridge.command_callback(command)
    bridge.control_timer_callback()
    bridge.control_timer_callback()
    assert bridge.carla_client.apply_batch_sync.call_count == 2
    bridge.ego_vehicle.apply_control.assert_not_called()
    bridge.ego_vehicle.apply_ackermann_control.assert_not_called()
    actor, control = bridge.carla_client.apply_batch_sync.call_args.args[0][0]
    assert actor == 42
    assert control.brake == 1.0 and control.throttle == 0.0


def test_missing_command_uses_the_same_actual_hold_path(bridge):
    bridge.control_timer_callback()
    bridge.carla_client.apply_batch_sync.assert_called_once()
    bridge.ego_vehicle.apply_ackermann_control.assert_not_called()


def test_explicit_reverse_command_keeps_the_existing_bridge_contract(bridge):
    command = AckermannDriveStamped()
    command.drive.speed = -1.0
    bridge.command_callback(command)
    bridge.control_timer_callback()
    sent = bridge.ego_vehicle.apply_ackermann_control.call_args.args[0]
    assert sent.speed == -1.0
    bridge.carla_client.apply_batch_sync.assert_not_called()
