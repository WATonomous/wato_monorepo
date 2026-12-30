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
"""The optional physics checks exercise Project Chrono's native vehicle library."""

import importlib.util
import math
import sys

import pytest

from watosim.chrono_vehicle import ChronoVehicle
from watosim.cli import run
from watosim.dynamics import BRAKE, stamp
from watosim.runtime import Options
from watosim.scenario import Scenario
from watosim.types import Command, Imu, Pose

requires_chrono = pytest.mark.skipif(
    importlib.util.find_spec("pychrono") is None, reason="Install PyChrono per docs/integrations.md"
)


def test_missing_chrono_is_explicit(monkeypatch):
    monkeypatch.setitem(sys.modules, "pychrono", None)
    with pytest.raises(RuntimeError, match="docs/integrations.md"):
        ChronoVehicle(Pose(0, 0, 0))


@requires_chrono
def test_native_sedan_and_heading_wrap():
    initial = Pose(12.5, -3.0, math.pi - 0.04, 6.0)
    plant = ChronoVehicle(initial)
    assert plant.system.GetChTime() == pytest.approx(0.0)
    assert plant.car.GetPos().x == pytest.approx(initial.x)
    assert plant.car.GetPos().y == pytest.approx(initial.y)
    assert plant.car.GetSpeed() == pytest.approx(initial.speed, abs=1e-4)
    assert plant.car.GetSuspension(0).GetTemplateName() == "DoubleWishbone"
    assert plant.car.GetSuspension(1).GetTemplateName() == "MultiLink"
    assert plant.car.GetSteering(0).GetTemplateName() == "RackPinion"
    assert plant.car.GetBrake(0, 0).GetTemplateName() == "BrakeShafts"
    for axle in (0, 1):
        for side in (0, 1):
            assert plant.car.GetTire(axle, side).GetTemplateName() == "TMeasyTire"
    for tick in range(60):
        plant.submit(Command(6.0, 0.12), stamp(tick))
        before = plant.pose
        imu = plant.step()
        assert isinstance(imu, Imu)
        assert abs(imu.yaw_rate) < 2.0
        assert imu.yaw_rate == pytest.approx((plant.pose.yaw - before.yaw) * 60)
        assert imu.accel == pytest.approx((plant.pose.speed - before.speed) * 60)
        assert plant.pose.x == pytest.approx(plant.car.GetPos().x)
        assert plant.pose.y == pytest.approx(plant.car.GetPos().y)
    assert plant.pose.x < initial.x - 4
    assert plant.pose.y < initial.y
    assert plant.pose.yaw > math.pi
    assert plant.system.GetChTime() == pytest.approx(1.0)
    assert (plant.quanta, plant.latches) == (300, 50)


@requires_chrono
def test_watchdog_brakes_and_restarts():
    plant = ChronoVehicle(Pose(0, 0, 0, 5.0))
    with pytest.raises(ValueError, match="Noncausal"):
        plant.submit(BRAKE, 1)
    command = Command(5.0, 0.0)
    plant.submit(command, 0)
    for _ in range(30):
        plant.step()
    assert plant.active == command and not plant.expired
    plant.step()
    assert plant.expired and plant.active == BRAKE
    for _ in range(89):
        plant.step()
    assert abs(plant.car.GetSpeed()) < 0.1
    assert plant.driver.m_throttle == 0.0 and plant.driver.m_braking > 0
    stopped = plant.pose.x
    for tick in range(120, 180):
        plant.submit(command, stamp(tick))
        plant.step()
    assert not plant.expired
    assert plant.pose.x > stopped + 0.5
    assert plant.pose.speed > 1


@requires_chrono
def test_rolling_start_has_no_driveline_shock():
    plant = ChronoVehicle(Pose(-12.5, 9.0, -1.9, 7.5))
    plant.submit(Command(7.5, 0.0), 0)
    for _ in range(15):
        assert abs(plant.step().accel) < 1
        assert plant.pose.speed == pytest.approx(7.5, abs=0.05)


@requires_chrono
def test_headless_chrono_repeats():
    scene = Scenario.load("crossing", duration=0.6)
    options = Options(physics="chrono")
    first = run(scene, options, None)
    second = run(scene, options, None)
    assert first["lidar_scans"] > 1
    assert first["motion_sha256"] == second["motion_sha256"]
    assert first["lidar_sha256"] == second["lidar_sha256"]
    assert first["motion_sha256"] != run(scene, Options(), None)["motion_sha256"]
