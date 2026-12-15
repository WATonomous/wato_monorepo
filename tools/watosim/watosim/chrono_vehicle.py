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
"""Project Chrono sedan adapter. Only loaded when the Chrono plant is requested."""

import ctypes
import math
import sys
from pathlib import Path

from .chrono_terrain import ContactSurface, TerrainCoverageError, measured_terrain, spawn_plane
from .dynamics import BRAKE, TICK_HZ, TIMEOUT_NS, Vehicle, limit
from .terrain import Terrain
from .types import Imu, Pose

__all__ = ["ChronoVehicle", "TerrainCoverageError"]

# Split each 300 Hz command scheduling quantum into four native dynamics steps.
SUBSTEPS = 4
DT = 1 / (300 * SUBSTEPS)
# Chrono 10 Sedan_TMeasyTire uses 245/40 R18.
RADIUS = 0.245 * 0.40 + 18 * 0.0254 / 2


def _libraries():
    try:
        # The macOS ARM 10.0.0 conda build needs OpenMP symbols in the global
        # namespace before importing _core. Only use this interpreter's runtime.
        if sys.platform == "darwin":
            omp = Path(sys.prefix) / "lib/libomp.dylib"
            if omp.is_file():
                ctypes.CDLL(str(omp), mode=ctypes.RTLD_GLOBAL)
        import pychrono
        import pychrono.vehicle as vehicle

        if not hasattr(vehicle, "Sedan"):
            raise ImportError("Missing Chrono::Vehicle Sedan model")
        return pychrono, vehicle
    except (ImportError, OSError) as exc:
        raise RuntimeError(
            f"Chrono physics requires Project Chrono's pychrono 10.0.0 package "
            f"in {sys.executable}. See docs/integrations.md. Import failed with {exc}"
        ) from exc


class ChronoVehicle(Vehicle):
    """Keep WATOSim's command validation and deadlines, replace its entire plant."""

    def __init__(self, initial_pose: Pose, terrain: Terrain | None = None):
        super().__init__(initial_pose)
        chrono, vehicle = _libraries()
        p = initial_pose
        # Warm up on a plane so the one-second rolling settle cannot stray
        # outside a finite patch. Switch to measured contact before tick zero.
        self.contact = None
        self.terrain = vehicle.FlatTerrain(0.0, 0.9)
        self.driver = vehicle.DriverInputs()
        self.sedan = vehicle.Sedan()
        self.sedan.SetBrakeType(vehicle.BrakeType_SHAFTS)
        self.sedan.SetTireType(vehicle.TireModelType_TMEASY)
        self.sedan.SetTireStepSize(DT)
        self.sedan.SetInitFwdVel(p.speed)
        self.sedan.SetInitWheelAngVel([p.speed / RADIUS] * 4)
        # Spindles are ~0.13 m above the chassis reference point at spawn.
        self.sedan.SetInitPosition(
            chrono.ChCoordsysd(chrono.ChVector3d(p.x, p.y, 0.2), chrono.QuatFromAngleZ(p.yaw))
        )
        self.sedan.Initialize()
        self.system = self.sedan.GetSystem()
        self.system.SetNumThreads(1, 1, 1)
        self.car = self.sedan.GetVehicle()
        self._max_steer = self.car.GetMaxSteeringAngle()
        # SetInitFwdVel sets the chassis velocity only. Initialize the unsprung
        # mass and steering/suspension links at the same linear velocity.
        velocity = chrono.ChVector3d(p.speed * math.cos(p.yaw), p.speed * math.sin(p.yaw), 0.0)
        for body in self.system.GetBodies():
            if not body.IsFixed():
                body.SetPosDt(velocity)
        self._integral = 0.0
        surface = ContactSurface(terrain) if terrain is not None else None
        self._settle(chrono, p, surface)
        if surface is not None:
            self.contact = surface
            self.terrain = measured_terrain(chrono, vehicle, surface)

    @property
    def chassis_z(self):
        return self.car.GetPos().z

    @property
    def pitch(self):
        """Positive nose-up pitch, radians."""
        axis = self.car.GetRot().GetAxisX()
        return math.atan2(axis.z, math.hypot(axis.x, axis.y))

    @property
    def roll(self):
        """Positive left-side-up roll, radians."""
        rot = self.car.GetRot()
        return math.atan2(rot.GetAxisY().z, rot.GetAxisZ().z)

    def tire_loads(self):
        """World-vertical force in newtons, ordered FL, FR, RL, RR."""
        return tuple(
            self.car.GetTire(axle, side).ReportTireForce(self.terrain).force.z
            for axle in (0, 1)
            for side in (0, 1)
        )

    def _settle(self, chrono, p, surface):
        # Settle the drivetrain and suspension before any sensor is captured.
        self.system.SetChTime(-1.0)
        for i in range(300):
            error = p.speed - (self.car.GetSpeed() if i else p.speed)
            self._pedal = limit(0.06 + 1.6 * error, -0.25, 0.7) if p.speed else -0.06
            self._advance()
        self.system.SetChTime(0.0)
        # A single rigid transform initializes the rolling assembly at the spawn.
        # The same speed correction on all links preserves relative velocities.
        pos = self.car.GetPos()
        origin = chrono.ChVector3d(pos.x, pos.y, pos.z)
        target = chrono.ChVector3d(p.x, p.y, pos.z)
        axis = self.car.GetRot().GetAxisX()
        rotation = chrono.QuatFromAngleZ(p.yaw - math.atan2(axis.y, axis.x))
        if surface is not None:
            target, rotation = spawn_plane(self.car, chrono, surface, p, origin)
        dv = rotation.Rotate(axis) * (p.speed - self.car.GetSpeed())
        for body in self.system.GetBodies():
            if not body.IsFixed():
                if surface is not None:
                    angular = rotation.Rotate(body.GetAngVelParent())
                body.SetPos(target + rotation.Rotate(body.GetPos() - origin))
                body.SetRot(rotation * body.GetRot())
                if surface is not None:
                    body.SetAngVelParent(angular)
                body.SetPosDt(rotation.Rotate(body.GetPosDt()) + dv)
        self.system.Update()

    def _advance(self):
        self.driver.m_throttle = max(0.0, self._pedal)
        self.driver.m_braking = max(0.0, -self._pedal)
        self.driver.m_steering = self.steering / self._max_steer
        for _ in range(SUBSTEPS):
            t = self.system.GetChTime()
            self.terrain.Synchronize(t)
            self.sedan.Synchronize(t, self.driver, self.terrain)
            if self.contact is not None:
                self.contact.require_coverage()
            self.terrain.Advance(DT)
            self.sedan.Advance(DT)

    def _latch(self):
        self.latches += 1
        self.expired = self.quanta * 1_000_000_000 // 300 - self._stamp >= TIMEOUT_NS
        self.active = BRAKE if self.expired else self._pending
        # The sedan accepts normalized pedal positions, not a speed command.
        # PI speed regulation with bounded trim and a separate stop/hold branch.
        speed = self.car.GetSpeed() if self.quanta else self.pose.speed
        if self.active.speed == 0:
            self._integral = 0.0
            self._pedal = min(0, self._pedal)
            self._demand = -limit(speed * 0.45, 0.06, 0.5)
        else:
            error = self.active.speed - speed
            self._integral = limit(self._integral + error / 50, -0.25, 0.6)
            effort = 0.07 + 0.45 * error + 0.2 * self._integral
            self._demand = limit(effort, -0.5, 0.42)

    def step(self) -> Imu:
        start = self.pose
        for _ in range(300 // TICK_HZ):
            if self.quanta % 6 == 0:
                self._latch()
            # Rate-limit one signed request so the pedals cannot overlap.
            self._pedal += limit(self._demand - self._pedal, -3 / 300, 3 / 300)
            target = limit(self.active.steer, -self._max_steer, self._max_steer)
            self.steering += limit(target - self.steering, -0.75 / 300, 0.75 / 300)
            self._advance()
            self.quanta += 1

        xyz = self.car.GetPos()
        forward = self.car.GetRot().GetAxisX()
        dyaw = math.remainder(math.atan2(forward.y, forward.x) - start.yaw, math.tau)
        speed = self.car.GetSpeed()
        if not all(math.isfinite(value) for value in (xyz.x, xyz.y, xyz.z, dyaw, speed)):
            raise RuntimeError("Chrono returned a non-finite chassis state")
        self.pose = Pose(xyz.x, xyz.y, start.yaw + dyaw, max(0.0, speed))
        self.accel = (self.pose.speed - start.speed) * TICK_HZ
        return Imu(self.accel, dyaw * TICK_HZ)
