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
"""Triangle parity, missing contact and live PyChrono suspension checks."""

import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

from watosim.chrono_terrain import ContactSurface
from watosim.chrono_vehicle import ChronoVehicle, TerrainCoverageError
from watosim.dynamics import BRAKE, stamp
from watosim.terrain import Terrain
from watosim.types import Command, Pose

native = pytest.mark.skipif(
    importlib.util.find_spec("pychrono") is None, reason="Requires PyChrono 10"
)
TILE = Path(__file__).resolve().parents[1] / "ring-road"


def plane():
    x, y = np.mgrid[-10:41, -5:6]
    return Terrain([-10, -5], 1.0, 1.5 + 0.06 * x + 0.02 * y, np.ones_like(x))


def test_native_scalar_sampler_matches_triangle_mesh():
    rng = np.random.default_rng(45)
    z = rng.normal(size=(8, 7))
    ground = Terrain([-1.0, 0.5], 0.25, z, np.ones(z.shape, dtype=int))
    contact = ContactSurface(ground)
    lo, bottom, hi, top = ground.bounds
    xy = rng.uniform([lo, bottom], [hi, top], size=(600, 2))
    xy = np.vstack([xy, [lo, bottom], [hi, top], [hi, bottom], [lo, top], [-0.875, 0.625]])
    samples = [contact.sample(x, y) for x, y in xy]
    np.testing.assert_allclose([z for z, _ in samples], ground.height(*xy.T), atol=1e-6)
    np.testing.assert_allclose([n for _, n in samples], ground.normal(*xy.T), atol=1e-6)
    contact.require_coverage()


def test_only_measured_triangles_are_valid_and_miss_is_latched():
    road = plane()
    road.hits[10, 5] = 0
    contact = ContactSurface(road)
    contact.sample(0.8, 0.8)  # Upper half does not touch the missing corner.
    contact.require_coverage()
    contact.sample(0.2, 0.2)
    contact.sample(-10.1, 0)
    contact.sample(0.8, 0.8)
    with pytest.raises(TerrainCoverageError, match=r"0\.200, 0\.200"):
        contact.require_coverage()


@native
def test_grade_crossfall_and_real_tire_force():
    road = plane()
    p = ChronoVehicle(Pose(0, 0, 0, 6.0), terrain=road)
    assert p.chassis_z == pytest.approx(1.71, abs=0.04)
    assert p.pitch == pytest.approx(math.atan(0.06), abs=0.015)
    assert p.roll == pytest.approx(math.atan(0.02), abs=0.01)
    initial = p.chassis_z
    for tick in range(60):
        p.submit(Command(6.0, 0.0), stamp(tick))
        p.step()
    assert p.contact.queries > 1000
    assert p.chassis_z - initial == pytest.approx(0.06 * p.pose.x, abs=0.03)
    assert 14000 < sum(p.tire_loads()) < 19000
    assert min(p.tire_loads()) > 2000


@native
def test_finite_road_stops_before_unmeasured_substep():
    p = ChronoVehicle(Pose(38, 0, 0, 6.0), terrain=plane())
    with pytest.raises(TerrainCoverageError):
        for tick in range(30):
            p.submit(Command(6.0, 0.0), stamp(tick))
            p.step()
    assert p.contact.missing[0] > 40
    assert p.pose.x < 39
    assert p.system.GetChTime() < 0.2


@native
def test_ring_road_reacts_to_steering_and_braking():
    terrain = Terrain.load(TILE / "terrain.npz")
    path = np.load(TILE / "path.npz")["points"]
    x = 25.0
    y0, y, y1 = np.interp([x - 2, x, x + 2], *path[:, :2].T)
    p = ChronoVehicle(Pose(x, float(y), math.atan2(y1 - y0, 4.0), 8.0), terrain=terrain)
    initial_z = p.chassis_z
    for tick in range(195):
        cmd = Command(8.0, 0.05 if 10 < tick < 50 else 0.0) if tick < 90 else BRAKE
        p.submit(cmd, stamp(tick))
        p.step()
    assert p.pose.speed < 0.1
    assert 40 < p.pose.x < 45
    assert p.pose.y > y + 1.8
    assert p.chassis_z < initial_z - 0.025
    assert p.chassis_z - terrain.height(p.pose.x, p.pose.y) == pytest.approx(0.21, abs=0.04)
    assert p.contact.missing is None
