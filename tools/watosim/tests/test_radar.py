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
import math
from dataclasses import replace

import numpy as np
import pytest

from watosim.radar import HEIGHT, MOUNT_X, Radar
from watosim.types import Body, Pose

EGO = Pose(0.0, 0.0, 0.0, 6.0)


def box(x, y=0, speed=0, yaw=0, width=2.0):
    return Body("target", "car", Pose(x, y, yaw, speed), 4.0, width, 1.5)


def test_empty_outside_and_blind_occlusion():
    radar = Radar(37)
    outside = [box(-8), box(4, 20), box(100), replace(box(12), height=0.3)]
    for bodies in ([], outside, [box(MOUNT_X + 2.1), box(15)]):
        points = radar.capture(EGO, bodies, 0)
        assert points.dtype == np.float32 and points.shape == (0, 4)


@pytest.mark.parametrize("target_speed", [0.0, 6.0, 10.0])
def test_first_surface_and_doppler_direction(target_speed):
    points = Radar(12).capture(EGO, [box(14, speed=target_speed)], 500_000_000)
    assert points.ndim == 2 and points.shape[1] == 4 and len(points) > 5
    assert points.dtype == np.float32
    assert np.allclose(points[:, 0], 12.0, atol=0.2)
    assert np.allclose(points[:, 2], HEIGHT)
    assert np.median(points[:, 3]) == pytest.approx(target_speed - EGO.speed, abs=0.15)
    angles = np.rad2deg(np.arctan2(points[:, 1], points[:, 0] - MOUNT_X))
    assert np.all(np.diff(np.rint(angles)) > 0)


def test_crossing_speed_projects_onto_the_beam():
    target = box(MOUNT_X + 15, 15, speed=10, yaw=math.pi / 2)
    points = Radar(55).capture(EGO, [target], 10)
    assert len(points) > 2 and np.all(points[:, 1] > 0)
    angles = np.arctan2(points[:, 1], points[:, 0] - MOUNT_X)
    expected = 10 * np.sin(angles) - EGO.speed * np.cos(angles)
    np.testing.assert_allclose(points[:, 3], expected, atol=0.4)


def test_occlusion_is_independent_of_labels_and_actor_order():
    radar = Radar(13)
    parked = box(10)
    behind = replace(box(20, speed=9), id="second")
    visible = radar.capture(EGO, [parked], 0)
    for actors in ([parked, behind], [behind, parked], [replace(parked, id="x", kind="van")]):
        np.testing.assert_array_equal(visible, radar.capture(EGO, actors, 0))
    partial = radar.capture(EGO, [replace(parked, width=0.4), behind], 0)
    assert np.any(partial[:, 3] > 2) and np.any(partial[:, 3] < -5)


def test_map_transform_and_timestamp_keyed_noise():
    target = box(16, 3, speed=4, yaw=0.35)
    radar = Radar(77)
    first = radar.capture(EGO, [target], 123)
    turned = replace(target, pose=Pose(7, -4, 0.35 + math.pi / 2, 4))
    transformed = radar.capture(Pose(10, -20, math.pi / 2, 6), [turned], 123)
    np.testing.assert_allclose(first, transformed, atol=1e-5)
    assert not np.array_equal(first, radar.capture(EGO, [target], 124))
    assert not np.array_equal(first, Radar(78).capture(EGO, [target], 123))
    np.testing.assert_array_equal(first, radar.capture(EGO, [target], 123))
