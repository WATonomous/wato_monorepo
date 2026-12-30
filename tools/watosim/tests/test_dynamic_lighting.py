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
"""Checks for the v2.4 environment and vehicle lamp projection in RGB views."""

import numpy as np
import pytest

from watosim.weather import active, apply_camera, image_effects


def test_twilight_grades_ambient_light_and_fog_without_changing_legacy_clear_frames():
    frame = np.full((2, 2, 3), 175, np.uint8)
    depth = np.array([[4, np.nan], [180, np.inf]])
    assert image_effects(frame, None, {"twilight": 0}, 0) is frame
    assert not active({"twilight": 0}) and active({"twilight": 0.5})
    dusk = image_effects(frame, depth, {"twilight": 0.45}, 0)
    late = image_effects(frame, depth, {"twilight": 1}, 0)
    overcast = image_effects(frame, depth, {"rain": 1, "twilight": 0.45}, 0)
    assert dusk[0, 0, 0] > dusk[0, 0, 1] > dusk[0, 0, 2]
    assert late[0, 0, 0] < late[0, 0, 1] < late[0, 0, 2]
    assert overcast[0, 0, 0] < overcast[0, 0, 2]
    assert np.all(late < dusk)
    fog = image_effects(frame, depth, {"twilight": 1, "visibility": 50}, 0)
    np.testing.assert_array_equal(fog[0, 1], fog[1, 0])
    assert fog[1, 0, 0] < fog[1, 0, 2] < 120
    for value in (1.01, -0.1, np.nan):
        with pytest.raises(ValueError):
            image_effects(frame, depth, {"twilight": value}, 0)


@pytest.fixture
def level_camera():
    # Forward +X, right -Y, centred two metres above a level road.
    cam = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 2], [0, 0, 0, 1]], float)
    k = np.array([[80, 0, 80.5], [0, 80, 40.5], [0, 0, 1]], float)
    frame = np.full((81, 161, 3), 120, np.uint8)
    depth = np.full(frame.shape[:2], 180, np.float32)
    depth[41:] = 160 / np.arange(1, 41)[:, None]
    state = {"x": 0, "y": 0, "z": 0, "yaw": 0, "environment": {"twilight": 1}}
    return frame, depth, state, cam, k


def test_headlights_follow_heading_and_ignore_occluders(level_camera):
    frame, depth, state, cam, k = level_camera
    forward = apply_camera(*level_camera)
    reversed_view = apply_camera(frame, depth, dict(state, yaw=np.pi), cam, k)
    # At 8 m the beam is brighter than the verge, sky and vertical occluder.
    assert forward[60, 80, 0] > reversed_view[60, 80, 0] + 30
    np.testing.assert_array_equal(forward[60, 5], reversed_view[60, 5])
    np.testing.assert_array_equal(forward[:40], reversed_view[:40])
    depth[60, 80] = 4
    blocked = apply_camera(*level_camera)
    np.testing.assert_array_equal(blocked[60, 80], reversed_view[60, 80])


def test_moving_vehicle_brake_lamps_track_actor_and_preserve_input(level_camera):
    frame, depth, state, cam, k = level_camera
    car = {"kind": "car", "x": 10.4, "y": 2.5, "yaw": 0, "length": 4}

    def render(**edits):
        return apply_camera(frame, depth, dict(state, actors=[dict(car, **edits)]), cam, k)

    tail = render()
    braking = render(brake=True)
    moved = render(brake=True, x=14)
    # Optical Z=8 m, lateral Y=3.2 m, just behind the car's left tail lamp.
    assert braking[60, 48, 0] > tail[60, 48, 0] > moved[60, 48, 0]
    np.testing.assert_array_equal(braking, render(brake=True))
    np.testing.assert_array_equal(moved[60, 48], render(kind="pedestrian")[60, 48])
    np.testing.assert_array_equal(apply_camera(*level_camera), render(kind="pedestrian"))
    alpha = np.ones_like(frame, float)
    original = depth.copy()
    apply_camera(*level_camera, alpha)
    np.testing.assert_array_equal(original, depth)
    assert np.all(frame == 120)


def test_near_vertical_camera_and_invalid_intrinsics(level_camera):
    frame, depth, state, cam, k = level_camera
    state["environment"]["rain"] = 0.75
    cam[:3, :3] = np.diag([1, -1, -1])
    with np.errstate(divide="raise", invalid="raise"):
        im = apply_camera(*level_camera)
        assert im.shape == frame.shape
        np.testing.assert_array_equal(im, apply_camera(*level_camera))
    k[0, 0] = 0
    with pytest.raises(ValueError, match="focal"):
        apply_camera(*level_camera)


def test_active_signal_uses_its_own_height_and_depth(level_camera):
    frame, depth, state, cam, k = level_camera
    signal = {"x": 8.35, "y": 0, "z": 0, "yaw": np.pi, "phase": "red"}
    state["signal"] = signal
    depth[21:36, 78:83] = 8
    red = apply_camera(*level_camera)
    assert red[23, 80, 0] == 255 and red[32, 80, 1] < 50
    signal["phase"] = "green"
    green = apply_camera(*level_camera)
    assert green[23, 80, 0] < 50 and green[32, 80, 1] == 255
    depth[32, 80] = 3
    blocked = apply_camera(*level_camera)
    assert blocked[32, 80, 1] < 50


def test_van_lamps_face_the_camera_and_stay_off_hidden_surfaces(level_camera):
    frame, depth, state, cam, k = level_camera
    car = {
        "kind": "car",
        "model": "van",
        "x": 10.28,
        "y": 0,
        "z": 0,
        "yaw": np.pi,
        "length": 4.8,
        "width": 2.22,
        "height": 2.087,
    }
    state["actors"] = [car]
    depth[45:56, 69:91] = 8
    lamps = apply_camera(*level_camera)
    assert np.all(lamps[52, [73, 86], 0] > 200)
    assert lamps[52, 80, 0] < 50
    depth[52, 73] = 4
    blocked = apply_camera(*level_camera)
    assert blocked[52, 73, 0] < 50
    assert blocked[52, 86, 0] > 200
