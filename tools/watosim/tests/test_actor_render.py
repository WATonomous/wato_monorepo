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
"""Shared mesh protocol, articulated motion and optical visibility."""

import importlib.util
import json

import numpy as np
import pytest

from watosim.actor_render import _pose, mesh_bytes, overlay_actors

CAR = {
    "id": "lead",
    "kind": "car",
    "x": 11.0,
    "y": 0.0,
    "z": 0.0,
    "yaw": 0.0,
    "length": 4.42,
    "width": 1.82,
    "height": 1.50,
    "vx": 4.0,
    "vy": 0.0,
    "phase": 0.0,
    "color": "#286997",
}
WALKER = {
    "id": "walker",
    "kind": "pedestrian",
    "x": 6.0,
    "y": 0.06,
    "z": 0.0,
    "yaw": np.pi / 2,
    "length": 0.5,
    "width": 0.57,
    "height": 1.76,
    "vx": 0.0,
    "vy": 1.36,
    "phase": 0.25,
    "color": "#FFAA31",
}
RGB = np.full((240, 400, 3), 135, np.uint8)
RGB.flags.writeable = False
CAM = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 1.5], [0, 0, 0, 1]])
K = np.array([[330, 0, 200], [0, 330, 120], [0, 0, 1]])
optical = pytest.mark.skipif(
    importlib.util.find_spec("embreex") is None,
    reason="Optical actor rendering requires watosim[drive]",
)


def test_mesh_protocol_and_metric_extents():
    library = json.loads(mesh_bytes())
    for actor in (CAR, WALKER):
        shape = library[actor["kind"]]
        frames = np.array(shape["frames"]).reshape(len(shape["frames"]), -1, 3)
        faces = np.array(shape["faces"]).reshape(-1, 8)
        assert np.isfinite(frames).all()
        assert faces[:, :3].min() >= 0 and faces[:, :3].max() < frames.shape[1]
        assert (faces[:, 7] == 255).any() and (faces[:, 7] < 255).any()
        world, indices, colors = _pose({**actor, "x": 0, "y": 0, "yaw": 0, "vx": 0, "vy": 0})
        np.testing.assert_allclose(
            world, frames[0] * [actor[k] for k in ("length", "width", "height")] / shape["size"]
        )
        np.testing.assert_array_equal(indices, faces[:, :3])
        solid = world[indices[colors[:, 3] == 255]]
        assert solid[:, :, 2].min() == pytest.approx(0.0, abs=0.004)
        assert solid[:, :, 2].max() == pytest.approx(actor["height"], abs=0.004)
        if actor["kind"] == "car":
            np.testing.assert_allclose(
                np.ptp(solid.reshape(-1, 3), axis=0), [4.42, 1.82, 1.50], atol=0.004
            )


def test_stride_wrap_and_stance():
    def points(phase, vy=1.36):
        return _pose({**WALKER, "phase": phase, "vy": vy})[0]

    np.testing.assert_allclose(points(-0.12), points(2 * np.pi - 0.12))
    np.testing.assert_array_equal(points(0, 0), points(np.pi, 0))
    # Opposite steps exchange feet. The planted sole remains on the road.
    a, b = points(np.pi / 2), points(-np.pi / 2)
    assert np.ptp((a - b)[:, 1]) > 1.0
    for t in np.linspace(0, 2 * np.pi, 21):
        p = points(t)
        assert p[p[:, 2] >= 0, 2].min() < 0.004


def test_grounded_shoe_stays_fixed_while_body_advances():
    soles = []
    for cycle in np.linspace(0.28, 0.72, 15):
        pose = {**WALKER, "y": 1.36 * cycle, "phase": cycle * 2 * np.pi}
        xyz, _, _ = _pose(pose)
        soles.append(xyz[np.isclose(xyz[:, 2], 0), :2].mean(axis=0))
    np.testing.assert_allclose(np.ptp(soles, axis=0), 0, atol=0.0001)


def test_empty_and_behind_camera():
    for actors in ([], [{**CAR, "x": -10}], [{**WALKER, "y": 40}]):
        np.testing.assert_array_equal(overlay_actors(RGB, CAM, K, actors), RGB)


@optical
def test_actor_depth_and_stable_overlap():
    front = overlay_actors(RGB, CAM, K, [WALKER])
    back = overlay_actors(RGB, CAM, K, [CAR])
    image = overlay_actors(RGB, CAM, K, [CAR, WALKER])
    np.testing.assert_array_equal(image, overlay_actors(RGB, CAM, K, [WALKER, CAR]))
    assert image.dtype == np.uint8 and image.shape == RGB.shape
    assert np.count_nonzero((front[:, :, 0] > 170) & (front[:, :, 2] < 80)) > 200
    assert np.count_nonzero(back[:, :, 2] > back[:, :, 0]) > 1000
    # The nearest actor survives an intervening measured return at 7 m.
    depth = np.full(RGB.shape[:2], 7.0, np.float32)
    np.testing.assert_array_equal(overlay_actors(RGB, CAM, K, [CAR, WALKER], depth), front)
    depth[:, :200] = 1
    depth[:, 200:] = np.nan
    partial = overlay_actors(RGB, CAM, K, [CAR, WALKER], depth)
    np.testing.assert_array_equal(partial[:, :200], RGB[:, :200])
    np.testing.assert_array_equal(partial[:, 200:], image[:, 200:])
