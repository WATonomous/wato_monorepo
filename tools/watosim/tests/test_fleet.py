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
"""Fleet, coupled optical and WebGL geometry and phase tests."""

import base64
import json

import numpy as np
import pytest
from PIL import Image

from watosim.actor_render import _pose, mesh_bytes, overlay_actors, signal_actors
from watosim.cycle_asset import cycle_model
from watosim.fleet import FLEET
from watosim.reality_view import chase_pose
from watosim.traffic_cars import NAMES, ROOT, geometry, load_car, pose, vertex_buffer


def actor(key):
    item = FLEET[key]
    length, width, height = item["size"]
    return {
        "model": key,
        "kind": item["kind"],
        "x": 14.0,
        "y": 0.0,
        "z": 0.0,
        "yaw": 0.0,
        "phase": 0.0,
        "vx": 5.0,
        "vy": 0.0,
        "length": length,
        "width": width,
        "height": height,
        "color": item["color"],
    }


@pytest.mark.parametrize("key", NAMES)
def test_fleet_lod_and_uv(key):
    full, far = load_car(key), load_car(key + "-far")
    assert len(far["triangles"]) < 0.6 * len(full["triangles"])
    for d in [full, far]:
        np.testing.assert_allclose(d["size"], FLEET[key]["size"], atol=2e-5)
        np.testing.assert_allclose(d["hubs"], full["hubs"])
        assert np.isfinite(d["normals"]).all()
        assert np.all(np.ptp(d["wheel"][d["triangles"]], axis=1) == 0)
        assert np.any(d["material"] == 5)
    if FLEET[key]["atlas"]:
        assert np.min(full["uv"]) >= 0 and np.max(full["uv"]) <= 1
        with Image.open(ROOT / (key + "-atlas.jpg")) as tex:
            tex.verify()
    assert len(vertex_buffer(key + "-far")) == 16 + len(far["triangles"]) * 3 * 64


@pytest.mark.parametrize("key", NAMES)
def test_steering_and_sprung_mass_do_not_steer_rear_axle(key):
    a = actor(key)
    xyz, _, model = geometry(a)
    steered = geometry(dict(a, steer=0.4))[0]
    rear = model["wheel"] > 2
    front = (model["wheel"] > 0) & ~rear
    np.testing.assert_array_equal(xyz[rear], steered[rear])
    assert np.max(np.abs(xyz[front] - steered[front])) > 0.04
    sprung = geometry(dict(a, heave=-0.03, pitch=0.02, roll=0.02))[0]
    np.testing.assert_array_equal(xyz[rear | front], sprung[rear | front])
    assert np.max(np.abs(xyz[~(rear | front)] - sprung[~(rear | front)])) > 0.025
    eye = np.zeros(3)
    off, on = [pose(dict(a, brake=b), eye)[2] for b in [False, True]]
    mask = model["material"] == 5
    assert on[: len(mask)][mask, 0].mean() > off[: len(mask)][mask, 0].mean() + 60
    np.testing.assert_array_equal(on[: len(mask)][~mask], off[: len(mask)][~mask])


def test_cycle_and_commuter():
    cycle = actor("cyclist")
    orig = _pose(cycle)[0]
    after = _pose(dict(cycle, phase=np.pi, cadence=np.pi))[0]
    _, end = cycle_model()[3]
    assert (orig[:end, 2] - after[:end, 2]).max() > 0.6
    assert (orig[end:, 0] - after[end:, 0]).max() > 0.25
    assert np.isfinite(after).all()
    np.testing.assert_allclose(
        _pose(dict(cycle, phase=np.pi * 2, cadence=np.pi * 2))[0], orig, atol=1e-8
    )
    assert len(_pose(actor("commuter"))[0]) != len(_pose(actor("pedestrian"))[0])


def test_articulated_wire_format_matches_optical():
    compact = mesh_bytes(compact=True)
    assert len(compact) < len(mesh_bytes())
    library = json.loads(compact)
    for key in ("pedestrian", "commuter", "cyclist"):

        def decode(s):
            return np.frombuffer(base64.b64decode(s), dtype="<i2")

        asset = library[key]
        rest = decode(asset["rest"]).reshape(-1, 3).copy()
        ids = decode(asset["changed"])
        rest[ids] = decode(asset["motion"]).reshape(asset["frameCount"] - 1, len(ids), 3)[0]
        a = actor(key)
        points, faces, _ = _pose(a)
        np.testing.assert_allclose(points - [a["x"], 0.0, 0.0], rest / 5000.0, atol=0.00011)
        np.testing.assert_array_equal(faces, decode(asset["indices"]).reshape(-1, 8)[:, :3])


def test_signal_phase_and_static_depth():
    pytest.importorskip("embreex")
    cam = chase_pose([0, 0, 0], 0, 0, 0, 1.6)
    k = np.array([[445, 0, 320], [0, 445, 180], [0, 0, 1]])
    blank = np.full((360, 640, 3), 110, dtype=np.uint8)
    signal = {
        "x": 10.0,
        "y": -2.0,
        "z": 0.0,
        "yaw": np.pi,
        "phase": "red",
        "stop_x": 8.0,
        "stop_y": 0.0,
        "stop_z": 0.0,
    }
    assert len(signal_actors(signal)) == 2
    red = overlay_actors(blank, cam, k, [], signal=signal)
    green = overlay_actors(blank, cam, k, [], signal=dict(signal, phase="green"))
    assert (red[:, :, 0] > 249).sum() > (green[:, :, 0] > 249).sum()
    assert (green[:, :, 1] > 240).sum() > (red[:, :, 1] > 240).sum()
    np.testing.assert_array_equal(
        overlay_actors(blank, cam, k, [], np.ones((360, 640)), signal), blank
    )


@pytest.mark.parametrize("key", NAMES)
def test_vehicle_indexed_wire_format(key):
    packed = vertex_buffer(key, compact=True)
    legacy = vertex_buffer(key)
    assert len(packed) < len(legacy)
    header = np.frombuffer(packed, "<f4", count=4)
    size = int(np.frombuffer(packed, "<u4", count=1, offset=16)[0])
    vertices = np.frombuffer(packed, "<f2", count=16 * size, offset=20).reshape(-1, 16)
    indices = np.frombuffer(packed, "<u4", offset=20 + 32 * size)
    assert -header[3] == len(indices)
    expanded = np.empty(vertices.shape, dtype="f")
    expanded[:, :6] = vertices[:, :6]
    expanded[:, 8:] = vertices[:, 8:]
    expanded[:, 6:8] = vertices.view("<u2")[:, 6:8].astype("f") / 65535.0
    expected = np.frombuffer(legacy, "<f4", offset=16).reshape(-1, 16)
    np.testing.assert_allclose(expanded[indices], expected, atol=0.002)
    np.testing.assert_allclose(expanded[indices, 6:8], expected[:, 6:8], atol=0.000008)


def test_output_depth_replaces_only_exposed_pixels():
    pytest.importorskip("embreex")
    cam = chase_pose([0, 0, 0], 0, 0, 0, 1.6)
    k = np.array([[445, 0, 320], [0, 445, 180], [0, 0, 1]])
    image = np.zeros((360, 640, 3), np.uint8)
    z = np.full(image.shape[:2], 78.0, np.float32)
    z[:, 320:] = 1.0
    out = z.copy()
    overlay_actors(image, cam, k, [actor("suv")], z, output_depth=out)
    np.testing.assert_array_equal(out[:, 320:], z[:, 320:])
    assert np.count_nonzero((out[:, :320] > 10) & (out[:, :320] < 17)) > 500
    assert out[0, 0] == 78.0
    assert np.all(z[:, :320] == 78.0)
