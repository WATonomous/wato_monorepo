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
"""Optical weather on the same actor and environment state as the sensor stream."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from watosim.drive_render import Front, socket_camera
from watosim.weather import image_effects


def test_clear_is_zero_cost_and_exposure_does_not_wrap():
    rgb = np.array([[[0, 127, 255], [2, 180, 210]]], np.uint8)
    z = np.full(rgb.shape[:2], 2.0, np.float32)
    assert image_effects(rgb, None, {}, 0) is rgb
    assert image_effects(rgb, z, {"rain": 0, "visibility": 2000, "exposure": 0}, 0) is rgb
    plus, minus = [image_effects(rgb, z, {"exposure": ev}, 0) for ev in (2.0, -2.0)]
    assert np.all(plus >= rgb) and np.all(minus <= rgb)
    assert plus[0, 1, 2] == 255 and minus[0, 1, 2] < 120
    assert rgb[0, 1, 2] == 210


def test_haze_uses_depth_and_handles_empty_sky():
    rgb = np.zeros((1, 6, 3), np.uint8)
    z = np.array([[1.0, 11.0, 45.0, 180.0, 0.0, np.nan]])
    fog = image_effects(rgb, z, {"visibility": 52}, 0)
    assert np.all(np.diff(fog[0, :4].astype(int), axis=0) > 0)
    np.testing.assert_array_equal(fog[0, 3], fog[0, 4])
    np.testing.assert_array_equal(fog[0, 3], fog[0, 5])
    with pytest.raises(ValueError):
        image_effects(rgb, z, {"visibility": 0}, 0)
    with pytest.raises(ValueError):
        image_effects(rgb, z[:, :-1], {"rain": 0.5}, 0)


def test_rain_replays_at_simulated_time():
    rgb = np.full((240, 320, 3), 140, np.uint8)
    z = np.full(rgb.shape[:2], 10.0, np.float32)
    rain = {"rain": 0.85}
    a = image_effects(rgb, z, rain, 78)
    b = image_effects(rgb, z, rain, 79)
    np.testing.assert_array_equal(a, image_effects(rgb, z, rain, 78))
    assert np.count_nonzero(a != b) > 500
    assert a[190:, 130:181].mean() < a[:51, 130:181].mean() - 10
    assert np.all(rgb == 140) and np.all(z == 10.0)


def test_front_renders_environment_from_state():
    torch = pytest.importorskip("torch")

    def render(pose, k, w, h):
        return (torch.full((h, w, 3), 0.25), torch.ones((h, w, 1)), torch.full((h, w), 30.0))

    sensor = Front.__new__(Front)
    sensor.scene = SimpleNamespace(render=render)
    state = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "tick": 75}
    clear = sensor.frame(state)
    assert clear.shape == (512, 640, 3)
    assert np.all(clear == 64)
    fog = sensor.frame(dict(state, environment={"visibility": 34.0}))
    assert np.all(fog > 150)


def test_socket_preserves_tick_and_environment(monkeypatch):
    import io
    import socket

    calls = []

    class Client:
        def __enter__(self):
            return self

        def __exit__(self, *exc):
            pass

        def connect(self, filename):
            pass

        def settimeout(self, seconds):
            pass

        def sendall(self, data):
            calls.append(json.loads(data))

        def makefile(self, mode):
            return io.BytesIO(bytes(640 * 512 * 3))

    monkeypatch.setattr(socket, "socket", lambda *a: Client())
    state = {
        "x": 0.0,
        "y": 0.0,
        "z": 0.1,
        "yaw": 0.0,
        "tick": 135,
        "environment": {"rain": 0.57, "visibility": 120},
    }
    camera = socket_camera("sensor")
    assert camera(SimpleNamespace(state=lambda: state))["front"].shape == (512, 640, 3)
    assert calls[0]["tick"] == 135 and calls[0]["environment"] == state["environment"]


def test_cpu_preview_does_not_import_torch(monkeypatch):
    import sys

    from watosim.cpu_view import PreviewScene

    def raster(pose, k, w, h):
        pixels = np.zeros((h, w, 5), dtype="f")
        pixels[:, :, :3] = 0.25
        pixels[:, :, 3:] = (1.0, 30.0)
        return pixels

    monkeypatch.setitem(sys.modules, "torch", None)
    scene = PreviewScene.__new__(PreviewScene)
    scene.raster = raster
    sensor = Front.__new__(Front)
    sensor.scene = scene
    state = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "tick": 75}
    assert np.all(sensor.frame(state) == 64)
    assert np.all(sensor.frame(dict(state, environment={"visibility": 34.0})) > 150)


def test_camera_server_survives_disconnected_clients(monkeypatch, tmp_path):
    import io
    from unittest.mock import MagicMock

    from watosim import drive_render

    bad, good = MagicMock(), MagicMock()
    for connection in (bad, good):
        connection.makefile.return_value = io.BytesIO(b"{}\n")
    bad.sendall.side_effect = BrokenPipeError
    server = MagicMock()
    server.__enter__.return_value = server
    server.accept.side_effect = [(bad, None), (good, None), KeyboardInterrupt]
    monkeypatch.setattr(drive_render.socket, "socket", lambda *_: server)
    pixels = np.zeros((1, 1, 3), dtype="u1")
    monkeypatch.setattr(
        drive_render, "Front", lambda _: SimpleNamespace(frame=lambda state: pixels)
    )
    filename = tmp_path / "sensor.sock"
    filename.touch()
    with pytest.raises(KeyboardInterrupt):
        drive_render.serve_sensor(tmp_path, filename)
    bad.sendall.assert_called_once()
    good.sendall.assert_called_once_with(pixels.tobytes())
    assert not filename.exists()
