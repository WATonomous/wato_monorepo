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
"""Exercise the fresh-checkout example through the same paths as the viewer."""

from io import BytesIO
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from watosim.demo import build
from watosim.web_scene import WebScene


def test_refuses_to_replace_existing_tile(tmp_path):
    marker = tmp_path / "terrain.npz"
    marker.write_bytes(b"keep me")
    with pytest.raises(FileExistsError, match="new directory"):
        build(tmp_path)
    assert marker.read_bytes() == b"keep me"


def test_demo_viewer_assets(demo_tile):
    scene = WebScene(demo_tile)
    count = scene.meta["count"]
    # The WebGL texture uses 12 float32 values per splat in padded rows of 1024.
    assert count > 0
    assert len(scene.get("/scene")) == ((count + 1023) // 1024) * 1024 * 12 * 4
    for route in ("/surface.jpg", "/confidence", "/eve.png", "/shadow.png"):
        with Image.open(BytesIO(scene.get(route))) as image:
            if route.endswith(".png"):
                source = Path(__file__).resolve().parents[1] / "watosim" / "assets" / route[1:]
                assert scene.get(route) == source.read_bytes()
                assert image.size == (1600, 900)
                assert image.getchannel("A").getbbox()
            else:
                surface = scene.meta["surface"]
                assert image.size == (surface["width"], surface["height"])


def test_demo_starts_with_crossing_signal_and_lidar(demo_tile):
    from watosim.drive import TileDrive

    sim = TileDrive(demo_tile, traffic="junction")
    state = sim.state()
    assert state["signal"]["phase"] == "red"
    assert state["x"] < state["signal"]["stop_x"] < state["signal"]["cross_x"] < sim.finish
    assert not state["contacts"]
    points = sim.last_scan.points
    assert np.isfinite(points).all()
    assert np.any(points[:, 2] > 1)
    assert np.any(np.abs(points[:, 2]) < 0.01)
