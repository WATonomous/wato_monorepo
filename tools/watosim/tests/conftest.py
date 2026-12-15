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
"""Small, deterministic fixtures for the simulator, independent of capture archives."""

import shutil

import numpy as np
import pytest


@pytest.fixture(scope="session")
def demo_tile(tmp_path_factory):
    pytest.importorskip("scipy")
    pytest.importorskip("pyproj")
    pytest.importorskip("embreex")
    from watosim.demo import build

    tile = tmp_path_factory.mktemp("scene") / "demo"
    build(tile)
    return tile


@pytest.fixture(scope="session")
def forecast_tile(demo_tile, tmp_path_factory):
    from watosim.tile_forecast import _SHAPES

    # Zero residual weights leave the explicit latest-return term intact.
    weights = {k: np.zeros(shape, np.float32) for k, shape in _SHAPES.items()}
    tile = shutil.copytree(demo_tile, tmp_path_factory.mktemp("forecast") / "demo")
    np.savez(tile / "forecast.npz", **weights)
    return tile


@pytest.fixture(scope="session")
def branch_tile(demo_tile, tmp_path_factory):
    torch = pytest.importorskip("torch")
    from watosim.branch_model import ActionForecast, save

    # Exercise alignment and inference without distributing a trained model.
    tile = shutil.copytree(demo_tile, tmp_path_factory.mktemp("branch") / "demo")
    with torch.random.fork_rng(devices=[]):
        torch.manual_seed(42)
        save(ActionForecast(), tile / "action.npz")
    return tile
