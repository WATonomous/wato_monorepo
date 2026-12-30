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
"""Analytic visibility sweep on a transparent near surface and opaque rear surface."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from .cpu_view import PreviewScene
from .reality_train import write_cloud


def check(out):
    # Each surface has its mean exactly on the centre ray, so its camera opacity
    # equals its analytically specified peak. The actor is always between them.
    alpha = np.arange(1, 20) / 20
    depths = np.arange(2.25, 10, 0.25)
    rows = []
    with TemporaryDirectory() as folder:
        root = Path(folder)
        write_cloud(
            root / "scene.ply",
            np.array([[0, 0, 2], [0, 0, 10]]),
            np.zeros(2),
            np.zeros((2, 3)),
            np.array([[1, 0, 0, 0]] * 2),
            np.array([[1, 0, 0], [0, 0, 1]]),
        )
        scene = PreviewScene(root / "scene.ply", root)
        k = np.array([[2, 0, 0.5], [0, 2, 0.5], [0, 0, 1.0]])
        for a in alpha:
            scene.p[:, 3] = [a, 0.8]
            for z in depths:
                static, prefix = scene.layers(np.eye(4), k, np.full((1, 1, 4), z))
                measured = float(1 - prefix[0, 0, 0, 3])
                original = float(z <= static[0, 0, 4] + 0.015)
                rows.append([1 - a, original, measured])
    data = np.array(rows)
    mae = np.abs(data[:, 1:] - data[:, :1]).mean(axis=0)
    result = {
        "scene": "Two pixel-centred splats at 2 and 10 m, opaque actor between them",
        "near_opacity": [0.05, 0.95, 0.05],
        "rear_opacity": 0.8,
        "actor_depth_m": [2.25, 9.75, 0.25],
        "combinations": len(data),
        "baseline_visibility_mae": float(mae[0]),
        "layered_visibility_mae": float(mae[1]),
    }
    out.parent.mkdir(exist_ok=True, parents=True)
    out.write_text(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    print(check(parser.parse_args().out))
