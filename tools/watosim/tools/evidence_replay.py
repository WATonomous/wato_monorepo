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
"""Check both logged forecasters against the same freshly raycast branch targets."""

import argparse
import json
from pathlib import Path

import numpy as np


def _score(hits, truth):
    axes = (0, 1, 3, 4, 5)
    a = hits.sum(axes)
    b = truth.sum(axes)
    c = (hits & truth).sum(axes)
    return {
        "f1": (2 * c / np.maximum(1, a + b)).tolist(),
        "pooled_f1": float(2 * c.sum() / max(1, a.sum() + b.sum())),
    }


def evaluate(folder):
    with (
        np.load(folder / "futures.npz") as main,
        np.load(folder / "alternate.npz") as alternate,
        np.load(folder / "tile_targets.npz") as labels,
    ):
        np.testing.assert_array_equal(main["time_ns"], alternate["time_ns"])
        np.testing.assert_array_equal(main["time_ns"], labels["time_ns"])
        info = json.loads((folder / "imagination.json").read_text())
        if info["actuation_enabled"]:
            raise ValueError("This replay expects an advisory model")
        truth = labels["hits"].astype(bool)
        primary = main["scores"] >= 0.5

        def unpack(k):
            return np.unpackbits(alternate[k], axis=-1, count=int(alternate["width"])).astype(bool)

        alt = unpack("hits")
        points = unpack("point_latest")
        if (
            truth.shape != primary.shape
            or alt.shape != truth.shape
            or points.shape != truth.shape
            or np.count_nonzero(alt != primary) != info["expert_comparison"]["changed_voxels"]
        ):
            raise ValueError("Inconsistent archive")
        scores = {
            info["model"]: _score(primary, truth),
            str(alternate["model"]): _score(alt, truth),
            "point_latest": _score(points, truth),
        }
        return {"anchors": len(truth), "grids": len(truth) * 12, "methods": scores}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    p = parser.parse_args().folder
    result = evaluate(p)
    (p / "comparison.json").write_text(json.dumps(result, indent=2, allow_nan=False))
    print(json.dumps(result, indent=2))
