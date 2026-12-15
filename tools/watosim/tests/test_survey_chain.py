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
"""Joint camera alignment keeps an exposure on one side of the global split."""

import json

import numpy as np
import pytest

pytest.importorskip("scipy")
from scipy.spatial.transform import Rotation

from watosim.survey_chain import fit_chain


def _chain(root):
    count = 158
    truth = np.repeat(np.eye(4)[None], count, axis=0)
    truth[:, 0, 3] = np.arange(count) * 0.85
    truth[:, :3, :3] = Rotation.from_rotvec(
        [0.195, 2.631, -0.935], degrees=True
    ).as_matrix() @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    cache = root / "reference.npz"
    np.savez(
        cache,
        metadata=json.dumps({"sha256": "c" * 64}),
        camera_ns=np.arange(count, dtype=np.int64) * 100000000,
        names=[f"nn/{i}.jpg" for i in range(count)],
        camera_to_tile=truth,
    )
    windows = []
    for name, begin, end, scale in ((".", 0, 95, 1.02), ("other", 60, count, 0.98)):
        m = truth[begin:end].copy()
        m[:, :3, 3] = (m[:, :3, 3] - m[0, :3, 3]) / scale
        path = root / f"poses{begin}.npz"
        np.savez(
            path,
            names=[f"images/nn/{i}.jpg" for i in range(end - begin)],
            poses=m,
            times=np.arange(end - begin) * 0.1,
        )
        windows.append((name, path, begin * 100000000))
    return windows, cache


def test_metric_scales_keep_common_images_in_the_same_fold(tmp_path):
    windows, cache = _chain(tmp_path)
    for fold in (0, 3):
        fitted = fit_chain(windows, cache, check_fold=fold)
        assert [f["metres_per_unit"] for f in fitted] == pytest.approx([1.02, 0.98])
        assert fitted[1]["time_offset_s"] == pytest.approx(6.0)
        shared = fitted[1]["overlap"]
        assert shared["shared"] == 35 and shared["held_out"] == 7
        assert shared["centre_rmse_m"] < 1e-5
        assert max(f["centre_rmse_m"] for f in fitted) < 1e-5


def test_chain_disallows_crossing_unverified_gaps(tmp_path):
    windows, cache = _chain(tmp_path)
    with pytest.raises(ValueError, match="increasing"):
        fit_chain(windows[::-1], cache)
    with pytest.raises(ValueError, match="fold"):
        fit_chain(windows, cache, check_fold=5)
    windows[1] = ("other", windows[1][1], 9400000000)
    with pytest.raises(ValueError, match="Insufficient shared"):
        fit_chain(windows, cache)


def test_held_out_clock_outlier_cannot_pull_the_model(tmp_path):
    windows, cache = _chain(tmp_path)
    first = windows[0][1]
    with np.load(first) as scene:
        data = dict(scene)
    # Exposure 75 is shared and withheld globally in fold 0.
    data["poses"][75, 0, 3] += 2.0
    np.savez(first, **data)
    with pytest.raises(ValueError, match="common pose"):
        fit_chain(windows, cache)
