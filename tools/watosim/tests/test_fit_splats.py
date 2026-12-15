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
"""CPU training, alpha compositing and static PLY interchange."""

import json

import numpy as np
import pytest
from PIL import Image

from watosim.reconstruct import write_example
from watosim.render import CameraRig
from watosim.splats import GaussianCloud, _read_vertices
from watosim.types import Pose

torch = pytest.importorskip("torch")
training = pytest.importorskip("watosim.fit_splats")


def test_alpha_depth_order_and_gradient():
    # Two coincident splats. Blue is twice as far from the optical centre.
    view = (
        torch.zeros((5, 5, 3)),
        None,
        torch.tensor([[4.0, 0, 2], [0, 4, 2], [0, 0, 1]]),
        torch.zeros(3),
    )
    positions = torch.tensor([[0.0, 0, 4], [0, 0, 2]], requires_grad=True)
    colors = torch.tensor([[0.0, 0, 1], [1, 0, 0]], requires_grad=True)
    opacity = torch.tensor([0.5, 0.5], requires_grad=True)
    scales = torch.full((2, 3), 0.25, requires_grad=True)
    rotations = torch.tensor([[1.0, 0, 0, 0], [1, 0, 0, 0]])
    rgb, alpha = training._render((positions, colors, opacity, scales, rotations), view)
    np.testing.assert_allclose(rgb[2, 2].detach(), [0.5, 0, 0.25])
    assert float(alpha[2, 2].detach()) == pytest.approx(0.75)
    rgb[2, 3].sum().backward()
    for parameter in (positions, colors, opacity, scales):
        assert torch.isfinite(parameter.grad).all() and parameter.grad.abs().max() > 0


def test_cpu_fit_static_mask_holdout_and_ply(tmp_path):
    path = write_example(tmp_path / "pairs")
    out = tmp_path / "small.ply"
    opts = {"width": 64, "max_points": 320, "voxel": 0.28, "steps": 10, "holdout": 1}
    report = training.fit(path, out, preview=tmp_path / "novel.png", **opts)
    with Image.open(tmp_path / "novel.png") as preview:
        assert preview.size == (64, 36) and preview.mode == "RGBA"
        assert np.ptp(np.asarray(preview)[:, :, 3]) > 0
    assert report == json.loads(out.with_suffix(".fit.json").read_text())
    assert report["points"] == 320
    assert report["train_frames"] == report["heldout_frames"] == 1
    assert report["after"]["train_mae"] < report["before"]["train_mae"]
    assert all(0 < p < 1 for p in report["coverage_per_frame"])
    cloud = GaussianCloud.read(out)
    assert np.linalg.eigvalsh(cloud.covariance).min() > 0
    assert np.ptp(cloud.opacity) > 0
    raw = _read_vertices(out)
    assert np.any(raw["scale_0"] != raw["scale_1"])
    assert np.any(raw["rot_1"] != 0)
    image = CameraRig(out, width=64, height=36).capture(Pose(0, 0, 0), (), ())["front"]
    assert image.shape == (36, 64, 3)
    # Changing the held-out RGB must have no effect on seeds or optimizer steps.
    data = json.loads(path.read_text())
    frame = data["frames"][-1]
    altered = path.parent / frame["rgb"]
    Image.new("RGB", (160, 90), (255, 0, 255)).save(altered)
    second = tmp_path / "other.ply"
    changed = training.fit(path, second, **opts)
    # Parallel CPU reductions may differ in the final bits.
    other = _read_vertices(second)
    for field in raw.dtype.names:
        np.testing.assert_allclose(raw[field], other[field], atol=1e-5, rtol=1e-5)
    assert changed["after"]["heldout_mae"] != report["after"]["heldout_mae"]
    with pytest.raises(ValueError, match="training frame"):
        training.fit(path, second, holdout=2)
