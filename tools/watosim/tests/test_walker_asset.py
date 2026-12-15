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
"""Geometry and gait checks for the shared walking adult."""

import numpy as np

from watosim.walker_asset import walker_model


def test_walker_geometry_contract():
    frames, faces, size = walker_model()
    assert frames.shape[0] == 17 and frames.shape[2] == 3
    np.testing.assert_allclose(size, [0.50, 0.57, 1.76])
    assert np.isfinite(frames).all()
    assert faces.shape[1] == 8 and np.issubdtype(faces.dtype, np.integer)
    indices = faces[:, :3]
    assert indices.min() == 0 and indices.max() == frames.shape[1] - 1
    assert (faces[:, 3] > 0).any() and (faces[:, 3] == 0).any()
    solid = np.unique(indices[faces[:, 7] == 255])
    shade = np.unique(indices[faces[:, 7] < 255])
    assert frames[:, shade, 2].max() < 0
    assert frames[:, solid, 2].min() == 0
    assert frames[0, solid, 2].max() == size[2]
    for vertices in frames:
        a, b, c = vertices[indices].transpose(1, 0, 2)
        area = np.linalg.norm(np.cross(b - a, c - a), axis=1)
        assert area.min() > 1e-9


def test_every_stance_has_a_stationary_foot():
    frames, _, _ = walker_model()
    rest = frames[0]
    # Test both half-strides, including the wrap through the end of the frame array.
    for sign, start in [(1, 4), (-1, 12)]:
        sole = (rest[:, 1] * sign > 0) & (rest[:, 2] == 0)
        assert sole.sum() > 4
        step = np.arange(start, start + 9)
        points = frames[1 + step % 16][:, sole]
        points[:, :, 0] += 1.36 * step[:, None] / 16
        np.testing.assert_allclose(np.ptp(points, axis=0), 0, atol=0.00002)
        assert points[:, :, 2].max() == 0
        assert frames[1 + (start + 12) % 16, sole, 2].min() > 0.035


def test_swinging_hand_opposes_foot_on_same_side():
    frames, _, _ = walker_model()
    rest = frames[0]
    for side in (-1, 1):
        hand = (rest[:, 1] * side > 0.17) & (rest[:, 2] > 0.66) & (rest[:, 2] < 0.815)
        foot = (rest[:, 1] * side > 0) & (rest[:, 2] == 0)
        motion = frames[5] - frames[13]
        assert motion[hand, 0].mean() * side < -0.25
        assert motion[foot, 0].mean() * side > 0.60
