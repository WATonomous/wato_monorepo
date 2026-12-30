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
"""RGB projection and scene-depth occlusion for the construction barrier."""

import numpy as np
import pytest

from watosim.roadblock import overlay

K = np.array([[300, 0, 200], [0, 300, 120], [0, 0, 1]])
CAM = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 1.5], [0, 0, 0, 1]])
BOX = (5, 0, 0, 0.52, 2.45, 1.05)
RGB = np.full((240, 400, 3), 140, np.uint8)
RGB.flags.writeable = False


def test_calibrated_front_face_and_feet():
    image = overlay(RGB, CAM, K, BOX)
    assert image.dtype == np.uint8 and image.shape == RGB.shape
    # At 4.74 m, the near face is 155 px across and extends down to row 215.
    row = image[170]
    changed = np.flatnonzero(np.any(row != RGB[170], axis=1))
    assert abs(changed[0] - 122) <= 1 and abs(changed[-1] - 277) <= 1
    assert np.count_nonzero((row[:, 0] > 220) & (row[:, 1] < 150)) > 60
    assert np.count_nonzero(row.min(axis=1) > 210) > 60
    assert image[212, 145].max() < 50
    # Ground between the feet is shaded and lighter than the rubber feet.
    assert image[212, 145].max() < image[212, 200].min() < 140


def test_scene_depth_occludes_only_the_nearer_pixels():
    depth = np.full(RGB.shape[:2], 9, np.float32)
    depth[:, :200] = 1
    image = overlay(RGB, CAM, K, BOX, depth)
    np.testing.assert_array_equal(image[:, :200], RGB[:, :200])
    np.testing.assert_array_equal(image[:, 200:], overlay(RGB, CAM, K, BOX)[:, 200:])
    # Both stripe pixels share the same optical depth despite different ray lengths.
    depth.fill(4.8)
    assert (overlay(RGB, CAM, K, BOX, depth)[170, 130:270] != 140).all()
    depth.fill(4.6)
    np.testing.assert_array_equal(overlay(RGB, CAM, K, BOX, depth)[170], RGB[170])


@pytest.mark.parametrize("box", [None, (-5, *BOX[1:]), (5, 50, *BOX[2:])])
def test_out_of_view_returns_original_pixels(box):
    np.testing.assert_array_equal(overlay(RGB, CAM, K, box), RGB)


def test_invalid_dimensions():
    with pytest.raises(ValueError, match="positive"):
        overlay(RGB, CAM, K, (*BOX[:5], 0))
