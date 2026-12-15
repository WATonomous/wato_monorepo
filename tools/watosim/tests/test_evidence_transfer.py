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
"""A separate analysis must leave release scoring and measured splits intact."""

import numpy as np
import pytest

from watosim.evidence_transfer import (
    slices,
)


def test_transfer_thinning_excludes_shared_packets_and_speed_slices_partition_data():
    ns = np.array([[0, 2, 5], [3, 4, 6], [5, 8, 10], [6, 9, 12], [13, 14, 18]])
    groups = slices(ns, np.array([0, 0.25, 0.3, 5, 6]))
    np.testing.assert_array_equal(groups["disjoint"], [True, False, False, True, True])
    np.testing.assert_array_equal(
        np.stack([groups[k] for k in ("stopped", "slow", "faster")]).sum(0), np.ones(5)
    )
    assert [int(groups[k].sum()) for k in ("stopped", "slow", "faster")] == [2, 2, 1]
    with pytest.raises(ValueError):
        slices(ns, np.array([0, -1, 0, 0, 0]))


def test_motion_selection_uses_nearby_pose_only_and_earliest_tie():
    from watosim.evidence_motion import select

    t = np.arange(0, 120, 0.05)
    path = np.stack((t, 2 * t, np.zeros_like(t)), axis=1)
    axis = np.stack((np.arange(240), np.zeros(240)), axis=1)
    picked = select(path, axis)
    assert picked["offset_s"] == 41
    assert picked["moving_near_road_s"] == 39
    # Interpolation over a long gap must not count as sustained motion.
    retained = (t < 5) | (t > 115)
    with pytest.raises(ValueError, match="Too little"):
        select(path[retained], axis)
    path[:, 2] = 9
    with pytest.raises(ValueError, match="Too little"):
        select(path, axis)
    path[:, 1:] = 0
    with pytest.raises(ValueError, match="Too little"):
        select(path, axis)


def test_motion_offset_cannot_substitute_for_original_training_or_test(tmp_path):
    from watosim.evidence_data import extract
    from watosim.field_data import _source

    for role in ("fit", "score", "corners"):
        with pytest.raises(ValueError, match="original split"):
            extract(tmp_path / "file", tmp_path, role, offset_s=140)
    with pytest.raises(ValueError, match="independent"):
        _source(tmp_path / "file", offset_s=20)
