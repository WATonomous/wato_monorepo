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
"""Contracts for measured-context projection and the advisory-only release decision."""

import numpy as np
import pytest

from watosim.evidence_data import ROLES, project_history, validate
from watosim.evidence_tracks import candidates, features, fit, predict
from watosim.types import Pose


def test_reproject_before_quantization_extends_forward_coverage():
    # A real measurement at 40 m is outside the original anchor grid.
    points = np.array([[40.1, 0.05, 1.0]], dtype="f")
    packets = [(i * 200_000_000, Pose(0, 0, 0, 10), points, None, None) for i in range(3)]
    moves = np.zeros((3, 6))
    moves[:, 0] = [2, 6, 10]
    x = project_history(packets, moves)
    assert x.shape == (3, 12, 36, 72)
    assert x[0].sum() == 0
    np.testing.assert_array_equal(np.argwhere(x[1, :9]), [[1, 18, 68], [4, 18, 68], [7, 18, 68]])
    assert x[1, 10, 18, 68] == pytest.approx(np.log(4) / np.log(17))
    assert x[2, 7, 18, 60] == 1
    assert points[0, 0] == pytest.approx(40.1)


def test_source_window_guard_covers_all_history_and_targets():
    ns = 9_000_000_000 + np.arange(9)[:, None] * 50_000_000 + [0, 400_000_000, 1_600_000_000]
    validate(ns, ROLES["score"]["gap_a"])
    for i, delta in [(0, -1), (2, 4_000_000_000)]:
        bad = ns.copy()
        bad[:, i] += delta
        with pytest.raises(ValueError, match="leaking"):
            validate(bad, ROLES["score"]["gap_a"])
    with pytest.raises(ValueError, match="leaking"):
        validate(ns, ROLES["fit"]["train"])


def test_relative_centre_fit_commutes_with_rigid_frame_changes():
    history = np.random.default_rng(8).normal(size=(20, 6, 2))
    rot = np.array([[0.0, 1.0], [-1.0, 0.0]])
    shift = [5.0, 3.0]
    target = candidates(history)["recent_velocity"]
    coeff = fit(history, target, 0.1)
    np.testing.assert_allclose(features(history @ rot + shift), features(history) @ rot, atol=1e-12)
    np.testing.assert_allclose(
        predict(history @ rot + shift, coeff), predict(history, coeff) @ rot + shift
    )
