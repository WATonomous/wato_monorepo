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
"""New observer proposals may not bridge gaps or reuse already fitted road."""

import numpy as np
import pytest

pytest.importorskip("scipy")
from watosim.survey_gaps import candidates


def test_repeat_pass_and_reserved_section():
    t = np.arange(0, 60, 0.05)
    s = 100 + (t % 30) * 10
    rows = candidates(t, s, np.zeros_like(t), np.column_stack((s, np.zeros_like(t))), [[180, 280]])
    assert len(rows) == 2
    spans = sorted(x["station_m"] for x in rows)
    assert spans[0][1] < 180 and spans[1][0] > 280
    assert rows[0]["estimated_new_m"] > 105
    assert rows == candidates(
        t, s, np.zeros_like(t), np.column_stack((s, np.zeros_like(t))), [[180, 280]]
    )


def test_slow_reverse_or_far_sections_rejected():
    t = np.arange(0, 20, 0.05)
    for s, offset in ((400 - t * 10, 0), (100 + t * 1.5, 0), (100 + t * 10, -5)):
        assert (
            candidates(t, s, np.full_like(t, offset), np.column_stack((s, np.zeros_like(t))), [])
            == []
        )


def test_missing_sweeps_split_candidate():
    t = np.r_[np.arange(0, 12, 0.05), np.arange(12.5, 24, 0.05)]
    s = t * 9.5
    rows = candidates(t, s, np.zeros_like(t), np.column_stack((s, np.zeros_like(t))), [])
    assert len(rows) == 2
    assert all(r["start_s"] > 12.5 or r["start_s"] + r["duration_s"] < 12 for r in rows)
    t[10] = t[9]
    with pytest.raises(ValueError, match="ordered"):
        candidates(t, s, np.zeros_like(t), np.column_stack((s, np.zeros_like(t))), [])


def test_decreasing_stations_keep_source_clock_and_exclude_existing_intervals():
    from watosim.survey_gaps import directional_candidates

    t = np.arange(0, 25, 0.05)
    s = 530.0 - t * 10
    xy = np.column_stack((s, np.zeros_like(t)))
    args = (t, s, np.zeros_like(s), xy, [[360.0, 440.0]], 1000.0)
    assert directional_candidates(*args) == []
    runs = directional_candidates(*args, direction=-1)
    assert len(runs) == 2 and all(r["direction"] == -1 for r in runs)
    for row in runs:
        low, high = row["station_m"]
        assert low < high and (high < 360.0 or low > 440.0)
        assert 530 - row["start_s"] * 10 == pytest.approx(high, abs=0.01)
    for invalid in [0, True, "-1", 2]:
        with pytest.raises(ValueError, match="direction"):
            directional_candidates(*args, direction=invalid)
