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
"""The receiver check counts observed stations without bridging off-route gaps."""

import numpy as np
import pytest

pytest.importorskip("scipy")
from tools.recording_overlap import screen

ROAD = [[0, 0], [2, 0], [2, 2], [0, 2]]


def test_disconnected_receiver_cells():
    result = screen(ROAD, [[0, 0], [2, 2], [100, 100], [2, 2], [0, 0]], [5, 3, 4, 3, 2], 1)
    assert result["fixes"] == 4 and result["nearby_fixes"] == 3
    assert result["visited_cells"] == 2
    assert result["station_intervals_m"] == [[0, 2], [4, 6]]
    assert result["visited_station_m"] == 4
    assert result["circuit_m"] == 8


def test_stationary_and_off_route():
    result = screen(ROAD, [[9, 2], [20, 2]], [2, 32])
    assert result["longest_gap_s"] == 30
    assert result["visited_station_m"] == 0
    assert result["station_intervals_m"] == []
    assert result["closest_sample_m"] == 7
    stopped = screen(ROAD, np.zeros((99, 2)), np.arange(99))
    assert stopped["visited_cells"] == 1


@pytest.mark.parametrize("clock", [[0, 0], [0, np.nan], [0]])
def test_bad_clock(clock):
    with pytest.raises(ValueError):
        screen(ROAD, [[1, 1], [1, 1]], clock)
