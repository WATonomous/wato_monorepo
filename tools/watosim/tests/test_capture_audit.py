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
"""The main blind interval often straddles Ring Road's station origin."""

import pytest

from tools.capture_audit import complement, record


def test_gap_over_zero_is_counted_once():
    gaps = complement(100, [[14, 24], [30, 82]])
    assert gaps == [
        {"start_m": 82, "end_m": 14, "wraps": True, "span_m": 32},
        {"start_m": 24, "end_m": 30, "wraps": False, "span_m": 6},
    ]
    assert record(100, [[0, 40], [40, 100]])["gaps"] == []
    assert record(100, [])["gaps"][0]["span_m"] == 100


@pytest.mark.parametrize("spans", [[[9, 7]], [[0, 4], [3, 6]], [[-3, 4]], [[5, 11]]])
def test_corrupt_coverage_rejected(spans):
    with pytest.raises(ValueError):
        record(10, spans)
