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
"""Precomputed, display-only point clouds belong to a specific bundled trace."""

import pytest

from watosim.stack_preview import build, load_preview


def test_no_user_path_or_corrupt_preview(tmp_path):
    assert load_preview(tmp_path, b"", b"") == b"null"
    (tmp_path / "lidar-preview.json.gz").write_bytes(b"bad")
    assert load_preview(tmp_path, b"", b"") == b"null"
    with pytest.raises(ValueError):
        build(tmp_path, "../imported")
