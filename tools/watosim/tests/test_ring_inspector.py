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
"""The standalone inspector must preserve per-cell evidence from a matching mesh."""

import base64
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("scipy")

from watosim.ring_network import RingNetwork

ROOT = Path(__file__).resolve().parents[1]
TILE = ROOT / "ring-road"
pytestmark = pytest.mark.skipif(
    not (TILE / "ring.npz").is_file(), reason="Requires the full Ring Road network"
)


def inspector():
    spec = importlib.util.spec_from_file_location("inspector", ROOT / "tools/ring_inspector.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_snapshot_represents_mesh(tmp_path):
    page = inspector().generate(TILE, tmp_path / "map.html").read_text()
    assert "<script src=" not in page and "fetch(" not in page
    assert "default-src 'none'" in page
    data = json.loads(
        page.split('<script id="network" type="application/json">')[1].split("</script>")[0]
    )
    network = RingNetwork.load(TILE)

    def array(key, dtype):
        return np.frombuffer(base64.b64decode(data[key]), dtype=dtype)

    np.testing.assert_array_equal(array("evidence", "u1"), network.evidence.ravel())
    np.testing.assert_array_equal(array("source", "<u4"), network.source.ravel())
    np.testing.assert_array_equal(array("station", "<f8"), network.route.s)
    np.testing.assert_allclose(array("xy", "<f4"), network.xy.ravel(), atol=0.0001)
    np.testing.assert_allclose(array("z", "<f4"), network.z.ravel())
    np.testing.assert_allclose(
        (array("obstacles", "<i2") + 0.5) * data["edge"], network.obstacles.ravel(), atol=0.0001
    )
    np.testing.assert_array_equal(array("support", "<u4"), network.obstacle_support)
    assert sum(data["levels"]) == pytest.approx(network.length)
    assert sum(stop["main"] for stop in data["stops"]) == 8
    assert len(data["stops"]) == 10


def test_snapshot_rejects_mismatched_transfer(tmp_path):
    report = json.loads((TILE / "ring.json").read_text())
    report["obstacle_cells"] += 1
    (tmp_path / "ring.json").write_text(json.dumps(report))
    (tmp_path / "ring.npz").write_bytes((TILE / "ring.npz").read_bytes())
    with pytest.raises(ValueError, match="ring.json"):
        inspector().generate(tmp_path, tmp_path / "map.html")
    assert not (tmp_path / "map.html").exists()
