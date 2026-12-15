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
"""Optional traffic mode. Actor truth belongs to the simulator, not ego gap control."""

from pathlib import Path

import pytest

pytest.importorskip("scipy")
pytest.importorskip("embreex")
from watosim.lap import LapSession

RING = Path(__file__).resolve().parents[1] / "ring-road"
pytestmark = pytest.mark.skipif(
    not (RING / "ring.npz").is_file(), reason="Requires the full Ring Road network"
)


@pytest.fixture(scope="module")
def road():
    return LapSession(RING)


def launch(road, reverse=False):
    return road.step(
        {"reset": True, "traffic": True, "station": road.map()["start"], "reverse": reverse}
    )


@pytest.mark.parametrize("reverse", (False, True))
def test_circuit_fleet_and_gap(road, reverse):
    initial = launch(road, reverse)
    assert len(initial["actors"]) == 8
    assert initial["following"]["gap"] == pytest.approx(11.5, abs=0.08)
    for _ in range(9):
        after = road.step({"ticks": 60})
    assert after["actors"] != initial["actors"]
    assert not after["contacts"]
    assert after["following"]["scans"] == 91
    assert after["following"]["limited_s"] > 7
    assert after["following"]["action"] == "following"
    assert 5.2 < after["speed"] < 6.2
    assert launch(road, reverse) == initial


def test_circuit_masked_scan_proves_no_actor_oracle(road, monkeypatch):
    launch(road)
    full_scan = road.scanner.capture

    def hide_actors(pose, timestamp, actors):
        assert len(actors) == 8
        return full_scan(pose, timestamp)

    monkeypatch.setattr(road.scanner, "capture", hide_actors)
    missing = launch(road)
    assert len(missing["actors"]) == 8 and missing["following"]["gap"] is None
    for _ in range(5):
        state = road.step({"ticks": 60})
    assert state["speed"] > 7
    assert state["following"]["limited_s"] == 0


def test_circuit_actor_contact_and_reset(road):
    launch(road)
    for _ in range(7):
        state = road.step({"mode": "manual", "ticks": 60, "throttle": 1})
        if state["contacts"]:
            break
    assert state["contacts"] == ["actor:road-1"]
    assert road.step({"ticks": 1}) == state
    with pytest.raises(ValueError):
        road.step({"traffic": False})
    with pytest.raises(ValueError):
        road.step({"reset": True, "traffic": 1})
    clean = road.step({"reset": True, "traffic": False})
    assert "actors" not in clean and "following" not in clean
    assert not clean["contacts"]
