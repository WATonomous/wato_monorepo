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
"""The interactive loop drives the real vehicle and road, independently of the tile."""

import json
from pathlib import Path

import pytest

pytest.importorskip("scipy")
from watosim.lap import LapSession

RING = Path(__file__).resolve().parents[1] / "ring-road"
pytestmark = pytest.mark.skipif(
    not (RING / "ring.npz").is_file(), reason="Requires the full Ring Road network"
)


@pytest.fixture(scope="module")
def session():
    pytest.importorskip("embreex")
    return LapSession(RING)


def test_lap_map_preserves_support_and_camera_registrations():
    lap = LapSession(RING)
    road = lap.map()
    json.dumps(road, allow_nan=False)
    assert road["length"] == pytest.approx(2629.78, abs=0.05)
    assert road["measured"] == pytest.approx(2612.29, abs=0.05)
    assert len(road["stops"]) == 8
    assert {int(row[-1]) for row in road["sections"]} >= {0, 2, 3}
    manifest = json.loads((RING / "scenes.json").read_text())
    strips = [
        json.loads((RING / r["path"] / "scenes.json").read_text())
        for r in manifest.get("strips", [])
    ]
    expected = sum(len(m["scenes"]) for m in [manifest, *strips])
    assert len(road["windows"]) == expected >= 4
    assert all(w["track"][0][3] < w["track"][-1][3] for w in road["windows"])
    direction_by_strip = {
        "main": 1,
        **{r["path"]: r.get("direction", 1) for r in manifest.get("strips", [])},
    }
    assert all(w["direction"] == direction_by_strip[w["strip"]] for w in road["windows"])
    assert lap.vehicle is None


def test_lap_fresh_returns_and_conservative_reset(session):
    initial = session.step(
        {"reset": True, "station": 0, "reverse": False, "conservative": False, "cloud": True}
    )
    json.dumps(initial, allow_nan=False)
    assert len(initial["cloud"]) % 3 == 0 and len(initial["cloud"]) > 300
    assert initial["scan_tick"] == 0
    assert "cloud" not in session.step({"ticks": 5, "cloud": True})
    new = session.step({"ticks": 1, "cloud": True})
    assert new["scan_tick"] == new["tick"] == 6
    count = len(session.scanner.cells)
    extra = session.step({"reset": True, "conservative": True})
    assert extra["tick"] == 0 and extra["conservative"]
    assert len(session.scanner.cells) == count + len(session.map()["disputed"]) > count


def test_lap_rejects_malformed_input_before_moving(session):
    initial = session.step(
        {"reset": True, "station": 0, "reverse": False, "conservative": False, "ticks": 6}
    )
    for packet in [
        None,
        [1],
        {"station": 23},
        {"ticks": True},
        {"ticks": -2},
        {"ticks": 61},
        {"mode": "bad"},
        {"reset": 1},
        {"cloud": "yes"},
        {"reset": True, "station": float("nan")},
        {"steer": 1.02},
        {"ticks": 20, "throttle": float("inf")},
        {"brake": -1},
    ]:
        with pytest.raises(ValueError):
            session.step(packet)
        assert session.step({}) == initial


def test_lap_manual_contact_freezes_clock(session):
    launch = session.map()["start"]
    session.step({"reset": True, "reverse": False, "conservative": False, "station": launch})
    command = {"mode": "manual", "steer": -0.5, "throttle": 1, "ticks": 60}
    after = session.step(command)
    assert after["speed"] > 1 and after["steering"] < 0
    hit = session.step(command)
    assert "road_edge" in hit["contacts"]
    assert session.step(command) == hit
    restart = session.step({"reset": True})
    assert not restart["contacts"]
    assert restart["tick"] == restart["progress"] == 0


def test_lap_autonomous_stop_and_manual_miss(session):
    for auto in (True, False):
        session.step({"reset": True, "station": 10, "reverse": False, "conservative": False})
        holding = False
        for _ in range(5 if auto else 3):
            state = session.step({"ticks": 60, "mode": "auto" if auto else "manual", "throttle": 1})
            assert not state["contacts"]
            holding |= state["holding"]
        assert holding == auto
        assert state["stopped"] == int(auto)
        assert state["missed"] == int(not auto)


@pytest.mark.parametrize("reverse", (False, True))
def test_lap_drives_both_lanes_across_the_seam(session, reverse):
    road = session.map()
    session.step(
        {"reset": True, "station": road["start"], "reverse": reverse, "conservative": False}
    )
    for _ in range(430):
        state = session.step({"ticks": 60})
        assert not state["contacts"]
        if state["completed"]:
            break
    assert state["completed"] == 1
    assert state["stopped"] == len(road["stops"])
    assert state["missed"] == 0
    assert road["length"] <= state["progress"] < road["length"] + 9
    assert abs(state["station"] - road["start"]) < 9
    # The next stop must remain scheduled after wrapping the divider.
    assert 0 < state["next_stop"] < road["length"]
