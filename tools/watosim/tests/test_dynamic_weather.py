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
"""Time-varying weather must agree across controls, sensors and saved drives."""

import json

import pytest

from watosim.conditions import WEATHER_PRESETS, weather, weather_at, weather_profile
from watosim.dynamics import TICK_HZ


def test_weather_timing_inherits_and_interpolates_density():
    profile = weather_profile(
        {
            "rain": 0.2,
            "exposure": 0.5,
            "visibility": 1200,
            "transition": {
                "start_s": 1,
                "duration_s": 2,
                "rain": 0.8,
                "visibility": 100,
                "twilight": 1,
            },
        }
    )
    initial = weather_at(profile, TICK_HZ)
    assert initial == {"rain": 0.2, "visibility": 1200, "exposure": 0.5, "twilight": 0}
    assert weather_at(profile, 0) == initial
    assert weather_at(profile, TICK_HZ * 2) == pytest.approx(
        {"rain": 0.5, "visibility": 2400 / 13, "exposure": 0.5, "twilight": 0.5}
    )
    final = weather_at(profile, 3 * TICK_HZ)
    assert final == {"rain": 0.8, "visibility": 100, "exposure": 0.5, "twilight": 1}
    assert weather_at(profile, 360 * TICK_HZ) == final
    assert weather_profile(profile) == profile
    assert weather_at(weather_profile(), 200) == {"rain": 0, "exposure": 0, "visibility": 2000}
    with pytest.raises(ValueError):
        weather(profile)


@pytest.mark.parametrize(
    "bad",
    [
        None,
        [],
        {},
        {"duration_s": 0},
        {"duration_s": 0.09},
        {"start_s": -1},
        {"start_s": 359, "duration_s": 1.1},
        {"duration_s": True},
        {"start_s": float("nan")},
        {"twilight": 1.1},
        {"twilight": None},
        {"visibility": 19},
        {"rain": float("inf")},
        {"transition": None},
        {"wind": 1},
    ],
)
def test_invalid_targets(bad):
    if bad is None:
        assert weather_profile({"transition": None}) == weather()
        return
    target = {"start_s": 0, "duration_s": 1, **bad} if bad else bad
    with pytest.raises(ValueError):
        weather_profile({"transition": target})


def test_attenuation_restart_and_replay(demo_tile):
    from watosim.drive import TileDrive
    from watosim.play import step
    from watosim.replay_drive import replay

    profile = {"transition": {"start_s": 0, "duration_s": 0.1, "visibility": 20, "rain": 1}}
    sim = TileDrive(demo_tile, environment=profile, seed=43)
    trace = []
    initial = sim.state()["environment"]
    clear_count = len(sim.last_scan.points)
    result = step(sim, {"ticks": 10, "mode": "manual"}, trace)
    assert initial["rain"] == 0 and result["environment"]["rain"] == 1
    assert 0 < len(sim.last_scan.points) < clear_count
    assert "transition" not in result["environment"]
    cfg = sim.config()
    with pytest.raises(ValueError):
        step(sim, {"reset": True, "environment": {"twilight": False}}, trace)
    assert sim.tick == 10 and sim.config() == cfg and len(trace) == 10
    assert replay(demo_tile, trace, cfg)["verified"]
    rows = [json.loads(row) for row in trace]
    rows[3]["environment"]["twilight"] = 0.8
    with pytest.raises(ValueError, match=r"tick 3.environment.twilight"):
        replay(demo_tile, rows, cfg)
    step(sim, {"reset": True}, trace)
    assert not trace and sim.environment == initial
    step(sim, {"ticks": 10, "mode": "manual"}, trace)
    assert [json.loads(row) for row in trace][6] == rows[6]


def test_fixed_and_preset_weather_cli(tmp_path, demo_tile):
    from watosim.cli import execute, parser

    base = ["drive", str(demo_tile), "--seconds", "0.2", "--out"]
    custom = tmp_path / "environment.json"
    custom.write_text(json.dumps(WEATHER_PRESETS["fog"]))
    for key, args in (
        ("fog", ["--weather-file", str(custom)]),
        ("dusk", ["--weather", "dusk"]),
        ("fixed", ["--twilight", "0.75", "--rain", "0.5"]),
    ):
        path = tmp_path / key
        execute(parser().parse_args([*base, str(path), *args]))
        env = json.loads((path / "config.json").read_text())["environment"]
        if key == "fixed":
            assert env["twilight"] == 0.75 and env["rain"] == 0.5
        else:
            assert env == WEATHER_PRESETS[key]
    with pytest.raises(ValueError, match="Choose a weather"):
        execute(parser().parse_args([*base, str(tmp_path), "--rain", "0", "--weather", "fog"]))
