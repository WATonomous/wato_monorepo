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
"""Portable editor scenes round-trip timed weather without changing traffic v1."""

import json

import pytest

from watosim.cli import execute, parser
from watosim.conditions import WEATHER_PRESETS, weather_profile
from watosim.reactive import validate, validate_scene_file


@pytest.fixture
def scene():
    return {
        "version": 2,
        "traffic": {
            "version": 1,
            "seed": 7,
            "actors": [{"id": "lead", "model": "sedan", "x": 50}],
            "signal": {"red": 8},
        },
        "environment": {
            "rain": 0.25,
            "transition": {"start_s": 1, "duration_s": 3, "twilight": 0.8},
        },
    }


def test_nested_scene_normalizes_detaches_and_preserves_legacy(scene):
    saved = validate_scene_file(scene)
    assert validate_scene_file(json.loads(json.dumps(saved))) == saved
    assert saved["traffic"] == validate_scene_file(scene["traffic"]) == validate(scene["traffic"])
    assert saved["environment"] == weather_profile(scene["environment"])
    assert saved["environment"]["transition"]["rain"] == 0.25
    assert validate_scene_file({"actors": []})["version"] == 1
    saved["traffic"]["actors"][0]["x"] = 60
    saved["environment"]["transition"]["twilight"] = 1
    assert scene["traffic"]["actors"][0]["x"] == 50
    assert scene["environment"]["transition"]["twilight"] == 0.8


def test_scene_validation_rejects_unexpected_or_incomplete_wrappers(scene):
    for missing in scene:
        with pytest.raises(ValueError):
            validate_scene_file({key: value for key, value in scene.items() if key != missing})
    for change in (
        {"version": 2.0},
        {"version": 3},
        {"sensors": {}},
        {"traffic": scene},
        {"traffic": {"actors": [], "version": 2}},
        {"environment": None},
        {"environment": {"rain": 1.2}},
        {"environment": {"transition": {"duration_s": 1}}},
    ):
        with pytest.raises(ValueError):
            validate_scene_file({**scene, **change})
    with pytest.raises(ValueError):
        validate(scene)


def test_drive_scene_uses_embedded_profile_until_explicit_override(tmp_path, demo_tile, scene):
    source = tmp_path / "scene.json"
    override = tmp_path / "weather.json"
    override.write_text("{}")
    for name, document, args, expected in (
        ("embedded", scene, [], scene["environment"]),
        ("preset", scene, ["--weather", "fog"], WEATHER_PRESETS["fog"]),
        ("fixed", scene, ["--rain", "0"], {"rain": 0}),
        ("file", scene, ["--weather-file", str(override)], {}),
        ("legacy", scene["traffic"], [], {}),
    ):
        source.write_text(json.dumps(document))
        out = tmp_path / name
        cmd = [
            "drive",
            str(demo_tile),
            "--seconds",
            "0.1",
            "--scene",
            str(source),
            "--out",
            str(out),
        ]
        execute(parser().parse_args([*cmd, *args]))
        config = json.loads((out / "config.json").read_text())
        assert config["traffic"] == validate(scene["traffic"])
        assert config["environment"] == weather_profile(expected)
