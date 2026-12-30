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
"""Editor contract, error handling and recorded-drive identity."""

import json
from threading import Thread
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from watosim.drive import TileDrive
from watosim.play import brand_assets, server, step
from watosim.replay_drive import replay


@pytest.fixture
def session(demo_tile):
    pytest.importorskip("embreex")
    pytest.importorskip("scipy")
    return TileDrive(demo_tile, traffic="reactive", initial_speed=3)


def test_brand_fonts_are_optional_and_restricted_to_known_faces(tmp_path, monkeypatch):
    monkeypatch.setenv("WATOSIM_FONT_DIR", str(tmp_path))
    (tmp_path / "private.otf").touch()
    css, fonts = brand_assets()
    assert not css.strip() and not fonts
    medium = tmp_path / "StyreneA-Medium.otf"
    medium.touch()
    css, fonts = brand_assets()
    assert fonts == {"/fonts/StyreneA-Medium.otf": medium}
    assert b"font-weight:500" in css and b"/fonts/StyreneA-Medium.otf" in css
    assert b"private.otf" not in css


def test_import_does_not_mutate_live_state(demo_tile, session):
    with server(session, 0) as http:
        worker = Thread(target=http.serve_forever, daemon=True)
        worker.start()

        def get(path, body=None):
            req = Request(
                "http://127.0.0.1:" + str(http.server_port) + path,
                data=json.dumps(body).encode() if body is not None else None,
                headers={"Content-Type": "application/json"},
            )
            with urlopen(req, timeout=10) as r:
                return r.read()

        try:
            cfg = json.loads(get("/editor"))
            assert {"cyclist", "commuter", "van", "suv"} <= cfg["models"].keys()
            assert cfg["lane"][0][0] <= session.spawn.x < cfg["lane"][-1][0]
            for path in (
                "workspace.js",
                "foxglove.js",
                "foxglove-sdk.mjs",
                "foxglove-layout.json",
                "cloud.js",
                "plot.js",
                "icons.js",
                "survey.js",
                "survey.css",
                "editor.js",
                "timeline.js",
                "placement.js",
                "recording.js",
                "editor.css",
            ):
                assert len(get("/" + path)) > 300
            assert get("/inter.woff2").startswith(b"wOF2")
            assert get("/wato-mark.png").startswith(b"\x89PNG")
            assert get("/watonomous.png").startswith(b"\x89PNG")
            theme = get("/style.css").decode()
            assert "--accent: #1f5d96" in theme.lower()
            assert "/watonomous.png" in theme and "Styrene A" in theme
            assert "/inter.woff2" in theme
            html = get("/").decode()
            assert "/wato-mark.png" in html and "/style.css" in html
            assert '<script src="https://' not in html
            scene = cfg["presets"]["junction"]
            assert json.loads(get("/validate", scene)) == scene
            world = {
                "version": 2,
                "traffic": cfg["presets"]["dynamic"],
                "environment": cfg["weather_presets"]["dusk"],
            }
            assert json.loads(get("/validate", world)) == world
            with pytest.raises(HTTPError, match="400"):
                get("/validate", {**world, "environment": {"transition": {"start_s": 99}}})
            before = json.loads(get("/experiment.json"))
            assert before["config"] == cfg["config"] and not before["states"]
            with pytest.raises(HTTPError, match="400"):
                get("/validate", {"actors": [{"model": "van", "id": "#bad", "x": 12}]})
            with pytest.raises(HTTPError, match="400"):
                get("/step", {"reset": True, "scene": scene, "sensors": {"camera_hz": 9}})
            assert json.loads(get("/experiment.json")) == before
            get(
                "/step",
                {
                    "reset": True,
                    "scene": scene,
                    "environment": {"rain": 0.5, "visibility": 150},
                    "sensors": {"lidar_hz": 5},
                },
            )
            for _ in range(3):
                get("/step", {"ticks": 10})
            trace = json.loads(get("/experiment.json"))
            assert trace["config"]["traffic"] == scene
            assert trace["config"]["sensors"]["lidar_hz"] == 5
            assert trace["config"]["environment"]["rain"] == 0.5
            assert [r["tick"] for r in trace["states"] if "scan_sha256" in r] == [0, 12, 24]
            assert replay(demo_tile, trace)["verified"]
            result = json.loads(get("/step", {"reset": True, "traffic": "custom"}))
            assert result["traffic"] == "custom" and result["tick"] == 0
            assert not json.loads(get("/experiment.json"))["states"]
        finally:
            http.shutdown()
            worker.join(2)


@pytest.mark.parametrize(
    "field,value",
    [
        ("sensors", {"range_m": True}),
        ("sensors", {"dropout": -1}),
        ("environment", {"rain": 1.1}),
        ("mesh_lidar", 1),
    ],
)
def test_rejects_invalid_settings_before_reset(session, field, value):
    trace = []
    step(session, {"ticks": 2}, trace)
    before = session.config()
    with pytest.raises(ValueError):
        step(session, {"reset": True, "traffic": "off", field: value}, trace)
    assert session.config() == before and len(trace) == session.tick == 2
