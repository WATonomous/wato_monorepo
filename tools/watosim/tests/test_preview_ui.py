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
"""Local viewers should never advertise missing reports or incomplete replay recordings."""

import json
import shutil
from threading import Thread
from urllib.request import urlopen

import pytest

from watosim.drive import TileDrive
from watosim.play import check_scene, server


def test_advertise_only_installed_resources(demo_tile, tmp_path):
    tile = shutil.copytree(demo_tile, tmp_path / "tile")
    with server(TileDrive(tile), 0) as http:
        worker = Thread(target=http.serve_forever, daemon=True)
        worker.start()

        def resources():
            with urlopen(f"http://127.0.0.1:{http.server_port}/meta", timeout=10) as reply:
                return json.load(reply)["resources"]

        try:
            assert resources() == {"links": [], "runs": [], "results": False, "procedural": True}
            reports = tmp_path / "reports"
            run = reports / "eve21" / "junction"
            run.mkdir(parents=True)
            (run / "states.jsonl").write_text("{}\n")
            assert resources()["runs"] == []
            (run / "config.json").write_text("{}")
            (reports / "integration").mkdir()
            (reports / "integration" / "index.html").write_text("<p>Report</p>")
            assert resources() == {
                "links": ["/integration"],
                "runs": ["/eve-junction"],
                "results": False,
                "procedural": True,
            }
        finally:
            http.shutdown()
            worker.join(timeout=3)


def test_drive_pack_diagnostics(demo_tile, tmp_path):
    check_scene(demo_tile)
    with pytest.raises(ValueError, match="Pass the unpacked ring-road folder"):
        check_scene(tmp_path / "not-extracted")
    with pytest.raises(ValueError, match="Omit --forecast"):
        check_scene(demo_tile, forecast=True)
