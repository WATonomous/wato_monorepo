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
"""Exercise the actual web camera selector on a tiny circuit, without WebGL."""

import json
import shutil
import subprocess
from pathlib import Path

import pytest


@pytest.mark.skipif(not shutil.which("node"), reason="Node.js needed for web module tests")
def test_lap_fades_and_lane_union(tmp_path):
    web = Path(__file__).resolve().parents[1] / "watosim/web"
    # Use file imports instead of the simulator's root-relative HTTP routes.
    (tmp_path / "package.json").write_text('{"type":"module"}')
    for name in ("actors.js", "vehicle.js", "view.js", "lap_view.js"):
        module = (web / name).read_text()
        for quote in ("'", '"'):
            module = module.replace(f"from {quote}/", f"from {quote}./")
        (tmp_path / name).write_text(module)
    script = """
        import {measureLapSupport} from "./lap_view.js";
        const road = {
            length: 400, width: 4, windows: [],
            sections: [[0,0],[100,0],[100,100],[0,100]].map(([x,y],i) =>
                [100*i,x,y,0,1,0,0,0,0,0,2]),
        };
        const strip = (direction) => ({
            tile: direction + 1, direction, scale: 1,
            transform: [[1,0,0,0],[0,1,0,0],[0,0,1,0]],
            track: Array.from({length:81}, (_,i) => [i+10,-2*direction,0,i+10]),
        });
        const empty = measureLapSupport(road);
        road.windows.push(strip(1));
        const forward = measureLapSupport(road);
        road.windows.push(strip(-1));
        const both = measureLapSupport(road);
        console.log(JSON.stringify({empty,forward,both}));
    """
    result = subprocess.run(
        ["node", "--input-type=module", "-e", script],
        cwd=tmp_path,
        check=True,
        capture_output=True,
        text=True,
        timeout=30,
    )
    reports = json.loads(result.stdout)
    for mode in ("roof", "chase"):
        assert reports["empty"][mode]["either"]["mesh_only_m"] == 400
        assert reports["forward"][mode]["decreasing"]["mesh_only_m"] == 400
        for lane in ("increasing", "decreasing"):
            totals = reports["both"][mode][lane]
            assert totals["opaque_m"] == 72
            assert totals["transition_m"] == 8
            assert totals["mesh_only_m"] == 320
            assert totals["integrated_fade_m"] == pytest.approx(76)
    # The two locations in each direction correspond to the same divider interval.
    # A roof camera's small longitudinal offset can shift the union by one bin.
    assert 72 <= reports["both"]["roof"]["either"]["opaque_m"] <= 72.5
