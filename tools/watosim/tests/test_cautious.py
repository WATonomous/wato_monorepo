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
"""Compare the same simulator seed and sensor model under two planners."""

import json

from watosim.cli import execute, parser


def command(*args):
    return execute(parser().parse_args([str(x) for x in args]))


def test_late_crossing_sweep_and_replay(tmp_path):
    reports = {}
    for policy in ("auto", "cautious"):
        reports[policy] = command(
            "sweep", "crossing", "--out", tmp_path / policy, "--policy", policy, "--shifts", 1
        )
    assert reports["auto"]["contacts"] == 1
    assert reports["cautious"]["contacts"] == 0
    assert reports["cautious"]["runs"][0]["progress_m"] > 35
    episode = tmp_path / "cautious" / "case-000"
    rows = [json.loads(row) for row in (episode / "trace.jsonl").read_text().splitlines()]
    assert any(r["decision"] == "limited_visibility" for r in rows)
    replay = command("replay", episode, "--out", tmp_path / "again")
    assert replay["passed"] and replay["cautious"]


def test_clear_road_matches_baseline(tmp_path):
    def simulate(policy):
        return command(
            "run", "empty", "--policy", policy, "--duration", 2, "--out", tmp_path / policy
        )

    assert simulate("auto")["motion_sha256"] == simulate("cautious")["motion_sha256"]


def test_sweep_changes_time_without_shortening_the_crossing():
    from watosim.scenario import Scenario

    base = Scenario.load("crossing").actors[1]
    shifted = Scenario.load("crossing", actor_shift=2.0).actors[1]
    assert shifted.start == base.start + 2
    assert shifted.stop == base.stop + 2
    assert shifted.at(12).pose == base.at(12).pose
