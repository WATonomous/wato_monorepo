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
"""Drive the bidirectional LiDAR regression from a fixed point on Ring Road."""

import argparse
import json
from pathlib import Path

from watosim.lap import LapSession


def trial(tile, reverse):
    run = LapSession(tile)
    run.step({"reset": True, "traffic": True, "station": run.map()["start"], "reverse": reverse})
    lateral = 0.0
    for _ in range(900):
        sample = run.step({"ticks": 60})
        lateral = max(lateral, abs(sample["error"]))
        if sample["completed"] or sample["contacts"]:
            break
    fields = (
        "tick",
        "completed",
        "progress",
        "stopped",
        "missed",
        "contacts",
        "reverse",
        "following",
    )
    status = {key: sample[key] for key in fields}
    status["actor_count"] = len(sample["actors"])
    status["max_one_second_error_m"] = lateral
    status["ok"] = bool(
        sample["completed"] == 1
        and sample["stopped"] == 8
        and not sample["missed"]
        and not sample["contacts"]
        and status["actor_count"] == 8
        and sample["following"]["scans"] == 1 + sample["tick"] // 6
        and sample["following"]["limited_s"] > 0
    )
    return status


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--tile", type=Path, default=Path("ring-road"))
    p.add_argument("--out", type=Path, default=Path("circuit.json"))
    args = p.parse_args()
    results = [trial(args.tile, reverse) for reverse in (False, True)]
    data = json.dumps(results, indent=2, allow_nan=False) + "\n"
    args.out.write_text(data)
    print(data)
    return int(not all(x["ok"] for x in results))


if __name__ == "__main__":
    raise SystemExit(main())
