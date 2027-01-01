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
"""
Play a recorded run back in CARLA.

ScenarioRunner records a run when it gets `--record FOLDER`. The CARLA server reads and writes the
log itself, so the log has to be in `results/`, which both containers share.

The simulation has to be running, because scenario_server is the clock of the replay too.

Usage: python3 replay_log.py LOG --port PORT [--start S] [--duration S] [--info]
"""

import argparse
import os
import sys
from pathlib import Path

import carla

RESULTS = Path(__file__).resolve().parent / "results"


def server_path(log):
    """Return the path of `log` on the CARLA server."""
    root = Path(os.getenv("SCENARIO_RUNNER_ROOT", "/opt/scenario_runner"))
    return str(root / "results" / Path(log).resolve().relative_to(RESULTS))


def main():
    """Play the log back, or print what it holds."""
    parser = argparse.ArgumentParser(description="Play a recorded run back in CARLA.")
    parser.add_argument("log", help="a .log file in results/")
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--start", type=float, default=0.0, help="seconds into the log")
    parser.add_argument(
        "--duration", type=float, default=0.0, help="seconds, 0 is all of it"
    )
    parser.add_argument(
        "--info", action="store_true", help="only print what the log holds"
    )
    args = parser.parse_args()
    if not Path(args.log).is_file():
        sys.exit(f"{args.log} does not exist")
    try:
        path = server_path(args.log)
    except ValueError:
        sys.exit(f"{args.log} is not in {RESULTS}, so the CARLA server cannot read it")

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    if args.info:
        print(client.show_recorder_file_info(path, False))
    else:
        print(client.replay_file(path, args.start, args.duration, 0))


if __name__ == "__main__":
    main()
