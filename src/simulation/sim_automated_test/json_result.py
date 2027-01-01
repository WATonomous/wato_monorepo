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
Read the JSON results that ScenarioRunner writes.

ScenarioRunner exits with 0 even when a test fails, and writes no file when a test cannot
start. So this script exits with 1 when a result failed and also when there is no result.

Usage: python3 json_result.py RESULT_DIR
"""

import json
import sys
from pathlib import Path


def read_results(result_dir):
    """Return every result in `result_dir`, oldest first."""
    paths = sorted(Path(result_dir).glob("*.json"), key=lambda p: p.stat().st_mtime)
    return [json.loads(path.read_text(encoding="utf-8")) for path in paths]


def main():
    """Print one line per result."""
    if len(sys.argv) != 2:
        sys.exit("Usage: python3 json_result.py RESULT_DIR")
    results = read_results(sys.argv[1])
    if not results:
        sys.exit("FAIL: no result file, so the test did not start")
    for result in results:
        failed = [c["name"] for c in result["criteria"] if not c["success"]]
        status = "PASS" if result["success"] else f"FAIL ({', '.join(failed)})"
        print(f"{result['scenario']}: {status}")
    sys.exit(not all(result["success"] for result in results))


if __name__ == "__main__":
    main()
