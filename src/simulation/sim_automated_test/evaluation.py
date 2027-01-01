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
Summarise a batch of results.

Reports the pass rate per scenario and the criteria that failed most often. Variations made by
sampler.py (straight_line_0, straight_line_1, ...) are counted together as straight_line. A test
that never started has no result file, so it is not counted here.

Usage: python3 evaluation.py RESULT_DIR
"""

import re
import sys
from collections import Counter

from json_result import read_results


def evaluate(results):
    """Return the summary of `results`, as read by json_result.read_results."""
    summary = {}
    for result in results:
        name = re.sub(r"_\d+$", "", result["scenario"])
        group = summary.setdefault(name, {"passed": 0, "total": 0, "failed_criteria": Counter()})
        group["total"] += 1
        group["passed"] += bool(result["success"])
        group["failed_criteria"].update(
            c["name"] for c in result["criteria"] if not c["success"]
        )
    for group in summary.values():
        group["pass_rate"] = group["passed"] / group["total"]
    return summary


def main():
    """Print the summary of one result folder."""
    if len(sys.argv) != 2:
        sys.exit("Usage: python3 evaluation.py RESULT_DIR")
    results = read_results(sys.argv[1])
    if not results:
        sys.exit("No result files found")
    for name, group in evaluate(results).items():
        print(f"{name}: {group['passed']}/{group['total']} passed ({group['pass_rate']:.0%})")
        for criterion, count in group["failed_criteria"].most_common():
            print(f"  {criterion} failed {count}x")


if __name__ == "__main__":
    main()
