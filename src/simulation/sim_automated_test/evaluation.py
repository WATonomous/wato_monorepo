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

Reports the pass rate per scenario, the criteria that failed most often, and the sampled values
of each failed test. Variations made by sampler.py (straight_line_0, straight_line_1, ...) are
counted together as straight_line.

The results are compared with the config that the batch ran. A test in the config without a
result file never started, and counts as not passed.

Usage: python3 evaluation.py RESULT_DIR [--config FILE]
"""

import argparse
import re
import sys
import xml.etree.ElementTree as ET
from collections import Counter

from json_result import read_results
from sampler import OUTPUT, RANGES, sampled_values

NOT_STARTED = "no result file"


def evaluate(scenarios, results):
    """
    Return the summary of `results`, as read by json_result.read_results.

    `scenarios` are the config's scenario elements. Every one of them is counted at least once.
    """
    by_name = {scenario.get("name"): [] for scenario in scenarios}
    for result in results:
        if result["scenario"] not in by_name:
            raise ValueError(
                f"{result['scenario']} has a result, but is not in the config"
            )
        by_name[result["scenario"]].append(result)

    summary = {}
    for scenario in scenarios:
        name = scenario.get("name")
        group = summary.setdefault(
            re.sub(r"_\d+$", "", name),
            {"passed": 0, "total": 0, "failed_criteria": Counter(), "failures": []},
        )
        # A test that ran more than once has more than one result.
        for result in by_name[name] or [None]:
            group["total"] += 1
            if result and result["success"]:
                group["passed"] += 1
                continue
            failed = (
                [c["name"] for c in result["criteria"] if not c["success"]]
                if result
                else [NOT_STARTED]
            )
            group["failed_criteria"].update(failed)
            group["failures"].append((name, failed, sampled_values(scenario, RANGES)))
    for group in summary.values():
        group["pass_rate"] = group["passed"] / group["total"]
    return summary


def main():
    """Print the summary of one result folder."""
    parser = argparse.ArgumentParser(description="Summarise a batch of results.")
    parser.add_argument("result_dir")
    parser.add_argument(
        "--config", default=OUTPUT, help="the config that the batch ran"
    )
    args = parser.parse_args()

    root = ET.parse(args.config).getroot()
    try:
        summary = evaluate(root.findall("scenario"), read_results(args.result_dir))
    except ValueError as error:
        sys.exit(f"{args.config} is not the config of this batch: {error}")

    print(f"Config: {args.config}, seed {root.get('seed', 'not set')}")
    for name, group in summary.items():
        print(
            f"{name}: {group['passed']}/{group['total']} passed ({group['pass_rate']:.0%})"
        )
        for criterion, count in group["failed_criteria"].most_common():
            print(f"  {criterion}: {count}x")
        for test, failed, values in group["failures"]:
            sampled = ", ".join(f"{key} {value}" for key, value in values.items())
            print(f"  {test} ({', '.join(failed)}): {sampled}")


if __name__ == "__main__":
    main()
