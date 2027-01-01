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
Turn one scenario config into many, by adding seeded random offsets to its values.

Only scenarios with randomize="true" are sampled. The others are left out of the output, so a
batch never runs the tests that fail on purpose. Run those from the template.

Usage: python3 sampler.py [--count N] [--seed N] [--scenario NAME ...] [--template FILE]
                          [--output FILE]
"""

import argparse
import copy
import random
import xml.etree.ElementTree as ET

# The template is only read. The variations go to a new file, so the original values stay known.
TEMPLATE = "scenario_config.xml"
OUTPUT = "scenario_config_run.xml"

# (element, attribute): (lowest offset, highest offset), added to the template's value
RANGES = {
    ("ego_vehicle", "x"): (-2.0, 2.0),
    ("ego_vehicle", "y"): (-0.3, 0.3),
    ("ego_vehicle", "yaw"): (-2.0, 2.0),
    ("goal", "distance_m"): (-10.0, 10.0),
    ("lead", "distance_m"): (-5.0, 5.0),
    ("lead", "speed_mps"): (-1.0, 1.0),
    ("lead", "brake"): (-0.2, 0.4),
    ("lead", "trigger_m"): (-3.0, 3.0),
    ("pedestrian", "distance_m"): (-10.0, 10.0),
    ("pedestrian", "speed_mps"): (-0.5, 0.5),
    ("pedestrian", "trigger_m"): (-2.0, 4.0),
    ("blocker", "distance_m"): (-5.0, 5.0),
}


def sample(scenarios, ranges, count, seed):
    """Return `count` variations of each scenario."""
    rng = random.Random(seed)
    entries = []
    for scenario in scenarios:
        for i in range(count):
            variation = copy.deepcopy(scenario)
            variation.set("name", f"{scenario.get('name')}_{i}")
            for (tag, attribute), (low, high) in ranges.items():
                for element in variation.findall(tag):
                    value = float(element.get(attribute)) + rng.uniform(low, high)
                    element.set(attribute, f"{value:.2f}")
            entries.append(variation)
    return entries


def sampled_values(scenario, ranges):
    """Return the values of `scenario` that `sample` varies, as {"element attribute": value}."""
    return {
        f"{tag} {attribute}": element.get(attribute)
        for tag, attribute in ranges
        for element in scenario.findall(tag)
    }


def main():
    """Write the sampled scenarios to the output file."""
    parser = argparse.ArgumentParser(
        description="Sample many scenarios from one config."
    )
    parser.add_argument("--count", type=int, default=10, help="variations per scenario")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument(
        "--scenario", nargs="+", metavar="NAME", help="default: all randomized"
    )
    parser.add_argument("--template", default=TEMPLATE)
    parser.add_argument("--output", default=OUTPUT)
    args = parser.parse_args()
    if args.count < 1:
        parser.error("--count has to be at least 1")

    template = ET.parse(args.template).getroot()
    scenarios = template.findall("scenario[@randomize='true']")
    if args.scenario:
        unknown = set(args.scenario) - {scenario.get("name") for scenario in scenarios}
        if unknown:
            parser.error(f"no randomized scenario named {', '.join(sorted(unknown))}")
        scenarios = [s for s in scenarios if s.get("name") in args.scenario]
    root = ET.Element("scenarios", seed=str(args.seed))
    root.extend(sample(scenarios, RANGES, args.count, args.seed))
    ET.indent(root)
    ET.ElementTree(root).write(args.output, encoding="utf-8", xml_declaration=True)
    print(f"Wrote {len(root)} tests to {args.output} (seed {args.seed})")


if __name__ == "__main__":
    main()
