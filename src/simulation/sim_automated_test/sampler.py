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
Turn one scenario config into many, by picking values from allowed ranges.
"""

import copy
import random
import xml.etree.ElementTree as ET

# inputs: 
#    <ego_vehicle x="-24.3" y="-57.8" z="0.6" yaw="0.6" model="vehicle.mini.cooper" rolename="ego_vehicle"/>
#    <other_actor x="10.7" y="-57.4" z="0.0" yaw="0.6" model="vehicle.does_not.exist"/>
#    <goal distance_m="70" radius_m="3" max_bend_deg="3" timeout_s="60"/>
# outputs: these but randomized

# use the existing scenario as a read-only template, and write the variations to a new file.
# dont edit actual file since it would prevent you from backtracking, make a copy instead
# copy over scenario file, just one scenario config for robot tests so can get link
TEMPLATE = "scenario_config.xml"
OUTPUT = "scenario_config_run.xml"

# (element, attribute): (lowest offset, highest offset), added to the template's value
RANGES = {
    ("ego_vehicle", "x"): (-2.0, 2.0),
    ("ego_vehicle", "y"): (-0.3, 0.3),
    ("ego_vehicle", "yaw"): (-2.0, 2.0),
    ("goal", "distance_m"): (-10.0, 10.0),
}


def sample(scenarios, ranges, count, seed):
    """Return `count` variations of each randomized scenario, and the others unchanged."""
    rng = random.Random(seed)
    entries = []
    for scenario in scenarios:
        # checks if scenario is supposed to be randomized or not
        if scenario.get("randomize", "false") != "true":
            entries.append(copy.deepcopy(scenario))
            continue
        for i in range(count):
            variation = copy.deepcopy(scenario)
            variation.set("name", f"{scenario.get('name')}_{i}")
            for (tag, attribute), (low, high) in ranges.items():
                for element in variation.findall(tag):
                    value = float(element.get(attribute)) + rng.uniform(low, high)
                    element.set(attribute, f"{value:.2f}")
            entries.append(variation)
    return entries


def main():
    """Write the sampled scenarios to OUTPUT."""
    template = ET.parse(TEMPLATE).getroot()
    root = ET.Element("scenarios")
    root.extend(sample(template.findall("scenario"), RANGES, count=3, seed=42))
    ET.indent(root)
    ET.ElementTree(root).write(OUTPUT, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()


