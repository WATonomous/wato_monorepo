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
"""Traffic asset geometry in metres. IDs are stable in replays."""


def _item(kind, size, radius, wheelbase, color, atlas=False, lod=45):
    return {
        "kind": kind,
        "size": size,
        "radius": radius,
        "wheelbase": wheelbase,
        "color": color,
        "atlas": atlas,
        "lod": lod,
    }


FLEET = {
    "sedan": _item("car", (4.918214, 1.849120, 1.614012), 0.338682, 2.776, "#205380"),
    "suv": _item("car", (5.332267, 2.333138, 2.077804), 0.440995, 3.26945, "#DBDCD8", True),
    "bus": _item("car", (12.646, 2.882, 3.367), 0.5261, 7.184, "#EEEEED", True, 63),
    "truck": _item("car", (9.071, 2.879, 3.682), 0.5263, 5.449, "#BD2C20", True, 58),
    "van": _item("car", (4.803, 2.220, 2.087), 0.3438, 2.4, "#EEE6D3", True, 43),
    "cyclist": _item("cyclist", (1.804, 0.635, 1.765), 0.341, 1.122, "#386795"),
    "pedestrian": _item("pedestrian", (0.5, 0.57, 1.76), 0.0, 0.0, "#FFAA31"),
    "commuter": _item("pedestrian", (0.5, 0.57, 1.68), 0.0, 0.0, "#8D4040"),
}
