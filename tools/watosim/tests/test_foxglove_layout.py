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
import json
from pathlib import Path

from watosim.live import ACTIONS, CAMERA, SERVICE, STATUS, TOPICS


def test_layout_only_references_actual_channels_and_services():
    path = Path(__file__).resolve().parents[1] / "foxglove" / "WATOSim-Live.json"
    layout = json.loads(path.read_text())

    def leaves(node):
        if isinstance(node, str):
            return [node]
        assert 0 < node["splitPercentage"] < 100
        assert node["direction"] in {"row", "column"}
        return leaves(node["first"]) + leaves(node["second"])

    configs = layout["configById"]
    assert sorted(leaves(layout["layout"])) == sorted(configs)
    actions = []
    for panel, config in configs.items():
        kind = panel.split("!")[0]
        if kind == "CallService":
            assert config["serviceName"] == SERVICE
            action = json.loads(config["requestPayload"])["action"]
            assert action in ACTIONS
            actions.append(action)
        elif kind == "Image":
            assert config["imageMode"]["imageTopic"] == CAMERA
        elif kind == "RawMessages":
            assert config["topicPath"] == STATUS
        elif kind == "Plot":
            assert all(series["value"].split(".")[0] in TOPICS for series in config["paths"])
        elif kind == "3D":
            assert set(config["topics"]).issubset(TOPICS)
        else:
            raise AssertionError(kind)
    assert sorted(actions) == ["pause", "play", "step"]
