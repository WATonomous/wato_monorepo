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

from watosim.live import ACTIONS, CAMERA, FORECAST, SERVICE, STATUS, TOPICS
from watosim.tile_forecast import CELL, THRESHOLD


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


def test_embedded_layout_uses_read_only_panels_and_live_ros_topics():
    path = Path(__file__).resolve().parents[1] / "watosim" / "web" / "foxglove-layout.json"
    layout = json.loads(path.read_text())
    # The embed SDK takes a v1 layout with inline panels. The desktop export
    # above uses panel IDs and a separate configById dictionary.
    assert set(layout) == {"version", "content"} and layout["version"] == 1
    split = layout["content"]
    assert split["type"] == "split" and split["direction"] == "column"
    top, bottom = split["items"]
    assert top["proportion"] > bottom["proportion"] > 0
    cloud, tabs = top["content"], bottom["content"]
    assert tabs["type"] == "tabs"
    assert 0 <= tabs["selectedTabIndex"] < len(tabs["tabs"])
    odom, speed, imu = [tab["content"] for tab in tabs["tabs"]]
    for panel, kind in (
        (cloud, "ThreeDee"),
        (odom, "RawMessages"),
        (speed, "Plot"),
        (imu, "RawMessages"),
    ):
        assert panel["type"] == "panel" and panel["version"] == 1
        assert panel["panelType"] == kind

    scene = cloud["config"]
    assert "publish" not in scene
    assert scene["followTf"] == "base_footprint" and scene["fixedFrame"] == "map"
    topics = scene["topics"]
    assert set(topics) == {"/lidar_cc/velodyne_points", "/watosim/radar", FORECAST}
    for topic in ("/lidar_cc/velodyne_points", "/watosim/radar"):
        assert TOPICS[topic] == "sensor_msgs/PointCloud2" and topics[topic]["visible"]
    overlay = topics[FORECAST]
    assert not overlay["visible"] and overlay["colorField"] == "probability"
    assert overlay["pointShape"] == "cube" and overlay["cubeSize"] == CELL
    assert (overlay["minValue"], overlay["maxValue"]) == (THRESHOLD, 1)
    assert scene["topics"]["/lidar_cc/velodyne_points"]["colorField"] == "z"
    source = odom["config"]["topicPath"]
    assert TOPICS[source] == "nav_msgs/Odometry"
    assert TOPICS[imu["config"]["topicPath"]] == "sensor_msgs/Imu"
    paths = speed["config"]["paths"]
    assert {p["value"] for p in paths} == {
        source + ".twist.twist.linear.x",
        "/vehicle/command/ackermann.drive.speed",
    }
    assert all(p["enabled"] and p["value"].split(".")[0] in TOPICS for p in paths)
