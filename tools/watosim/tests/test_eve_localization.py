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
"""Check the native SLAM and controller odometry wiring without requiring ROS."""

import json

from watosim.eve_localization import localization_nodes


def _settings(spec):
    args = spec[-1]
    assert args[::2] == ["-p"] * (len(args) // 2)
    settings = dict(entry.split(":=", 1) for entry in args[1::2])
    assert len(settings) * 2 == len(args)
    return settings


def test_localization_uses_only_measured_data():
    specs = localization_nodes({"spawn": [37.5, -4.6, 0.5]})
    assert specs == localization_nodes({})
    slam, ekf = specs
    assert slam[:4] == ("eidos", "eidos_node", "eidos_node", "/world_modeling")
    assert ekf[:4] == (
        "eidos_transform",
        "eidos_transform_node",
        "eidos_transform_node",
        "/world_modeling",
    )
    graph, local = _settings(slam), _settings(ekf)
    assert graph["factor_plugins"] == "[liso_factor]"
    assert graph["liso_factor.plugin"] == "eidos::LisoFactor"
    assert graph["liso_factor.submap_source"] == "recent_keyframes"
    assert graph["liso_factor.lidar_topic"] == "/lidar/all/points_merged"
    assert graph["liso_factor.imu_topic"] == local["imu_raw.topic"] == "/novatel/oem7/imu/data"
    assert graph["liso_factor.lidar_frame"] == "base_footprint"
    assert graph["liso_factor.imu_frame"] == local["imu_raw.imu_frame"] == "base_footprint"
    assert local["imu_raw.use_orientation"] == "false"
    assert local["imu_raw.use_angular_velocity"] == "true"
    assert "map_sources" not in local


def test_controller_uses_filtered_incremental_odometry():
    graph, local = map(_settings, localization_nodes({}))
    assert local["odom_sources"] == "[liso_odom, imu_raw]"
    assert graph["liso_factor.odometry_incremental_topic"] == local["liso_odom.topic"]
    assert local["liso_odom.topic"] == "/world_modeling/liso/odometry_incremental"
    for field, enabled in (("pose", {2, 3, 4}), ("twist", {3, 4})):
        mask = json.loads(local[f"liso_odom.{field}_mask"])
        noise = json.loads(local[f"liso_odom.{field}_noise"])
        assert len(mask) == len(noise) == 6
        assert {i for i, on in enumerate(mask) if on} == enabled
        assert min(noise) > 0
    assert local["topics.odom"] == "/world_modeling/slam/odometry"
    assert len({graph["topics.odom"], local["topics.odom"], local["liso_odom.topic"]}) == 3
