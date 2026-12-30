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
"""Check the EVE launch contract without importing a ROS installation."""

import os

import pytest

from watosim import eve_action


def _config(package):
    path = package / "config/action.yaml"
    path.parent.mkdir(parents=True)
    path.touch()
    return path


def test_action_nodes_route_native_planners_to_mpc(tmp_path, monkeypatch):
    overlay = tmp_path / "custom overlay"
    installed = _config(overlay / "share/action_bringup")
    _config(tmp_path / "share/action_bringup")
    monkeypatch.setenv("AMENT_PREFIX_PATH", os.pathsep.join(map(str, (overlay, tmp_path))))
    nodes = eve_action.action_nodes()
    assert [(pkg, exe, f"{ns}/{name}") for pkg, exe, name, ns, _ in nodes] == [
        (
            "lattice_planning",
            "lattice_planning_node",
            "/action/lattice_planning/lattice_planning_node",
        ),
        (
            "trajectory_planner",
            "trajectory_planner_node",
            "/action/trajectory_planning/trajectory_planner_node",
        ),
        ("mpc_controller", "mpc_controller_node", "/action/mpc_controller_node"),
    ]
    routes = {}
    parameters = {}
    for package, _, _, _, args in nodes:
        assert args[:2] == ["--params-file", str(installed)]
        routes[package], parameters[package] = {}, {}
        for flag, value in zip(args[2::2], args[3::2], strict=True):
            key, setting = value.split(":=", 1)
            target = {"-r": routes[package], "-p": parameters[package]}[flag]
            assert key not in target
            target[key] = setting
        assert parameters[package]["use_sim_time"] == "true"
        assert routes[package]["odom"] == "/world_modeling/slam/odometry"
        assert routes[package]["execute_behaviour"] == "/behaviour/execute_behaviour"
    assert routes["lattice_planning"]["lanelet_ahead"] == "/world_modeling/lanelet/lanelet_ahead"
    planner = routes["trajectory_planner"]
    assert planner["input_path"] == nodes[0][3] + "/path"
    assert planner["costmap"] == "/world_modeling/costmap"
    assert planner["lane_context"] == "/world_modeling/lanelet/lane_context"
    assert parameters["trajectory_planner"]["footprint_frame"] == "base_footprint"
    mpc = routes["mpc_controller"]
    assert mpc["trajectory"] == planner["trajectory"] == "/action/trajectory_planning/trajectory"
    assert mpc["predicted_path"] == "/action/mpc/predicted_path"
    assert mpc["ackermann"] == "/action/ackermann"
    assert parameters["mpc_controller"]["invert_steering"] == "false"
    assert parameters["mpc_controller"]["standby_speed"] == "0.0"
    assert parameters["mpc_controller"]["disable_standby"] == "false"


def test_action_requires_production_parameters(tmp_path, monkeypatch):
    module = tmp_path / "tools/watosim/watosim/eve_action.py"
    module.parent.mkdir(parents=True)
    monkeypatch.setattr(eve_action, "__file__", str(module))
    monkeypatch.delenv("AMENT_PREFIX_PATH", raising=False)
    with pytest.raises(FileNotFoundError, match="action_bringup/config/action.yaml"):
        eve_action.action_nodes()
    source = _config(tmp_path / "src/action/action_bringup")
    assert all(args[1] == str(source.resolve()) for *_, args in eve_action.action_nodes())


def test_pure_pursuit_replaces_only_the_controller(tmp_path, monkeypatch):
    installed = _config(tmp_path / "share/action_bringup")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    mpc = eve_action.action_nodes()
    assert mpc == eve_action.action_nodes("mpc")
    pursuit = eve_action.action_nodes("pure-pursuit")
    assert pursuit[:2] == mpc[:2] and len(pursuit) == 3
    package, executable, name, namespace, args = pursuit[2]
    assert package == "ackermann_pure_pursuit" and executable == "pure_pursuit_node"
    assert f"{namespace}/{name}" == "/action/pure_pursuit_node"
    assert args[:2] == ["--params-file", str(installed)]
    routes = [target for flag, target in zip(args[2::2], args[3::2], strict=True) if flag == "-r"]
    assert set(routes) == {
        "odom:=/world_modeling/slam/odometry",
        "execute_behaviour:=/behaviour/execute_behaviour",
        "trajectory:=/action/trajectory_planning/trajectory",
        "ackermann:=/action/ackermann",
        "controller_status:=/action/controller_status",
    }
    for override in [
        "use_sim_time:=true",
        "invert_steering:=false",
        "standby_speed:=0.0",
        "disable_standby:=false",
    ]:
        assert override in args
    assert sum("ackermann:=/action/ackermann" in spec[-1] for spec in pursuit) == 1


def test_controller_selection_rejects_unrecognized_values():
    with pytest.raises(ValueError, match="controller"):
        eve_action.action_nodes("unknown")
