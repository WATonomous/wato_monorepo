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
"""Launch EVE's planners and one native controller in the isolated WATOSim graph."""

import os
from pathlib import Path


def _action_config() -> Path:
    # Honour colcon overlay order, including images with just the installed YAML.
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if prefix:
            config = Path(prefix) / "share/action_bringup/config/action.yaml"
            if config.is_file():
                return config
    # A source checkout may build only the three executables, omitting bringup.
    config = (
        Path(__file__).resolve().parent / "../../../src/action/action_bringup/config/action.yaml"
    )
    if config.is_file():
        return config.resolve()
    raise FileNotFoundError("Source the EVE workspace containing action_bringup/config/action.yaml")


def action_nodes(controller: str = "mpc") -> list[tuple[str, str, str, str, list[str]]]:
    """Return package, executable, name, namespace and ROS arguments in activation order.

    Lattice compares raw odometry poses to map-frame lanelets. Use a common
    spawn origin and heading for map and odom, and start odometry before the
    first lanelet update. Each incoming costmap triggers a trajectory update.
    Pure pursuit needs TF from the trajectory frame to rear_axle, plus
    front_axle for EVE's wheelbase. Its diagnostic is ControllerStatus.
    """
    if controller == "mpc":
        package, executable = "mpc_controller", "mpc_controller_node"
        diagnostics = ["-r", "predicted_path:=/action/mpc/predicted_path"]
    elif controller == "pure-pursuit":
        package, executable = "ackermann_pure_pursuit", "pure_pursuit_node"
        diagnostics = ["-r", "controller_status:=/action/controller_status"]
    else:
        raise ValueError("Expected controller 'mpc' or 'pure-pursuit'")
    common = [
        "--params-file",
        str(_action_config()),
        "-p",
        "use_sim_time:=true",
        "-r",
        "odom:=/world_modeling/slam/odometry",
        "-r",
        "execute_behaviour:=/behaviour/execute_behaviour",
    ]
    return [
        (
            "lattice_planning",
            "lattice_planning_node",
            "lattice_planning_node",
            "/action/lattice_planning",
            [
                *common,
                "-r",
                "lanelet_ahead:=/world_modeling/lanelet/lanelet_ahead",
            ],
        ),
        (
            "trajectory_planner",
            "trajectory_planner_node",
            "trajectory_planner_node",
            "/action/trajectory_planning",
            [
                *common,
                "-r",
                "input_path:=/action/lattice_planning/path",
                "-r",
                "costmap:=/world_modeling/costmap",
                "-r",
                "lane_context:=/world_modeling/lanelet/lane_context",
                "-r",
                "trajectory:=/action/trajectory_planning/trajectory",
                "-p",
                "footprint_frame:=base_footprint",
            ],
        ),
        (
            package,
            executable,
            executable,
            "/action",
            [
                *common,
                "-r",
                "trajectory:=/action/trajectory_planning/trajectory",
                "-r",
                "ackermann:=/action/ackermann",
                *diagnostics,
                # The simulated plant uses positive left steering and zero speed
                # for a stop. Keep the behaviour tree's standby interlock active.
                "-p",
                "invert_steering:=false",
                "-p",
                "standby_speed:=0.0",
                "-p",
                "disable_standby:=false",
            ],
        ),
    ]
