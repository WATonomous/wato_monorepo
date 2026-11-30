#!/usr/bin/env bash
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

set -eo pipefail
source /opt/ros/jazzy/setup.bash
cd /ws
export CMAKE_BUILD_PARALLEL_LEVEL=2

colcon build --base-paths \
  /repo/src/world_modeling/lanelet_msgs \
  /repo/src/world_modeling/world_model_msgs \
  /repo/src/world_modeling/behaviour_msgs \
  /repo/src/world_modeling/costmap_msgs \
  /repo/src/action/wato_trajectory_msgs \
  /repo/src/action/lattice_planning_msgs \
  /repo/src/action/osqp_eigen_vendor \
  /repo/src/world_modeling/behaviour/behaviortree_ros2_vendor \
  --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
source /ws/install/setup.bash

colcon build --base-paths \
  /repo/src/wato_test \
  /repo/src/world_modeling/world_model \
  /repo/src/world_modeling/behaviour/behaviour \
  /repo/src/world_modeling/behaviour_ui \
  /repo/src/world_modeling/world_modeling_bringup \
  /repo/src/infrastructure/wato_lifecycle_manager \
  /repo/src/action/action_bringup \
  /repo/src/action/fake_planner \
  /repo/src/action/lattice_planning \
  /repo/src/action/trajectory_planner \
  /repo/src/action/ackermann_pure_pursuit \
  /repo/src/action/mpc_controller \
  /repo/src/simulation/carla_ros_bridge/carla_common \
  /repo/src/simulation/carla_ros_bridge/carla_localization \
  /repo/src/simulation/carla_ros_bridge/carla_control \
  /repo/src/simulation/carla_ros_bridge/carla_perception \
  --parallel-workers 2 --cmake-args -DBUILD_TESTING=ON
source /ws/install/setup.bash
colcon test --base-paths \
  /repo/src/world_modeling/world_model \
  /repo/src/world_modeling/behaviour/behaviour \
  /repo/src/action/trajectory_planner \
  /repo/src/action/ackermann_pure_pursuit \
  /repo/src/action/mpc_controller \
  /repo/src/action/fake_planner \
  --event-handlers console_direct+ --return-code-on-test-failure
colcon test-result --verbose
ROS_DOMAIN_ID=149 python3 -m pytest -q -o cache_dir=/tmp/eve-perception-pytest \
  /repo/src/simulation/carla_ros_bridge/carla_perception/tests \
  /repo/src/simulation/carla_ros_bridge/carla_common/tests \
  /repo/src/simulation/carla_ros_bridge/carla_control/tests

ROS_DOMAIN_ID=146 QT_QPA_PLATFORM=offscreen python3 /repo/docs/behaviour-v2/reproduction/operator_demo.py \
  --check-delayed-cleanup --check-route-delays --check-restarts
ROS_DOMAIN_ID=146 QT_QPA_PLATFORM=offscreen python3 /repo/docs/behaviour-v2/reproduction/operator_demo.py \
  --controller mpc --output /tmp/eve-operator-demo-mpc

for controller in pure_pursuit mpc; do
  ROS_DOMAIN_ID=148 QT_QPA_PLATFORM=offscreen python3 /repo/docs/behaviour-v2/reproduction/intersection_demo.py \
    --controller "$controller" --costmap-frame base_link --output "/tmp/eve-intersection-$controller-signal"
  ROS_DOMAIN_ID=148 QT_QPA_PLATFORM=offscreen python3 /repo/docs/behaviour-v2/reproduction/intersection_demo.py \
    --controller "$controller" --stop-sign --output "/tmp/eve-intersection-$controller-stop"
  ROS_DOMAIN_ID=148 QT_QPA_PLATFORM=offscreen python3 /repo/docs/behaviour-v2/reproduction/intersection_demo.py \
    --controller "$controller" --yield-sign --output "/tmp/eve-intersection-$controller-yield"
  ROS_DOMAIN_ID=148 QT_QPA_PLATFORM=offscreen python3 /repo/docs/behaviour-v2/reproduction/intersection_demo.py \
    --controller "$controller" --lane-change --output "/tmp/eve-lane-change-$controller"
  ROS_DOMAIN_ID=148 QT_QPA_PLATFORM=offscreen python3 /repo/docs/behaviour-v2/reproduction/intersection_demo.py \
    --controller "$controller" --overtake --output "/tmp/eve-overtake-$controller"
done

for controller in pure_pursuit mpc; do
  ROS_DOMAIN_ID=143 python3 /repo/docs/behaviour-v2/reproduction/controller_rig_demo.py \
    --controller "$controller" --output "/tmp/eve-controller-rig-$controller"
done

# Compile the diagnosis fixture against the original production headers, even
# after the implementation removes or changes those interfaces.
mkdir -p /tmp/eve-baseline
git -c safe.directory=/repo -C /repo archive \
  dde956ef72df09edb20e5476af9ad3f3f58fd158 \
  src/world_modeling/behaviour/behaviour/include | tar -x -C /tmp/eve-baseline
cmake -S /repo/docs/behaviour-v2/reproduction -B /tmp/eve-baseline-build \
  -DBASELINE_INCLUDE=/tmp/eve-baseline/src/world_modeling/behaviour/behaviour/include
cmake --build /tmp/eve-baseline-build -j2
/tmp/eve-baseline-build/baseline_replay
