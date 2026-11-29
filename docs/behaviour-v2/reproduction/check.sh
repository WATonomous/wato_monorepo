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

colcon build --base-paths \
  /repo/src/world_modeling/lanelet_msgs \
  /repo/src/world_modeling/world_model_msgs \
  /repo/src/world_modeling/behaviour_msgs \
  /repo/src/world_modeling/costmap_msgs \
  /repo/src/world_modeling/behaviour/behaviortree_ros2_vendor \
  --cmake-args -DBUILD_TESTING=OFF
source /ws/install/setup.bash

colcon build --base-paths \
  /repo/src/wato_test \
  /repo/src/world_modeling/world_model \
  /repo/src/world_modeling/behaviour/behaviour \
  --cmake-args -DBUILD_TESTING=ON
source /ws/install/setup.bash
colcon test --base-paths \
  /repo/src/world_modeling/world_model \
  /repo/src/world_modeling/behaviour/behaviour \
  --event-handlers console_direct+ --return-code-on-test-failure
colcon test-result --verbose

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
