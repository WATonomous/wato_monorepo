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
source /ws/install/setup.bash
python3 - <<'PY'
from zipfile import ZipFile
with ZipFile('/repo/src/simulation/carla_sim/dist/carla-0.10.0-cp312-cp312-linux_x86_64.whl') as wheel:
    wheel.extractall('/tmp/eve-carla-client')
PY
export PYTHONPATH="/tmp/eve-carla-client${PYTHONPATH:+:$PYTHONPATH}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-147}" QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}" \
  python3 /repo/docs/behaviour-v2/reproduction/carla_demo.py "$@"
