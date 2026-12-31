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
Record a run with CARLA's recorder, so that it can be replayed.

Planned: wrap `client.start_recorder` and `client.stop_recorder`. The CARLA server writes the
log inside its own container, so this first needs a folder shared with the simulation container.
"""


def start_recording(client, log_path):
    """Start recording to `log_path`, a path on the CARLA server."""
    raise NotImplementedError("Replay logs are not built yet")


def stop_recording(client):
    """Stop recording and close the log."""
    raise NotImplementedError("Replay logs are not built yet")
