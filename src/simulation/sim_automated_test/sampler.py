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
Turn one scenario config into many, by picking values from allowed ranges.

Planned: read the ranges, pick values with a fixed seed, and write one `scenario` entry per
pick, in the format of scenario_config.xml.
"""


def sample(ranges, count, seed):
    """Return `count` scenario entries. The same seed gives the same entries."""
    raise NotImplementedError("The sampler is not built yet")
