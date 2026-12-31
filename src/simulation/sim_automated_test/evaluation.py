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
Summarise a batch of results.

Planned: take the results from json_result.py and report the pass rate per scenario type and
the criteria that failed most often.
"""


def evaluate(results):
    """Return the summary of `results`, as read by json_result.read_results."""
    raise NotImplementedError("The batch evaluation is not built yet")
