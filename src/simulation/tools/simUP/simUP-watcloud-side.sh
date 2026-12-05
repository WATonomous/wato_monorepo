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

# =============================================================================
#  simUP: Sim Utility Program (WATcloud side)
# =============================================================================
#  Author: Aryaan Ray
#
#  Runs on the WATcloud login node. It gets (or reuses) a Slurm job, then,
#  inside that job, starts the WATonomous CARLA sim stack with watod.
#  You normally don't run this yourself: simUP-local-side.sh runs it over SSH.
#
#  Usage (on the login node):
#    simUP-watcloud-side.sh up  
#    simUP-watcloud-side.sh status
#    simUP-watcloud-side.sh shell   [SERVICE]     # default: simulation_bringup
#    simUP-watcloud-side.sh down

