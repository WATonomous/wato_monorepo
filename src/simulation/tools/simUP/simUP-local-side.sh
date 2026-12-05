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
#  simUP: Sim Utility Program (local side)
# =============================================================================
#  Author: Aryaan Ray (a28ray@uwaterloo.ca)
#  One command on your laptop to get the WATonomous CARLA sim running on
#  WATcloud and reachable from your browser / Foxglove.
#
#  It SSHes to the WATcloud login node and runs simUP-watcloud-side.sh, which 
#  takes care of the watcloud side of setting up the sim
#
#  Shell usage:
#    simUP-local-side.sh                       # bring the sim up and tunnel
#
#
#  Placeholders the user still has to fill in are marked __FILL_ME__.

# ─────────────────────────── User configuration ─────────────────────────────
# Prereq:
# Read this to get access to watcloud first and understand how it works
# (https://cloud.watonomous.ca/docs/compute-cluster/getting-access)
# TLDR: you need:
# 1. Uni VPN (to connect to server since its hosted on uni wifi) -> 
# USE THIS GUIDE: https://uwaterloo.ca/science-computing/how-tos/networking/campus-vpn-virtual-private-network
# ***Make sure you're connected to the uni vpn, then run this script,
# otherwise will not work

# 2. your ssh config file for login 1 and login 2
# (specific to computer, as it has its own unique ssh key)
# follow format, just make sure the names are wato-login1 and 2 respectively:
# # WATcloud

# # Login node 1
# Host wato-login1
#     HostName wato-login1.cluster.watonomous.ca
#     User johndoe
#     IdentityFile ~/.ssh/whatever-your-key-is
#     IdentitiesOnly yes
#     ServerAliveInterval 60
#     ServerAliveCountMax 3

# # Login node 2
# Host wato-login2
#     HostName wato-login2.cluster.watonomous.ca
#     User johndoe
#     IdentityFile  ~/.ssh/whatever-your-key-is
#     IdentitiesOnly yes
#     ServerAliveInterval 60
#     ServerAliveCountMax 3

# notes

# link to the watcloud script (part 2)
WATCLOUD_SCRIPT="src/simulation/tools/simUP/simUP-watcloud-side.sh"

# first, run the ssh config to ssh into wato,
ssh -v wato-login1