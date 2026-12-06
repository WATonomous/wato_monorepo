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

# Sim Utility Program (simUP)
# One command brings up the CARLA sim in 3 tmux panes (sim | world modeling | action)
#
# USAGE
#   simUP.sh [1|2]        WATcloud via wato-login1 or 2 (default: 1, or 2 if 1 is unreachable); Foxglove: ws://localhost:<port watod prints>
#   simUP.sh down [1|2]   cancel SLURM job and close panes
#   simUP.sh local        (Linux/WSL2 + NVIDIA GPU, not macOS); needs tmux, git, Docker + NVIDIA Container Toolkit
#   simUP.sh local down
#   Options (env vars): SIMUP_REPO=<monorepo path>, SIMUP_SLURM_ARGS="<sbatch resources>"
#
# WATcloud prereqs: ~/.ssh/config hosts wato-login1/wato-login2 with your WATcloud key
# (https://cloud.watonomous.ca/docs/compute-cluster/getting-access)
#
# This is the launcher you run on your laptop. The sim itself is run by simUP-CARLA-runner.sh (next to this file),
# on WATcloud or, in local mode, on this machine. You never run the runner by hand.

# Only ssh/scp and bash-3.2-safe syntax, so the same code runs on macOS's built-in bash 3.2 and on WSL2/Linux.

# Stop at the first failure instead of carrying on with half-set-up state.
set -euo pipefail
# The runner script, found next to this one wherever the repo is cloned.
RUNNER="$(dirname "$0")/simUP-CARLA-runner.sh"

# Local mode
if [[ ${1:-} == local ]]; then
  # macOS catch
  [[ $(uname -s) != Darwin ]] || { echo "local mode needs Linux/WSL2 with an NVIDIA GPU; on macOS run without 'local' to use WATcloud" >&2; exit 1; }
  # watod runs from the monorepo this file lives in
  export SIMUP_REPO=${SIMUP_REPO:-$(git -C "$(dirname "$0")" rev-parse --show-toplevel)}
  # Locally there's no tunnel, so port is BASE_PORT=uid*20, Foxglove=BASE_PORT+2
  echo "Foxglove: ws://localhost:$(( $(id -u) * 20 + 2 ))"
  # Hand over to the runner on this machine with the "local" wrapper: `local` → attach, `local down` → down
  exec bash "$RUNNER" "${2:-attach}" local
fi

# WATcloud mode (default)
# Run the runner on WATcloud in a login shell: plain `ssh host cmd` doesn't put /opt/slurm/bin (squeue, sbatch) on PATH.
R="bash -l .simUP-CARLA-runner.sh"
# `down` is a one-off: forward it to the chosen login node and stop here.
if [[ ${1:-} == down ]]; then ssh "wato-login${2:-1}" "$R down"; exit; fi
# Reject anything but 1 or 2, so a typo doesn't become a nonexistent host like wato-loginfoo.
[[ ${1:-1} =~ ^[12]$ ]] || { echo "usage: $0 [1|2] | down [1|2] | local [down]" >&2; exit 1; }

# Pick login node 1 or 2 (default 1). Both submit to the same Slurm queue, so this only helps if a login node is down.
HOST=wato-login${1:-1}
# If no node was chosen and login1 doesn't answer within 5s, fall back to login2.
[[ -n ${1:-} ]] || ssh -o ConnectTimeout=5 -o BatchMode=yes "$HOST" true 2>/dev/null || HOST=wato-login2

# Copy the runner to WATcloud
# allows backwards compatiblity as it doesn't assume the WATcloud branch already has this script and sends it anyway
scp -q "$RUNNER" "$HOST:.simUP-CARLA-runner.sh"

# Get/wait for the Slurm job; queue status streams on stderr, the last stdout line is "<compute node> <foxglove port>".
read -r NODE PORT < <(ssh "$HOST" "$R start" | tail -1)
# Tunnel Foxglove from the compute node through the login node (replaces the PDF's manual ssh -L). Same port on
# both ends, so localhost uses the port `watod up` prints; it's unique per user (uid-based), so it rarely clashes.
ssh -N -o ExitOnForwardFailure=yes -L "$PORT:$NODE:$PORT" "$HOST" & TUNNEL=$!
# Close the tunnel when this script exits (detach/quit), so a stale tunnel doesn't hold the port.
trap 'kill $TUNNEL 2>/dev/null' EXIT
# Tell the user where things are.
echo "Job running on $NODE. Foxglove: ws://localhost:$PORT"
# Open (or reattach to) the 3 tmux panes; -t gives tmux a real terminal.
ssh -t "$HOST" "$R attach"
