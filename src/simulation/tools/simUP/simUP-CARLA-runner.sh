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

# simUP CARLA runner: the part that actually runs the sim, either on WATcloud or locally.
# Don't run this by hand: simUP.sh runs it (on WATcloud it copies it to ~/.simUP-CARLA-runner.sh first).
#   start              WATcloud login node: get (or reuse) the Slurm job, wait until it runs, print "<node> <foxglove port>"
#   attach [local]     login node (or this machine): open/reattach the tmux session with the 3 panes
#   pane X [ARGS]      inside the job (or this machine), one per pane: X = sim | world_modeling | action
#   down [local]       cancel the job (WATcloud) or stop the containers (local), and close the panes

set -uo pipefail
# One name for the Slurm job and the tmux session, so reruns find both instead of making duplicates.
NAME=simUP
# Monorepo that watod runs from (the launcher sets it for local mode; WATcloud default is your dev_cloud checkout).
REPO=${SIMUP_REPO:-$HOME/dev_cloud/wato_monorepo}
# GPU CARLA everywhere (watod's default is no_gpu); exported so build/up/down all pick the same carla profile.
export CARLA_RENDER_MODE=gpu
# The PDF's modules, passed to watod as -m flags (they override watod-config.sh), so no tracked file is edited.
M="-m action:dev -m world_modeling:dev -m simulation"
# 8 GB VRAM for CARLA (1 shard = 1 MiB), 24G RAM for CARLA + ROS, 80 GB /tmp because Docker images live there
# and are wiped when the job ends, 4h since every new job rebuilds images.
SLURM_ARGS=${SIMUP_SLURM_ARGS:---cpus-per-task 8 --mem 24G --gres shard:8192,tmpdisk:81920 --time 4:00:00}
# Our existing simUP job id (if any), so rerunning reuses it; empty locally, where there's no Slurm.
JOB=$(squeue -h -u "$USER" -n $NAME -o %i 2>/dev/null | head -1)

case ${1:-} in
start)
  # No job yet: submit one whose batch step starts rootless dockerd (not automatic on WATcloud)
  # and sleeps so dockerd stays alive for the whole job.
  [[ -n $JOB ]] || JOB=$(sbatch --parsable -J $NAME -o /dev/null $SLURM_ARGS --wrap "slurm-start-dockerd.sh && sleep infinity")
  # Wait for the job to start, showing Slurm's reason and estimated start time (stderr, so it doesn't pollute the result).
  until [[ $(squeue -h -j "$JOB" -o %T) == RUNNING ]]; do squeue -h -j "$JOB" -o "job %i %T (%r), est. start %S" >&2; sleep 20; done
  # Result for the laptop tunnel: compute node + Foxglove port (watod uses BASE_PORT=uid*20, Foxglove=BASE_PORT+2).
  echo "$(squeue -h -j "$JOB" -o %N) $(( $(id -u) * 20 + 2 ))" ;;
attach)
  # The wrapper is the only cloud/local difference: on WATcloud each pane is a step inside the Slurm job (sharing its
  # GPU, /tmp and dockerd); locally it runs directly. ${JOB:?} refuses to run the sim on the login node if the job is gone.
  W=""; [[ ${2:-} == local ]] || W="srun --jobid=${JOB:?no simUP job running} --overlap --pty"
  # Each pane runs this file's pane mode; SIMUP_REPO goes on the command line because a running tmux server won't pass on our env.
  P="SIMUP_REPO=$(printf %q "$REPO") $W bash $(printf %q "$(realpath "$0")") pane"
  # Create the 3 panes only once (later runs just reattach); on WATcloud tmux lives on the login node, so a VPN drop kills nothing.
  # The pane args are the PDF's launch commands; mouse on lets you scroll.
  tmux has-session -t $NAME 2>/dev/null || tmux new-session -d -s $NAME "$P sim" \; \
    split-window "$P world_modeling world_modeling_sim.launch.yaml use_eidos:=false" \; \
    split-window "$P action action_sim.launch.yaml" \; select-layout even-vertical \; set mouse on
  # Show the panes.
  exec tmux attach -t $NAME ;;
pane)
  # Only inside a Slurm job (srun sets SLURM_JOB_ID): use the job's rootless dockerd socket and the WATcloud compose
  # overlay (PDF: WATCLOUD_MODE="true"). Locally the defaults (system Docker, WATCLOUD_MODE=false) are right.
  [[ -z ${SLURM_JOB_ID:-} ]] || export DOCKER_HOST=unix:///tmp/run/docker.sock WATCLOUD_MODE=true
  # watod must run from the monorepo.
  cd "$REPO" || exit 1
  # On WATcloud the batch step may still be starting dockerd; locally this catches Docker not running.
  until docker ps >/dev/null 2>&1; do echo "waiting for dockerd..."; sleep 5; done
  # PDF terminal 1: build images, then start CARLA, the bridge, Foxglove and the dev containers.
  if [[ $2 == sim ]]; then ./watod $M build && ./watod $M up
  else
    # Wait until the sim pane's `watod up` has started this module's dev container.
    until docker ps --format '{{.Names}}' | grep -q "${2}_bringup_dev"; do echo "waiting for ${2}_bringup_dev (sim pane)..."; sleep 10; done
    # PDF terminals 2/3: build and launch inside the container (service and package are both <module>_bringup);
    # -i loads the container's ROS env, `exec bash` keeps you in the container afterwards.
    ./watod $M exec -it "${2}_bringup_dev" bash -ic "colcon build --packages-up-to ${2}_bringup && source install/setup.sh && ros2 launch ${2}_bringup ${*:3}; exec bash"
  fi
  # Keep the pane open as a shell (inside the job on WATcloud).
  exec bash ;;
down)
  # WATcloud: cancelling the job kills dockerd and every container. Local: no job, so stop all watod containers directly.
  if [[ ${2:-} == local ]]; then (cd "$REPO" && ./watod down all); else scancel -n $NAME -u "$USER"; fi
  # Close the panes either way.
  tmux kill-session -t $NAME 2>/dev/null ;;
*) echo "usage: $0 start | attach [local] | pane X [ARGS] | down [local]  (run by simUP.sh, not by hand)" >&2; exit 1 ;;
esac
