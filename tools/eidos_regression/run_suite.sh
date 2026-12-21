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

# Run the eidos regression suite (tools/eidos_regression/suite.py write) one configuration after
# another through tools/eidos_visual_eval.sh on the July 7 2026 drive, then check the rule.
#
#   run_suite.sh [config ...]      # only these configurations (default: all, in runs.tsv order)
#
# Environment:
#   PREFIX=reg_                    run names are <PREFIX><config> under bags/eidos_visual_eval
#   STAND_INS=abl_                 older run prefixes the check falls back to for configurations
#                                  without a PREFIX run (empty: only this suite's runs count)
#   SUITE_DIR=bags/eidos_regression   where suite.py wrote params/, runs.tsv and suite.json
#   TF_STATIC=tools/eidos_regression/tf/jul7_fixed.yaml   corrected extrinsics (see README)
#   CHECKPOINT=facebook/map-anything                       the model the server is started with
#   MAX_LOAD=14                    wait while the 1-min load average is above this
#
# - Skips configurations whose run already saved a map; leaves a failed run's directory alone.
# - Single-tenant: waits while another eidos_visual_eval.sh runs, or while a file PAUSE exists in
#   SUITE_DIR (so another session can take a turn), or while the CPU is loaded (a loaded CPU slows
#   the pose service, and camera keyframes then thin out).
# - Frees stale Zenoh shared memory between runs when /dev/shm fills up (SHM_CLEANUP script).
# - When the map_anything server never becomes ready, kills it and retries once.
set -u
MONO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PREFIX="${PREFIX:-reg_}"
SUITE_DIR="$(realpath "${SUITE_DIR:-$MONO/bags/eidos_regression}")"
BAG="$MONO/bags/jul7_2026_07_07/sensors_2026_07_07-23_01_24_2_with_eidos.mcap"
TF="${TF_STATIC:-$MONO/tools/eidos_regression/tf/jul7_fixed.yaml}"
CHECKPOINT="${CHECKPOINT:-facebook/map-anything}"
MAX_LOAD="${MAX_LOAD:-14}"
SHM_CLEANUP="${SHM_CLEANUP:-/mnt/data/bags/ma_work/shm_cleanup.sh}"
ALL_CAMS="camera_pano_nn camera_pano_ne camera_pano_ee camera_pano_se camera_pano_ss camera_pano_sw camera_pano_ww camera_pano_nw"
[[ -f "$SUITE_DIR/runs.tsv" ]] || { echo "no $SUITE_DIR/runs.tsv: run tools/eidos_regression/suite.py write"; exit 1; }
set -a
# shellcheck disable=SC1091
source "$MONO/modules/.env"
set +a
PC="${COMPOSE_PROJECT_NAME}-perception_bringup_dev-1"
mkdir -p "$SUITE_DIR/logs"
log() { echo "$(date '+%F %T') $*" | tee -a "$SUITE_DIR/suite.log"; }
only=" $* "
cd "$MONO" || exit 1

load1() { cut -d' ' -f1 /proc/loadavg; }
busy() {
  pgrep -f '^(/usr/bin/)?bash [^ ]*tools/eidos_visual_eval\.sh' >/dev/null || [[ -e "$SUITE_DIR/PAUSE" ]] ||
    awk -v l="$(load1)" -v m="$MAX_LOAD" 'BEGIN { exit !(l > m) }'
}

while IFS=$'\t' read -r name cams rate gps_outage lidar_outage; do
  [[ "$only" == "  " || "$only" == *" $name "* ]] || continue
  [[ "$gps_outage" == - ]] && gps_outage=""
  [[ "$lidar_outage" == - ]] && lidar_outage=""
  run="$PREFIX$name"
  out="$MONO/bags/eidos_visual_eval/$run"
  if [[ -f "$out/map.map" ]]; then log "skip $run: done"; continue; fi
  if [[ -e "$out/out" ]]; then log "skip $run: an earlier attempt left $out (inspect, remove, rerun)"; continue; fi
  while busy; do sleep 20; done
  if [[ -x "$SHM_CLEANUP" || -f "$SHM_CLEANUP" ]] && (( $(df --output=used /dev/shm | tail -1) > 6000000 )); then
    log "shm cleanup"
    bash "$SHM_CLEANUP" 2>&1 | tail -1 | tee -a "$SUITE_DIR/suite.log"
  fi
  limit=$(awk -v r="$rate" 'BEGIN { printf "%d", 307 / r + 900 }')
  if [[ "$cams" == all ]]; then cameras="$ALL_CAMS"; else cameras="camera_pano_nn"; fi
  for attempt in 1 2; do
    log "start $run (rate $rate${gps_outage:+, GPS outage $gps_outage s}${lidar_outage:+, lidar outage $lidar_outage s}, load $(load1), attempt $attempt)"
    RATE=$rate MODE=slam PARAMS="$SUITE_DIR/params/$name.yaml" SAVE_MAP=1 CHECKPOINT="$CHECKPOINT" \
      CAMERAS="$cameras" EVAL_DOMAIN_ID="${EVAL_DOMAIN_ID:-82}" TF_STATIC="$TF" GPS_OUTAGE="$gps_outage" \
      LIDAR_OUTAGE="$lidar_outage" EXTRA_RECORD_TOPICS="/world_modeling/multiview_odometry_factor/bias" \
      timeout "$limit" tools/eidos_visual_eval.sh "$BAG" "$run" </dev/null >"$SUITE_DIR/logs/$run.log" 2>&1
    rc=$?
    counters=$(grep -h '\[multiview_odometry_factor\] keyframes' "$out/eidos.log" 2>/dev/null | tail -1 | sed 's/^.*keyframes=/keyframes=/' | cut -c1-110)
    log "end $run rc=$rc map=$([[ -f "$out/map.map" ]] && echo yes || echo NO) load $(load1) $counters"
    grep -q "server did not become ready" "$SUITE_DIR/logs/$run.log" || break
    # The server never came up: keep its log, kill it, retry once from an empty run directory.
    docker exec "$PC" cat /tmp/map_anything_server.log >"$SUITE_DIR/logs/$run.server.$attempt.log" 2>&1
    docker exec "$PC" pkill -KILL -f 'map_anything.launch.yaml|lib/map_anything/server_node' 2>/dev/null
    docker exec "$PC" rm -f /tmp/map_anything_server.log
    [[ -d "$out" && -z "$(ls -A "$out")" ]] && rmdir "$out"
    if (( attempt == 2 )); then log "map_anything server failed twice; stopping"; exit 1; fi
    sleep 10
  done
done <"$SUITE_DIR/runs.tsv"
log "suite runs finished; checking the rule"
prefixes=(--prefix "$PREFIX")
for p in ${STAND_INS-abl_}; do prefixes+=(--prefix "$p"); done
python3 "$MONO/tools/eidos_regression/check.py" --suite "$SUITE_DIR/suite.json" "${prefixes[@]}" \
  --json "$SUITE_DIR/check.json" | tee "$SUITE_DIR/check.txt"
