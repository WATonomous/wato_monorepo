#!/bin/bash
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
# Iterative LiDAR-IMU calibration refinement.
#
#   iterative_calibration.sh <num_iterations> <bag> [<bag> ...]
#
# <bag> is a rosbag2 directory or .mcap file as seen inside the container (e.g. /ws/bags/...).
# Pass 1 runs the full LI-Init, which estimates rotation, translation and time lag from scratch.
# Every later pass runs skip_init seeded with the previous pass's result, time lag included
# (skip_init does not re-estimate the time lag). To seed pass 1 instead of running the full init:
#
#   INIT_RPY="r p y" INIT_XYZ="x y z" INIT_LAG=t iterative_calibration.sh 100 <bag>
#
# with the "parent=imu_link, child=lidar_link" rpy (rad) / xyz (m) and the time lag li_init printed.
#
# Environment:
#   YAML_FILE         config to start from (default: the installed velodyne.yaml); never edited
#   OUT_DIR           where the config copy, logs and calibration_results.csv go
#                     (default: ./calibration_<date>_<time>)
#   IMU_AXES_YAW_DEG  yaw from the IMU message axes to imu_link, applied to the recommended URDF
#                     values (default: 90 when the IMU topic is .../data_raw, else 0)

set -eu

usage() {
    sed -n '15,33p' "$0" | sed 's/^# \{0,1\}//'
    exit 1
}
[ $# -ge 2 ] || usage
NUM_ITERATIONS=$1
shift
BAG_FILES=("$@")

SRC_YAML=${YAML_FILE:-/ws/install/lidar_imu_calib/share/lidar_imu_calib/config/velodyne.yaml}
OUT_DIR=${OUT_DIR:-$PWD/calibration_$(date +%Y%m%d_%H%M%S)}
LOG_DIR="$OUT_DIR/logs"
YAML_FILE="$OUT_DIR/velodyne.yaml"
RESULTS_CSV="$OUT_DIR/calibration_results.csv"
mkdir -p "$LOG_DIR"
cp "$SRC_YAML" "$YAML_FILE"

set +u  # the ROS setup scripts read unset variables
source /ws/install/setup.bash
set -u

read -r LID_TOPIC IMU_TOPIC < <(python3 -c '
import sys, yaml
c = yaml.safe_load(open(sys.argv[1]))["laser_mapping"]["ros__parameters"]["common"]
print(c["lid_topic"], c["imu_topic"])' "$YAML_FILE")
if [ -z "${IMU_AXES_YAW_DEG:-}" ]; then
    case "$IMU_TOPIC" in
        */data_raw) IMU_AXES_YAW_DEG=90 ;;
        *) IMU_AXES_YAW_DEG=0 ;;
    esac
fi
echo "Topics: $LID_TOPIC $IMU_TOPIC; IMU axes -> imu_link yaw: $IMU_AXES_YAW_DEG deg; output: $OUT_DIR"

# Seeds (R_LI rpy rad, T_LI xyz m, time lag s). Empty -> pass 1 runs the full LI-Init.
read -r RPY_R RPY_P RPY_Y <<< "${INIT_RPY:-}" || true
read -r XYZ_X XYZ_Y XYZ_Z <<< "${INIT_XYZ:-}" || true
TIME_LAG=${INIT_LAG:-0.0}
if [ -n "${RPY_Y:-}" ] && [ -n "${XYZ_Z:-}" ]; then SKIP_INIT=true; else SKIP_INIT=false; fi

echo "iteration,skip_init,rot_roll_deg,rot_pitch_deg,rot_yaw_deg,trans_x,trans_y,trans_z,time_lag,urdf_xyz_x,urdf_xyz_y,urdf_xyz_z,urdf_rpy_r,urdf_rpy_p,urdf_rpy_y" > "$RESULTS_CSV"

cleanup() {
    pkill -f "li_init" 2>/dev/null || true
    pkill -f "ros2.bag.play" 2>/dev/null || true
    sleep 1
    pkill -9 -f "li_init" 2>/dev/null || true
    pkill -9 -f "ros2.bag.play" 2>/dev/null || true
    sleep 1
}
trap cleanup EXIT

for i in $(seq 1 "$NUM_ITERATIONS"); do
    echo "============================================"
    echo "  Iteration $i / $NUM_ITERATIONS (skip_init $SKIP_INIT)"
    if [ "$SKIP_INIT" = true ]; then
        echo "  Input RPY: $RPY_R $RPY_P $RPY_Y  XYZ: $XYZ_X $XYZ_Y $XYZ_Z  lag: $TIME_LAG"
        sed -i "s|^\( *\)init_rpy_LI: \[.*\]|\1init_rpy_LI: [$RPY_R, $RPY_P, $RPY_Y]|" "$YAML_FILE"
        sed -i "s|^\( *\)init_xyz_LI: \[.*\]|\1init_xyz_LI: [$XYZ_X, $XYZ_Y, $XYZ_Z]|" "$YAML_FILE"
        sed -i "s|^\( *\)init_time_lag: .*|\1init_time_lag: $TIME_LAG|" "$YAML_FILE"
    fi
    sed -i "s|^\( *\)skip_init: .*|\1skip_init: $SKIP_INIT|" "$YAML_FILE"
    echo "============================================"

    LOG_FILE="$LOG_DIR/iteration_${i}.log"
    # point_filter_num, max_iteration and cube_side_length come from the config
    ros2 run lidar_imu_calib li_init \
        --ros-args \
        --params-file "$YAML_FILE" \
        > "$LOG_FILE" 2>&1 &
    NODE_PID=$!
    sleep 3

    # 0.75x so the node keeps up
    for bag in "${BAG_FILES[@]}"; do
        if ! ros2 bag play "$bag" --rate 0.75 --topics "$LID_TOPIC" "$IMU_TOPIC" >> "$LOG_DIR/bag_play.log" 2>&1; then
            echo "ERROR: ros2 bag play $bag failed; see $LOG_DIR/bag_play.log"
            exit 1
        fi
    done

    # The node prints "[Final Result]" when online refinement completes. It also prints one when it is
    # stopped before that (after "Online refinement not finished yet"), which must not be used.
    echo "  Bag done, waiting for refinement to complete..."
    FINISHED=false
    for w in $(seq 1 300); do
        if grep -q "Final Result" "$LOG_FILE" 2>/dev/null; then
            echo "  Results found after ${w}s"
            FINISHED=true
            sleep 3  # let it finish writing the URDF lines
            break
        fi
        if ! kill -0 "$NODE_PID" 2>/dev/null; then
            echo "  Node exited early after ${w}s"
            break
        fi
        sleep 1
    done
    cleanup
    wait "$NODE_PID" 2>/dev/null || true

    CLEAN_FILE="${LOG_FILE}.clean"
    sed 's/\x1b\[[0-9;]*m//g' "$LOG_FILE" \
        | grep -E "(Final Result|URDF|parent=|HARD time lag|refinement not finished)" > "$CLEAN_FILE" || true

    FINAL_ROT=$(grep "Final Result.*Rotation LiDAR to IMU" "$CLEAN_FILE" | tail -1 | sed 's/.*= *//' | sed 's/ *deg//')
    FINAL_TRANS=$(grep "Final Result.*Translation LiDAR to IMU" "$CLEAN_FILE" | tail -1 | sed 's/.*= *//' | sed 's/ *m//')
    FINAL_LAG=$(grep "Final Result.*Time Lag IMU to LiDAR" "$CLEAN_FILE" | tail -1 | sed 's/.*= *//' | sed 's/ *s.*//')
    HARD_LAG=$(grep "HARD time lag is" "$CLEAN_FILE" | tail -1 | sed 's/.*is *//' | awk '{print $1}')
    # parent=lidar, child=imu (the URDF direction)
    URDF_XYZ=$(grep -A1 "parent=lidar_link" "$CLEAN_FILE" | grep "xyz=" | tail -1 | sed 's/.*xyz="//' | sed 's/"//')
    URDF_RPY=$(grep -A2 "parent=lidar_link" "$CLEAN_FILE" | grep "rpy=" | tail -1 | sed 's/.*rpy="//' | sed 's/"//')
    # parent=imu, child=lidar (R_LI / T_LI, the seed for the next pass)
    NEW_RPY=$(grep -A2 "parent=imu_link" "$CLEAN_FILE" | grep "rpy=" | tail -1 | sed 's/.*rpy="//' | sed 's/"//')
    NEW_XYZ=$(grep -A1 "parent=imu_link" "$CLEAN_FILE" | grep "xyz=" | tail -1 | sed 's/.*xyz="//' | sed 's/"//')

    if [ "$FINISHED" != true ] || grep -q "refinement not finished" "$CLEAN_FILE" \
        || [ -z "$FINAL_ROT" ] || [ -z "$FINAL_TRANS" ] || [ -z "$FINAL_LAG" ] || [ -z "$NEW_RPY" ] || [ -z "$NEW_XYZ" ]; then
        echo "WARNING: iteration $i did not finish refinement; log kept at $LOG_FILE. Tail:"
        tail -30 "$LOG_FILE"
        echo "Skipping..."
        continue
    fi
    rm -f "$LOG_FILE"  # the raw log is large

    read -r ROT_R ROT_P ROT_Y <<< "$FINAL_ROT"
    read -r TRANS_X TRANS_Y TRANS_Z <<< "$FINAL_TRANS"
    read -r U_XYZ_X U_XYZ_Y U_XYZ_Z <<< "$URDF_XYZ"
    read -r U_RPY_R U_RPY_P U_RPY_Y <<< "$URDF_RPY"
    echo "$i,$SKIP_INIT,$ROT_R,$ROT_P,$ROT_Y,$TRANS_X,$TRANS_Y,$TRANS_Z,$FINAL_LAG,$U_XYZ_X,$U_XYZ_Y,$U_XYZ_Z,$U_RPY_R,$U_RPY_P,$U_RPY_Y" >> "$RESULTS_CSV"

    echo "  Result: Rot=($ROT_R, $ROT_P, $ROT_Y) deg  Trans=($TRANS_X, $TRANS_Y, $TRANS_Z) m  lag $FINAL_LAG s"

    # Next pass: seed with this result. The printed lag includes the clock offset the node measures
    # itself when the two clocks differ by > 1 s ("HARD time lag"); init_time_lag is the rest.
    read -r RPY_R RPY_P RPY_Y <<< "$NEW_RPY"
    read -r XYZ_X XYZ_Y XYZ_Z <<< "$NEW_XYZ"
    TIME_LAG=$(awk -v a="$FINAL_LAG" -v b="${HARD_LAG:-0}" 'BEGIN { printf "%.8f", a - b }')
    SKIP_INIT=true
    echo ""
done

echo ""
echo "============================================"
echo "  All $NUM_ITERATIONS iterations complete"
echo "  Results saved to: $RESULTS_CSV"
echo "============================================"

echo ""
python3 - "$RESULTS_CSV" "$IMU_AXES_YAW_DEG" << 'EOF'
import csv
import math
import statistics
import sys


def rpy_to_R(r, p, y):  # URDF fixed-axis rpy: Rz(y) Ry(p) Rx(r)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def R_to_rpy(R):
    return (math.atan2(R[2][1], R[2][2]), math.asin(max(-1.0, min(1.0, -R[2][0]))), math.atan2(R[1][0], R[0][0]))


def matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def circ_mean(vals):
    return math.atan2(sum(map(math.sin, vals)), sum(map(math.cos, vals)))


rows = list(csv.DictReader(open(sys.argv[1])))
axes_yaw = float(sys.argv[2])
if not rows:
    sys.exit('No results')

# Skip the first passes as burn-in
burn_in = min(10, len(rows) // 2)
rows = rows[burn_in:]

fields = {
    'Yaw (deg)': 'rot_yaw_deg',
    'Roll (deg)': 'rot_roll_deg',
    'Pitch (deg)': 'rot_pitch_deg',
    'URDF X (m)': 'urdf_xyz_x',
    'URDF Y (m)': 'urdf_xyz_y',
    'URDF Z (m)': 'urdf_xyz_z',
    'URDF Roll (rad)': 'urdf_rpy_r',
    'URDF Pitch (rad)': 'urdf_rpy_p',
    'URDF Yaw (rad)': 'urdf_rpy_y',
    'Time lag (s)': 'time_lag',
}
print(f'Summary over {len(rows)} iterations (after {burn_in} burn-in); URDF columns are parent=lidar, child=IMU message axes')
print(f'{"Parameter":<20} {"Mean":>12} {"Std":>12} {"Min":>12} {"Max":>12}')
print('-' * 68)
for name, col in fields.items():
    vals = [float(r[col]) for r in rows if r[col]]
    if vals:
        sd = statistics.stdev(vals) if len(vals) > 1 else 0
        print(f'{name:<20} {statistics.mean(vals):>12.6f} {sd:>12.6f} {min(vals):>12.6f} {max(vals):>12.6f}')

xyz = [statistics.mean(float(r[f'urdf_xyz_{k}']) for r in rows) for k in 'xyz']
# mean angles (the per-pass spread is small), then IMU message axes -> imu_link: R * Rz(axes_yaw)
mean_rpy = [circ_mean([float(r[f'urdf_rpy_{k}']) for r in rows]) for k in 'rpy']
rpy = R_to_rpy(matmul(rpy_to_R(*mean_rpy), rpy_to_R(0.0, 0.0, math.radians(axes_yaw))))
print()
print(f'Recommended URDF (mean values, parent=lidar_cc, child=imu_link; IMU axes yaw {axes_yaw:+g} deg applied):')
print(f'  <origin xyz="{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f}" rpy="{rpy[0]:.6f} {rpy[1]:.6f} {rpy[2]:.6f}"/>')
print(f'  rpy (deg): {" ".join(f"{math.degrees(v):+.3f}" for v in rpy)}')
print()
print('Paste into imu_xyz / imu_rpy of xacro:roof_mount in eve_description/urdf/eve_kia_soul_ev.xacro.')
print('This calibrates the IMU against lidar_cc only. base_link -> lidar_cc (the lidar mount) comes from')
print('tools/lidar_extrinsic/lidar_vehicle_extrinsic_v2.py; do not move IMU roll/pitch onto the lidar joint.')
EOF
