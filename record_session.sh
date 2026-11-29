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
#
# Brings up a recording session, without recording. By default that is the sensor drivers
# (interfacing + cameras), world modeling (eidos SLAM, world model) and the controller test rig
# (fake planner + pure pursuit on the action.yaml tuning), so the bag holds the whole controller
# chain. The rig stays in standby until its start_trajectory service is called. Options:
#
#   --b,  --bevfusion        full perception launch: cameras plus camera_sync, BEVFusion, tracking
#   --wm, --world-modeling   world modeling (already on with a controller; kept for --sensors-only)
#   --p,  --prediction       MTR prediction on TensorRT; implies --wm, needs --b for tracked objects
#   --a,  --action           full action stack (lattice planner, trajectory planner, pure pursuit)
#                            instead of the rig; localized on the test track map (lanelets), not SLAM
#   --fp, --fake-planner     the controller test rig (the default)
#   --s,  --sensors-only     no controller (and no world modeling unless --wm/--p)
#
# The controllers command the car through the ackermann mux: only release them with a safety driver.
#
#   ./record_session.sh [up] [--b] [--wm] [--p] [--a|--fp|--s]   start containers, build and start (no recording)
#   ./record_session.sh status                    check that what is running is publishing
#   ./record_session.sh record                    record until Ctrl+C (can be run again for each take)
#   ./record_session.sh down                      stop everything and the containers
#
# Only the topics in the pano_cameras_lidar_cc recording profile are recorded: the sensors plus the
# controller-debug topics (/action, steering chain, odometry); BEVFusion, tracking and prediction
# outputs are not. /tf is recorded, so with --wm it also
# carries the map -> odom -> base_footprint transforms that eidos_transform broadcasts.
#
# Bags go to $BAG_DIRECTORY (default /mnt/data/bags).

set -euo pipefail

MONO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WATOD="$MONO_DIR/watod"
PROFILE="$MONO_DIR/src/perception/perception_bringup/config/bag_recorder/pano_cameras_lidar_cc.yaml"

usage() {
  echo "Usage: $0 [up|status|record|down] [--b|--bevfusion] [--wm|--world-modeling] [--p|--prediction]" \
    "[--a|--action | --fp|--fake-planner | --s|--sensors-only]" >&2
  exit 1
}

COMMAND=up
WITH_BEVFUSION=false
WITH_WORLD_MODELING=false
WITH_PREDICTION=false
# fake_planner (default) | action | none
CONTROLLER_MODE=""
command_set=false
set_controller() {
  if [[ -n "$CONTROLLER_MODE" && "$CONTROLLER_MODE" != "$1" ]]; then
    echo "--a, --fp and --s are exclusive (both controllers publish /action/ackermann); pick one." >&2
    exit 1
  fi
  CONTROLLER_MODE=$1
}
for arg in "$@"; do
  case "$arg" in
    --b | --bevfusion) WITH_BEVFUSION=true ;;
    --wm | --world-modeling) WITH_WORLD_MODELING=true ;;
    --p | --prediction)
      # TODO(ashish): re-enable once prediction merges in (prediction_ml, the AV2 contract and
      # the mtr_planar_inputs launch arg are not on this branch yet)
      echo "--p is disabled until prediction merges in." >&2
      exit 1
      # WITH_PREDICTION=true
      ;;
    --a | --action) set_controller action ;;
    --fp | --fake-planner) set_controller fake_planner ;;
    --s | --sensors-only) set_controller none ;;
    -h | --help) usage ;;
    up | status | record | down)
      $command_set && usage
      COMMAND=$arg
      command_set=true
      ;;
    *)
      echo "Unknown argument: $arg" >&2
      usage
      ;;
  esac
done

# prediction_ml is launched by world_modeling.launch.yaml and needs eidos for its map frame
$WITH_PREDICTION && WITH_WORLD_MODELING=true

CONTROLLER_MODE=${CONTROLLER_MODE:-fake_planner}
WITH_ACTION=false
WITH_FAKE_PLANNER=false
[[ "$CONTROLLER_MODE" == action ]] && WITH_ACTION=true
[[ "$CONTROLLER_MODE" == fake_planner ]] && WITH_FAKE_PLANNER=true
# The controllers need world modeling's odometry and TF (and, for --a, its lanelets and behaviour tree)
WITH_CONTROLLER=false
if $WITH_ACTION || $WITH_FAKE_PLANNER; then
  WITH_CONTROLLER=true
  WITH_WORLD_MODELING=true
fi

MODULES=(-m interfacing:dev -m perception:dev)
$WITH_WORLD_MODELING && MODULES+=(-m world_modeling:dev)
$WITH_CONTROLLER && MODULES+=(-m action:dev)
# down stops every container this script can start, whatever flags were used for up
ALL_MODULES=(-m interfacing:dev -m perception:dev -m world_modeling:dev -m action:dev)

# Same config watod reads, so the container names match
[[ -f "$MONO_DIR/watod-config.sh" ]] && source "$MONO_DIR/watod-config.sh"
[[ -f "$MONO_DIR/watod-config.local.sh" ]] && source "$MONO_DIR/watod-config.local.sh"
PROJECT="${COMPOSE_PROJECT_NAME:-watod_$USER}"
INTERFACING="$PROJECT-interfacing_bringup_dev-1"
PERCEPTION="$PROJECT-perception_bringup_dev-1"
WORLD_MODELING="$PROJECT-world_modeling_bringup_dev-1"
ACTION="$PROJECT-action_bringup_dev-1"
# Runs the Zenoh router and the Foxglove bridge
INFRASTRUCTURE="$PROJECT-infrastructure_bringup-1"
export BAG_DIRECTORY="${BAG_DIRECTORY:-/mnt/data/bags}"

# MTR prediction (Argoverse 2 model). The engine is machine-local: build it on this machine with
# the steps in src/world_modeling/prediction_ml/DEVELOPING.md. Paths are inside the world modeling
# dev container, which mounts $MONO_DIR/models at /ws/models.
MTR_ENGINE=/ws/models/prediction/mtr_av2_r2.engine

# Run a command inside a dev container with ROS and the workspace sourced.
# docker exec skips the entrypoint, so the Isaac ROS underlay (rectify, H.264 encoder) is sourced here.
in_container() {
  local container=$1
  shift
  docker exec "$container" bash -c "
    source /opt/ros/\$ROS_DISTRO/setup.bash
    [[ -n \"\${ISAAC_ROS_INSTALL:-}\" ]] && source \"\$ISAAC_ROS_INSTALL/local_setup.bash\"
    [[ -f /ws/install/setup.bash ]] && source /ws/install/setup.bash
    $*"
}

# Same, but detached; output goes to a log file inside the container
in_container_detached() {
  local container=$1 log=$2
  shift 2
  docker exec -d "$container" bash -c "
    source /opt/ros/\$ROS_DISTRO/setup.bash
    [[ -n \"\${ISAAC_ROS_INSTALL:-}\" ]] && source \"\$ISAAC_ROS_INSTALL/local_setup.bash\"
    source /ws/install/setup.bash
    { $*; } > $log 2>&1"
}

container_running() {
  [[ "$(docker inspect -f '{{.State.Running}}' "$1" 2> /dev/null)" == true ]]
}

# [x]yz patterns keep pgrep from matching the bash -c wrapper that runs it
full_perception_running() {
  container_running "$PERCEPTION" \
    && in_container "$PERCEPTION" "pgrep -f '[p]erception_bringup perception.launch' > /dev/null"
}

cameras_only_running() {
  container_running "$PERCEPTION" && in_container "$PERCEPTION" "pgrep -f '[c]amera_container' > /dev/null"
}

world_modeling_running() {
  container_running "$WORLD_MODELING" \
    && in_container "$WORLD_MODELING" "pgrep -f '[w]orld_modeling_bringup world_modeling.launch' > /dev/null"
}

action_running() {
  container_running "$ACTION" && in_container "$ACTION" "pgrep -f '[a]ction_bringup action.launch' > /dev/null"
}

fake_planner_running() {
  container_running "$ACTION" && in_container "$ACTION" "pgrep -f '[f]ake_planner fake_planner_vehicle.launch' > /dev/null"
}

profile_topics() {
  python3 -c 'import sys, yaml
print("\n".join(yaml.safe_load(open(sys.argv[1]))["bag_recorder"]["ros__parameters"]["record"]["topics"]))' "$PROFILE"
}

preflight() {
  if pgrep -f "watod-compose.sh build" > /dev/null; then
    echo "A watod build is still running. Wait for it to finish, then rerun." >&2
    exit 1
  fi

  # The cameras and lidars only accept one driver at a time
  local others
  others=$(docker ps --format '{{.Names}}' | grep -E '(perception|interfacing)_bringup' | grep -v "^$PROJECT-" || true)
  if [[ -n "$others" ]]; then
    echo "Another stack is running sensor drivers. Ask its owner to stop it first:" >&2
    echo "$others" >&2
    exit 1
  fi

  # Each perception mode starts its own camera drivers, and the cameras accept one at a time
  if $WITH_BEVFUSION && cameras_only_running; then
    echo "Cameras-only drivers are running. Run ./record_session.sh down, then up --b." >&2
    exit 1
  fi
  if ! $WITH_BEVFUSION && full_perception_running; then
    echo "BEVFusion/tracking perception is running. Run ./record_session.sh down first, or keep it with up --b." >&2
    exit 1
  fi

  # World modeling only reads the prediction flags at launch
  if world_modeling_running; then
    echo "Note: world modeling is already running and keeps its current prediction mode;" >&2
    echo "      run ./record_session.sh down first to switch --p on or off." >&2
  fi

  if $WITH_PREDICTION && [[ ! -f "$MONO_DIR/models/prediction/$(basename "$MTR_ENGINE")" ]]; then
    echo "MTR engine not found at models/prediction/$(basename "$MTR_ENGINE")." >&2
    echo "Build it with the steps in src/world_modeling/prediction_ml/DEVELOPING.md." >&2
    exit 1
  fi

  if $WITH_PREDICTION && ! $WITH_BEVFUSION; then
    echo "Note: --p without --b: MTR prediction gets no tracked objects to predict." >&2
  fi

  # Only one controller may drive /action/ackermann
  if $WITH_ACTION && fake_planner_running; then
    echo "The fake planner rig is running. Run ./record_session.sh down first, or keep it with up --fp." >&2
    exit 1
  fi
  if $WITH_FAKE_PLANNER && action_running; then
    echo "The action stack is running. Run ./record_session.sh down first, or keep it with up --a." >&2
    exit 1
  fi
}

build() {
  # --base-paths src: /ws/bags is a bind mount of BAG_DIRECTORY and colcon must not crawl it
  # The whole workspace: interfacing_bringup does not declare every package its launch uses
  echo "==> Building interfacing (~2 min the first time, incremental after)"
  in_container "$INTERFACING" "cd /ws && colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF"

  if $WITH_BEVFUSION; then
    # perception.launch.yaml needs the camera drivers, BEVFusion and everything perception_bringup
    # depends on (tracking, patchwork++, camera_sync, spatial_association, ...)
    echo "==> Building perception (cameras, BEVFusion, tracking)"
    in_container "$PERCEPTION" "cd /ws \
      && colcon build --base-paths src --packages-up-to perception_bringup camera_aravis2 bevfusion \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF"
  else
    # Only what the camera launch needs. Ignoring the rest of the workspace stops colcon from
    # requiring perception_bringup's other dependencies (detection, tracking, ...) to be built.
    echo "==> Building camera drivers"
    in_container "$PERCEPTION" "cd /ws \
      && others=\$(colcon list --base-paths src --names-only | grep -vxE 'perception_bringup|camera_aravis2|camera_aravis2_msgs|camera_calib') \
      && colcon build --base-paths src --packages-up-to perception_bringup camera_aravis2 --packages-ignore \$others \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF"
  fi

  if $WITH_WORLD_MODELING; then
    # The whole workspace: prediction_ml is launched (on its fallback) even without --p
    echo "==> Building world modeling (localization, world model, prediction)"
    in_container "$WORLD_MODELING" "cd /ws && colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF"
  fi

  if $WITH_CONTROLLER; then
    echo "==> Building action (planners, pure pursuit, fake planner)"
    in_container "$ACTION" "cd /ws && colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF"
  fi
}

start() {
  if in_container "$INTERFACING" "pgrep -f '[i]nterfacing_bringup interfacing.launch' > /dev/null"; then
    echo "==> Interfacing drivers already running"
  else
    echo "==> Starting interfacing drivers (GPS, lidars, CAN)"
    in_container_detached "$INTERFACING" /tmp/interfacing.log \
      "ros2 launch interfacing_bringup interfacing.launch.yaml"
  fi

  if $WITH_BEVFUSION; then
    # The full perception launch: the camera drivers plus camera_sync, BEVFusion and tracking,
    # all in perception_container
    if full_perception_running; then
      echo "==> Perception already running"
    else
      echo "==> Starting perception (cameras, BEVFusion, tracking)"
      in_container_detached "$PERCEPTION" /tmp/perception.log \
        "ros2 launch perception_bringup perception.launch.yaml"
    fi
  else
    # Cameras only: a component container plus all_cameras_composed, without the
    # detection/tracking nodes that perception.launch.yaml also starts
    if cameras_only_running; then
      echo "==> Camera drivers already running"
    else
      echo "==> Starting camera drivers"
      in_container_detached "$PERCEPTION" /tmp/cameras.log \
        "ros2 run rclcpp_components component_container_mt --ros-args -r __node:=camera_container &
         ros2 launch perception_bringup all_cameras_composed.yaml container_name:=camera_container
         wait"
    fi
  fi

  if $WITH_WORLD_MODELING; then
    if world_modeling_running; then
      echo "==> World modeling already running"
    else
      # Eidos runs SLAM from wherever the car starts (no prior map): localization mode only works on
      # the test track. MTR needs its map frame and ego pose; the OSM lanelets are optional.
      # eidos_map_path is '' (quotes included): ros2 launch rejects an empty value, and launch_ros
      # parses the quotes as YAML into the empty path that skips loading a map.
      # Without --p, mtr_mode stays at its launch default (disabled): prediction_ml still publishes
      # the world object seeds, from its fallback only.
      # --a follows the test track lanelets, so it needs the launch defaults: localization on the
      # test track's prior map, which puts the car in the lanelet map's frame.
      local eidos_args="eidos_config:=\$(ros2 pkg prefix world_modeling_bringup)/share/world_modeling_bringup/config/eidos_slam.yaml \
          eidos_map_path:=\"''\"" localization="eidos SLAM"
      if $WITH_ACTION; then
        eidos_args="" localization="eidos localization on the test track map"
      fi
      local prediction_args="" what="$localization, world model, prediction fallback"
      if $WITH_PREDICTION; then
        prediction_args="mtr_mode:=tensorrt mtr_engine_path:=$MTR_ENGINE mtr_planar_inputs:=true \
          mtr_metadata_path:=\$(ros2 pkg prefix prediction_ml)/share/prediction_ml/config/contract_8_target_av2.yaml"
        what="$localization, world model, MTR prediction"
      fi
      echo "==> Starting world modeling ($what)"
      in_container_detached "$WORLD_MODELING" /tmp/world_modeling.log \
        "ros2 launch world_modeling_bringup world_modeling.launch.yaml \
          $eidos_args \
          $prediction_args"
    fi
  fi

  if $WITH_ACTION; then
    if action_running; then
      echo "==> Action stack already running"
    else
      echo "==> Starting action stack (lattice planner, trajectory planner, pure pursuit)"
      in_container_detached "$ACTION" /tmp/action.log "ros2 launch action_bringup action.launch.yaml"
    fi
  fi

  if $WITH_FAKE_PLANNER; then
    if fake_planner_running; then
      echo "==> Fake planner rig already running"
    else
      # Anchors the maneuver on the pose the car is at now; holds in standby until released
      echo "==> Starting fake planner rig (pure pursuit, maneuver ${MANEUVER:-steady_state_slalom})"
      in_container_detached "$ACTION" /tmp/fake_planner.log \
        "ros2 launch fake_planner fake_planner_vehicle.launch.yaml maneuver:=${MANEUVER:-steady_state_slalom}"
    fi
  fi
}

# Prints each topic's publish rate over 5 s, measured from inside the given container
topic_rates() {
  local container=$1
  shift
  in_container "$container" "
    for t in $*; do
      ( rate=\$(timeout -s INT 5 ros2 topic hz \"\$t\" 2>/dev/null | grep -m1 -o 'average rate: [0-9.]*' | cut -d' ' -f3)
        printf '  %-48s %s Hz\n' \"\$t\" \"\${rate:--}\" ) &
    done
    wait"
}

# Checks the sensor topics, plus perception, world modeling and controller outputs when those are running
status() {
  echo "==> Publish rates over 5 s (blank = nothing received)"
  local topics=(
    /camera_pano_nn/image_rect_compressed /camera_pano_ne/image_rect_compressed
    /camera_pano_ee/image_rect_compressed /camera_pano_se/image_rect_compressed
    /camera_pano_ss/image_rect_compressed /camera_pano_sw/image_rect_compressed
    /camera_pano_ww/image_rect_compressed /camera_pano_nw/image_rect_compressed
    /lidar_cc/velodyne_points /novatel/oem7/fix /interfacing/can_state_estimator/body_velocity
  )
  # Not recorded: BEVFusion, tracking and prediction outputs
  full_perception_running && topics+=(/perception/detections_3d_bev /perception/detections_3D_tracked)
  world_modeling_running && topics+=(/world_modeling/world_object_seeds)
  # Recorded: the controller command chain and the pose it runs on. The /action topics are checked
  # from the action container, which has their message types. /action/ackermann stays blank while
  # the fake planner is in standby.
  local action_topics=()
  if action_running || fake_planner_running; then
    topics+=(/interfacing/can_state_estimator/steering_angle /world_modeling/transform/odometry)
    action_topics+=(/action/ackermann /action/controller_status)
  fi
  action_running && action_topics+=(/action/trajectory_planning/trajectory /behaviour/execute_behaviour)
  fake_planner_running && action_topics+=(/action/fake_planner/trajectory)

  topic_rates "$PERCEPTION" "${topics[@]}"
  ((${#action_topics[@]})) && topic_rates "$ACTION" "${action_topics[@]}"

  local port
  port=$(docker inspect -f '{{join .Config.Cmd " "}}' "$INFRASTRUCTURE" 2> /dev/null \
    | grep -o 'foxglove_port:=[0-9]*' | cut -d= -f2 || true)
  if [[ -n "$port" ]] && ss -ltn "sport = :$port" | grep -q LISTEN; then
    echo "  Foxglove bridge: ws://$(hostname):$port"
  else
    echo "  Foxglove bridge: not listening (is $INFRASTRUCTURE running?)"
  fi
}

case "$COMMAND" in
  up)
    preflight
    started="interfacing + perception dev"
    $WITH_WORLD_MODELING && started+=" + world modeling dev"
    $WITH_CONTROLLER && started+=" + action dev"
    echo "==> Starting containers ($started, infrastructure)"
    "$WATOD" "${MODULES[@]}" up -d
    build
    start
    echo "==> Waiting 20 s for the drivers to come up"
    sleep 20
    status
    echo
    echo "Drivers are running; nothing is being recorded."
    if $WITH_BEVFUSION; then
      echo "  BEVFusion loads its engines ~20 s after start and can take a minute or two more;"
      echo "  rerun ./record_session.sh status if its topics are still blank."
      echo "  Logs:   docker exec $PERCEPTION tail -f /tmp/perception.log"
    else
      echo "  Logs:   docker exec $PERCEPTION tail -f /tmp/cameras.log"
    fi
    $WITH_WORLD_MODELING && echo "          docker exec $WORLD_MODELING tail -f /tmp/world_modeling.log"
    $WITH_ACTION && echo "          docker exec $ACTION tail -f /tmp/action.log"
    $WITH_FAKE_PLANNER && echo "          docker exec $ACTION tail -f /tmp/fake_planner.log"
    echo "          docker exec $INTERFACING tail -f /tmp/interfacing.log"
    echo "  Record: ./record_session.sh record   (Ctrl+C to stop)"
    echo "  Foxglove can stay connected while recording; close image panels to spare CPU."
    echo "  Keep infrastructure running: its Zenoh router is how the recorder finds the topics."
    if $WITH_FAKE_PLANNER; then
      srv=/action/fake_planner/fake_planner_node
      echo "  Fake planner is in standby (maneuver anchored where the car first had odometry)."
      echo "  At the test spot: reset (re-anchors on the current pose), start recording, then start"
      echo "  with the safety driver ready; stop_trajectory puts it back in standby:"
      echo "    docker exec $ACTION bash -c 'source /ws/install/setup.bash &&" \
        "ros2 service call $srv/reset std_srvs/srv/Trigger'"
      echo "    docker exec $ACTION bash -c 'source /ws/install/setup.bash &&" \
        "ros2 service call $srv/start_trajectory std_srvs/srv/Trigger'"
      echo "  Sensors only, no controller: ./record_session.sh down, then up --s"
    fi
    ;;
  status)
    status
    ;;
  record)
    # Only the profile's topics (sensors + controller debug): perception and prediction outputs are left out
    mapfile -t topics < <(profile_topics)
    "$WATOD" "${MODULES[@]}" bag record -o "pano_lidar_cc_$(date +%Y%m%d_%H%M%S)" --topics "${topics[@]}"
    ;;
  down)
    "$WATOD" "${ALL_MODULES[@]}" down
    ;;
esac
