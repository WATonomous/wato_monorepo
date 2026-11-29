# EVE operator window

The window is a ROS client process. The behaviour backend owns mission phase, route approval
and execution authority; closing the window does not cancel or stop the mission.

## Local desktop

With the workspace built and sourced, open a client alongside an already running backend:

```sh
ros2 run behaviour_ui operator_ui --ros-args -p use_sim_time:=true
```

Use `use_sim_time:=false` with a real-time backend. The UI and backend must use the same
ROS domain and middleware. The window displays the backend's candidate identity and command
acceptance/completion separately. A map click fills the goal coordinates; Submit Goal sends
them. Confirm refers to the displayed candidate. Stale state disables ordinary commands;
Stop remains available. Reset completes only after the backend verifies hold and cleanup.

Both bringup files default to headless operation. A desktop launch can include the window:

```sh
ros2 launch world_modeling_bringup world_modeling_sim.launch.yaml use_eidos:=false operator_ui:=true
ros2 launch world_modeling_bringup world_modeling.launch.yaml operator_ui:=true
```

The Qt dependency is `python3-pyqt5`. No display is needed when `operator_ui:=false`.
The client reads `/behaviour/state` and `/behaviour/events`, and calls `/behaviour/command`.
It never publishes execution authority or trajectories.

## Operator laptop through the existing Zenoh router

Build and source matching `behaviour_ui` and `behaviour_msgs` packages on the laptop, with
`rmw_zenoh_cpp` and PyQt5 installed. Use the backend's `ROS_DOMAIN_ID` and clock mode.
For a backend running the repository's Zenoh router on port 7447, open an SSH tunnel:

```sh
ssh -N -L 17447:127.0.0.1:7447 operator@eve-host
```

In a second laptop terminal, from this repository root:

```sh
cp docker/config/rmw_zenoh_session_config.json5 /tmp/eve-operator-session.json5
python3 - <<'PY'
from pathlib import Path
p = Path('/tmp/eve-operator-session.json5')
p.write_text(p.read_text().replace('"tcp/localhost:7447"', '"tcp/127.0.0.1:17447"'))
PY
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_SESSION_CONFIG_URI=/tmp/eve-operator-session.json5
export ROS_DOMAIN_ID=0  # Replace with the backend's domain.
ros2 run behaviour_ui operator_ui --ros-args -p use_sim_time:=true
```

This routes ROS messages and services through the existing middleware endpoint. A real-time
backend and laptop need synchronized clocks; a simulation client must receive the same `/clock`.
The repository's session configuration documents the router endpoint and the watod configuration
exposes `ZENOH_SESSION_CONFIG_URI`. This laptop connection procedure has not yet been tested
against a remote backend in this workspace.

## Stationary acceptance fixture

In the Jazzy check container after building the mission, UI, world model, lattice planner,
trajectory planner and pure pursuit packages:

```sh
ROS_DOMAIN_ID=146 QT_QPA_PLATFORM=offscreen \
  python3 /repo/docs/behaviour-v2/reproduction/operator_demo.py
```

The fixture launches real ROS processes on an isolated domain, publishes a stationary ego and
an empty costmap, drives the Qt buttons and saves screenshots and command identities under
`/tmp/eve-operator-demo`. Virtual wall services are fixture stubs; there is no actuator or CARLA
bridge attached. CARLA intersection verification is a separate acceptance requirement.
