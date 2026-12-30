# Optional integrations

Run these examples from `tools/watosim`. Use fresh output paths for each run. The CPU examples work independently of ROS 2 and CUDA.

## Tile LiDAR on CPU

The `drive` extra installs `embreex` for ray intersections. Use a Python and platform combination with an available wheel. The scanner reads road and obstacle geometry from `terrain.npz` and `obstacles.npz`. Camera appearance has no effect on range measurements.

```bash
uv run --locked --python 3.11 --extra drive python -m watosim.demo runs/lidar-tile
uv run --locked --python 3.11 --extra drive watosim drive runs/lidar-tile \
  --traffic junction --seconds 12 --out runs/lidar-drive
```

If the native binding is unavailable, `uv run --locked --python 3.11 watosim run crossing --out runs/crossing` exercises the analytic sensor on a scripted scene.

## Reactive traffic with SUMO

In the bundled `sumo` scenario, WATOSim controls EVE and SUMO controls the lead and following vehicles. This worker supports one straight, one-way lane. Use the tile traffic presets for intersections and pedestrians.

```bash
uv run --locked --python 3.11 --extra sumo watosim run sumo --out runs/sumo
```

Both `sumo` and `netconvert` must be on the process path. The extra supplies them on platforms with compatible wheels. The worker uses a local TraCI connection and closes it when the run ends.

## Vehicle dynamics with PyChrono

Install the native Project Chrono bindings in a separate environment. The CPU backend simulates a multibody sedan with suspension and tyre dynamics. This scripted crossing uses flat terrain. Omit `--physics chrono` for the default bicycle model.

```bash
micromamba create -y -n watosim-chrono -c projectchrono/label/release -c conda-forge \
  python=3.12 pychrono=10.0.0 numpy pillow pip
micromamba run -n watosim-chrono python -m pip install .
micromamba run -n watosim-chrono python -m watosim run ringroad-crossing \
  --physics chrono --seed 37 --out runs/chrono
```

## EVE closed loop

For ROS 2 perception through control, use the [EVE integration guide](eve.md). The guide includes WATO BEVFusion, Eidos, the world model and behaviour tree, lattice and trajectory planning, and a choice of controller. The shorter controller-only exercise below isolates a different question.

## Isolated ROS 2 controller bridge

The same isolation checks apply to `watosim run --policy ros`. Run it inside the offline container described below. For a recording without a live ROS graph, use `--mcap` with the built-in policy.

Use an offline Linux container with ROS 2 Jazzy, WATOSim, `rclpy`, `ackermann_msgs`, `behaviour_msgs`, `wato_trajectory_msgs` and the compiled WATO controller already installed and sourced. Supply your own image as `WATO_IMAGE`. Its entrypoint must source the ROS and WATO environments before running the supplied command.

```bash
docker run --rm --network none \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e WATOSIM_ISOLATED_TEST=1 \
  "$WATO_IMAGE" python3 -m watosim.wato_bridge --controller pure-pursuit
```

The [bridge](../watosim/wato_bridge.py) checks both environment variables and requires `lo` to be the only network interface. Keep it disconnected from vehicle hardware and live ROS graphs. WATOSim supplies observations and a trajectory. The controller supplies commands on `/vehicle/command/ackermann`. Inspect the printed JSON for `passed`. Use `--controller mpc` with the compiled MPC node. The default exercise covers controller response to a sensor dropout. It does not launch the full EVE stack.

## Offline Gaussian rendering on CUDA

For a static chase view along the generated tile's path, use a separate Linux x86-64 environment with an NVIDIA driver compatible with CUDA 12.4. The following wheels target Python 3.10 and PyTorch 2.4.1. Generate `runs/lidar-tile` above first.

```bash
uv venv --python 3.10 .cuda
uv pip install --python .cuda/bin/python 'torch==2.4.1+cu124' \
  --index-url https://download.pytorch.org/whl/cu124
uv pip install --python .cuda/bin/python 'gsplat==1.5.3+pt24cu124' \
  --extra-index-url https://docs.gsplat.studio/whl/pt24cu124 \
  'numpy<2' 'opencv-python-headless<4.12' packaging setuptools scipy .
.cuda/bin/watosim reality-view runs/lidar-tile runs/observer.png --start 7 --scale 0.5
```

For a movie, replace the PNG path with `runs/observer.mp4` and install FFmpeg with libx264. The renderer follows `path.npz` and renders the static scene. It does not replay dynamic traffic or closed-loop commands.
