# WATOSim

Drive EVE through a reconstructed section of the University of Waterloo's Ring Road, edit traffic and replay the same commands against a fresh simulation. This preview runs alongside the [CARLA simulation module](../../src/simulation/SIMULATION_README.md). It leaves the vehicle launch files and `watod` configuration unchanged.

[![WATO's Kia Soul approaching a crossing in Reality View with LiDAR and telemetry](../../.img/watosim/ring-road.gif)](../../.img/watosim/ring-road.mp4)

[Watch the full 17.5-second run](../../.img/watosim/ring-road.mp4). The simulated car brakes for a red light, waits while a cyclist and a pedestrian cross, then passes an oncoming bus. The vehicle and traffic react to simulation time. The background comes from a static Gaussian reconstruction.

## Drive Ring Road

Use Python 3.11 through [uv](https://docs.astral.sh/uv/), a desktop browser with WebGL 2 and the team’s **WATOSim Ring Road Drive Pack**. The scene is distributed separately. Ask the PR author for team access. This release uses no CARLA server, ROS installation or CUDA device for the browser view.

1. From the repository root, enter the simulator directory.

   ```bash
   cd tools/watosim
   ```

2. Extract `WATOSim-Ring-Road-Drive-Pack.zip` here. Check that `ring-road/scene.ply` and `ring-road/chase/eve.png` exist. If you already have the full WATOSim 2.1 alpha bundle, point the command at its existing `ring-road` folder instead. Keep scene data and recorded runs out of Git.

3. Start the local server.

   ```bash
   uv run --locked --python 3.11 --extra drive --extra live \
     watosim play ring-road --traffic junction --forecast \
     --port 8810 --foxglove-port 8811 --live-camera synthesis
   ```

4. Open [Reality View](http://127.0.0.1:8810/), keep **Chase** and **Auto** selected, then press **Drive**. Watch the target speed fall to zero before the stop line. Open **Plot** to compare commanded and actual speed. Press **F** to toggle the 400 ms forecast on the LiDAR panel.

The initial view is paused. One browser session and the optional Foxglove controller share the simulation clock. Save your run before pressing **R**, changing traffic or applying a scene. Stop the server with **Ctrl+C**. If the ports are busy, change both port numbers and open the corresponding addresses.

## Edit and replay a crossing

1. Pause with **P** and choose **Edit scene**. Click an actor to change its speed or spawn time. To add one, select a model, press **+ Place**, click a lane and drag the label to adjust its start.
2. In **World**, change the signal timing, visibility or LiDAR dropout. Choose **Apply & reset** and press **Drive**.
3. Pause and drag the timeline to find the first braking command. Use the step buttons for individual 1/60 s frames. Choose **Go live** to return to the current state.
4. **File → Save scene** exports the actors and signal. **File → Save run** includes the simulation settings, command history and state. **File → Import scene or run** loads either JSON file. Imported runs open for review.

Use **1 / 2 / 3** for chase, roof and free cameras. Free view pauses the simulation. Use **W / S** to accelerate or brake and **A / D** to steer. Driving input takes over from Auto. Press **M** to resume lane tracking.

## Record and verify without a browser

Run these commands from `tools/watosim`. Use a new output directory for each trial.

```bash
uv run --locked --python 3.11 --extra drive watosim drive ring-road \
  --traffic junction --seconds 17.5 --mcap --out runs/crossing
uv run --locked --python 3.11 --extra drive \
  python -m watosim.replay_drive ring-road runs/crossing
```

The directory contains `drive.mcap`, `config.json`, `states.jsonl` and `report.json`. Look for `"verified": true` and inspect the contact list. To check a browser export, replace `runs/crossing` in the second command with the path to `experiment.json`. Use the original scene and matching simulator version. This verifies reproduction of the recorded commands and measurements. It cannot establish how a physical vehicle would respond.

## Inspect data in Foxglove

Open `drive.mcap` in Foxglove, or connect to `ws://127.0.0.1:8811` using **Foxglove WebSocket** while the browser server is running. Import [WATOSim-Live.json](foxglove/WATOSim-Live.json) as a new layout for the live connection.

| Panel | What to inspect |
| --- | --- |
| 3D | Set the fixed frame to `map` and enable `/lidar_cc/velodyne_points`. |
| Plot | Compare `/world_modeling/slam/odometry.twist.twist.linear.x` and `/vehicle/command/ackermann.drive.speed`. |
| Image | Select `/camera_pano_nn/image_rect_compressed` for the optional live roof camera. The first subscriber needs a local C++17 compiler. The headless example records no images. |
| Raw Messages | Watch the tick, owner and contacts on `/watosim/state` during a live drive. |

Use the [optional control panel](foxglove/README.md) or the built-in service controls. The loopback connection allows clients to advance and reset the simulation. Keep it local. If you only need the browser, omit `--foxglove-port`, `--live-camera synthesis` and `--extra live`.

## Test from a clean checkout

Without the team scene pack, use the small procedural crossing to check the editor, vehicle dynamics and sensor pipeline. It uses the same EVE chase view on a fictional test road. It contains no trained forecast or Ring Road reconstruction.

```bash
uv run --locked --python 3.11 --extra drive python -m watosim.demo runs/test-tile
uv run --locked --python 3.11 --extra drive \
  watosim play runs/test-tile --traffic junction --port 8810
```

Generate the test tile once. The generator refuses to overwrite an existing directory. To run the Python test suite, use the following command. Some tests skip when a native runtime, trained model or archived report is unavailable.

```bash
uv run --locked --python 3.11 --extra dev --extra drive --extra live \
  --extra observer --extra scene --extra forecast --extra reality --extra sumo \
  python -m pytest -q -rs
```

## What the preview measures

- [TileDrive](watosim/drive.py) advances the bicycle model, traffic and sensors at a 60 Hz control rate. The default LiDAR rate is 10 Hz. Auto uses the built-in controller. The optional forecast is advisory.
- [Reality View](watosim/web/view.js) draws a static scene with simulated road users. The chase camera composites [EVE’s Kia Soul](../../src/interfacing/eve_description/meshes/kia_soul_ev.stl) using [Blender renders](tools/render_eve.py). Sensor housings and livery are approximations. The observer image is separate from the simulated sensor topics.
- The drive pack covers one editable segment. The extended survey, full-lap viewer, recorded EVE runs and experiment reports appear only with their additional files. The public checkout includes no raw capture or trained scene.
- The vehicle model has not matched CARLA braking response. Use [the existing simulation module](../../src/simulation/SIMULATION_README.md) for comparisons. This preview does not control EVE hardware.

See [optional integrations](docs/integrations.md), [traffic assets](docs/traffic-assets.md), [map attribution](watosim/data/NOTICE.txt), [Inter](docs/INTER-LICENSE) and [Lucide](docs/LUCIDE-LICENSE).
