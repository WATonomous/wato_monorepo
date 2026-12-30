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

4. Open [Reality View](http://127.0.0.1:8810/), keep **Chase** and **Auto** selected, then press **Drive**. Watch the target speed fall to zero before the stop line. Sign in to Foxglove in the right panel and choose **Speed** to compare commanded and actual speeds. For offline use, follow the [local panel instructions](#native-panels-inside-reality-view).

The initial view is paused. One browser session and the optional Foxglove controller share the simulation clock. Save your run before pressing **R**, changing traffic or applying a scene. Stop the server with **Ctrl+C**. If the ports are busy, change both port numbers and open the corresponding addresses.

## Run EVE in closed loop

Use the [v2.6 ROS 2 guide](docs/eve.md) for the eight-camera BEVFusion drive or the LiDAR-only barrier test. Both run WATO’s localization, world model, behaviour tree, lattice and trajectory planners and selected controller against the simulated vehicle. You can inspect the ROS recording in Foxglove. The normal browser drive stays independent of ROS.

## WATonomous branding

Reality View, the full circuit and the survey share [WATonomous blue](https://github.com/WATonomous/wato_website_v2/blob/main/tailwind.config.js#L26-L47) (`#1F5D96`) and the [team website’s Styrene A typeface](https://github.com/WATonomous/wato_website_v2/blob/main/components/Layout.tsx#L9-L31). The header switches from the full wordmark to the W mark on small screens.

If Styrene A is installed locally, the browser can use it directly. To serve licensed copies with the simulator, set `WATOSIM_FONT_DIR` to the font directory or put the files in `.wato-fonts/` in the directory where you launch WATOSim. Restart the server. It recognizes `StyreneA-Regular.otf`, `StyreneA-Medium.otf`, `StyreneA-Bold.otf` and `StyreneA-Black.otf`. These files are optional and excluded from the distribution. The bundled Inter font works offline.

Foxglove controls its own interface. The supplied layouts use WATOSim colors for LiDAR and speed plots. To preserve a customized desktop layout, import the updated JSON as a separate layout.

## Dynamic world in v2.4

Try the five-actor crossing on the same Ring Road segment. Stop the earlier server first if you want to reuse its ports.

```bash
uv run --locked --python 3.11 --extra drive --extra live \
  watosim play ring-road --traffic dynamic --weather dusk --forecast \
  --port 8810 --foxglove-port 8811
```

Press **Drive**. An SUV passes EVE. A pedestrian walks along the verge, checks the crossing and turns onto the road. A cyclist approaches from the other side and waits for a gap. The oncoming sedan yields and the van queues behind it. Both vehicles resume as the crossing clears and the light turns green. Change the start speed or a crossing delay to test a different interaction.

- **Edit scene → Actors** controls speed, timing and placement. **Approach (m)** sets the distance along the road before a pedestrian or cyclist turns. A positive value increases local X. Use zero for a direct crossing or at least 2 m in either direction.
- **World → Atmosphere** offers **Clear**, **Rain at dusk**, **Shower** and **Fog**. Set a start time, duration and target values, then choose **Apply & reset**. The dusk preset fades from daylight to 60% rain, 145 m visibility and 82% twilight between 1 and 12 seconds. Pause and reset use simulation time.
- **File → Save scene** writes a version 2 JSON file with traffic, signal and weather. Import it in the editor and apply it, or pass it to `--scene`. Version 1 traffic files still work. **Save run** also records sensors, commands and the weather on each physics tick.

For a fixed environment, use `--rain 0.4 --visibility 180 --twilight 0.7 --exposure 0`. For a custom transition, save the following as `weather.json` and use `--weather-file weather.json` with `play` or `drive`. Choose one of fixed settings, a file or a preset. Any explicit choice replaces the weather in a scene file.

```json
{
  "rain": 0,
  "visibility": 2000,
  "twilight": 0,
  "exposure": 0,
  "transition": {
    "start_s": 1,
    "duration_s": 11,
    "rain": 0.6,
    "visibility": 145,
    "twilight": 0.82
  }
}
```

The schedule changes illumination, optical haze, rain streaks, wet-road highlights and distance-dependent LiDAR return loss. Visibility interpolates in inverse metres. Omitted targets retain the initial value. The daylight capture still contains baked shadows. These are synthetic sensor perturbations with unchanged tire friction. The traffic agents use rules for gaps, following and signals. They have no learned behaviour policy.

## Edit and replay a crossing

1. Pause with **P** and choose **Edit scene**. Click an actor to change its speed or spawn time. To add one, select a model, press **+ Place**, click a lane and drag the label to adjust its start.
2. In **World**, change the signal timing, visibility or LiDAR dropout. Choose **Apply & reset** and press **Drive**.
3. Pause and drag the timeline to find the first braking command. Use the step buttons for individual 1/60 s frames. Choose **Go live** to return to the current state.
4. **File → Save scene** exports the actors, signal and weather. **File → Save run** includes the simulation settings, command history and state. **File → Import scene or run** loads either JSON file. Imported runs open for review.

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

### Native panels inside Reality View

With `--foxglove-port`, WATOSim opens [Foxglove Embed](https://docs.foxglove.dev/docs/embed) alongside the driving view. Sign in to an organization with embedding access and a seat that supports live connections. Use Chrome on localhost. No API key or Foxglove Desktop installation is needed for this view.

- The native **3D** panel shows roof LiDAR and radar relative to EVE. The **Odometry**, **Speed** and **IMU** tabs show ROS 2 messages and a plot of actual and target speeds. With `--forecast`, enable `/watosim/forecast_400ms` in the 3D panel’s topic settings to show predicted occupancy.
- Drag the divider or maximize the dock to inspect a point. Foxglove saves layout edits in the browser. **Reconnect** reloads the viewer. Closing the dock restores the local panels. **Layout → Show Foxglove** brings it back.
- The [parent-owned transport](https://docs.foxglove.dev/docs/embed/parent-owned-live-transport) opens only the simulator’s loopback WebSocket. The Foxglove-hosted frame receives subscribed topic data. The dock accepts subscriptions and blocks publishing and service calls. Use **Drive**, **Pause** and **Reset** in WATOSim.
- Reviewing a saved JSON run disconnects the live viewer. Choose **Go live** to resume. To inspect recorded sensor messages, open a recorded MCAP in Foxglove.
- For a local-only browser session without the hosted viewer, open [local panels](http://127.0.0.1:8810/?panels=local) or omit `--foxglove-port`, `--live-camera synthesis` and `--extra live`. Local panels retain the **F** forecast shortcut.

### Foxglove Desktop and MCAP

Open `drive.mcap` in Foxglove, or connect to `ws://127.0.0.1:8811` using **Foxglove WebSocket** while the browser server is running. Import [WATOSim-Live.json](foxglove/WATOSim-Live.json) as a new layout for the live connection.

| Panel | What to inspect |
| --- | --- |
| 3D | Set the fixed frame to `map` and enable `/lidar_cc/velodyne_points`. |
| Plot | Compare `/world_modeling/slam/odometry.twist.twist.linear.x` and `/vehicle/command/ackermann.drive.speed`. |
| Image | Select `/camera_pano_nn/image_rect_compressed` for the optional live roof camera. The first subscriber needs a local C++17 compiler. The headless example records no images. |
| Raw Messages | Watch the tick, owner and contacts on `/watosim/state` during a live drive. |

Use the [optional control panel](foxglove/README.md) or the built-in service controls. Choose **Copy control token** in the browser’s Foxglove connection dialog and paste the token in the panel to enable control for this server session. The SDK accepts connections from other browser origins. Anyone who can reach the loopback socket can subscribe to sensor data. Omit `--foxglove-port` when working with sensitive recordings.

## Test from a clean checkout

Without the team scene pack, use the small procedural crossing to check the editor, vehicle dynamics and sensor pipeline. It uses the same EVE chase view on a fictional test road. It contains no trained forecast or Ring Road reconstruction.

```bash
uv run --locked --python 3.11 --extra drive python -m watosim.demo runs/test-tile
uv run --locked --python 3.11 --extra drive \
  watosim play runs/test-tile --traffic dynamic --weather dusk --port 8810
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
