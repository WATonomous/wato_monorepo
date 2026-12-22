# Eidos

<div align="center">
  <img src=".img/EIDOS.gif" height="250"/>
  <img src=".img/reloc.gif" height="250"/>
</div>

Eidos is a plugin-based LiDAR-inertial SLAM and localization system for ROS 2. In mapping it builds a map from sensor data. In localization it tracks the vehicle in a map built before. Eidos keeps a factor graph of vehicle poses and optimizes it with GTSAM's ISAM2. Plugins supply the sensors and the constraints, so a new sensor needs no change to the core:

- Factor plugins create graph states, or attach factors to states that another plugin created.
- Relocalization plugins find the start pose in a prior map.
- Visualization plugins publish the optimized state for RViz.

Eidos does not broadcast TF or run an EKF. The separate [`eidos_transform`](../eidos_transform/README.md) package fuses odometry and broadcasts `map->odom`, `odom->base_link` and `utm->map`. It takes its map-frame pose from the front end (`liso/odometry`), not from `slam/pose`.

## Quick start

`world_modeling.launch.yaml` starts `eidos` and `eidos_transform` together:

```bash
ros2 launch world_modeling_bringup world_modeling.launch.yaml                 # localization (default)
ros2 launch world_modeling_bringup world_modeling.launch.yaml mapping:=true   # mapping
```

The commands below start only `eidos_node` and its lifecycle manager, so nothing broadcasts `map->odom->base_link`.

For a bag, `use_sim_time:=true` and `--clock` belong together. Eidos ticks on ROS time, so without `/clock` it does nothing and warns `No SLAM tick for N s`. With `eidos_transform`, play with `--clock 200` or more, because it ticks at 200 Hz and at most once per `/clock` message.

**Mapping (live):**

```bash
ros2 launch eidos eidos.launch.yaml
```

**Localization (live):**

```bash
ros2 launch eidos eidos.launch.yaml \
  eidos_config_file:=$(ros2 pkg prefix eidos)/share/eidos/config/example_localization.yaml \
  eidos_map_path:=/path/to/map.map
```

**Mapping (from bag):**

```bash
ros2 launch eidos eidos.launch.yaml use_sim_time:=true

# In a separate terminal
ros2 bag play /path/to/bag --clock
```

**Localization (from bag):**

```bash
ros2 launch eidos eidos.launch.yaml \
  eidos_config_file:=$(ros2 pkg prefix eidos)/share/eidos/config/example_localization.yaml \
  eidos_map_path:=/path/to/map.map \
  use_sim_time:=true

# In a separate terminal
ros2 bag play /path/to/bag --clock
```

The example configs are `config/example_slam.yaml` and `config/example_localization.yaml`. Copy one and set the topic names, sensor frames and tuning for your platform.

`world_modeling_bringup/config` also has configs for an F1TENTH car (`eidos_slam_f1tenth*.yaml`). Run them on a converted bag (see [eidos_tools](../eidos_tools/README.md#bag-converters)) with `world_modeling_bringup/launch/eidos_f1tenth.launch.yaml config_file:=<config>`. Their Foxglove layouts are in the repository's `config/foxglove_config/`. The repository's `tools/eidos_offline_to_bag.sh` maps an EVE bag offline and merges the result into a copy of the bag.

## Mapping vs localization

Eidos has no global mode switch. Mapping and localization are two configurations of the same plugins. Each plugin's parameters decide whether it adds factors to the graph and where its submap comes from. `example_slam.yaml` and `example_localization.yaml` show both.

**Mapping** builds a new map. Factor plugins add constraints to the graph (`add_factors: true`), the optimizer runs whenever a plugin delivers factors, loop closures are on, and the result is saved to a `.map` file (see [Map files](#map-files)). Eidos publishes `slam/pose` after each optimization.

**Localization** tracks against a prior map. Factor plugins produce odometry only (`add_factors: false`) and match against the prior map's stored data instead of building new submaps. The `map->odom` transform follows LISO's match of each scan (`liso/odometry`).

**Sessions.** Every activation starts a new session in a new frame: the origin, or the place that relocalization finds in the prior map. It drops the keyframes of the previous session. Deactivation autosaves that session first, and `slam/save_map` works while the node is inactive.

## State machine

The node goes through these states, published on `slam/status` (`eidos_msgs/msg/SlamStatus`):

```
INITIALIZING ──on_activate()──> WARMING_UP ──all isReady()──> RELOCALIZING ──relocalized──> TRACKING
                                     │                              ^                           │
                                     └──no prior map────────────────┼──────────────────────────>┤
                                                                    └──tracking lost (optional)─┘
```

1. **INITIALIZING** (enum 0). The node is created but not yet configured and activated.
2. **WARMING_UP** (enum 1). `InitSequencer` polls every factor plugin's `isReady()` each tick ([`init_sequencer.cpp:handleWarmingUp`](src/init_sequencer.cpp)) and waits until **every** plugin is ready. In SLAM, `LisoFactor::isReady()` waits for roll and pitch from the IMU. An IMU that reports no orientation has to stand still for that ([`liso_factor.hpp:isReady`](include/eidos/plugins/factors/liso_factor.hpp)). The node then goes to RELOCALIZING if a prior map is loaded, else straight to TRACKING.
3. **RELOCALIZING** (enum 2). A prior map is loaded, and the node polls the relocalization plugins each tick. After `relocalization_timeout` seconds, `relocalization_timeout_action` decides. `wait` keeps polling and sets `relocalization_timed_out` in `slam/status`. `identity` starts tracking at the prior map's origin, which is wrong unless the vehicle is there.
4. **TRACKING** (enum 3). Factor plugins produce constraints, the graph optimizer runs, and poses are published. While a plugin reports that it lost track (LISO: no match for `liso_factor.tracking_lost.timeout`, 2 s), the node withholds `slam/pose` and `slam/odometry` and `slam/status` shows `tracking_lost`. The node then goes back to RELOCALIZING if `tracking_lost_relocalize_after` is > 0, a prior map is loaded and a relocalization plugin can run (GPS-ICP needs a recent fix). The localization configs use 5 s.

### When the node refuses to start

- **Configure fails** on an unknown plugin class, a missing `<name>.plugin`, a name used twice, two state-creating factor plugins, malformed noise values, values out of range (`slam_rate`, `map.autosave_keep`, `map.memory_budget_mb`), or an unknown `tick_mode` or `relocalization_timeout_action`. It warns about every parameter in the YAML that nothing uses, such as typos and removed keys.
- **Activate fails** (the lifecycle manager logs `Failed to activate node`) when `map.load_path` cannot be loaded or has no keyframes, when a plugin cannot work with a prior map, and when a prior map is loaded without a relocalization plugin under `relocalization_timeout_action: wait`.

### SLAM tick

`tick_mode` decides what runs a SLAM step (ask the plugins, optimize, publish):

- `ros_time` (default): a timer at `slam_rate` on the node's ROS clock. A bag gets the same number of steps per second of data at any playback rate. Without `/clock`, or while the bag is paused, no step runs, and `slam/status` is still published once a second.
- `wall`: a timer on the wall clock. The number of steps per second of data then depends on the playback rate.
- `on_data`: like `ros_time`, plus a step as soon as a plugin has a new keyframe. Before a step adds a state, it waits up to `on_data_latch_timeout` for the other plugins' data of that time. Use it for replays that must repeat.

### Deterministic replays

Two replays of a bag normally choose slightly different keyframes. To get identical ones, for example to compare two versions of the code, set

- `tick_mode: on_data`,
- `liso_factor.num_threads: 1` (parallel GICP sums in a varying order),
- `euclidean_distance_loop_closure_factor.deterministic: true`,
- `reliable` for `liso_factor.lidar_qos`, `liso_factor.imu_qos`, `liso_factor.guess.odom_qos` (if `guess.odom_topic` is set), `gps_factor.gps_qos` and `gps_factor.imu_qos`,

and play the bag at 0.5x or slower with reliable publishers:

```yaml
# replay_reliable.yaml
/lidar_cc/velodyne_points: {reliability: reliable, history: keep_last, depth: 200, durability: volatile}
/novatel/oem7/imu/data: {reliability: reliable, history: keep_last, depth: 1000, durability: volatile}
/novatel/oem7/fix: {reliability: reliable, history: keep_last, depth: 100, durability: volatile}
```

```bash
ros2 bag play <bag> --clock 200 --rate 0.5 --qos-profile-overrides-path replay_reliable.yaml
```

The overrides are required: a reliable subscription receives nothing from the best-effort publisher that `ros2 bag play` creates by default. The waits inside Eidos have time limits, so runs can still differ on an overloaded computer. Do not use these settings live: they are slower and not more accurate. What LISO waits for: [LisoFactor](docs/plugins/factors/liso_factor.md#deterministic-replays).

## Configuration

All parameters are under `/**/eidos_node/ros__parameters`. `example_slam.yaml` and `example_localization.yaml` have the same parameters with different values.

The tables below list the core parameters. Plugin parameters are on the plugin pages. The default columns show the values of the two example configs. "(not set)" means that the config does not set it and the code default is shown.

### Frames

| Parameter | SLAM Default | Localization Default | Description |
|---|---|---|---|
| `frames.base_link` | `"base_footprint"` | `"base_footprint"` | Robot body frame |
| `frames.map` | `"map"` | `"map"` | Map frame (global) |

### Core

| Parameter | SLAM Default | Localization Default | Description |
|---|---|---|---|
| `slam_rate` | `10.0` | `10.0` | Main SLAM loop frequency (Hz) on `tick_mode`'s clock, > 0 |
| `tick_mode` | `ros_time` | `ros_time` | `ros_time`, `wall` or `on_data`, see [SLAM tick](#slam-tick) |
| `on_data_latch_timeout` | `0.2` (not set) | `0.2` (not set) | `on_data` only: longest wait for the plugins' data of a new state (s of ROS time, capped at max(1 s, 5x this) of wall time) |
| `allow_multiple_state_creators` | `false` (not set) | `false` (not set) | Let several factor plugins create states. Not validated: their chains are connected only weakly |
| `relocalization_timeout` | `30.0` | `180.0` | Seconds of relocalizing before `relocalization_timeout_action` applies |
| `relocalization_timeout_action` | `wait` (not set) | `wait` | `wait` or `identity`, see [State machine](#state-machine) |
| `tracking_lost_relocalize_after` | `0.0` (not set) | `5.0` | Seconds tracking may stay lost before the node relocalizes; `0` = never |

### ISAM2 optimizer

| Parameter | SLAM Default | Localization Default | Description |
|---|---|---|---|
| `isam2.update_iterations` | `2` | (not set) | ISAM2 update iterations per optimization step |
| `isam2.correction_iterations` | `5` | (not set) | Extra iterations when a correction factor (e.g. GPS) is added |
| `isam2.loop_closure_iterations` | `5` | (not set) | Extra iterations when loop closure is detected (code default 20) |
| `isam2.relinearize_threshold` | `0.01` | `0.01` | Variable relinearization threshold |
| `isam2.relinearize_skip` | `1` | `1` | Steps between relinearization checks |

### Prior

| Parameter | SLAM Default | Localization Default | Description |
|---|---|---|---|
| `prior.pose_cov` | `[1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2]` | `[1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2]` | Prior factor variances on the first state of a session [x, y, z, roll, pitch, yaw] (m^2, rad^2) |

### Map

| Parameter | SLAM Default | Localization Default | Description |
|---|---|---|---|
| `map.load_path` | `""` | `"/opt/watonomous/maps/wrestrc.map"` | Path to load a prior map on activation. Empty = no load. Overridden by `eidos_map_path` launch arg in localization mode. |
| `map.save_path` | `"/opt/watonomous/maps/wrestrc.map"` | `""` | Default save path used by `save_map` service when no path is specified in the request; also the base name of the autosave file. |
| `map.autosave_on_exit` | `true` | `true` (not set) | Save a changed session on deactivate, shutdown and Ctrl-C. Off when `autosave_path` and `save_path` are both empty |
| `map.autosave_path` | `""` | (not set) | Autosave file; empty = `<save_path stem>.autosave<ext>` |
| `map.autosave_keep` | `3` | `3` (not set) | Autosave files kept, the newest included (1-1000) |
| `map.autosave_period` | `0.0` | `0.0` (not set) | Seconds between autosaves while active, `0` = off; needs `map.autosave_on_exit`. Waits at least 20 times the duration of the last autosave |
| `map.memory_budget_mb` | `0` | `512` | Limit on keyframe data in memory (MB), `0` = none, see [Memory budget](#memory-budget) |
| `map.spill_directory` | `""` | `""` | Directory of the spill file; empty = system temp directory. Must be on a disk, not tmpfs |

### Plugins

Each plugin is configured under its own YAML namespace. [PLUGINS.md](PLUGINS.md#plugin-documentation) lists the plugins and links each one's parameter page.

## Map files

Eidos stores a map as an SQLite database with the `.map` extension. It holds the keyframe poses, the keyframes' point clouds and other data, the graph edges, and global data such as the GPS factor's UTM-to-map anchor.

**Saving a map:**

```bash
# Save to a given path:
ros2 service call /world_modeling/slam/save_map eidos_msgs/srv/SaveMap "{filepath: '/opt/watonomous/maps/wrestrc.map'}"

# Or with an empty filepath to use map.save_path:
ros2 service call /world_modeling/slam/save_map eidos_msgs/srv/SaveMap "{filepath: ''}"
```

The service refuses a map without keyframes (unless `allow_empty: true`) and keeps an existing file as `<path>.bak`. With `world_modeling.launch.yaml mapping:=true`, `map.save_path` is the launch argument `eidos_save_path`, by default the map that localization loads.

**Autosave.** A changed session is also saved on deactivate, shutdown and Ctrl-C, to `<save_path stem>.autosave.map`. That file holds the newest session. Earlier ones move to `.autosave.1.map`, `.autosave.2.map`, and so on, up to `map.autosave_keep` files. An autosave never overwrites `map.save_path`, and localization never loads it: rename it or pass it as `eidos_map_path` to use it.

- **Wait for `Autosave done`** after Ctrl-C and do not press Ctrl-C again. The launch files allow 30 s + 30 s (`sigterm_timeout`, `sigkill_timeout`), enough for a map of about 16 GB (3 hours of EVE mapping). Use larger values for larger maps. `docker stop` allows only 10 s by default (about 2.7 GB).
- **A crash loses everything since the last save.** With `map.autosave_period`, the session is also saved in the background while mapping (`eidos_slam.yaml`: every 300 s). Each save writes the whole map (about 2 s per GB), and up to three copies are on disk meanwhile.

**Loading a map:**

```bash
# Through the service (only while the node is inactive; used from the next activation on):
ros2 service call /world_modeling/slam/load_map eidos_msgs/srv/LoadMap "{filepath: '/opt/watonomous/maps/wrestrc.map'}"

# Or through the config (loaded on node activation):
# Set map.load_path in the YAML config, or pass eidos_map_path:= at launch.
```

Loading is refused for a file that is unreadable or has no keyframes. The service also refuses while the last session is unsaved.

**No open database.** The map is in memory, and the file is open only while saving or loading. The exception is a prior map under a memory budget: its file stays open for reading. A save writes a new file and renames it, so an interrupted save leaves the old one intact.

### Memory budget

Every keyframe keeps its full point cloud, so memory grows with the drive. `map.memory_budget_mb` limits it:

- Clouds of the prior map are read from the `.map` file when they are first needed. Do not modify that file meanwhile (`save_map` over it is safe).
- Clouds of the session are copied to `eidos_spill_<pid>_<n>.sqlite` in `map.spill_directory` (about 1.5 MB/s on EVE). The file is temporary and no backup.
- Over the limit, the clouds not used for the longest time leave memory and are read back when needed (about 1 ms each). The limit is soft: data not yet on disk stays in memory.

The localization configs use 512 MB. On a 1 GB map that cuts the process from 1445 MB to 574 MB with the same accuracy. SLAM configs use no limit. For EVE, about 2048 MB is a starting point, but replay a bag first and check that LISO does not stall.

## Topics and services

All names are relative to the node's namespace: with the launch files, `slam/pose` is `/world_modeling/slam/pose`. The `topics.*` parameters set the topic names.

### Published topics

| Topic | Type | Description |
|---|---|---|
| `slam/pose` | `geometry_msgs/msg/PoseStamped` | Current optimized pose in the map frame, stamped with the keyframe sensor time (not wall-clock). Published after each optimization. In localization it is LISO's pose, once per matched scan. Withheld while tracking is lost. |
| `slam/odometry` | `nav_msgs/msg/Odometry` | Current pose as odometry (map frame, base_link child). Stamped with keyframe sensor time. Includes covariance from `topics.odom_pose_cov`. Published together with `slam/pose`. |
| `slam/status` | `eidos_msgs/msg/SlamStatus` | System status: current state, how tracking started, tracking health, keyframe and factor counts, active plugins, error counters and memory; fields in [SlamStatus.msg](../eidos_msgs/msg/SlamStatus.msg). Published every tick. |
| `slam/visualization/map` | `sensor_msgs/msg/PointCloud2` | Keyframe map point cloud for RViz (from `keyframe_map_visualization` plugin). |
| `slam/visualization/factor_graph` | `visualization_msgs/msg/MarkerArray` | Factor graph structure for RViz (from `factor_graph_visualization` plugin, SLAM only). |
| `liso/odometry` | `nav_msgs/msg/Odometry` | LISO scan-matching odometry (from `liso_factor` plugin). |
| `liso/odometry_incremental` | `nav_msgs/msg/Odometry` | LISO incremental odometry (from `liso_factor` plugin). |
| `imu_factor/odometry` | `nav_msgs/msg/Odometry` | IMU preintegrated odometry with body-frame twist (from `imu_factor` plugin, if loaded). |
| `gps_factor/utm_to_map_tf` | `geometry_msgs/msg/TransformStamped` | UTM-to-map transform published on a latched topic by `gps_factor` (no static TF broadcaster). Consumed by `eidos_transform` for `utm->map` TF broadcasting. Exact everywhere with `gps_factor.anchor_frame: utm` (default); with `enu` it is off by about 0.43 m per km from the first fix, which also shifts a lanelet map placed through it. |

### Services

| Service | Type | Description |
|---|---|---|
| `slam/save_map` | `eidos_msgs/srv/SaveMap` | Save the current map to disk. If `filepath` in the request is empty, uses `map.save_path` from config. See [Map files](#map-files). |
| `slam/load_map` | `eidos_msgs/srv/LoadMap` | Load a map from disk at the given `filepath`; only while the node is inactive. |

## Known limits

Expect about 0.4 m RMS against the INS on EVE. The recorded EVE GPS fix is the INS solution itself, so this number is not independent of GPS, and real GPS noise has not been tested.

### GPS

- Mapping adds no GPS factor before the vehicle is `gps_factor.anchor_refine_distance` away from its first fix in a straight line (100 m in the EVE config). A drive that never gets that far has no GPS correction: use a smaller value on small sites.
- For about 16 s after that, the position can be up to 1.2 m off to the side, until the second GPS factor corrects the heading.
- After a long outage, GPS offsets of up to about 16 m are accepted (after 420 m without GPS). The same outlier can pass the gate when it repeats often enough between good fixes.
- Right after LISO lost and regained its position, a GPS error of 6-12 m that lasts five or more keyframes is accepted, because it looks like a wrong position estimate.
- In localization, the GPS consistency check does not notice a wrong position 3-7 m off.

### Lidar gaps and repeating places

- The published speed is 0 while tracking is lost for more than 2 s.
- After a gap, places that repeat exactly, such as equal parking bays, can be matched one period off.
- When the vehicle accelerates or brakes during a gap, the predicted position can be 8-12 m off, and lidar alone cannot recover. Localization publishes no pose until GPS relocalizes (about 4 s after the lidar returns). Mapping continues at the predicted position until GPS corrects it.
- Localization that has had no match for more than 10 s waits for GPS. After a shorter gap it accepts only matches within 2 m of the prediction, so without GPS it can stay lost.
- If more than 10 s of poor but accepted matches come before a gap, that 2 m limit applies however good the prediction is.
- Scans every 0.5 s without an IMU are not supported: the odometry can jump by up to 4 m when a scan does not match.

### Computer load

- On an overloaded computer, localization may not get from relocalizing to tracking while the vehicle moves.
- Starting or resetting mapping while driving on an overloaded computer can place the first poses up to 10 m off. Reset at a standstill, or reset again.

### Bags and shutdown

- Stop Eidos before a bag repeats while mapping: the jump back to the start tilts and shifts the map by hundreds of metres. Localization and Scan2DFactor handle a repeated bag.
- Scan2DFactor with odometry from TF has to be activated again after the clock jumps back.
- `eidos_transform` does not check the second map pose after a start for outliers.
- A cleanup within milliseconds of a configure can hang in the ROS TF listener. The lifecycle manager does this only when a reset or shutdown arrives in that instant.

### F1TENTH

- LISO slips along plain corridors with a 2D laser: the map error varied between 0.11 m and 0.45 m over identical runs. Use [Scan2DFactor](../eidos_scan2d/docs/scan2d_factor.md) there.

## Related packages

- [eidos_transform](../eidos_transform/README.md): EKF odometry fusion and the `map->odom->base_link` TF tree. It subscribes to the factor plugins' odometry topics, not to `slam/pose`.
- [eidos_msgs](../eidos_msgs/): message and service definitions (`SlamStatus`, `SaveMap`, `LoadMap`, `PredictRelativeTransform`).
- [eidos_scan2d](../eidos_scan2d/README.md): `Scan2DFactor`, SLAM on 2D laser scans.
- [eidos_tools](../eidos_tools/README.md): the `eidos` CLI, which prints a `.map` file's metadata, poses and graph edges and exports PCD maps.
