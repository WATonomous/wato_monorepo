# Eidos developer guide

## 1. System overview

Eidos is a ROS 2 lifecycle node. What it does and what `eidos_transform` does instead is in the
[README](README.md). This guide describes the code.

```
                         EidosNode (LifecycleNode)
                         ========================
                         |                      |
        tick() @ slam_rate_ Hz          services: save_map / load_map
                         |
          +--------------+----------------+
          |              |                |
    InitSequencer    GraphOptimizer      PluginRegistry
    (state machine)  (ISAM2 engine) (owns all plugins + ClassLoaders)
          |              |                |
          |              |     +----------+----------+-----------+
          |              |     |          |                      |
          |              |   Factor    Relocalization      Visualization
          |              |   Plugins   Plugins             Plugins
          |              |
          |            MapManager
          |            (keyframe poses + data,
          |             SQLite persistence)

Data flow (per SLAM tick):
  Sensor callbacks --> FactorPlugin buffers (each plugin guards its own)
  SLAM tick        --> poll plugins for factors --> commitTick() --> GraphOptimizer.optimize()
  GraphOptimizer        --[LockFreePose]--> published slam/pose topic
  GraphOptimizer        --[AtomicSlot<Values>]--> VisualizationPlugins (reads lock-free)
  GraphOptimizer        --> MapManager.applyOptimization()
```

## 2. Core components

### EidosNode

The lifecycle node. It owns `GraphOptimizer`, `InitSequencer`, `MapManager` and
`PluginRegistry`, and runs the SLAM loop on a timer at `slam_rate_` Hz. Each tick goes to
`InitSequencer` until `TRACKING`, then to `handleTracking()`, which polls the factor plugins,
feeds their factors to `GraphOptimizer`, and publishes `slam/pose` and `slam/odometry`. The node
serves `save_map` and `load_map` and shares a `tf2_ros::Buffer` with the plugins for extrinsic
lookups (static transforms from the URDF).

Lifecycle:
- `on_configure` declares the parameters, creates the plugins (`PluginRegistry::loadAll()`)
  and fails on an invalid setup. It warns about configured parameters that nothing declared.
- `on_activate` loads the prior map, asks every plugin's `checkConfiguration()`, drops the
  previous session's keyframes (`MapManager::clearSession()`), activates the plugins and
  starts the tick.
- `on_deactivate` stops the tick, waits for a running one, runs one flush step (`flush()` on
  every factor plugin plus one tracking step), deactivates the plugins, waits up to 3 s for
  their running callbacks, and autosaves. `on_shutdown` and `main()` after `spin()` autosave too.
- `on_cleanup` destroys the plugins, services, publishers and the TF listener. The map store
  stays, so an unsaved session can still be saved after the next configure.

### GraphOptimizer

The ISAM2 wrapper. `EidosNode` decides when it optimizes. Maintains a monotonic state timeline (`Symbol('x', N)`): `reset()` starts a new graph
but never rewinds the index, and a new session numbers its states above every stored keyframe
(`reserveStateIndices()`), so a key is never reused within a process. After each
`optimize()` call, it writes the latest optimized pose to a `LockFreePose` and the
full optimized `Values` to an `AtomicSlot`, which the visualization plugins read. The
`extra_iterations` argument of `optimize()` adds iterations after a loop closure or a GPS
correction. When GTSAM throws, `optimize()` rolls the graph
back to its state before the call and returns `std::nullopt` (`lastError()` has the message).
Configured via `configure(logger, relinearize_threshold, relinearize_skip, prior_pose_cov)`.
Key methods: `configure()`, `reset()`, `reserveStateIndices()`, `optimize()`, `createState()`,
`hasKey()`, `getPose()`, `getCovariance()`.

A tracking step has two ROS-free halves in `core/tick_commit.hpp`:

- `collectTick()` calls every plugin's `produceFactor()`, gives each new state its initial
  estimate and collects every plugin's `latchFactor()` for it.
- `commitTick()` decides what enters the graph. Factors that name an unknown key are dropped.
  A new state that nothing connects gets a weak `BetweenFactor` to the previous state (sigmas
  0.2 rad, 1 m). The first state of a session gets the prior. If ISAM2 fails, it is retried with
  the state creators' factors only, then with the weak links only, so a new state is never
  dropped. `slam/status` counts all of these cases.

After optimization, `EidosNode` calls `onOptimizationComplete(values, graph_corrected)`
on every factor plugin. `graph_corrected` is true when a result of the tick had
`StampedFactorResult::loop_closure` or `StampedFactorResult::correction` set. Plugins use it to
re-anchor internal state. LISO, for example, rebuilds its submap.

### MapManager

The store of keyframe poses and data. All per-keyframe and global data is in memory as
`std::any`, accessed through the typed `store<T>()`/`retrieve<T>()` templates. It keeps the
keyframe positions and poses as point clouds (`getKeyPoses3D()`, `getKeyPoses6D()`), a KD-tree
over the positions, and the graph edges (pairs of keyframes). It saves to and loads from one
SQLite `.map` file. Plugins link their data keys to named formats of the shared format registry
with `registerKeyframeFormat()` and `registerGlobalFormat()`. Call `configure(logger)` once to
give it the ROS logger. `addKeyframe()` requires an `owner` plugin name (no default). Key methods:
`configure()`, `addKeyframe()`, `applyOptimization()`, `store<T>()`/`retrieve<T>()`,
`storeGlobal<T>()`/`retrieveGlobal<T>()`, `getKeyframeSnapshot()`, `clearSession()`,
`saveMap()`, `loadMap()`. All are thread-safe.

- `applyOptimization()` applies a tick's edges, poses and keyframes under one lock, so a save
  never sees half of a tick.
- `getKeyframeSnapshot()` returns keys, poses, the KD-tree and the `generation()` from one lock.
  Use it instead of separate getters, and compare `generation()` before reusing indices: it
  changes when the store is replaced or shrinks.
- With a memory budget (`setMemoryBudget()`), `retrieve()` may read from disk. To check whether
  cached data is still current, compare `dataRevision(key, data_key)` instead of retrieving. A
  format reports its size through `Format::memoryBytes()`; one that returns 0 is never evicted.

### PluginRegistry

Loads and owns all plugins, with one `pluginlib::ClassLoader` per plugin type.
`loadAll()` runs in every `EidosNode::on_configure()` and returns false, keeping nothing, on any
error. Between configure and cleanup the registry is read-only.
Plugin collections are public for read access: `factor_plugins`, `reloc_plugins`,
`vis_plugins`. Provides `findFactor(name)` for named lookup.

`clear()` waits up to 3 s for running plugin callbacks, calls every plugin's cleanup hook, waits
up to 3 s again and then destroys the plugins. The first wait keeps a hook from releasing what a
running callback still uses. If a callback still runs after the second wait, the plugins are
leaked (ERROR in the log) instead of destroyed under it. The waits see only MutuallyExclusive
callback groups other than the node's default group.

### InitSequencer

Runs the `INITIALIZING -> WARMING_UP -> RELOCALIZING -> TRACKING` state machine (section 5), apart
from `EidosNode` so that it can be tested alone. `EidosNode` calls `step()` each SLAM tick, only from
the SLAM loop thread, and `configure()` gives it the logger. When tracking begins, it calls the
`on_tracking` callback, which runs `EidosNode::beginTracking()`. The relocalization timeout is not
counted while ROS time is 0, and a backward clock jump restarts it. `relocalize()` goes back from
`TRACKING` to `RELOCALIZING`.

### Key data types

**`StampedFactorResult`** (`utils/types.hpp`) is the return type of `produceFactor()` and
`latchFactor()`. Its fields are in the [factor plugin page](docs/plugins/factors/README.md#stampedfactorresult).

**`TickInput`** (`core/tick_commit.hpp`) is everything the factor plugins delivered in one tick,
from `collectTick()` to `commitTick()`: the new `states` (key, timestamp, owner, initial pose),
every factor with its owner and role, and the initial `values` of other new variables.

**`TrackingStart`** (`utils/types.hpp`): passed to `FactorPlugin::onTrackingBegin()`: the start
`pose`, how it was obtained, and `pose_stamp`, the sensor time of the scan it refers to.

**`LatchContext`** (`utils/types.hpp`): passed to `FactorPlugin::latchFactor()`: the new state's
`key`, `timestamp`, `initial_pose`, `owner` and `loose_link_variance`.

### Noise parameter conventions

Noise parameters differ in order and meaning. Check this table before changing a value. Eidos
checks most lists at configure (number of values, finite, > 0; `eidos::declareNoiseParameter()`),
and `eidos_transform` checks its source noise lists.

| Parameter | Meaning | Order |
|---|---|---|
| `prior.pose_cov`, `liso_factor.odom_pose_cov`, `..loop_closure_factor.loop_closure_cov` | variances (m^2, rad^2) | `[x, y, z, roll, pitch, yaw]`, reordered for GTSAM |
| `topics.odom_pose_cov` | variances, written into `slam/odometry` only | `[x, y, z, roll, pitch, yaw]` |
| `liso_factor.odom_twist_cov` | variances, published only, never a factor | `[vx, vy, vz, wx, wy, wz]` |
| `liso_factor.reacquire.sigma`, `.sigma_per_s` | standard deviations (rad, m), and per second of gap | `[rotation, translation]` |
| `gps_factor.gps_cov` | variance floors (m^2) | `[x, y, z]` |
| `motion_model_factor`, `odometry_factor`: `rot_sigma`, `trans_sigma`, `*_per_m` | standard deviations (rad, m), and per metre driven | scalars |
| `imu_factor.acc_cov`, `gyr_cov`, `integration_cov` | continuous-time variances | `[x, y, z]` |
| `imu_factor.*_sigma`, `*_bias_rw` | standard deviations; random walk per sqrt(s) | scalars |
| `eidos_transform` `<source>.pose_noise`, `orientation_noise` | standard deviations | `[rx, ry, rz, tx, ty, tz]` |
| `eidos_transform` `<source>.twist_noise`, `angular_velocity_noise` | standard deviations | `[wx, wy, wz, vx, vy, vz]` |
| `eidos_transform` `<source>.linear_acceleration_noise` | standard deviations (m/s^2) | `[ax, ay, az]` |
| `eidos_transform` `<ekf>.process_noise` | variance rates (per second) | `[pose (rot first), velocity (angular first), accel_bias]` |

Keep factor noise no tighter than the measurement can deliver: a loop closure with millimetre
sigmas outweighs the whole odometry chain.

## 3. Threading model

Eidos runs on a multi-threaded executor. Each component has its own callback group, so the
components run in parallel where that is safe.

### SLAM loop (`slam_rate`, 10 Hz in the shipped configs)

- Own `MutuallyExclusive` callback group (`slam_callback_group_`).
- The `tick()` timer fires at `slam_rate_` Hz on the clock `tick_mode` names (ROS time by
  default). A 1 Hz wall-clock watchdog warns and publishes `slam/status` while ROS time stands still.
- With `tick_mode: on_data` a step thread outside the executor also runs a step for each
  `FactorPlugin::requestStep()` (`core/step_scheduler.hpp`). Such a step polls the plugins up to
  two more times while a poll commits something, so follow-up factors enter the same step.
- `tick()` and the step thread hold `tick_mtx_` for a whole step. `on_deactivate` and
  `slam/save_map` take the same lock, so plugin `deactivate()` never overlaps a SLAM hook.
- Processes all factor plugins in one tick: polls each for factors, feeds them to
  GraphOptimizer, and runs the ISAM2 optimization. An exception escaping a hook is caught
  at the top of the tick (`slam/status.tick_exceptions`) instead of ending the process.
- Writes to `LockFreePose` and `AtomicSlot<Values>` after optimization.
- Calls `MapManager::applyOptimization()`.
- Publishes `slam/pose` and `slam/odometry` after an optimization (in localization: once
  per matched scan, with the scan's stamp) and `slam/status` every tick.

### Visualization plugins (1 Hz each)

- Each visualization plugin has its own callback group and 1 Hz wall timer.
- Reads `AtomicSlot<Values>` from GraphOptimizer (pointer-swap read).
- Reads from `MapManager` (mutex-protected).
- Independent of SLAM loop timing.

### Plugin sensor callbacks

- The registry gives each plugin one `MutuallyExclusive` callback group, so a slow callback
  (e.g. a scan match) holds up a high-rate one (e.g. IMU). Give high-rate subscriptions a group
  of their own, a mutex on the buffer and a deeper queue, as LISO does for its IMU.
- Callbacks keep being dispatched after `deactivate()`: return at once while the plugin is inactive.
- Sensor data arrives concurrently with the SLAM loop.
- Plugins buffer data internally and expose it through thread-safe getters, such as
  `getOdomPose()`, which reads a `LockFreePose`.
- The SLAM loop polls plugins via `produceFactor()`; each plugin guards the state it shares
  with its callbacks.

```
Thread 1 (SLAM loop @ 10 Hz):
  tick() -> poll plugins -> commitTick() -> GraphOptimizer::optimize()
         -> LockFreePose.store()
         -> AtomicSlot<Values>.store()   --> [read by Thread 2..N]
         -> MapManager::applyOptimization()
         -> publish slam/pose, slam/odometry (after an optimization), slam/status

Thread 2..N (Visualization plugins @ 1 Hz each):
  timer -> AtomicSlot<Values>.load() [pointer swap]
        -> MapManager reads [mutex]
        -> publish

Thread M..Z (Plugin sensor callbacks):
  subscription callback -> buffer data internally
                        -> LockFreePose.store() for odom/map pose
```

## 4. Data shared across threads

### LockFreePose (mutex-guarded pose slot)

Thread-safe storage for one `gtsam::Pose3` (~100 bytes). Despite its name, it is a mutex around one
copy. `store()`, `load()` and `clear()` are safe from any thread.

Usage points:
- **GraphOptimizer -> EidosNode**: GraphOptimizer writes `optimized_pose_` after each
  `optimize()` call. EidosNode reads it to publish `slam/pose`.
- **Plugin -> EidosNode**: Factor plugins write their odom-frame and map-frame poses
  from sensor callbacks via `setOdomPose()`/`setMapPose(pose, stamp)`. In localization
  EidosNode publishes the stamped map-frame pose on `slam/pose`, once per stamp.

### AtomicSlot (pointer swap)

Single-writer, multi-reader slot for large payloads. The writer creates a new
`shared_ptr<const T>` and swaps it in under a brief mutex. Readers get the latest
snapshot as a `shared_ptr<const T>`.

Usage points:
- **GraphOptimizer -> VisualizationPlugins**: GraphOptimizer writes `optimized_values_`
  (full `gtsam::Values`) after each optimization. Visualization plugins read via
  `load()` to render the pose graph.

### Plugin pose slots

Factor plugins expose `getOdomPose()` and `getMapPose()` from their own `LockFreePose` instances,
written by the plugin's sensor callbacks. Eidos uses them only internally, for the localization
`slam/pose`. The rules are in [PLUGINS.md](PLUGINS.md#pose-outputs).

## 5. State machine

```
  +----------------+
  | INITIALIZING   |  Node created, not yet configured/activated.
  +-------+--------+
          |
          |  on_activate() -> InitSequencer::reset()
          v
  +----------------+
  | WARMING_UP     |  Polling isReady() on all factor plugins each tick.
  +-------+--------+
          |
          +--- any plugin !isReady() ---> stay in WARMING_UP
          |
          +--- all plugins ready, no prior map ---> on_tracking(Identity)
          |
          +--- all plugins ready, prior map loaded:
          v
  +----------------+
  | RELOCALIZING   |  Polling relocalization plugins each tick.
  +-------+--------+
          |
          +--- reloc plugin returns a pose ---> on_tracking(reloc_pose)
          |
          +--- timeout, action "wait" (default) --> stay, keep polling
          |
          +--- timeout, action "identity" ----> on_tracking(Identity)
          v
  +----------------+
  | TRACKING       |  SLAM loop active. GraphOptimizer running.
  +-------+--------+
          |
          +--- a plugin's trackingLost() reports a reason --> outputs withheld, stay
          |
          +--- lost for tracking_lost_relocalize_after s (> 0), prior map and a
               relocalization plugin --> InitSequencer::relocalize() --> RELOCALIZING
```

**Transition triggers:**

- `INITIALIZING -> WARMING_UP`: `EidosNode::on_activate()` calls `InitSequencer::reset()`.
- `WARMING_UP -> TRACKING`: All factor plugins report `isReady() == true` and no prior
  map is loaded. `on_tracking` callback is invoked with `Pose3::Identity()`.
- `WARMING_UP -> RELOCALIZING`: All factor plugins report `isReady() == true` and a
  prior map is loaded (`map_manager_->hasPriorMap()`).
- `RELOCALIZING -> TRACKING`: A relocalization plugin returns a valid pose via
  `tryRelocalize()`, or the relocalization timeout expires with
  `relocalization_timeout_action: identity` (starts at the prior map's origin).
  `on_tracking` callback is invoked with the resulting pose.
- `TRACKING -> RELOCALIZING`: tracking stayed lost for `tracking_lost_relocalize_after` seconds
  (> 0), a prior map is loaded and a relocalization plugin can run. The next lock starts a new
  session.

The `on_tracking` callback triggers `EidosNode::beginTracking()`, which resets the
GraphOptimizer and notifies all plugins (`onRelocalizationEnd()`, then `onTrackingBegin()`).
`TRACKING` is set only after that, so callbacks that check the state see what
`onTrackingBegin()` wrote. The graph is new: plugins must drop per-key state there.

## 6. Map persistence

A map is one SQLite `.map` file. The `data_formats` table records the serialization format of each
data key, so other tools can read the file without plugin code. The
[`eidos_tools`](../eidos_tools/README.md) package has the `eidos` CLI for it.

### SQLite schema

```sql
-- Key-value metadata (version, num_states, etc.)
CREATE TABLE metadata (
  key   TEXT PRIMARY KEY,
  value TEXT
);

-- Keyframe poses (6-DOF + timestamp + owner plugin)
CREATE TABLE keyframes (
  id        INTEGER PRIMARY KEY,
  gtsam_key INTEGER UNIQUE,
  x REAL, y REAL, z REAL,
  roll REAL, pitch REAL, yaw REAL,
  time REAL,
  owner TEXT
);

-- Per-keyframe binary data blobs (point clouds, descriptors, etc.)
CREATE TABLE keyframe_data (
  gtsam_key INTEGER,
  data_key  TEXT,
  data      BLOB,
  PRIMARY KEY (gtsam_key, data_key)
);

-- Global binary data blobs (e.g. the GPS anchor)
CREATE TABLE global_data (
  data_key TEXT PRIMARY KEY,
  data     BLOB
);

-- Factor graph edges between keyframes
CREATE TABLE edges (
  key_a INTEGER,
  key_b INTEGER,
  owner TEXT,
  PRIMARY KEY (key_a, key_b)
);

-- Self-describing format registry (maps data keys to format handlers)
CREATE TABLE data_formats (
  data_key TEXT PRIMARY KEY,
  format   TEXT,
  scope    TEXT   -- "keyframe" or "global"
);
```

### Format registry

A shared format registry (`eidos::formats::registry()`) serializes the data. Each format is a
subclass of `eidos::formats::Format` with `serialize(std::any) -> bytes` and
`deserialize(bytes) -> std::any`. The registry maps a format name, such as `"pcl_pcd_binary"`, to
its `Format` instance. `eidos` and `eidos_tools` link the same registry.

### How plugins register formats

In `onInitialize()`, each plugin that saves data calls:

```cpp
map_manager->registerKeyframeFormat("my_plugin/cloud", "pcl_pcd_binary");
map_manager->registerGlobalFormat("my_plugin/anchor", "raw_double5");
```

On save, `MapManager` then serializes the `std::any` stored under `"my_plugin/cloud"` with the
`"pcl_pcd_binary"` format. The `data_formats` table records this, so loading finds the
deserializer without depending on the plugin.

**Type contract.** The `std::any` stored with `store()` under a `data_key` must hold the C++ type
that the format expects. `"pcl_pcd_binary"`, for example, expects `pcl::PointCloud<PointType>::Ptr`.
A mismatch throws `std::bad_any_cast` at save time, which is caught and logged.

### Adding a new format

To persist a new C++ type through the map file:

1. **Create the format handler** in `include/eidos/map/`. Inherit `eidos::formats::Format`
   and implement `serialize` / `deserialize`:

```cpp
// include/eidos/map/my_type_binary.hpp
#pragma once
#include <cstring>
#include "eidos/map/format.hpp"

namespace eidos::formats {

class MyTypeBinary : public Format {
public:
  std::vector<uint8_t> serialize(const std::any & data) override {
    auto val = std::any_cast<MyType>(data);       // throws bad_any_cast on wrong type
    std::vector<uint8_t> buf(sizeof(MyType));
    std::memcpy(buf.data(), &val, sizeof(MyType));
    return buf;
  }

  std::any deserialize(const std::vector<uint8_t> & bytes) override {
    if (bytes.size() < sizeof(MyType)) return std::any{};
    MyType val;
    std::memcpy(&val, bytes.data(), sizeof(MyType));
    return val;
  }
};

} // namespace eidos::formats
```

1. **Register the format** in `src/format_registry.cpp`:

```cpp
#include "eidos/map/my_type_binary.hpp"

// Inside the registry() lambda:
r["my_type_binary"] = std::make_unique<MyTypeBinary>();
```

1. **Use the format in your plugin**. During `onInitialize()`, register the data key
   with MapManager so save/load knows which format to use:

```cpp
void MyPlugin::onInitialize() {
  // For per-keyframe data:
  map_manager_->registerKeyframeFormat("my_plugin/data", "my_type_binary");

  // For global (non-keyframe) data:
  map_manager_->registerGlobalFormat("my_plugin/config", "my_type_binary");
}
```

1. **Store/retrieve data** at runtime using the typed templates:

```cpp
// Store (in sensor callback or produceFactor):
map_manager_->store<MyType>(gtsam_key, "my_plugin/data", value);

// Retrieve (in onTrackingBegin or submap build):
auto val = map_manager_->retrieve<MyType>(gtsam_key, "my_plugin/data");
if (val) { /* use *val */ }
```

`saveMap()` then serializes the data and `loadMap()` deserializes it. The `data_formats` table
records the mapping, so `eidos_tools` can read the data without your plugin.

**Existing formats:**

| Format Name | C++ Type | Size | Header |
|---|---|---|---|
| `pcl_pcd_binary` | `pcl::PointCloud<PointType>::Ptr` | N *sizeof(PointXYZI) | `pcl_pcd_binary.hpp` |
| `small_gicp_binary` | `small_gicp::PointCloud::Ptr` | 8 + N* 32 bytes | `small_gicp_binary.hpp` |
| `raw_double3` | `gtsam::Point3` (Eigen::Vector3d) | 24 bytes | `raw_double3.hpp` |
| `raw_double4_eigen` | `Eigen::Vector4d` | 32 bytes | `raw_double4_eigen.hpp` |
| `raw_double5` | `std::array<double, 5>` | 40 bytes | `raw_double5.hpp` |

### Save and load

- **Save** (`saveMap(path, allow_empty = false)`): refuses an empty path and a store without
  keyframes. Copies the store under the lock and serializes without it. Writes metadata,
  keyframe poses, serialized keyframe data blobs, global data blobs, edges, and format mappings
  to `<path>.tmp` in a single transaction, keeps an existing file as `<path>.bak`, then renames
  the new file over `path`.
- **Autosave** (`EidosNode::autosave()`): only if the map changed since the last save. A
  session's first autosave rotates the earlier files (`core/autosave_files.hpp`). The periodic
  one runs in its own callback group beside the SLAM tick.
- **Load** (`loadMap(path)`): Opens the SQLite file read-only and reads everything before it
  swaps the store, so an unreadable file leaves the current map as it was. Reads the
  `data_formats` table to discover which format handles each data key; data of unknown keys is
  kept and written back by the next save. Loaded keyframes are tracked as prior map keys so the
  system can distinguish them from newly created keyframes.

## 7. Replaying old bags without Eidos topics

A bag recorded without Eidos running has no `slam/pose` or `slam/odometry`. Run Eidos during the
playback to process the bag's sensor data.

The bag must contain:

- `/lidar_cc/velodyne_points` (LISO)
- `/novatel/oem7/imu/data`
- `/novatel/oem7/fix` (GPS factor)

**Steps:**

```bash
# Start interfacing + world_modeling in dev mode (also brings up infrastructure)
./watod -m interfacing:dev world_modeling:dev up -d

# In the world_modeling container (after building the workspace), launch with sim time
./watod -t world_modeling_bringup
ros2 launch world_modeling_bringup world_modeling.launch.yaml use_sim_time:=true   # add mapping:=true to map

# In another terminal, play the bag with its clock
./watod bag play <bag_name> --clock 200

# Check that Eidos publishes poses
./watod -t world_modeling_bringup
ros2 topic echo /world_modeling/slam/pose
```

`use_sim_time:=true` and `--clock` belong together, and `eidos_transform` needs `--clock 200` or
more (see the README). The default launch loads `eidos_map_path` and goes
`WARMING_UP -> RELOCALIZING -> TRACKING`; with `mapping:=true` it goes `WARMING_UP -> TRACKING`.
The first poses appear after a few seconds of IMU warm-up.

## 8. Troubleshooting

### Memory growth across restarts

If RAM use grows after repeated restarts of Eidos, or of any ROS 2 node that uses `rmw_zenoh_cpp`, stale zenoh shared memory segments in `/dev/shm/` are the cause. Zenoh does not remove its segments when a process is killed.

Stop all containers, then remove the segments:

```bash
watod down all
rm -f /dev/shm/*.zenoh
```

Do this only while no ROS 2 process runs. Never remove `/dev/shm/*.zenoh` while containers are up.
