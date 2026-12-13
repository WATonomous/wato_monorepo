# Eidos Developer Guide

## 1. System Overview

Eidos is a plugin-based SLAM and localization system built as a ROS 2 lifecycle node.
It uses GTSAM's ISAM2 for incremental factor graph optimization. Plugins provide
sensor-specific factors, relocalization strategies, and visualization. Eidos is
pure SLAM -- it does not broadcast TF or run an EKF. TF broadcasting and odometry
fusion are handled by the separate `eidos_transform` package.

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

## 2. Core Components

### EidosNode

Top-level lifecycle node that owns all core components: `GraphOptimizer`, `InitSequencer`,
`MapManager`, and `PluginRegistry`. It drives the SLAM loop via a timer at `slam_rate_`
Hz. Each tick delegates to `InitSequencer` until `TRACKING` is reached, then calls
`handleTracking()` which polls factor plugins, feeds factors to `GraphOptimizer`, and
publishes pose/odometry. Exposes `save_map` and `load_map` ROS services. Shares a
`tf2_ros::Buffer` with plugins for extrinsic lookups (static transforms from URDF).

Does not broadcast TF. Publishes `slam/pose` and `slam/odometry` after each optimization;
`eidos_transform` takes its map-frame pose from the front end (`liso/odometry`).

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

ISAM2 optimization engine. Has no orchestration logic -- `EidosNode` tells it when to
optimize. Maintains a monotonic state timeline (`Symbol('x', N)`): `reset()` starts a new graph
but never rewinds the index, and a new session numbers its states above every stored keyframe
(`reserveStateIndices()`), so a key is never reused within a process. After each
`optimize()` call, it writes the latest optimized pose to a `LockFreePose` and the
full optimized `Values` to an `AtomicSlot` (read by visualization plugins). Provides
extra convergence iterations after loop closure or GPS corrections (via the
`extra_iterations` parameter to `optimize()`). When GTSAM throws, `optimize()` rolls the graph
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
on every factor plugin. The `graph_corrected` bool is true when a loop closure or
correction factor was present (i.e., `StampedFactorResult::loop_closure ||
StampedFactorResult::correction`). Plugins use this to decide whether to re-anchor
internal state (e.g., LISO triggers a submap rebuild when `graph_corrected` is true).

### MapManager

Centralized keyframe pose and data store. At runtime, all per-keyframe and global data
lives in memory as `std::any`, accessed via typed `store<T>()`/`retrieve<T>()` templates.
Manages keyframe 3D/6D point clouds and a KD-tree for spatial queries. Tracks graph
edges (pairs of keyframes). For persistence, uses a single SQLite `.map` file.
Plugins register data formats via `registerKeyframeFormat()` and `registerGlobalFormat()`,
linking data keys to named format handlers from the shared format registry. Has a
`configure(logger)` method that must be called once to provide the ROS logger.
`addKeyframe()` requires an `owner` plugin name (no default). Key methods:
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

Loads, owns, and provides lookup for all plugins. Uses `pluginlib::ClassLoader` for
each plugin category: factor plugins, relocalization plugins, and visualization plugins.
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

Manages the `INIT -> WARMING_UP -> RELOCALIZING -> TRACKING` state machine, separated
from `EidosNode` so orchestration logic stays clean. Receives an rclcpp logger via
`configure()` for status messages. `EidosNode` calls `step()` each
SLAM tick. In `WARMING_UP`, the sequencer polls all factor plugins' `isReady()` each
tick and will not proceed until every plugin reports ready (e.g. LisoFactor and ImuFactor
both gate on IMU warmup; see their docs). Once all plugins are ready:
if a prior map is loaded, it transitions to `RELOCALIZING` and polls relocalization
plugins; if no prior map, it transitions directly to `TRACKING` with an identity pose.
Once a relocalization result is obtained, it invokes the `on_tracking` callback which triggers
`EidosNode::beginTracking()`. After `relocalization_timeout`, `relocalization_timeout_action`
decides whether it keeps polling or starts at the map origin. The timeout is not counted while
ROS time is 0, and a backward clock jump restarts it. `relocalize()` returns from `TRACKING` to
`RELOCALIZING`. Only called from the SLAM loop thread.

### Key Data Types

**`StampedFactorResult`** (`utils/types.hpp`): Return type for `produceFactor()` and
`latchFactor()`. Fields:
- `timestamp` (`std::optional<double>`): If set, EidosNode creates a new ISAM2 state at
  this sensor time. If nullopt, factors are latched onto an existing state.
- `factors`: Vector of GTSAM factors to add to the graph.
- `values`: Initial value estimates for any new variables.
- `loop_closure` (`bool`): When true, the optimizer runs extra loop closure iterations.
- `correction` (`bool`): When true (and `loop_closure` is false), extra correction
  iterations run (e.g. GPS unary factor).

**`NewState`** (namespace-level struct in `core/eidos_node.hpp`): Collects the output of
a `produceFactor()` call that created a new state. Fields: `key`, `ts` (sensor timestamp),
`result` (the `StampedFactorResult`), and `owner` (plugin name).

**`TrackingStart`** (`utils/types.hpp`): passed to `FactorPlugin::onTrackingBegin()`: the start
`pose`, how it was obtained, and `pose_stamp`, the sensor time of the scan it refers to.

**`LatchContext`** (`utils/types.hpp`): passed to `FactorPlugin::latchFactor()`: the new state's
`key`, `timestamp`, `initial_pose` and `owner`.

### Noise Parameter Conventions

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

## 3. Threading Model

Eidos uses a multi-threaded executor. Each component has its own callback group to
allow concurrent execution where safe.

### SLAM Loop (configurable, typically 10 Hz)

- Own `MutuallyExclusive` callback group (`slam_callback_group_`).
- The `tick()` timer fires at `slam_rate_` Hz on the clock `tick_mode` names (ROS time by
  default). A 1 Hz wall-clock watchdog warns and publishes `slam/status` while ROS time stands still.
- With `tick_mode: on_data` a step thread outside the executor also runs a step for each
  `FactorPlugin::requestStep()` (`core/step_scheduler.hpp`). Such a step polls the plugins up to
  two more times while a poll commits something, so follow-up factors enter the same step.
- `tick()` and the step thread hold `tick_mtx_` for a whole step. `on_deactivate` and
  `slam/save_map` take the same lock, so plugin `deactivate()` never overlaps a SLAM hook.
- Processes all factor plugins synchronously in a single tick (polls each for factors,
  feeds to GraphOptimizer, runs ISAM2 optimization). An exception escaping a hook is caught
  at the top of the tick (`slam/status.tick_exceptions`) instead of ending the process.
- Writes to `LockFreePose` and `AtomicSlot<Values>` after optimization.
- Calls `MapManager::applyOptimization()`.
- Publishes `slam/pose` and `slam/odometry` after an optimization (in localization: once
  per matched scan, with the scan's stamp) and `slam/status` every tick.

### Visualization Plugins (typically 1 Hz each)

- Each visualization plugin has its own callback group and timer.
- Reads `AtomicSlot<Values>` from GraphOptimizer (pointer-swap read).
- Reads from `MapManager` (mutex-protected).
- Independent of SLAM loop timing.

### Plugin Sensor Callbacks

- The registry gives each plugin one `MutuallyExclusive` callback group, so a slow callback
  (e.g. a scan match) holds up a high-rate one (e.g. IMU). Give high-rate subscriptions a group
  of their own, a mutex on the buffer and a deeper queue, as LISO does for its IMU.
- Callbacks keep being dispatched after `deactivate()`: return at once while the plugin is inactive.
- Sensor data arrives concurrently with the SLAM loop.
- Plugins buffer data internally and expose it via thread-safe getters
  (e.g., `getOdomPose()` returns from a `LockFreePose`).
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

## 4. Data Shared Across Threads

### LockFreePose (mutex-guarded pose slot)

Thread-safe storage for one `gtsam::Pose3` (~100 bytes). Despite the name it is a mutex around a
single copy. `store()`, `load()` and `clear()` are safe from any thread.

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

### Plugin Pose Slots

Factor plugins expose `getOdomPose()` and `getMapPose()` returning
`std::optional<gtsam::Pose3>` via their own `LockFreePose` instances. The plugin's
sensor callback thread writes. These are used for pose sharing within eidos (e.g. the
localization-mode `slam/pose`) -- not for TF broadcasting (which is handled by
`eidos_transform`).

## 5. State Machine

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

## 6. Map Persistence

Maps are stored as single SQLite `.map` files. The file is self-describing: a
`data_formats` table records which serialization format each data key uses, so external
tools can deserialize without external knowledge. The [`eidos_tools`](../eidos_tools/README.md)
package provides the `eidos` CLI for inspecting maps, dumping poses, building PCD exports,
and viewing graph structure.

### SQLite Schema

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

-- Global binary data blobs (e.g., SC matrix for loop closure)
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

### Format Registry Pattern

Serialization is handled by a shared format registry (`eidos::formats::registry()`).
Each format is a subclass of `eidos::formats::Format` providing `serialize(std::any) ->
bytes` and `deserialize(bytes) -> std::any`. The registry is a global map from format
name (e.g., `"pcl_pcd_binary"`) to `Format` instance. Both `eidos` and `eidos_tools`
link the same registry.

### How Plugins Register Formats

During initialization, each plugin that persists data calls:

```cpp
map_manager->registerKeyframeFormat("my_plugin/cloud", "pcl_pcd_binary");
map_manager->registerGlobalFormat("my_plugin/global_descriptor", "eigen_binary");
```

This tells `MapManager` that when saving, the `std::any` stored under key
`"my_plugin/cloud"` should be serialized using the `"pcl_pcd_binary"` format handler.
The `data_formats` table records this mapping so that loading can find the correct
deserializer without any compile-time coupling to specific plugins.

**Type contract**: The `std::any` stored via `store()` for a given `data_key` must
contain the C++ type that the named format expects (e.g., `"pcl_pcd_binary"` expects
`pcl::PointCloud<PointType>::Ptr`). A mismatch causes `std::bad_any_cast` at save time,
which is caught and logged.

### Adding a New Format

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

The format is now automatically serialized during `saveMap()` and deserialized during
`loadMap()`. The `data_formats` table records the mapping so `eidos_tools` and any
future reader can deserialize without knowing about your plugin.

**Existing formats** for reference:

| Format Name | C++ Type | Size | Header |
|---|---|---|---|
| `pcl_pcd_binary` | `pcl::PointCloud<PointType>::Ptr` | N *sizeof(PointXYZI) | `pcl_pcd_binary.hpp` |
| `small_gicp_binary` | `small_gicp::PointCloud::Ptr` | 8 + N* 32 bytes | `small_gicp_binary.hpp` |
| `raw_double3` | `gtsam::Point3` (Eigen::Vector3d) | 24 bytes | `raw_double3.hpp` |
| `raw_double4_eigen` | `Eigen::Vector4d` | 32 bytes | `raw_double4_eigen.hpp` |
| `raw_double5` | `std::array<double, 5>` | 40 bytes | `raw_double5.hpp` |

### Save / Load Flow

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

## 7. Replaying Old Bags Without EIDOS Topics

If you have a rosbag that was recorded before EIDOS was running (no `slam/pose` or
`slam/odometry`), you can run EIDOS live alongside playback and it will process the
raw sensor data from the bag in real time.

**Requirements** — the bag must contain:
- `/lidar_cc/velodyne_points` (LiSO factor)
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

# Verify EIDOS is publishing pose estimates
./watod -t world_modeling_bringup
ros2 topic echo /world_modeling/slam/pose
```

`use_sim_time:=true` and `--clock` belong together, and `eidos_transform` needs `--clock 200` or
more (see the README). The default launch loads `eidos_map_path` and goes
`WARMING_UP -> RELOCALIZING -> TRACKING`; with `mapping:=true` it goes `WARMING_UP -> TRACKING`.
Allow a few seconds for IMU warmup before pose estimates appear.

## 8. Troubleshooting

### Memory growth across restarts

If RAM usage grows after repeatedly restarting eidos (or any ROS 2 node using `rmw_zenoh_cpp`), the cause is stale zenoh shared memory segments in `/dev/shm/`. Zenoh allocates shared memory for inter-process communication but does not clean up segments when processes are killed.

To fix: stop all containers, then clear the segments:

```bash
watod down all
rm -f /dev/shm/*.zenoh
```

This is safe only when no ROS 2 processes are running. Do not clean `/dev/shm/*.zenoh` while containers are active.
