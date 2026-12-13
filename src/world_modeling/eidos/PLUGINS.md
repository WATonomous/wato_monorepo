# Eidos Plugins

Eidos uses a pluginlib-based architecture where each plugin is self-contained: it manages
its own subscriptions, publishers, and internal state. Plugins are loaded from XML
descriptors and instantiated at runtime based on YAML configuration.

## Plugin Types

| Type | Base Class | Purpose |
|---|---|---|
| Factor | `eidos::FactorPlugin` | Produce GTSAM factors from sensor data for the SLAM graph. |
| Relocalization | `eidos::RelocalizationPlugin` | Determine initial pose against a prior map. First plugin to succeed wins. |
| Visualization | `eidos::VisualizationPlugin` | Read-only rendering of optimized state to RViz topics on an independent timer. |

## FactorPlugin API

Base class: `eidos::FactorPlugin` (`plugins/base_factor_plugin.hpp`).

### Lifecycle

| Method | When Called | Purpose |
|---|---|---|
| `onInitialize()` | Once per plugin instance, on configure | Declare params, create subs/pubs, register map formats. |
| `checkConfiguration(prior_map_loaded)` | On activate, once the prior map is known | Return each contradiction with how the node is started; activation then fails with these messages. Default: none. |
| `activate()` | Node transitions to ACTIVE | Enable subscriptions and processing. |
| `deactivate()` | Node transitions to INACTIVE | Stop publishing and processing; clear the active flag first. Never overlaps a SLAM loop hook, but can overlap the plugin's own callbacks and threads. |
| `onCleanup()` | Before the plugin is destroyed | Reset subscriptions, timers, clients and callback groups, join the plugin's threads. Default: no-op. |
| `createsStates()` | On configure, after `onInitialize()` | True if `produceFactor()` ever sets `result.timestamp`. Configure fails when two plugins return true, unless `allow_multiple_state_creators`. Default: false. |

Rules for every plugin type:

- Declare parameters with `eidos::declareParameterOnce(node_, name, default)` (`eidos/core/parameters.hpp`). Plugins are created again by the next configure while the node's parameters stay, so a plain `declare_parameter()` throws the second time. `eidos::declareNoiseParameter()` also checks the size and values of a noise vector.
- Callbacks keep arriving after `deactivate()` (rclcpp cannot pause a subscription): return at once from each while an atomic active flag is cleared.
- Use `callback_group_` or your own MutuallyExclusive groups, not the node's default group or a Reentrant one. The node waits up to 3 s for running callbacks after `deactivate()` and before and after `onCleanup()`, and it can only see MutuallyExclusive groups. If a callback still runs after the last wait, the plugin is leaked instead of destroyed under it.

### SLAM Loop Hooks

| Method | Signature | Purpose |
|---|---|---|
| `produceFactor()` | `(Key key, double timestamp) -> StampedFactorResult` | Return factors to create a new state (set `result.timestamp`) or empty if no new data. Factors returned without a timestamp are added between existing states (e.g. a finished loop closure). Also called while RELOCALIZING, with the result discarded. |
| `latchFactor()` | `(const LatchContext & ctx) -> StampedFactorResult` | Attach additional factors to a newly created state (its key, timestamp, initial pose, owner), e.g. GPS unary. Return empty if nothing to attach. The default forwards to the older `(Key key, double timestamp)` overload. |
| `isReady()` | `() const -> bool` | Whether the plugin has warmed up. Default: true. Plugins with sensor warmup (e.g. ImuFactor gates on IMU stationarity detection) override to return false until ready; `notReadyReason()` is logged meanwhile. InitSequencer blocks in WARMING_UP until all plugins report ready. |
| `onTrackingBegin()` | `(const TrackingStart & start)` | Called when a tracking session starts (each activation, and after a relocalization) with the pose, its source and its scan stamp. The graph is new: drop all per-key state here. The default forwards to the older `(const Pose3 & pose)` overload. |
| `onOptimizationComplete()` | `(const Values & values, bool graph_corrected)` | Called after every successful ISAM2 optimization. `graph_corrected` is true when a loop closure or correction factor was present. Use to re-anchor internal state (e.g. LISO applies a pending correction to `prev_incremental_pose_` and triggers submap rebuild). |
| `trackingLost()` | `() const -> optional<string>` | Return a reason while the plugin cannot tell where the vehicle is; the node then withholds its pose and can relocalize. Must not block. Default: never lost. |
| `flush()` | `()` | Finish asynchronous work; called before a map is saved. Default: no-op. |
| `readyForLatch()` | `(double timestamp) const -> bool` | `tick_mode: on_data` only: whether the plugin's data for a state at this time has arrived. Must not block. Default: true. |

With `tick_mode: on_data` a plugin can also call `requestStep()` after storing a result, which runs a SLAM step at once and returns a ticket (0 in the timer modes), and `waitForStep(ticket, timeout)`, which returns true once that step has finished. Never hold a lock that a SLAM loop hook takes while waiting. `stepsOnData()` tells whether requests are served.

### Pose Outputs

Factor plugins expose `getMapPose()` and `getOdomPose()` (read from any thread). Sensor
callbacks write via `setMapPose(pose, stamp)` / `setOdomPose(pose)`. These use a small mutex-guarded
slot (`LockFreePose`) internally. In localization the node publishes the stamped map pose on
`slam/pose`, so write measurements only, never a start pose or a prediction, and call
`clearMapPose()` when a session starts.

## Plugin Documentation

### [Factor Plugins](docs/plugins/factors/README.md)

- [LisoFactor](docs/plugins/factors/liso_factor.md) -- LiDAR-Inertial Submap Odometry (GICP scan-to-submap matching)
- [GpsFactor](docs/plugins/factors/gps_factor.md) -- Unary GPS position constraints
- [EuclideanDistanceLoopClosureFactor](docs/plugins/factors/loop_closure_factor.md) -- nearest-keyframe search + GICP loop closure detection
- [ImuFactor](docs/plugins/factors/imu_factor.md) -- IMU preintegration with velocity and bias states
- [MotionModelFactor](docs/plugins/factors/motion_model_factor.md) -- BetweenFactor from the motion `eidos_transform` estimated between consecutive states
- [OdometryFactor](docs/plugins/factors/odometry_factor.md) -- BetweenFactors from an external `nav_msgs/Odometry` source
- [Scan2DFactor](../eidos_scan2d/docs/scan2d_factor.md) -- 2D LaserScan SLAM front end modelled on slam_toolbox (separate package `eidos_scan2d`, LGPL-3.0-or-later)

### [Relocalization Plugins](docs/plugins/relocalization/README.md)

- [GpsIcpRelocalization](docs/plugins/relocalization/gps_icp_relocalization.md) -- GPS coarse + GICP fine alignment against prior map
- [BnbVoxelRelocalization](docs/plugins/relocalization/bnb_voxel_relocalization.md) -- GPS-free global relocalization via branch-and-bound voxel search + GICP refinement

### [Visualization Plugins](docs/plugins/visualization/README.md)

- [KeyframeMapVisualization](docs/plugins/visualization/keyframe_map_visualization.md) -- Accumulated/windowed point cloud map
- [FactorGraphVisualization](docs/plugins/visualization/factor_graph_visualization.md) -- RViz MarkerArray of the pose graph
