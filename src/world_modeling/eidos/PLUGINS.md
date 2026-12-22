# Eidos plugins

Eidos loads its plugins with pluginlib. The YAML configuration names the plugins, and the XML descriptors map each name to a class. Each plugin owns its subscriptions, publishers and internal state.

## Plugin types

| Type | Base Class | Purpose |
|---|---|---|
| Factor | `eidos::FactorPlugin` | Produce GTSAM factors from sensor data for the SLAM graph. |
| Relocalization | `eidos::RelocalizationPlugin` | Find the initial pose in a prior map. The first plugin to succeed wins. |
| Visualization | `eidos::VisualizationPlugin` | Publish the optimized state to RViz topics on an independent timer, without changing it. |

## FactorPlugin API

Base class: `eidos::FactorPlugin` (`plugins/base_factor_plugin.hpp`). The signatures are in [the factor plugin page](docs/plugins/factors/README.md).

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

- Declare parameters with `eidos::declareParameterOnce(node_, name, default)` (`eidos/core/parameters.hpp`). The next configure creates the plugins again while the node's parameters stay, so a plain `declare_parameter()` throws the second time. `eidos::declareNoiseParameter()` also checks the size and values of a noise vector.
- Callbacks keep arriving after `deactivate()`, because rclcpp cannot pause a subscription. Return at once from each callback while an atomic active flag is cleared.
- Use `callback_group_` or your own MutuallyExclusive groups, not the node's default group or a Reentrant one. The node waits up to 3 s for running callbacks after `deactivate()` and before and after `onCleanup()`, and it can only see MutuallyExclusive groups. If a callback still runs after the last wait, the node leaks the plugin instead of destroying it under the callback.

### SLAM loop hooks

| Method | Signature | Purpose |
|---|---|---|
| `produceFactor()` | `(Key key, double timestamp) -> StampedFactorResult` | Return factors to create a new state (set `result.timestamp`) or empty if no new data. Factors returned without a timestamp are added between existing states (e.g. a finished loop closure). Also called while RELOCALIZING, with the result discarded. |
| `latchFactor()` | `(const LatchContext & ctx) -> StampedFactorResult` | Attach additional factors to a newly created state (its key, timestamp, initial pose, owner and `loose_link_variance`), e.g. GPS unary. Return empty if nothing to attach. The default forwards to the older `(Key key, double timestamp)` overload. |
| `isReady()` | `() const -> bool` | Whether the plugin has warmed up. Default: true. Plugins with sensor warmup (e.g. ImuFactor gates on IMU stationarity detection) override to return false until ready; `notReadyReason()` is logged meanwhile. InitSequencer blocks in WARMING_UP until all plugins report ready. |
| `onTrackingBegin()` | `(const TrackingStart & start)` | Called when a tracking session starts (each activation, and after a relocalization) with the pose, its source and its scan stamp. The graph is new: drop all per-key state here. The default forwards to the older `(const Pose3 & pose)` overload. |
| `onOptimizationComplete()` | `(const Values & values, bool graph_corrected)` | Called after every successful ISAM2 optimization. `graph_corrected` is true when a loop closure or correction factor was present. Use to re-anchor internal state (e.g. LISO applies a pending correction to `prev_incremental_pose_` and triggers submap rebuild). |
| `trackingLost()` | `() const -> optional<string>` | Return a reason while the plugin cannot tell where the vehicle is; the node then withholds its pose and can relocalize. Must not block. Default: never lost. |
| `flush()` | `()` | Finish asynchronous work; called before a map is saved. Default: no-op. |
| `readyForLatch()` | `(double timestamp) const -> bool` | `tick_mode: on_data` only: whether the plugin's data for a state at this time has arrived. Must not block. Default: true. |

With `tick_mode: on_data`, a plugin can also call `requestStep()` after it stores a result. That runs a SLAM step at once and returns a ticket (0 in the timer modes). `waitForStep(ticket, timeout)` returns true once that step has finished. Never hold a lock that a SLAM loop hook takes while waiting. `stepsOnData()` tells whether the node serves requests.

### Pose outputs

Factor plugins expose `getMapPose()` and `getOdomPose()`, which any thread can read. Sensor callbacks write them with `setMapPose(pose, stamp)` and `setOdomPose(pose)`. A small mutex guards each slot (`LockFreePose`). In localization the node publishes the stamped map pose on `slam/pose`. So write measurements only, never a start pose or a prediction, and call `clearMapPose()` when a session starts.

## Plugin documentation

The type pages describe the base classes and how to register a plugin: [factor](docs/plugins/factors/README.md), [relocalization](docs/plugins/relocalization/README.md), [visualization](docs/plugins/visualization/README.md).

| Plugin | Type | What it does |
|---|---|---|
| [LisoFactor](docs/plugins/factors/liso_factor.md) | Factor, creates states | LiDAR-inertial submap odometry: GICP of each scan against a submap |
| [GpsFactor](docs/plugins/factors/gps_factor.md) | Factor | Unary GPS position factors on states that another plugin created |
| [ImuFactor](docs/plugins/factors/imu_factor.md) | Factor | IMU preintegration with velocity and bias states, warm-up gating |
| [EuclideanDistanceLoopClosureFactor](docs/plugins/factors/loop_closure_factor.md) | Factor | Nearest-keyframe search, then GICP verification of the loop closure. Mapping only |
| [MotionModelFactor](docs/plugins/factors/motion_model_factor.md) | Factor | `BetweenFactor` from the motion that `eidos_transform` estimated between consecutive states |
| [OdometryFactor](docs/plugins/factors/odometry_factor.md) | Factor | `BetweenFactor`s from an external `nav_msgs/Odometry` source |
| [Scan2DFactor](../eidos_scan2d/docs/scan2d_factor.md) | Factor, creates states | 2D LaserScan SLAM front end modelled on slam_toolbox (package `eidos_scan2d`). Mapping only |
| [GpsIcpRelocalization](docs/plugins/relocalization/gps_icp_relocalization.md) | Relocalization | GPS for the position, then GICP against the prior map |
| [BnbVoxelRelocalization](docs/plugins/relocalization/bnb_voxel_relocalization.md) | Relocalization | Global relocalization without GPS: branch-and-bound voxel search, then GICP |
| [KeyframeMapVisualization](docs/plugins/visualization/keyframe_map_visualization.md) | Visualization | Point cloud map of all keyframes, or of those near the vehicle |
| [FactorGraphVisualization](docs/plugins/visualization/factor_graph_visualization.md) | Visualization | RViz `MarkerArray` of the pose graph. Mapping only |
