# eidos_transform

Dual-EKF multi-source odometry fusion and TF broadcasting for ROS 2.

`eidos_transform` runs as a standalone lifecycle node, separate from eidos SLAM. It maintains two independent EKF instances -- a **local EKF** operating in the odom frame and a **global EKF** operating in the map frame -- fuses configurable measurement sources into each, broadcasts the resulting TF tree, and publishes a fused odometry topic.

## Architecture

### Dual-EKF design

The node follows a robot_localization-style dual-EKF architecture:

- **Local EKF (odom frame):** Fuses `odom_sources` only. Produces a smooth, continuous `odom -> base_link` transform and the published `/odom` topic. This EKF never receives map-frame corrections, so it remains jitter-free.
- **Global EKF (map frame):** Fuses `odom_sources` (same data as the local EKF) plus `map_sources` (e.g. SLAM pose, GPS corrections). Used solely to derive the `map -> odom` transform.

Both EKFs are the same pluginlib-loaded model (e.g. `HolonomicEKF`), instantiated twice with separate parameter namespaces (`holonomic_ekf` for local, `holonomic_ekf_global` for global).

### map -> odom computation

The `map -> odom` transform is computed directly from the two EKF poses without any TF lookup:

```
map_to_odom = global_ekf_pose * inverse(local_ekf_pose)
```

Both EKFs are updated in the same tick, so the local EKF pose used here is exactly the `odom -> base_link` that was just broadcast. This eliminates timestamp-matching issues entirely.

### Rewind-replay for delayed measurements

Map-frame sources (e.g. SLAM) often arrive with latency. The global EKF handles this with a rewind-replay mechanism:

1. Every tick (and after each replayed measurement), a `StateSnapshot` of the global EKF is saved to a history bounded by `history_window` seconds.
2. When a measurement arrives stamped at or before the latest snapshot, the algorithm finds the latest snapshot before that timestamp. Measurements older than the whole window are dropped with a throttled warning.
3. The global EKF is restored to that snapshot.
4. All measurements from that point forward (including the delayed one) are sorted by time and replayed with predict steps between them.
5. Snapshots are rebuilt during replay and a final predict brings the EKF to the current time.

This only applies to the global EKF. The local EKF fuses each measurement when it arrives, without rewinding, which would make `odom -> base_link` jump. It compensates the latency instead: a pose stamped `L` seconds ago (up to 1 s) is compared with the state moved back by the EKF's own motion over `L` and then carried forward to now. Otherwise `odom -> base_link` would lag by speed x `L`.

Twists are fused as current. A twist that is a pose difference (LISO: the motion since its previous scan divided by the interval) is really the velocity at the middle of that interval, and would pull the estimate back under acceleration (0.45 m/s at 10 Hz, 0.1 s latency and 3 m/s^2 braking). Set `twist_interval_mean: true` for such a source.

A message that repeats the previous one is ignored. One with the same stamp but another value replaces the earlier one in the global EKF.

### When sources stop

Both EKFs are constant-velocity models, so without measurements they would drive on forever.

- The angular velocity is held at zero once nothing has observed the rotation for `odom_source_timeout`.
- The linear velocity is held at zero once nothing has observed the translation for `odom_source_timeout`, or, while an IMU is live, for `dead_reckoning_timeout`. The IMU carries the vehicle through short stalls of the odometry front end.
- The TF keeps being broadcast, standing still. A warning is logged once per outage.

A source with a twist should be faster than `odom_source_timeout`, or the distance driven during each hold is lost. For a source close to that limit the hold waits up to 1.2 times the timeout.

### odom -> base_link does not jump

The local EKF takes an odom source's *motion*, not its position. When a source's pose is not connected to its previous one, the source is **re-referenced**: an offset (translation and yaw) is fitted so that its pose coincides with the EKF's, and later poses go through that offset. The distance driven meanwhile is missing in `odom`; `map -> odom` absorbs it. A source is re-referenced

- when it marks a new segment (next section) or a new publisher appears on its topic,
- when its pose steps by more than 0.25 m or 20 deg beyond what its own twist allows (e.g. a restarted wheel odometry),
- with the first pose after a hold, or after a tick stall of more than 1 s,
- when `outlier_accept_after` confirms a jump.

After a hold or a stall there are two exceptions, because the poses are then the only motion there is and `odom -> base_link` has to step to the next one: a source that fuses no linear twist, and a message without a twist from a source that has not fallen silent (its last interval is at most twice the one before).

### Messages without a twist

An odometry source that has no twist for a message must say so, or the zero would be fused as a standstill:

| `twist.covariance[0]` | Meaning | Sent by LISO |
|---|---|---|
| `-1` | No twist; the pose is connected to the previous one and carries motion | for a match more than 0.52 s after the last |
| `-2` | No twist; the pose starts a new segment | for a session's first match |

A twist and covariance that are all zero count as `-1` if the source has filled its covariance before. A source that never fills it (e.g. F1TENTH wheel odometry) measures a real standstill.

### When map -> odom is broadcast

`map -> odom` is only broadcast while the map pose is trustworthy, so that TF consumers notice a lost localization:

- It **starts** with the first map pose fused while the velocity is known from a twist, at the latest with the second map pose.
- It **stops** when no map pose stamped within the last `map_source_timeout` seconds has arrived for that long, after a tick stall of more than 1 s, or briefly after a stall longer than `odom_source_timeout`.
- It **resumes** like at the start.

`topics.map_valid` (latched) tells whether it is being broadcast, and `topics.map_odom` is only published while it is. Use one of them if you need to know whether the map pose is current: a TF lookup at time 0 ("latest", e.g. RViz) keeps returning the frozen pose until it leaves the tf2 cache (10 s by default).

### Outliers

With `outlier_threshold`, a measurement whose normalised innovation exceeds that many sigma is down-weighted (Huber), so a single wrong pose moves the state by a bounded amount. A source that has really jumped (graph correction, relocalisation) would then be followed only slowly; with `outlier_accept_after: n`, the `n`-th consecutive outlier that agrees with the ones before is taken in full.

The gate is off for the record that re-initialises the state: the first one after a reset, a velocity hold or a skipped tick, and every map pose while `map -> odom` is not broadcast.

Messages that cannot be right are dropped with a warning: non-finite values, degenerate quaternions, and linear speeds above 100 m/s.

### Map poses and the velocity

Map poses correct only the pose, because a loop closure is not motion. If no twist or gyro observes the motion any more (e.g. the wheel odometry died), map poses drive the global velocity instead, with a warning. The local EKF has no such fallback: `odom -> base_link` stands still.

### Time jumps and stalls

If ROS time jumps back by more than 1 s (bag loop or seek, simulator reset), both EKFs are reset and pending messages dropped. A tick that comes more than 1 s after the previous one is skipped without predicting over the gap, and the next record of every source re-initialises the state.

### Measurement sources

Sources are configured as a unified `MeasurementSource` struct supporting two types via the `type` field:

- **`type: "odom"`** -- subscribes to a `nav_msgs/Odometry` topic. Provides 6-DOF pose and 6-DOF twist, each independently masked and with per-DOF noise. Pose masks select axes of the error in the body frame. If no rotation (or no translation) is fused, that part of the message is ignored.
- **`type: "imu"`** -- subscribes to a `sensor_msgs/Imu` topic. Provides angular velocity, orientation, and optionally linear acceleration with gravity compensation and accelerometer bias estimation.

Sources are assigned to EKFs by which list they appear in:

| List | Local EKF | Global EKF |
|---|---|---|
| `odom_sources` | Yes | Yes (twist, IMU rates and acceleration; odom-frame poses and IMU orientation are skipped) |
| `map_sources` | No | Yes |

### IMU source processing

When an IMU source is fused:

1. **Frame rotation:** The `imu_frame -> base_link` static TF is looked up once and cached. All IMU measurements are rotated into the base link frame before fusion. Until the TF is available the IMU is not fused.
2. **Angular velocity:** Fused as a twist update (rotation DOFs only) using `updateTwist`.
3. **Orientation:** The IMU quaternion is converted to a rotation matrix, combined with the IMU-to-base rotation, and fused as a pose update (rotation DOFs only) using `updatePose`. The current EKF translation is preserved so `Logmap` only sees rotation error. Only roll and pitch are fused unless `use_absolute_yaw` is set, because an INS reports an absolute heading while the odom frame starts at yaw 0. The global EKF takes them only if it removes gravity itself (`use_linear_acceleration` without `gravity_compensated`); otherwise they come from the map poses, which must therefore fuse rotation. An odom source that also fuses rotation must report a gravity-aligned odom frame; if it does not, set `use_orientation: false`.
4. **Linear acceleration** (optional): Gravity is removed using the EKF's current orientation estimate (unless `gravity_compensated` is true). The raw reading is expected to follow REP-145: +g upwards at rest. The centripetal acceleration at the IMU's mounting position is removed too. The result is passed to `updateAcceleration`, which subtracts the estimated bias and integrates it into the velocity.

### Data flow

```
odom_sources (wheel odom, LiDAR odom, IMU) --> [Local EKF]  --> odom->base_link TF + /odom topic
odom_sources + map_sources (SLAM, GPS)      --> [Global EKF] --> map->odom TF + map_odometry, map_valid
UTM transform                               --> [broadcast]  --> utm->map static TF
```

## Quick start

Standalone launch:

```bash
ros2 launch eidos_transform eidos_transform.launch.yaml
```

With a custom config:

```bash
ros2 launch eidos_transform eidos_transform.launch.yaml config_file:=/path/to/params.yaml
```

Launch arguments:

| Argument | Default | Description |
|---|---|---|
| `config_file` | `$(find-pkg-share eidos_transform)/config/params.yaml` | Path to parameter file |
| `use_sim_time` | `false` | Use `/clock` topic for time (set `true` for bag replay or simulation) |
| `autostart` | `true` | Auto-configure and activate the lifecycle node |

The node runs under the `/world_modeling` namespace and is managed by `wato_lifecycle_manager`.

## Configuration

All parameters live under `/**/eidos_transform_node/ros__parameters`. At configure the node warns about parameters it does not use (a misspelt key, or the block of a source that is not listed).

### Core parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `tick_rate` | double | `200.0` | Main loop frequency in Hz |
| `tick_mode` | string | `"ros_time"` | Clock of the tick timer. `ros_time`: `/clock` under `use_sim_time`, so a replay gets `tick_rate` ticks per second of data at any playback rate. `wall`: steady clock |
| `history_window` | double | `5.0` | Seconds of global EKF history kept for replaying delayed measurements |
| `odom_source_timeout` | double | `0.5` | Seconds without an observation after which a motion is stale (see [When sources stop](#when-sources-stop)) |
| `dead_reckoning_timeout` | double | `2.0` | The same for the linear velocity while an IMU is live; at least `odom_source_timeout` |
| `map_source_timeout` | double | `2.0` | Seconds without a fresh map-source measurement after which `map->odom` is no longer broadcast. `0` disables: it then starts with the first map pose and never stops |
| `predict_history` | double | `120.0` | Seconds of local pose history for `PredictRelativeTransform`; must exceed the longest keyframe gap |
| `frames.odom` | string | `"odom"` | Odom frame ID |
| `frames.base_link` | string | `"base_footprint"` | Base link frame ID |
| `frames.map` | string | `"map"` | Map frame ID |
| `frames.utm` | string | `"utm"` | UTM frame ID |
| `topics.odom` | string | `"transform/odometry"` | Fused odometry output topic |
| `topics.map_odom` | string | `"transform/map_odometry"` | Global EKF output topic (map frame). `""` disables |
| `topics.map_valid` | string | `"transform/map_valid"` | Topic that tells whether `map->odom` is broadcast. `""` disables |
| `topics.utm_to_map` | string | `""` | `TransformStamped` topic for the static UTM-to-map transform. Set to `""` to disable. |
| `topics.predict_service` | string | `"transform/predict_relative"` | Service name for `PredictRelativeTransform` |

### EKF model plugin

| Parameter | Type | Default | Description |
|---|---|---|---|
| `ekf.plugin` | string | `"eidos_transform::HolonomicEKF"` | Fully qualified plugin class name |
| `ekf.name` | string | `"holonomic_ekf"` | Instance name (used to namespace plugin-specific parameters). The global EKF instance uses `<name>_global` automatically. |

The HolonomicEKF plugin reads process noise under `<ekf.name>.process_noise`:

| Parameter | Type | Default | Description |
|---|---|---|---|
| `holonomic_ekf.process_noise` | double[15] | `[1e-4]*6 + [1e-2]*6 + [1e-6]*3` | 15 diagonal process noise values: 6 for pose (rx, ry, rz, tx, ty, tz), 6 for velocity (angular_x, angular_y, angular_z, linear_x, linear_y, linear_z), 3 for accelerometer bias (bias_ax, bias_ay, bias_az) |
| `holonomic_ekf_global.process_noise` | double[15] | same | Process noise for the global EKF instance (tuned independently) |
| `holonomic_ekf.initial_bias_sigma` | double | `1.0` | Sigma (m/s^2) of the accelerometer bias at start and after a reset. Set it to what the sensor can really have (EVE: 0.05): with the default, the noise of the first scan-matching twists ends up in the bias. Leave it larger if the node removes gravity, because the bias then also absorbs tilt errors (0.17 m/s^2 per degree) |
| `holonomic_ekf_global.initial_bias_sigma` | double | `1.0` | The same for the global EKF instance |

### Odom sources (both EKFs)

Sources are listed by name in `odom_sources`, then each name gets its own parameter block. These are fed to the local EKF, and their frame-independent parts (twist, IMU rates and acceleration) to the global EKF. All noise lists are standard deviations; a wrong length, or a non-positive value on an axis the source fuses, fails `configure`.

#### Odom-type source

```yaml
odom_sources:
  - "liso_odom"

liso_odom:
  type: "odom"
  topic: "liso/odometry_incremental"
  pose_mask: [true, true, true, true, true, true]
  twist_mask: [false, false, false, false, false, false]
  pose_noise: [1.0e-3, 1.0e-3, 1.0e-3, 1.0e-3, 1.0e-3, 1.0e-3]
  twist_noise: [1.0e-2, 1.0e-2, 1.0e-2, 1.0e-2, 1.0e-2, 1.0e-2]
```

| Parameter | Type | Default | Description |
|---|---|---|---|
| `<name>.type` | string | `"odom"` | Source type. `"odom"` for `nav_msgs/Odometry` topics. |
| `<name>.topic` | string | `""` | Topic to subscribe to (SensorDataQoS). Required. |
| `<name>.pose_mask` | bool[6] | `[false]*6` | Which pose DOFs to fuse: `[rx, ry, rz, tx, ty, tz]` |
| `<name>.twist_mask` | bool[6] | `[false]*6` | Which twist DOFs to fuse: `[angular_x, angular_y, angular_z, linear_x, linear_y, linear_z]` |
| `<name>.pose_noise` | double[6] | `[1e-2]*6` | Standard deviations for each pose DOF |
| `<name>.twist_noise` | double[6] | `[1e-2]*6` | Standard deviations for each twist DOF |
| `<name>.outlier_threshold` | double | `0.0` | Robust update above this many sigma (see [Outliers](#outliers)); `0` disables. Also for IMU sources. The shipped configs use 5 for LISO and for map sources |
| `<name>.outlier_accept_after` | int | `0` | Pose sources with `outlier_threshold`: number of consecutive outliers that confirm a jump; `0`: never. The shipped configs use 3 for map sources |
| `<name>.twist_interval_mean` | bool | `false` | The twist is a pose difference, i.e. the mean velocity since the previous message (see [Rewind-replay](#rewind-replay-for-delayed-measurements)) |
| `<name>.use_message_covariance` | bool | `false` | Take the noise from each message's covariance diagonal. A 3x3 block that is not all positive uses the configured noise. Also for IMU sources |

#### IMU-type source

```yaml
odom_sources:
  - "imu_raw"

imu_raw:
  type: "imu"
  topic: "/novatel/oem7/imu/data"
  imu_frame: "imu_link"
  use_orientation: true
  use_angular_velocity: true
  use_linear_acceleration: false
  use_absolute_yaw: false
  gravity: 9.80511
  gravity_compensated: false
  orientation_noise: [1.0e-2, 1.0e-2, 1.0e-2, 1.0, 1.0, 1.0]
  angular_velocity_noise: [1.0e-4, 1.0e-4, 1.0e-4, 1.0, 1.0, 1.0]
  linear_acceleration_noise: [1.0e-1, 1.0e-1, 1.0e-1]
```

| Parameter | Type | Default | Description |
|---|---|---|---|
| `<name>.type` | string | -- | Must be `"imu"` for `sensor_msgs/Imu` topics. |
| `<name>.topic` | string | `""` | Topic to subscribe to (SensorDataQoS). Required. |
| `<name>.imu_frame` | string | `"imu_link"` | TF frame of the IMU sensor (used for `imu_frame -> base_link` rotation lookup) |
| `<name>.use_orientation` | bool | `true` | Fuse IMU orientation as a rotation-only pose update |
| `<name>.use_angular_velocity` | bool | `true` | Fuse IMU angular velocity as a twist update (rotation DOFs) |
| `<name>.use_linear_acceleration` | bool | `false` | Fuse IMU linear acceleration (with gravity compensation and bias estimation) |
| `<name>.use_absolute_yaw` | bool | `false` | Also fuse the yaw of the IMU orientation (local EKF). Enable it only if no other odom source fuses yaw |
| `<name>.gravity` | double | `9.80511` | Gravity magnitude (m/s^2) for gravity removal |
| `<name>.gravity_compensated` | bool | `false` | If true, the sensor already removes gravity; skip gravity compensation (EVE's NovAtel `imu/data` does) |
| `<name>.orientation_noise` | double[6] | `[1e-2, 1e-2, 1e-2, 1.0, 1.0, 1.0]` | Noise for orientation pose update (only rotation DOFs [0..2] matter) |
| `<name>.angular_velocity_noise` | double[6] | `[1e-4, 1e-4, 1e-4, 1.0, 1.0, 1.0]` | Noise for angular velocity twist update (only rotation DOFs [0..2] matter) |
| `<name>.linear_acceleration_noise` | double[3] | from `linear_velocity_noise[3..5]` | Accelerometer noise (m/s^2) |
| `<name>.linear_velocity_noise` | double[6] | `[1.0, 1.0, 1.0, 1e-1, 1e-1, 1e-1]` | Deprecated: set `linear_acceleration_noise` |

### Map sources (global EKF only)

Sources listed in `map_sources` are fed to the global EKF only. They use the same parameter format as odom sources (both odom-type and imu-type are supported). Map sources support rewind-replay for delayed measurements.

List **one map-frame pose source**. A front end's pose (`liso/odometry`, `scan2d_factor/odometry`) and the optimised pose (`slam/odometry`) disagree after every graph correction until the front end re-anchors, so fusing both makes `map -> odom` jump back and forth. The shipped SLAM configs use the front end's.

```yaml
map_sources:
  - "liso_map"

liso_map:
  type: "odom"
  topic: "liso/odometry"
  pose_mask: [true, true, true, true, true, true]
  twist_mask: [false, false, false, false, false, false]
  pose_noise: [1.0e-3, 1.0e-3, 1.0e-3, 1.0e-3, 1.0e-3, 1.0e-3]
  twist_noise: [1.0e-3, 1.0e-3, 1.0e-3, 1.0e-3, 1.0e-3, 1.0e-3]
```

## TF tree

The node broadcasts the following transforms:

| Parent | Child | Type | Condition |
|---|---|---|---|
| `odom` | `base_footprint` | Dynamic (every tick) | If an odom source fuses its position, from its first pose on; otherwise always |
| `map` | `odom` | Dynamic (every tick) | Only while the map pose is valid (see [When map -> odom is broadcast](#when-map---odom-is-broadcast)) |
| `utm` | `map` | Static (`/tf_static`) | Only if `topics.utm_to_map` is set and a message is received |

When a SLAM session starts without a GPS anchor, `gps_factor` sends a message with an empty `child_frame_id`. The node then withdraws an earlier `utm -> map` by re-parenting `map` to the unconnected frame `<frames.utm>_unanchored`, so that lookups fail instead of returning the previous session's anchor. A non-finite message does the same.

## Topics

### Subscriptions

| Topic | Type | QoS | Description |
|---|---|---|---|
| `<source>.topic` (odom type) | `nav_msgs/Odometry` | SensorDataQoS | Odometry source (one per configured odom-type source) |
| `<source>.topic` (imu type) | `sensor_msgs/Imu` | SensorDataQoS | IMU source (one per configured imu-type source) |
| `topics.utm_to_map` | `geometry_msgs/TransformStamped` | Reliable, transient local, depth 1 | Static UTM-to-map transform |

### Publications

| Topic | Type | QoS | Description |
|---|---|---|---|
| `topics.odom` | `nav_msgs/Odometry` | Default (depth 10) | Fused odometry from the local EKF (odom frame, base_footprint child). Includes pose and twist. |
| `topics.map_odom` | `nav_msgs/Odometry` | Default (depth 10) | Global EKF state (map frame, base_footprint child), published while `map->odom` is broadcast |
| `topics.map_valid` | `std_msgs/Bool` | Reliable, transient local, depth 1 | Whether `map->odom` is being broadcast; published on every change |

## Services

### PredictRelativeTransform

**Name:** value of `topics.predict_service` (default: `transform/predict_relative`)

**Type:** `eidos_msgs/srv/PredictRelativeTransform`

**Request:**
- `float64 timestamp_from` -- start time (seconds)
- `float64 timestamp_to` -- end time (seconds)

**Response:**
- `geometry_msgs/Pose relative_pose` -- predicted relative motion
- `bool success` -- false if the motion cannot be given (see below)
- `float64[36] covariance` -- uncertainty of `relative_pose`, row-major `[x, y, z, rot_x, rot_y, rot_z]` about the axes of the frame at `timestamp_from`; zeros if the EKF plugin reports no pose covariance
- `string message` -- why `success` is false (empty on success)

The service returns the motion the local EKF estimated between two times, `T(timestamp_from)^-1 * T(timestamp_to)`, interpolated from its pose history. If the local EKF also fuses the SLAM front end's odometry, the answer is not independent of that front end.

`success` is false, with the reason in `message`, if

- the interval is negative or not finite, or the node is not active,
- `timestamp_from` is older than `predict_history`, or `timestamp_to` is more than two tick periods ahead of the latest tick,
- no odom source that observes the linear motion has been fused yet, or they were stale at some point of the interval,
- the history has a gap of more than 0.5 s in the interval (stall, time jump, filter reset).

`covariance` is the uncertainty the motion model added over the interval. It grows with time and turning like odometry drift, and follows `process_noise`, which is tuned for the TF and not for weighting a graph factor. To use it as the noise of a GTSAM `BetweenFactor<Pose3>`, reorder it to `[rot, trans]` and rotate both 3x3 blocks into the frame at `timestamp_to`: `B * Sigma * B^T` with `B = blockdiag(R^T, R^T)` and `R` the rotation of `relative_pose`.
