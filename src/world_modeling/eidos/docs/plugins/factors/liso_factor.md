# LisoFactor

**Class:** `eidos::LisoFactor`
**Type:** Factor (state-creating via `produceFactor`)
**XML:** `factor_plugins.xml`

LiDAR-Inertial Submap Odometry: matches each LiDAR scan against a submap with GICP (small_gicp), starting from a guess made with the IMU.

- In **mapping** it creates the graph's states: every `min_scan_distance` the match becomes a new state, tied to the previous one by a `BetweenFactor<Pose3>`. The submap is built from the session's recent keyframes.
- In **localization** it matches against the keyframe clouds of a loaded prior map and adds nothing to the graph.
- In both it publishes a map-frame and an odom-frame odometry, which `eidos_transform` turns into TF.

Per keyframe it stores two clouds in base_link, which are saved with the map: `liso_factor/gicp_cloud` (the downsampled scan) and `liso_factor/cloud` (the full scan, see `raw_cloud_leaf_size`). Both stay in RAM, so memory grows with the number of keyframes.

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `lidar_topic` | string | `"/lidar/points"` | PointCloud2 with FLOAT32 or FLOAT64 x/y/z in the host byte order. NaN/Inf and (0,0,0) points are dropped. |
| `deskew.time_field` | string | `"auto"` | Per-point time field for [motion compensation](#motion-compensation). `"auto"`: the first of `t`, `time`, `timestamp`, `offset_time`; `"azimuth"`: derive the times from each point's azimuth; `""`: off. |
| `deskew.azimuth_period` | double | `0.0` | `azimuth` only: seconds per turn, at most 1. `0`: measured from the header stamps. |
| `deskew.azimuth_rotation` | string | `"auto"` | `azimuth` only: `clockwise` or `counterclockwise` seen from above, or `auto` (from the point order). |
| `deskew.azimuth_stamp` | string | `"end"` | `azimuth` only: whether the header stamp is the `end` or the `start` of the sweep. |
| `deskew.time_unit` | double | `0.0` | Seconds per unit of that field. `0`: integer fields are nanoseconds, float fields seconds. |
| `min_range`, `max_range` | double | `0.0` | Drop points closer / farther than this from the LiDAR (m). `0`: no limit. |
| `raw_cloud_leaf_size` | double | `0.0` | Voxel size (m) of the stored full scan. `0`: full resolution. |
| `odom_topic` | string | `"liso/odometry"` | Published map-frame odometry topic. |
| `odometry_incremental_topic` | string | `"liso/odometry_incremental"` | Published odom-frame incremental odometry topic. |
| `add_factors` | bool | `true` | Whether to produce factors for the SLAM graph. |
| `submap_source` | string | `"recent_keyframes"` | `recent_keyframes` (mapping) or `prior_map` (localization). |
| `scan_ds_resolution` | double | `0.5` | Voxel downsample resolution for incoming scans (meters). |
| `submap_ds_resolution` | double | `0.5` | Voxel downsample resolution for submap assembly (meters). |
| `num_neighbors` | int | `10` | Number of neighbors for normal/covariance estimation. |
| `planar_scan` | bool or string | `false` | Covariances for a 2D scan: `false`, `true` or `"auto"` (decided by the first cloud). See [2D scans](#2d-scans). |
| `submap_radius` | double | `20.0` | Spatial radius for collecting keyframes into the submap (meters). |
| `max_submap_states` | int | `10` | Maximum number of keyframe states in the submap. |
| `max_correspondence_distance` | double | `2.0` | GICP max correspondence distance (meters). |
| `max_iterations` | int | `20` | GICP iterations per pass. |
| `translation_eps`, `rotation_eps` | double | `0.001`, `0.001745` | GICP has converged when a step is below both (m, rad). |
| `retry_unconverged` | bool | `true` | A match that runs out of iterations continues once from where it stopped. Otherwise slow but moving matches would be rejected in favour of ones stuck at the guess. |
| `retry_settle_tolerance` | double[2] | `[0.0087, 0.0]` | [rad, m] Accept a second pass that only cycles within this tolerance, which can happen with line covariances. Translation `0`: off. Experimental: such matches were less accurate than converged ones. |
| `num_threads` | int | `16` | Threads for GICP and preprocessing. |
| `min_inliers` | int | `50` | Fewest inliers (points with a partner) of an accepted match. Scans with fewer points are dropped. |
| `max_error_per_inlier` | double | `0.0` | Reject a match with a larger GICP error per inlier. `0`: off. Tune it from the `match quality` DEBUG line. |
| `degeneracy.min_information` | double | `1.0` | Translation information per inlier below which a direction counts as unconstrained. Surface points give about 500 across the surface and 0.5 along it. `0`: off. |
| `degeneracy.sigma` | double | `1.0` | Sigma (m) added to the `BetweenFactor` along such a direction. |
| `min_scan_distance` | double | `5.0` | Minimum travel distance (meters) before creating a new factor. |
| `min_scan_rotation` | double | `0.0` | Also a keyframe after this much rotation (rad), for sensors with a narrow field of view. `0`: off. |
| `reacquire.gap` | double | `1.0` | Mapping only: after this long without a match (s) a failing scan becomes a new state at the predicted pose. `0`: never. |
| `reacquire.sigma` | double[2] | `[0.02, 1.0]` | [rad, m] Sigma of that state's `BetweenFactor`. |
| `reacquire.sigma_per_s` | double[2] | `[0.01, 1.0]` | Added per second of the gap. Sized for a road car. |
| `reacquire.sigma_per_s_without_gyro` | double | `0.3` | Added to the rotation sigma per second without IMU samples. |
| `tracking_lost.timeout` | double | `2.0` | Report tracking lost after this long without a match or a scan (s). `0`: never. |
| `odom_pose_cov` | double[6] | `[0.01, 0.01, 0.005, 1e-6, 1e-6, 1e-3]` | Variances [x, y, z, roll, pitch, yaw] of the published odometry and of the `BetweenFactor`. All > 0. |
| `odom_twist_cov` | double[6] | `[1e-4, 1e-4, 1e-8, 1e-10, 1e-10, 1e-6]` | Diagonal twist covariance for published odometry. |
| `lidar_frame` | string | `"lidar"` | TF frame of the LiDAR sensor. |
| `odom_frame` | string | `"odom"` | `frame_id` of the odom-frame odometry. |
| `lidar_qos` | string | `"sensor_data"` | `sensor_data` (live) or `reliable` (see [Deterministic replays](#deterministic-replays)). |
| `imu_qos` | string | `"sensor_data"` | As `lidar_qos`. |
| `imu_topic` | string | `"/imu/data"` | IMU topic for gyro-based initial guess and warmup detection. |
| `imu_frame` | string | `"imu_link"` | TF frame of the IMU sensor. |
| `guess.odom_topic` | string | `""` | `nav_msgs/Odometry` of base_link (e.g. wheel odometry) for the translation of the guess. Empty: the velocity of the last matches. Never use LISO's own odometry or a filter fed by it. |
| `guess.odom_max_gap` | double | `0.5` | With a longer gap (s) between its samples the velocity is used instead. |
| `guess.odom_qos` | string | `"sensor_data"` | As `lidar_qos`. |
| `guess.imu_acceleration` | string | `"none"` | `gravity_free`: also integrate the IMU's acceleration. It must have gravity removed and be given along the vehicle's axes, as an INS reports it. |
| `guess.max_gap` | double | `10.0` | Seconds without a match after which a velocity guess is too uncertain to accept any match. |
| `guess.prior_sigma` | double[2] | `[0.0, 0.0]` | [rad, m] [Motion prior](#motion-prior): how far a match may leave the guess. `0`: no prior on that component. |
| `guess.prior_sigma_per_motion` | double[2] | `[0.02, 0.1]` | [rad per rad, m per m] Share of the predicted motion added to `guess.prior_sigma` in quadrature. |
| `initialization.warmup_samples` | int | `200` | Window for estimating roll and pitch with an IMU that reports no orientation. |
| `initialization.stationary_gyr_threshold` | double | `0.005` | Such an IMU is still when the RMS of its gyro norm is below this (rad/s). Raise it for an IMU with a larger gyro bias. |
| `initialization.max_still_wait` | double | `1.0` | How long to wait for a still window (s) before estimating while moving. `< 0`: wait for ever. |

Unknown option names and malformed sigmas fail configure with a message naming the parameter.

## `isReady()` and IMU Warmup

Mapping needs roll and pitch for its first state, so LISO is ready (`isReady()`) once the TF to `imu_frame` resolves and

- an IMU with orientation output (`orientation_covariance[0] >= 0`) has sent a sample, or
- an IMU without it has filled a window of samples. Roll and pitch then come from the accelerometer, preferably while the vehicle stands still. While moving, the estimate can be tilted by a few degrees (WARN).

`notReadyReason()` says what it is waiting for. Localization starts from a given pose and is ready at once.

The first scan then depends on the mode:

- **Mapping:** it becomes the first state, at the origin with the IMU's roll and pitch.
- **Mapping on a prior map** (a relocalization placed the vehicle): it is matched against the prior map around the relocalized pose. If that fails the next scan is tried, because a wrong first state would stay in the graph.
- **Localization:** it is matched against the submap around the relocalized pose. Without prior keyframes there, no map pose is published and the submap build is retried every 5 s where the vehicle is predicted to be.

A relocalized pose refers to an earlier scan, so it is moved by the motion predicted since. As there is no velocity yet, LISO measures one by registering the scan against the one received just before it.

## How a scan is matched

1. Read the cloud, transform it to base_link and motion-compensate it.
2. Predict the motion since the last match: the rotation from the gyro, the translation from `guess.odom_topic` or from the velocity of the last matches (low-pass filtered).
3. Downsample and run GICP against the submap, starting from the last match moved by that prediction.
4. Check the result (see [Rejected matches](#rejected-matches)), then update the velocity and publish.
5. If the vehicle moved far enough, cache the match as the next keyframe.

Along a corridor or a straight road the scan does not constrain the travel: the result stays at the guess there. Such directions show up in the GICP Hessian (`degeneracy.*`), and the keyframe's factor is loosened along them.

After every graph update the submap is rebuilt from the optimized keyframes and installed together with the correction of the newest state, so a scan never sees one without the other.

### Motion prior

With `guess.prior_sigma` the guess is not only the start of GICP but also a measurement: a term `0.5 d^T I d` is added to the cost, with `d` the result relative to the guess and `I = diag(1 / sigma^2)`. Directions the scan constrains well follow the scan, the others stay at the prediction. Choose the sigmas as the per-scan uncertainty of the prediction: small (millimetres) for good wheel odometry and gyro, larger for the velocity of the last matches. The translation part only applies when a translation was predicted.

### Motion compensation

A spinning LiDAR measures its points over 50-100 ms while the vehicle moves. With per-point times every point is moved to base_link at the newest point's time, by the gyro and the velocity of the last matches. That time becomes the scan's stamp in the graph and in the published odometry.

The field may hold offsets from the header stamp (within 1 s of zero) or absolute stamps (within 1 s of the header stamp). Without usable times the scan stays as it is. LISO logs once whether it compensates, or why not.

`deskew.time_field: azimuth` is for rotating LiDARs without a usable time field. The cloud must be in firing order, as Velodyne, Hesai and RoboSense drivers publish it.

### 2D scans

For a 2D laser use `Scan2DFactor`. LISO can match a flat cloud too, with this set-up:

- `planar_scan: auto` or `true`. The default covariances turn GICP on a flat cloud into point-to-point matching, which sticks to the last keyframe along walls. The planar ones constrain a wall point only across the wall.
- `guess.prior_sigma` together with `guess.odom_topic`. Nothing in the scan holds the pose along a corridor any more, so the prediction must.
- `max_correspondence_distance` of a few scan-to-scan motions (0.15 m for a small indoor car).

A planar input without this set-up is reported once as a WARN.

## Rejected matches

A match is rejected when

- GICP did not converge, or there are fewer than `min_inliers` inliers,
- it ends more than `max_correspondence_distance` from the predicted pose,
- its error per inlier is above `max_error_per_inlier`,
- it comes after a gap of more than 0.33 s and fits much worse than the last 20 accepted matches: less than 0.85 x the inlier fraction and more than 3 x the error. This is a safety net against false matches close to the guess.
- nothing has matched for `guess.max_gap` seconds.

The last two apply only to a guess from the velocity of the last matches. Failures are summarized by reason in a WARN at most every 5 s; the DEBUG line `match quality` shows the compared values for every scan.

While scans fail, the guess keeps following the predicted motion. Then:

- **Mapping:** after `reacquire.gap` LISO gives up on the old submap. The scan becomes a state at the predicted pose with a loose `BetweenFactor`, and the submap restarts from it. If that state does not reach the graph, the next scan re-acquires again.
- **Localization:** the submap follows the predicted pose.
- After `tracking_lost.timeout` LISO reports tracking lost. EidosNode then stops publishing the pose and, if configured, relocalizes. A re-acquired state does not count as a match.

Limits:

- Localization does not recover from a gap longer than `guess.max_gap` without a relocalization.
- Without `guess.odom_topic` or `guess.imu_acceleration`, braking during a gap puts the guess off; the right match is refused if it is then too far away.
- Repeated structure, such as parking bays, one period apart fits as well as the right place.

## Published odometry

Each match publishes the odom-frame message first, then the map-frame one with the same stamp. The twist of both is the constant body twist from the previous match to this one, in base_link. A message without a twist has zeros, and `twist.covariance[0]` tells how its pose relates to the previous message's:

| `twist.covariance[0]` | Meaning | When |
|---|---|---|
| `-1` | No twist, but the pose is connected: the step is measured motion. | More than 0.52 s (or less than 0.01 s) since the last match. |
| `-2` | A new segment: the step means nothing. | First match of a session, after a re-acquired state, or after the scan clock went back. |

The odom-frame pose goes on over later sessions from where the last one ended. `eidos_transform` keeps odom->base_link continuous.

Scan stamps must increase. A scan up to 1 s older than the newest one, or with the same stamp, is dropped. An older one means that time went back (bag loop): the prediction then starts over from it.

## Deterministic replays

Two replays of a bag give the same result only if every scan sees the same samples and the same submap:

- `tick_mode: on_data` on the node. LISO then waits before each scan for an IMU (and `guess.odom_topic`) sample at or after it, and after each keyframe for the graph step.
- `lidar_qos`, `imu_qos` and `guess.odom_qos` `reliable`, with a player that publishes these topics reliable.
- `num_threads: 1`, since multi-threaded GICP sums in varying order. Matching then takes two to three times as long.
- A replay rate of 0.5x or slower.

The wait for a sample is bounded: 0.2 s of ROS time past the scan for the IMU and 0.1 s for the odometry, or up to 3 s with `reliable` (but less than `tracking_lost.timeout`). It also ends after 2 s of wall time in which ROS time stands still and after 10 s in all. A wait that ends without the sample is logged.

## Mapping vs Localization

| Parameter | Mapping | Localization |
|---|---|---|
| `add_factors` | `true` | `false` |
| `submap_source` | `"recent_keyframes"` | `"prior_map"` |
| `submap_radius` | `20.0` | `30.0` |
| `max_submap_states` | `10` | `15` |

In **mapping**, LISO builds submaps from recent keyframes in the current session and produces `BetweenFactor` constraints that grow the pose graph.

In **localization**, LISO matches scans against the keyframe clouds of the loaded map and adds no factors.

`submap_source: prior_map` without a prior map, and `recent_keyframes` with `add_factors: false`, can never match a scan and are rejected on activation.
