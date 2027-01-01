# LisoFactor

**Class:** `eidos::LisoFactor`
**Type:** Factor (state-creating via `produceFactor`)
**XML:** `factor_plugins.xml`

LiDAR-Inertial Submap Odometry. Subscribes to LiDAR and IMU, performs GICP scan-to-submap matching to produce `BetweenFactor<Pose3>` entries for the SLAM graph. Writes both map-frame and odom-frame poses lock-free. Publishes odometry on dedicated topics. Registers `liso_factor/cloud` (PCL PCD) and `liso_factor/gicp_cloud` (small_gicp binary) with MapManager for persistence.

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `lidar_topic` | string | `"/lidar/points"` | Input LiDAR PointCloud2 topic. |
| `odom_topic` | string | `"liso/odometry"` | Published map-frame odometry topic. |
| `odometry_incremental_topic` | string | `"liso/odometry_incremental"` | Published odom-frame incremental odometry topic. |
| `add_factors` | bool | `true` | Whether to produce factors for the SLAM graph. |
| `submap_source` | string | `"recent_keyframes"` | Submap assembly mode: `"recent_keyframes"` or `"prior_map"`. |
| `scan_ds_resolution` | double | `0.5` | Voxel downsample resolution for incoming scans (meters). |
| `submap_ds_resolution` | double | `0.5` | Voxel downsample resolution for submap assembly (meters). |
| `num_neighbors` | int | `10` | Number of neighbors for normal/covariance estimation. |
| `submap_radius` | double | `20.0` | Spatial radius for collecting keyframes into the submap (meters). |
| `max_submap_states` | int | `10` | Maximum number of keyframe states in the submap. |
| `max_correspondence_distance` | double | `2.0` | GICP max correspondence distance (meters). |
| `max_iterations` | int | `20` | GICP max iterations. |
| `num_threads` | int | `16` | Thread count for GICP and preprocessing. |
| `min_inliers` | int | `50` | Minimum GICP inlier count to accept a match. |
| `min_noise` | double | `0.01` | Minimum noise floor for the between-factor covariance. |
| `min_scan_distance` | double | `5.0` | Minimum travel distance (meters) before creating a new factor. |
| `odom_pose_cov` | double[6] | `[0.01, 0.01, 0.005, 1e-6, 1e-6, 1e-6]` | Diagonal pose covariance for published odometry and BetweenFactor noise, see [Choosing `odom_pose_cov`](#choosing-odom_pose_cov). |
| `odom_twist_cov` | double[6] | `[1e-4, 1e-4, 1e-8, 1e-10, 1e-10, 1e-6]` | Diagonal twist covariance for published odometry. |
| `lidar_frame` | string | `"lidar"` | TF frame of the LiDAR sensor. |
| `imu_topic` | string | `"/imu/data"` | IMU topic for gyro-based initial guess and warmup detection. |
| `imu_frame` | string | `"imu_link"` | TF frame of the IMU sensor. |
| `initialization.warmup_samples` | int | `200` | Number of IMU samples required for warmup. |
| `initialization.stationary_gyr_threshold` | double | `0.005` | Gyroscope RMS threshold for stationary detection during warmup. |
| `reacquire.gap` | double | `1.0` | Seconds without a match after which a scan that still does not match starts over, at the newest state of another plugin or at the dead-reckoned pose (see Re-acquiring). `0`: never. Only with `submap_source: recent_keyframes` and `add_factors: true`. |
| `reacquire.max_match_gap` | double | `0.0` | After more seconds than this without a match, a scan starts over even if it matches the old submap (see Re-acquiring). `0`: never. Same conditions as `reacquire.gap`, but independent of it. |
| `reacquire.sigma` | double[2] | `[0.02, 1.0]` | Sigma of the re-acquired state's `BetweenFactor`, if it gets one (see Re-acquiring): rotation (rad), translation (m). |
| `reacquire.sigma_per_s` | double[2] | `[0.01, 1.0]` | Added to those per second of gap. |

### Choosing `odom_pose_cov`

`odom_pose_cov` is the variance of one LISO link, the same for every match. Its rotation values (1e-6 rad², 0.06°) fit a dense 360° lidar on a car. The heading error measured there was about 0.01° per link (rms) with scans corrected for the motion during the sweep, and 0.07° to 0.28° without that correction.

Measure your own against a reference and set the variance to the square of 3 to 5 times that error. Use a larger value for a sparse lidar, few features, or fast turns without correction of the scans. Do not make it much looser when `imu_factor` is on: with 1e-3 the gyro bias has to explain the heading and runs away.

## `isReady()` and IMU Warmup

LisoFactor overrides `isReady()` to return `false` until IMU warmup is complete (`imu_warmup_complete_` is set). This gates the `InitSequencer` state machine alongside any other plugins that require warmup (e.g. ImuFactor). IMU warmup performs stationary detection and gravity alignment identically to ImuFactor's warmup: after `warmup_samples` consecutive stationary IMU samples, a gravity-aligned initial orientation (roll + pitch, yaw = 0) is computed and used to seed the first scan's pose.

Warmup also decides whether the IMU's acceleration can be used for the guess: an IMU that reports specific force reads about 1 g at rest, and taking gravity out of its forward axis would need the vehicle's pitch, so only gravity-compensated acceleration (mean |accel| under 0.5 g during warmup, as `/novatel/oem7/imu/data` is) is used. The warmup log line says which.

## GICP Initial Guess

The guess is dead-reckoned from the last match with all IMU samples since then (in `base_link` axes; kept for at most 300 s, see [Re-acquiring](#re-acquiring)):

- **Rotation:** the last matched orientation plus the integrated gyro.
- **Translation:** travel along `base_link` +x as the gyro turns it, at the forward speed, which the IMU's forward acceleration changes along the way (if it is gravity-compensated). Sideways and vertical speed are left out: a car has next to none. This assumes a ground vehicle whose `base_link` +x points forward.
- **Forward speed:** after each match, the dead-reckoned speed plus how far along +x the match landed from the guess per second, low-pass filtered. The first measurement is taken whole. The time constant is 2 s when the accelerometer is used: it follows the speed changes, so the filter only averages out match noise. Without it, 0.25 s, so the filter follows acceleration itself.

The guess has to be within `max_correspondence_distance` of the true pose. Holding the position still would put it one scan's travel off: 1.2 m for a 10 Hz lidar (VLS-128) at 12 m/s, and over the 2.0 m default once a single scan is skipped. Dead-reckoning continues for however long nothing matches, so the first scan after a lidar outage is guessed where the vehicle went (from another plugin's states if there are any, see Re-acquiring). Dead-reckoning from LISO's own matches on the Nov 24 2026 drive (moving, gravity-compensated accel), the guess error was p95 0.71 m / max 1.45 m 2 s ahead and p95 1.31 m / max 2.41 m 5 s ahead. Without the accelerometer it was p95 3.3 m 2 s ahead, so outages of more than about a second usually re-acquire instead of matching.

Once the forward speed is known, a match that ends up more than `max_correspondence_distance` from the guess is rejected like a failed one. GICP does not land that far from a good guess; it gets there by sliding, typically along a straight road, and locking on there would offset everything after it. Before the speed is known (the first scans) the guess assumes standing still and this check is off.

With `submap_source: prior_map` (localization) LISO never re-acquires. Its guess is dead-reckoned there too, and a match far from the guess is rejected, so after a lidar outage long enough for dead-reckoning to be off by more than `max_correspondence_distance` it does not find the map again: on the July 7 2026 drive, 20 % of 20 s outages while moving, none of 10 s.

The IMU subscription has its own callback group, so samples keep arriving while a scan is being matched.

## Re-acquiring

When a scan fails to match (or is rejected as above) and nothing has matched for `reacquire.gap` seconds, LISO stops trying the submap of the place where the last match was:

- **If another plugin made states since the last match** (the camera), the scan becomes a new state at the newest of those that is not later than the scan, carried forward to the scan with the gyro and the speed between the last states. LISO goes on with that speed, not with the one it had before the gap, so a car that stopped meanwhile does not make it start over twice. The state is linked to that plugin's state, not to LISO's last one: only the short stretch between the two is dead-reckoned, so the old prediction cannot pull the camera's chain. The sigma is `reacquire.sigma` + `reacquire.sigma_per_s` × that stretch (2 m / 0.03 rad for 1 s), because the speed over it is only known roughly. If that state is more than 5 s older than the scan (the camera died early in the outage) there is no link, as below: LISO's guess over a long stretch is no better from there. The other plugin should make states also at rest (`keyframe_max_interval`), or its last speed is held too long.
- **Otherwise** that scan becomes a new state at the pose dead-reckoned from LISO's last match. After a gap of up to 5 s a `BetweenFactor` from the previous LISO state carries the dead-reckoned motion, with sigma `reacquire.sigma` + `reacquire.sigma_per_s` × gap. Across a longer gap LISO adds no link. With `ImuFactor`, its factor joins the two sides: once LISO matches again, the speed at both ends of the gap is known, and the IMU factor then gives the way between them better than LISO's dead-reckoning, which would pull against it. **Until that second scan the live pose is only the IMU factor's prediction:** after a long outage it can be hundreds of metres off, for 0.1 to 1 s (199 to 465 m after 120 s in five rebuilt outages). Without an IMU factor over the gap (no `ImuFactor`, or a hole in its data) the SLAM loop ties the state to the latest one, very loosely (1 rad of yaw, 0.1 rad of roll and pitch, 10 m + 30 m per second of gap), and it stays where dead-reckoning put it until GPS or a loop closure pulls it into place.
- After a gap of more than 300 s the oldest IMU samples are gone, so turns and stops at its start are missing from the dead-reckoned pose. LISO then warns with the length of the gap.
- Scans are skipped until that state is optimized. Then the submap is rebuilt from it alone: submaps never reach back past it, since the keyframes before it are only tied to it by dead-reckoning.
- The submap is built from states with a LiDAR cloud only. When another plugin made the states of a lidar outage (the latched camera), it starts at the newest state that has one, which is where the outage began. If the vehicle is still within that submap's reach the first scan matches it. If the vehicle is farther away, the scan does not match, and LISO re-acquires there as above; it does not match the far submap.
- A rebuild that finds nothing to build from keeps the old submap in use, so scans go on and the next one can match or re-acquire.
- Odom-frame odometry does not jump: the next match's odometry step carries the travel during the gap.

A gap that a match can bridge does not re-acquire: after it, the scan matches the old submap from the dead-reckoned guess and the map stays continuous. Re-acquiring is for outages too long for that (on the Nov 24 drive a 10 s, 103 m outage re-acquired, 2-5 s ones matched), and for GICP failing for a second with the lidar present.

**A wrong match after a long gap.** After `reacquire.gap` the guess starts from the newest state of another plugin, if one made states since the last match. Without one it is dead-reckoned by LISO alone, with its last speed and the gyro heading, and after tens of seconds it can be tens of metres off. GICP can then find a similar looking place next to it. Such a match is within `max_correspondence_distance` of the guess and gets the normal, tight `BetweenFactor`: in replays of 30 s and 60 s outages, from before LISO used the camera's states, this put the map about 70 m off, even though the camera had tracked the outage well. With `reacquire.max_match_gap` (try `5.0`) the old submap is no longer trusted after that long and the scan always starts over. The cost is that a correct match after a long gap is given up too, so without GPS, a camera or loop closures the state stays where dead-reckoning put it. Even from a good guess, scans can slide along the edge of a far submap by up to `max_correspondence_distance`, so set it with a camera too. The log line `GICP match not used after a long gap` says what the match would have been.

LISO has to keep up with the lidar, so build it optimized. small_gicp is header-only and is compiled with eidos's flags; eidos's `CMakeLists.txt` defaults to `Release` when no `CMAKE_BUILD_TYPE` is given.

## Notes

- LISO always creates states via `produceFactor()` when `add_factors` is on; `MultiViewOdometryFactor` can too.
- With `state_reorder_delay` above 0, tracking has to start with the vehicle at rest. There is no submap until the first state enters the graph, and the first guess assumes standing still, so after a moving start the first match can be wrong. In a test on a street that repeats every 20 m the error was 8 to 125 m at 5 to 20 m/s. `ImuFactor` prevents this, because its warmup waits for rest.
- Implements `onTrackingBegin()` to build an initial submap from the prior map at the relocalized position.
- Implements `onOptimizationComplete(values, graph_corrected)` to rebuild the submap. However far optimization moved the newest LISO state is applied, as a map-frame transform, to the last matched pose, the incremental odometry reference and any match not yet added to the graph. The submap and that correction are swapped in together, so a guess is never matched against a submap from the other side of a correction. The last match is not reset to the keyframe, which may be older than it.
- Published twist is in body frame, derived from the `between()` delta of consecutive matched poses divided by dt.
- IMU is used only for dead-reckoning the initial guess (gyro, and forward acceleration if gravity-compensated) and warmup detection, not for preintegration factors.

## Mapping vs Localization

| Parameter | Mapping | Localization |
|---|---|---|
| `add_factors` | `true` | `false` |
| `submap_source` | `"recent_keyframes"` | `"prior_map"` |
| `submap_radius` | `20.0` | `30.0` |
| `max_submap_states` | `10` | `15` |

In **mapping**, LISO builds submaps from recent keyframes in the current session and produces `BetweenFactor` constraints that grow the pose graph.

In **localization**, LISO matches scans against point clouds stored in the prior `.map` file. It does not produce factors -- it only provides odom-frame and map-frame pose estimates via lock-free pose slots. The submap radius and state count are larger to provide a broader matching context against the prior map. On `onTrackingBegin()`, an initial submap is built at the relocalized position from the prior map's stored clouds.
