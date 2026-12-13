# GpsIcpRelocalization

**Class:** `eidos::GpsIcpRelocalization`
**XML:** `relocalization_plugins.xml`

Finds the vehicle's pose in a prior map. GPS gives the approximate position, GICP of the live LiDAR scan against the map gives the pose. It does nothing without a prior map.

The map must hold point clouds and a GPS anchor (see [GpsFactor](../factors/gps_factor.md#anchor-formats); both formats work).

## How an attempt works

1. Take the latest scan and the usable GPS fix nearest to it. A fix is usable if it has a position, and a 3-sigma error within `gps_candidate_radius`.
2. Map the fix into the map frame through the stored anchor, and collect the keyframes of the prior map within `gps_candidate_radius`.
3. Merge their clouds into a submap. It is reused while the set of keyframes stays the same.
4. Run GICP from one or more yaw seeds. The initial guess is the GPS position minus the anchor's lever arm, the z of the nearest keyframe, and the IMU's roll and pitch.
5. Accept or reject the best result, and hand it over if it is still current.

**Yaw seeds.** With an absolute IMU heading, GICP starts from that heading. The yaws of the map's keyframes can differ from it by a degree or two, so two more seeds at -/+ `imu_heading_spread_deg` run when they can help. Without a heading, and after 3 failed attempts with one, `yaw_seeds` evenly spaced yaws are tried.

**Acceptance.** All of these must hold:

- (a) The GICP error per inlier is at most `fitness_threshold`.
- (b) At least `min_inlier_ratio` of the scan points have a map point within `inlier_distance`.
- (c) The result lies within max(`max_gps_deviation`, 3 sigma) of the GPS position. Only if no seed there passes (a) and (b), up to `gps_candidate_radius` is allowed, because a GPS bias does not show in the covariance.
- (d) No clearly different pose (> 2 m or > 20 deg) scores within `ambiguity_ratio` of the best.

**Handover.** A yaw sweep can take seconds. A result whose scan is older than `handoff.max_age` is used only if GPS shows that the vehicle has not moved since. Otherwise its yaw becomes the only heading seed of the next attempt, on a newer scan (logged as "accepted but not handed over").

## Parameters

### Inputs

| Parameter | Type | Default | Description |
|---|---|---|---|
| `gps_topic` | string | `"gps/fix"` | Input NavSatFix topic. |
| `lidar_topic` | string | `"velodyne_points"` | Input LiDAR PointCloud2 topic. |
| `imu_topic` | string | `"/imu/data"` | Input IMU topic (for roll/pitch). |
| `lidar_frame` | string | `"velodyne"` | TF frame of the LiDAR sensor. |
| `imu_frame` | string | `"imu_link"` | Frame the IMU orientation is given in; empty or base_link means no rotation. Use the same value as for GpsFactor. |
| `trust_flagged_orientation` | bool | `false` | Use the IMU orientation even if `orientation_covariance[0] < 0` ("not provided"). |
| `imu_max_age` | double | `0.5` | Maximum time (s) between the scan and the IMU heading. `<= 0` disables the check. |
| `max_scan_age` | double | `1.0` | Maximum age (s) of the scan when the attempt starts. `<= 0` disables the check. |
| `max_fix_scan_dt` | double | `0.5` | Maximum time (s) between the scan and the fix. `<= 0` disables the check. |
| `min_range`, `max_range` | double | `0.0` | Range limits (m) of the live scan; 0 means none. Use the same values as for LISO. |
| `pointcloud_from` | string | `"liso_factor/cloud"` | Map data key of the keyframe clouds (`pcl::PointCloud<PointType>`). |
| `gps_from` | string | `"gps_factor"` | Map data prefix of the anchor. GpsFactor always uses `gps_factor`. |

### Submap

| Parameter | Type | Default | Description |
|---|---|---|---|
| `gps_candidate_radius` | double | `30.0` | Horizontal search radius (m) around the GPS position, and the farthest from it a result may be accepted. GICP itself usually converges only from about 10 m or less. |
| `max_candidates` | int | `40` | Maximum number of keyframes in the submap (the nearest ones). |
| `candidate_bin_size` | double | `2.0` | Keep one keyframe per cell of this size (m), so that repeated passes do not enlarge the submap. `<= 0` disables. |
| `submap_leaf_size` | double | `0.4` | Voxel downsample leaf size for the assembled prior map submap (meters). |
| `scan_ds_resolution` | double | `0.5` | Voxel downsample resolution for the live LiDAR scan (meters). |

### Yaw seeds

| Parameter | Type | Default | Description |
|---|---|---|---|
| `use_imu_heading` | bool | `true` | Seed the yaw from the IMU. Set false for an IMU without an absolute (true-north) heading. |
| `imu_heading_spread_deg` | double | `2.5` | Offset (deg) of the two extra seeds on either side of the heading. `<= 0` uses the heading alone. |
| `imu_heading_spread_error` | double | `0.15` | The extra seeds run if the heading's result is accepted with an error per inlier above this, or if nothing is accepted on the first attempt of a series or in a sweep. `<= 0` always runs them. |
| `yaw_seeds` | int | `8` | Number of evenly spaced yaws in a sweep. |

### GICP and acceptance

| Parameter | Type | Default | Description |
|---|---|---|---|
| `max_correspondence_distance` | double | `2.0` | GICP max correspondence distance (meters). |
| `max_icp_iterations` | int | `100` | GICP max iterations. |
| `num_threads` | int | `4` | Thread count for GICP and preprocessing. |
| `num_neighbors` | int | `10` | Number of neighbors for normal/covariance estimation. |
| `fitness_threshold` | double | `1.0` | Maximum GICP error per inlier. On EVE correct matches score about 0.2, wrong ones 3 or more. |
| `inlier_distance` | double | `0.5` | Radius (m) of the inlier count for (b). |
| `min_inlier_ratio` | double | `0.5` | Minimum inlier fraction for (b). |
| `max_gps_deviation` | double | `10.0` | Distance (m) from GPS for (c). |
| `ambiguity_ratio` | double | `1.5` | Score ratio for (d). `<= 1` disables. |

### Handover

| Parameter | Type | Default | Description |
|---|---|---|---|
| `handoff.max_age` | double | `0.5` | A result whose scan is older than this (s) is handed over only if the vehicle has not moved. `<= 0` hands over every result. |
| `handoff.max_shift` | double | `0.5` | "Not moved": every fix since the one used lies within this distance (m) of it. Without a recent fix the motion is unknown and the attempt is repeated. |

## Notes

- IMU orientation is transformed to body frame using the `base_link` to `imu_frame` TF (resolved once on first message).
- Only keyframes of the prior map are candidates. Those added while tracking may have been placed by a lost tracker.
- The result is stamped with the scan's time. For an older scan of a vehicle that has not moved, it is the time of the newest fix.
- An attempt runs on the SLAM thread and delays its tick. A GICP from a good seed takes about 20-40 ms on EVE, one from a wrong yaw 0.2-0.4 s.
- Scans are buffered and processed only while relocalizing. Fixes are always buffered: `canRelocalize()` is true if a usable one is at most `max_fix_scan_dt` old, and the node does not leave TRACKING otherwise.
- The plugin never changes the map's anchor. A correction from one fix would write that fix's error into the map.

## Mapping vs Localization

This plugin is loaded in both modes. In mapping mode (when no prior map is loaded), `tryRelocalize()` returns immediately because `hasPriorMap()` is false — the system skips relocalization and starts from the origin. In localization mode, it actively relocalizes against the loaded prior map.
