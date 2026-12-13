# GpsFactor

**Class:** `eidos::GpsFactor`
**Type:** Factor (matched in `latchFactor`, delivered by `produceFactor`)
**XML:** `factor_plugins.xml`

Adds GPS position factors to states that other plugins (e.g. LISO) created.

1. `latchFactor()` matches the fix nearest to the new state (within 0.2 s) and checks it.
2. The first usable fix makes the **anchor**, the transform from GPS coordinates to the map frame: its yaw is the IMU's true heading minus the state's map heading, and its offset puts the fix on the state's antenna position.
3. `onOptimizationComplete()` maps each matched fix into the map frame, applies the gates below, and builds a factor at the state's optimized pose.
4. `produceFactor()` delivers the factor on the next tick, as a correction on an existing state.

The anchor and the GPS positions are saved with the map. In localization the anchor is loaded from the prior map.

## Parameters

### Inputs

| Parameter | Type | Default | Description |
|---|---|---|---|
| `gps_topic` | string | `"gps/fix"` | Input NavSatFix topic. |
| `imu_topic` | string | `"imu/data"` | IMU input. The orientation must be an absolute ENU heading (yaw 0 = east, counter-clockwise, true north). Only the anchor and `utm_pose` use it. |
| `imu_frame` | string | `"imu_link"` | Frame the IMU orientation is given in. Empty uses the message's `frame_id`. For an INS that reports the vehicle's attitude (NovAtel on EVE) set the base_link frame, otherwise the IMU mounting rotation is applied twice. Without its TF, GPS cannot anchor (warning). |
| `gps_frame` | string | `""` | Frame of the point the receiver reports (usually the antenna). The `base_link -> gps_frame` translation is the lever arm. Empty uses the message's `frame_id`. If `gps_frame` is set, fixes are not used until its TF exists; if the frame comes from the message and has no TF, the lever arm is zero (warning). |
| `gps_qos`, `imu_qos` | string | `"sensor_data"` | `sensor_data` (best effort, for live use) or `reliable` (repeatable replays; the bag player must publish reliable). |
| `trust_flagged_orientation` | bool | `false` | Use the IMU orientation even if `orientation_covariance[0] < 0` ("not provided", REP-145). Such IMUs often publish identity. |
| `imu_max_age` | double | `0.5` | Maximum time (s) between the IMU heading and the anchoring state. `<= 0` uses the latest heading. |

### Factors

| Parameter | Type | Default | Description |
|---|---|---|---|
| `add_factors` | bool | `true` | Whether to add GPS factors to the graph. When false, GPS data is still tracked and persisted but no factors are created. |
| `max_cov` | double | `2.0` | Maximum accepted position covariance from the GPS sensor. Fixes with higher covariance are rejected. |
| `gps_cov` | double[3] | `[1.0, 1.0, 1.0]` | Variance floor [x, y, z] (m^2). The factor uses `max(sensor variance, gps_cov)`. Each entry must be > 0. |
| `min_radius` | double | `5.0` | Path driven between two GPS factors (m). While the innovation gate rejects, every fix is tested. |
| `use_elevation` | bool | `false` | Use GPS altitude. Then only a fix with an altitude can anchor; set it to false for a receiver that reports none. Ignored (warning) on a prior map anchored without elevation. |
| `robust_kernel` | string | `"none"` | M-estimator on the GPS noise: `none`, `huber` or `cauchy`. |
| `robust_k` | double | `1.345` | Kernel threshold (whitened units). |

### Anchor

| Parameter | Type | Default | Description |
|---|---|---|---|
| `anchor_frame` | string | `"utm"` | Local frame of new anchors, `utm` or `enu` (see [Anchor formats](#anchor-formats)). Any other value throws at configure. A loaded map keeps its own. |
| `anchor_refine_distance` | double | `0.0` | If > 0, the anchor from the first fix is provisional. Once the recorded states reach this far (m) from the first one, it is replaced by the rigid motion that best maps the GPS track onto the driven track. This removes heading errors of the IMU and the LiDAR extrinsics and the error of the first fix. No factors are added before that, so a drive shorter than this gets none. A loose link (a state placed at a guess) restarts the recording. A loaded anchor is never refined. |

### Innovation gate

| Parameter | Type | Default | Description |
|---|---|---|---|
| `innovation_gate` | double | `0.0` | Reject a fix whose horizontal distance from the predicted antenna position exceeds this chi-square value (2 DOF; `13.8` = 99.9 %). `<= 0` disables. |
| `innovation_drift_ratio` | double | `0.01` | Odometry drift (standard deviation per metre driven) that the gate allows since the last accepted fix. |
| `innovation_reacquire_distance` | double | `300.0` | Accept rejected fixes again once they span this much driving (m) and agree with each other. Keep it longer than the GPS faults to be ignored. `<= 0` disables. |

### Tracking-consistency check

| Parameter | Type | Default | Description |
|---|---|---|---|
| `consistency.pose_topic` | string | `""` | `nav_msgs/Odometry` with the tracked pose in the map frame, stamped at its sensor time (e.g. `liso/odometry`). Empty disables the check. |
| `consistency.max_deviation` | double | `7.0` | Distance (m) between the tracked antenna position and the fix above which a check disagrees. Keep it above the GPS bias to be expected between mapping and now. |
| `consistency.lost_distance` | double | `50.0` | Path (m) over which the checks must disagree before tracking is reported lost. |

## Innovation gate

The gate compares a fix with the state's predicted antenna position. The variance per axis is `max(sensor variance, gps_cov) + (innovation_drift_ratio * d)^2`, where `d` is the path driven since the last accepted fix, so the gate widens while there is no GPS. The first fix on a prior map is gated too.

- **Long jumps.** While fixes are rejected, `d` stays at its value at the first rejected fix. A GPS jump therefore cannot pass just because it lasts long.
- **Outages.** More than `max(50 m, innovation_reacquire_distance / 4)` of driving without a fix ends a streak of rejections: the old rejected fixes are dropped and `d` grows by the length of the gap.
- **Re-acquisition.** If the rejected fixes (at least 3) span `innovation_reacquire_distance` and match the odometry up to one rigid 2D motion, the graph is off, not GPS. They are then added, spaced by `min_radius`. At most 256 are kept, so with states closer than 1.2 m they cannot span 300 m.
- **Loose links.** When LISO restarts at a guessed pose, the gate is widened by the variance of that link (at most 36 m^2 in sum). A fix is used through the widened gate only if 5 in a row pass it and agree on one offset; it is then used at once, whatever `min_radius` says. A link does not widen the gate if GPS was already being rejected before it.
- **Heights.** With `use_elevation`, the height has its own gate. A fix that fails only that one keeps its x/y. A height offset that lasts over `innovation_reacquire_distance` is re-acquired.

After 5 rejections in a row an error is logged (throttled).

## Tracking-consistency check

For localization, where no GPS factor enters the graph. Each tracked pose is compared with the fix at its stamp, through the anchor. A check disagrees if the two are more than `consistency.max_deviation` apart and the distance also fails `innovation_gate` (13.8 if that is off). After `consistency.lost_distance` of disagreement (at least 5 checks) `trackingLost()` reports it, and the node relocalizes. 5 m of agreement ends the streak. Standing still and driving without GPS do not count.

If the relocalization returns to the same offset from GPS, the prior map has confirmed the tracked pose. The offset is then taken as a GPS bias and accepted until the checks agree with GPS itself again.

Limits:

- A wrong pose less than `max_deviation` off is not detected.
- If a relocalization lands at the same wrong pose again, that pose's offset is learned as a GPS bias.

## Anchor formats

A map stores its anchor in one of two formats and keeps it. Both map a position `p` in a local frame to the map with `p_map = Rz(-yaw) * p - b`.

| | `utm` (default) | `enu` |
|---|---|---|
| Local frame | UTM grid: easting, northing, altitude | Tangent plane at the anchoring fix: east, north, up |
| Stored as | `gps_factor/utm_to_map` = `[bx, by, bz, zone * 10 + is_north, yaw]` | `gps_factor/enu_to_map` = `[bx, by, bz, 2, yaw]` and `gps_factor/enu_origin` = (latitude, longitude, height) |
| Distances | Grid distances: on EVE's route 0.04 % shorter than true ones, and the map takes that scale | True metres |
| `utm -> map` TF | Exact everywhere | Exact at the anchoring fix only, about 0.4 m off per km from it |

Use `utm` if the map is combined with UTM-projected data such as the lanelet maps.

A map with an `enu` anchor also stores a matching `utm_to_map`, for the TF and for readers that know only that key. A map without `enu_to_map` is read as `utm`. `gps_factor/anchor_lever` holds the lever arm the anchor was made with; all fixes are applied with it. A map without it was anchored without a lever arm.

The anchoring fix sets the UTM zone and hemisphere of the map. Later fixes are projected into the same zone, so a route across a zone border or the equator stays continuous.

## Topics

| Topic | Type | Description |
|---|---|---|
| `<name>/utm_to_map_tf` | `TransformStamped` | `utm -> map`, transient-local, published whenever the anchor is set or loaded. `eidos_transform` puts it on `/tf_static`. An empty `child_frame_id` with a NaN transform means "no anchor": a session that starts without one withdraws an earlier transform this way. |
| `<name>/utm_pose` | `PoseStamped` | Each valid fix in UTM, with the latest IMU heading. Starts once there is one. |

Here `<name>` is the plugin's name in the configuration, usually `gps_factor`.

## Notes

- GPS never creates its own states in the graph; it only latches onto states created by other plugins (e.g. LISO).
- Without a prior map, activation and every tracking start forget the anchor: the map frame it belonged to no longer exists.
- Queued fixes are kept for 10 s. A warning reports states that are older than that, and one with the reasons appears if 20 states in a row got no usable fix.
- With the node's `tick_mode: on_data`, `readyForLatch()` waits for a fix at or after the state's time, unless none has arrived for 2 s.

## Mapping vs Localization

| Parameter | Mapping | Localization |
|---|---|---|
| `add_factors` | `true` | `false` |
| `min_radius` | `5.0` | `200.0` |
| `consistency.pose_topic` | - | `liso/odometry` |

In **mapping**, GPS adds unary position constraints to the graph at regular intervals (every `min_radius` meters of travel). These constraints prevent drift over long distances and anchor the map to a global coordinate frame.

In **localization**, GPS does not add factors. The plugin loads the prior map's anchor, publishes the `utm -> map` transform that the world model needs for lanelet maps, and runs the consistency check.
