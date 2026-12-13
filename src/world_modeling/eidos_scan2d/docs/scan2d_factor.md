# Scan2DFactor

**Class:** `eidos::Scan2DFactor`
**Type:** Factor (state-creating via `produceFactor`)
**Package:** `eidos_scan2d` (LGPL-3.0-or-later, see its [README](../README.md#licence))
**XML:** `factor_plugins.xml`

A 2D lidar SLAM front end that takes `sensor_msgs/LaserScan` directly. It needs no point-cloud conversion and no IMU.

It is a reimplementation of the mapping front end of [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) (the Karto algorithm), written for Eidos and with Eidos' GTSAM/ISAM2 graph as the back end. The parameters keep slam_toolbox's names and shipped YAML defaults. Three of them act differently: slam_toolbox squares `distance_variance_penalty`, `angle_variance_penalty` and `loop_match_maximum_variance_coarse` after reading them, this plugin uses them as given.

Use it for robots whose only range sensor is a planar 2D lidar, such as the F1TENTH car. `LisoFactor` is built for 3D lidar and slides along featureless corridors with a 2D scan.

## How It Works

Matching runs on a worker thread. The scan callback only queues messages, and the SLAM loop takes finished keyframes in `produceFactor()`. Slow matches, such as a wide loop-closure search, therefore never stall the graph.

1. **Gate.** A scan becomes a keyframe when either of these holds:
   - the odometry moved ≥ `minimum_travel_distance`;
   - the odometry turned ≥ `minimum_travel_heading`, and also moved ≥ 0.9 × the distance (the slam_toolbox node check is position-only).

   In both cases, at least `minimum_time_interval` must have passed since the last keyframe.
2. **Predict.** `pose = last_keyframe_pose ⊕ (odom_last⁻¹ ⊕ odom_now)`. The odometry comes from `odom_topic`, or from TF `odom_frame → base_link` if `odom_topic` is empty.
   - The odometry is used only here and as the centre of the search penalty, exactly as in slam_toolbox.
   - It is **not** a factor.
3. **Match (correlative).** The scan is matched against the running buffer of up to `scan_buffer_size` recent keyframes, spanning at most `scan_buffer_maximum_scan_distance`.
   - **Grid.** The buffer is rasterised into a `correlation_search_space_resolution` grid. Each hit is blurred with a Gaussian of `correlation_search_space_smear_deviation`, and overlapping blurs are max-combined. Surfaces facing away from the new viewpoint are culled.
   - **Coarse search.** Every pose in a `correlation_search_space_dimension` square, at 2 × the resolution, × `coarse_search_angle_offset` / `coarse_angle_resolution` headings is scored. Each score is multiplied by a penalty for moving away from the prediction (`distance_variance_penalty`, `angle_variance_penalty`). Exact ties are averaged.
   - **Fine pass.** The heading is then refined in steps of `fine_search_angle_offset`.
   - **Covariance.** The covariance comes from the spread of near-best responses: positional from the coarse surface, heading from the fine one.
4. **Link.** The keyframe gets `BetweenFactor<Pose3>` links to:
   - the previous keyframe;
   - the closest running-buffer keyframe within `link_scan_maximum_distance`;
   - earlier passes ("near chains": runs of ≥ `loop_match_minimum_chain_size` graph-connected keyframes within `link_scan_maximum_distance`) whose match response is > `link_match_minimum_response_fine`.

   Each link's noise is the matcher covariance, rotated into the link frame. z, roll and pitch get `planar_sigma`.
5. **Close loops.** The plugin looks for a chain of ≥ `loop_match_minimum_chain_size` consecutive earlier keyframes. The chain must lie within `loop_search_maximum_distance` of the new keyframe but have no graph path to it through nearby keyframes.
   - **Coarse match.** The keyframe is matched against the chain over a `loop_search_space_dimension` window at `loop_search_space_resolution`.
   - **Accept.** It is accepted if the coarse response > `loop_match_minimum_response_coarse` with variance < `loop_match_maximum_variance_coarse`, and the fine re-match response ≥ `loop_match_minimum_response_fine`.
   - **Result.** A loop-closure `BetweenFactor` is added to the closest chain keyframe. `isam2.loop_closure_iterations` has no effect here: `EidosNode` reads the `loop_closure` flag only from factors that do not create a state. Use `isam2.update_iterations`.
   - **Unlinked match.** If an accepted loop match cannot be linked (no chain keyframe within `link_scan_maximum_distance`), the keyframe's pose is reverted. A pose change with no constraint behind it would otherwise propagate into the next predictions. slam_toolbox's post-closure re-solve has the same effect.
6. **Feed back.** After every ISAM2 update, `onOptimizationComplete` passes the optimised poses back to the matcher.
   - **Use.** The running buffer, the predictions and the loop search then use the corrected map.
   - **Pending keyframes.** Keyframes not yet in the graph are moved rigidly with the newest optimised one.
   - **Wait.** Like slam_toolbox, which matches the next scan only after its post-closure solve, the worker waits up to `graph_sync_timeout` until the previous keyframe has come back optimised.

Each keyframe stores its scan in the base frame as `<name>/cloud` (`pcl_pcd_binary`). The scan is saved with the map, and `KeyframeMapVisualization` can draw it (`pointcloud_from: scan2d_factor/cloud`).

### Results

Measured on two F1TENTH recordings of the same building (not in this repository), using the car's EKF odometry for the prediction. The error is the mean distance from the run's wall cells to the walls of an existing map of the building, after a rigid alignment, with each distance capped at 1 m. It is not a trajectory error. On the 482 s recording only the main corridor loop is scored.

| Configuration | 235 s recording | 482 s recording |
|---|---|---|
| `eidos_slam_f1tenth_scan2d.yaml` as shipped (4 runs each) | 0.099, 0.099, 0.101, 0.104 m | 0.151, 0.155, 0.155, 0.359 m |
| plus `robust_kernel: huber`, `robust_k: 2.0` (2 runs each) | 0.094, 0.101 m | 0.149, 0.153 m |

Repeated runs of one configuration differ, so compare several runs when tuning. Denser keyframes (`minimum_travel_distance` and `minimum_time_interval` 0.3) were worse on both recordings (one run each: 0.220 and 0.467 m).

### Differences from slam_toolbox

- **Back end.** The pose graph is Eidos' ISAM2, updated every SLAM tick. slam_toolbox re-solves with Ceres only after a loop closure.
- **Extra factors.** Other Eidos factor plugins (IMU, GPS, ...) can add constraints to the same states.
- **Opposite-direction revisits (opt-in, not recommended in corridors).** `loop_by_sensor_position` measures loop distances between sensor positions. Karto uses scan barycentres; a scan's points lie mostly ahead of the robot, so revisits driven in the opposite direction are rarely tried or linked with barycentres. In plain corridors, opposite-direction matches can slide along the corridor and still score a high response.
- **Upside-down lasers.** These are handled by reversing the reading order, so back-face culling still works.
- **Not reimplemented.** The interactive tools, localization mode, multi-robot and map serialisation of slam_toolbox. The occupancy grid is not published. Maps are saved as Eidos `.map` files. Localizing in, or extending, a loaded map is not supported.

## Parameters

Parameters are under `<plugin name>.` (e.g. `scan2d_factor.scan_topic`). Defaults are slam_toolbox's shipped `mapper_params_online_sync.yaml` values.

| Parameter | Type | Default | Description |
|---|---|---|---|
| `scan_topic` | string | `/scan` | Input `sensor_msgs/LaserScan`. |
| `odom_topic` | string | `""` | `nav_msgs/Odometry` used for prediction (child frame must be `frames.base_link`). Empty = use TF. |
| `odom_frame` | string | `odom` | TF odometry frame when `odom_topic` is empty. |
| `laser_frame` | string | `""` | Laser frame for the base ← laser TF lookup. Empty = the scan's `header.frame_id`. |
| `max_laser_range` | double | 20.0 | Longest reading used (m); clamped to the scan's `range_max`. |
| `transform_timeout` | double | 0.2 | How long to wait for odometry covering a scan (s). |
| `minimum_time_interval` | double | 0.5 | Minimum time between keyframes (s). |
| `minimum_travel_distance` | double | 0.5 | Keyframe distance (m). |
| `minimum_travel_heading` | double | 0.5 | Keyframe heading change (rad). |
| `scan_buffer_size` | int | 10 | Keyframes in the running buffer. |
| `scan_buffer_maximum_scan_distance` | double | 10.0 | Maximum span of the running buffer (m). |
| `link_match_minimum_response_fine` | double | 0.1 | Minimum response to link to a near chain. |
| `link_scan_maximum_distance` | double | 1.5 | Maximum distance between linked keyframes (m). |
| `do_loop_closing` | bool | true | Enable loop closure. |
| `loop_search_maximum_distance` | double | 3.0 | Loop candidate search radius (m). |
| `loop_match_minimum_chain_size` | int | 10 | Minimum keyframes in a loop (or near) chain. |
| `loop_match_maximum_variance_coarse` | double | 3.0 | Maximum coarse loop-match variance (m²). |
| `loop_match_minimum_response_coarse` | double | 0.35 | Minimum coarse loop-match response. |
| `loop_match_minimum_response_fine` | double | 0.45 | Minimum fine loop-match response. |
| `use_scan_barycenter` | bool | true | Measure keyframe distances between scan barycentres. |
| `loop_by_sensor_position` | bool | false | Loop candidate search and loop link gate use sensor positions instead of barycentres. Catches revisits driven the other way, but in corridors those matches alias (see above). Not in slam_toolbox. |
| `correlation_search_space_dimension` | double | 0.5 | Sequential search window (m). |
| `correlation_search_space_resolution` | double | 0.01 | Sequential grid resolution (m). |
| `correlation_search_space_smear_deviation` | double | 0.1 | Sequential grid blur (m). |
| `loop_search_space_dimension` | double | 8.0 | Loop search window (m). |
| `loop_search_space_resolution` | double | 0.05 | Loop grid resolution (m). |
| `loop_search_space_smear_deviation` | double | 0.03 | Loop grid blur (m). |
| `distance_variance_penalty` | double | 0.5 | Penalty scale for moving away from the prediction. |
| `angle_variance_penalty` | double | 1.0 | Penalty scale for turning away from the prediction. |
| `minimum_distance_penalty` | double | 0.5 | Floor of the distance penalty. |
| `minimum_angle_penalty` | double | 0.9 | Floor of the angle penalty. |
| `coarse_search_angle_offset` | double | 0.349 | Half-width of the coarse heading search (rad). |
| `coarse_angle_resolution` | double | 0.0349 | Coarse heading step (rad). |
| `fine_search_angle_offset` | double | 0.00349 | Fine heading step (rad). |
| `use_response_expansion` | bool | true | Widen the heading search by 20° (up to 3×) when nothing matched. |
| `planar_sigma` | double | 0.001 | Sigma on z, roll and pitch of every link (m, rad). |
| `robust_kernel` | string | `none` | `none`, `huber` or `cauchy` on the links. |
| `robust_k` | double | 1.0 | Robust kernel parameter. |
| `max_queue` | int | 400 | Scans queued for the worker before the oldest are dropped. |
| `graph_sync_timeout` | double | 0.5 | Wait up to this long (s) for the previous keyframe's optimised pose before matching; 0 disables. |
| `debug_edges_file` | string | `""` | If set, every keyframe and link is written to this CSV (for offline analysis). |

## Topics

| Topic | Type | Description |
|---|---|---|
| `<scan_topic>` (sub) | `sensor_msgs/LaserScan` | Lidar input. |
| `<odom_topic>` (sub) | `nav_msgs/Odometry` | Odometry for prediction (if set). |
| `<name>/odometry` (pub) | `nav_msgs/Odometry` | Corrected pose in `frames.map`, one per scan (predicted between keyframes). Feed it to `eidos_transform` as a map source. |

## Example

```yaml
factor_plugins: [scan2d_factor]
scan2d_factor:
  plugin: eidos::Scan2DFactor
  scan_topic: /hal/scan
  odom_topic: /eidos/ekf_odom      # or "" with odom_frame: odom to use TF like slam_toolbox
keyframe_map_visualization:
  pointcloud_from: scan2d_factor/cloud
```
