# Scan2DFactor

**Class:** `eidos::Scan2DFactor`
**Type:** Factor (state-creating via `produceFactor`; `createsStates()` is true, so configure fails with a second state creator unless `allow_multiple_state_creators` is set)
**Package:** `eidos_scan2d`
**XML:** `factor_plugins.xml`

A 2D lidar SLAM front end that takes `sensor_msgs/LaserScan` directly. It needs odometry, but no point-cloud conversion and no IMU.

Use it for robots whose only range sensor is a planar 2D lidar, such as the F1TENTH car. `LisoFactor` is built for 3D lidar and slides along featureless corridors with a 2D scan.

## Origin

The front end does what the mapping algorithm of [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) does, with ISAM2 as the back end. The matcher and the scan graph are a clean-room implementation written from a behaviour spec (see the [README](../README.md#licence) and [cleanroom_quirks.md](cleanroom_quirks.md)). The parameters keep slam_toolbox's names and defaults, so a `mapper_params_*.yaml` can be carried over line by line.

## How it works

Matching runs on a worker thread. The scan callback only queues messages, and the SLAM loop takes finished keyframes in `produceFactor()`, so a slow match never stalls the graph.

1. **Gate.** A scan is a candidate when `minimum_time_interval` has passed and the odometry moved at least √0.8 × `minimum_travel_distance` since the last candidate. Turning alone never makes a candidate.
   - `keyframe_gate: slam_toolbox`: every candidate becomes a keyframe. The spacing is max(0.89 × `minimum_travel_distance`, speed × `minimum_time_interval`).
   - `keyframe_gate: two_stage`: a candidate also needs `minimum_travel_distance` (or `minimum_travel_heading`) since the last keyframe. Below `minimum_travel_distance` / `minimum_time_interval` (1 m/s with the defaults) every second candidate becomes a keyframe, 0.9-1 m apart.
2. **Predict.** The pose of the last keyframe plus the odometry motion since then. The odometry comes from `odom_topic`, or from TF `odom_frame -> base_link` if that is empty. It is only the prediction, not a factor: add an `OdometryFactor` if you want one.
3. **Match.** The scan is matched against the last `scan_buffer_size` keyframes.
   - The keyframes are drawn into a grid, each hit blurred with a Gaussian. Surfaces facing away from the new viewpoint are left out.
   - Every pose of a window around the prediction is scored, with a penalty for moving away from it. The heading of the best pose is then refined.
   - The covariance comes from the spread of the near-best scores.
   - If the best pose lies on the border of the window and matches poorly (`sequential_research_maximum_response`), the scan is matched once more around it. If nothing matches (`sequential_match_minimum_response`), the keyframe keeps the prediction. A match that stays on the border, or none, gets a position covariance at least as wide as the window, on both axes.
4. **Link.** The keyframe gets `BetweenFactor<Pose3>` links to the previous keyframe, to the closest recent one within `link_scan_maximum_distance`, and to nearby earlier passes ("near chains"). z, roll and pitch get `planar_sigma`.
5. **Close loops.** The plugin looks for a chain of at least `loop_match_minimum_chain_size` consecutive earlier keyframes within `loop_search_maximum_distance` that the graph does not already connect to the new one nearby. It matches the scan against the chain in a wide, coarse window and then in a fine one. The loop edge is added if the coarse response and variance and the fine response pass the `loop_match_*` gates and a chain keyframe is within `link_scan_maximum_distance`. ISAM2 then runs `isam2.loop_closure_iterations` extra iterations.
6. **Feed back.** After every ISAM2 update the optimised poses go back to the matcher. The worker waits up to `graph_sync_timeout` for the last keyframe's optimised pose before it matches the next scan. With the node's `tick_mode: on_data` a bag replay therefore gives the same keyframes at any playback rate.

Each keyframe stores its scan in the base frame as `<name>/cloud` (`pcl_pcd_binary`). It is saved with the map, and `KeyframeMapVisualization` can draw it.

### Keyframe spacing and chains

Chain sizes count keyframes. A chain of N keyframes fits only while their spacing is at most 2 × radius / (N - 1): 0.67 m for loop chains and 0.33 m for near chains with the defaults, so near chains never form (as in slam_toolbox). The speeds at which loop chains fit are logged at start-up, and a WARN appears while the vehicle drives outside them:

- `slam_toolbox` gate: up to 1.33 m/s with the defaults.
- `two_stage` gate: 1.00-1.33 m/s. Below that, lower `minimum_travel_distance` or use the `slam_toolbox` gate.

A smaller `loop_match_minimum_chain_size` weakens the protection against look-alike corridors. Check any change on corridor data.

### Loop-closure options

All are off by default, as in slam_toolbox. The F1TENTH YAML sets the first two.

- **`loop_match_anti_aliasing`.** The coarse search steps 10 cm and 2°, but the loop grid is blurred by only 3 cm, so the score depends on where the drift falls between two steps. This option removes that dependence: the match is scored on the grid max-filtered over 3 × 3 cells, the heading is refined, and the position covariance is taken from a second coarse search whose headings are centred on the refined heading (a coarse heading half a step off makes far points miss, and the spread of the scores is then wrong). The response then saturates near 1 and only the variance gate still rejects.
- **`loop_edge_coarse_covariance`.** The fine match sees only a small window, so along a corridor its variance is far too small. This option widens it to the variance of the coarse match. Corridor closures then constrain mostly the cross-track position and the heading.
- **`loop_by_sensor_position`.** Finds revisits driven in the opposite direction. Not recommended in corridors: such matches slide along the corridor with high responses.

Do not turn anti-aliasing on without the coarse covariance and with a 9 m² gate (`loop_match_maximum_variance_coarse: 3.0`): closures in featureless corridors then enter the graph with a small along-track sigma. The plugin warns at start-up when anti-aliasing is on and the coarse covariance is off.

### Bad or missing input

- **Odometry jump.** A step that the recent motion does not explain is replaced by the expected motion, with a WARN. A source that restarts elsewhere, close enough to be explained by acceleration during a gap, is taken as motion. With TF odometry only steps between scans at most 0.5 s apart are checked.
- **Odometry gap.** Scans between two odometry samples more than 0.25 s apart are skipped, so `odom_topic` must run at 4 Hz or more. A scan whose odometry has not arrived after `transform_timeout` is skipped too; the newest older sample is never used in its place.
- **Covered or broken lidar.** A scan with fewer than `sequential_match_minimum_points` usable readings is skipped.
- **Tracking lost.** When for `tracking_lost.timeout` seconds no scan arrived, no odometry arrived (`odom_topic` only) or no scan could be used, the plugin reports tracking lost: EidosNode withholds `slam/pose` and `slam/odometry` and sets `tracking_lost` on `slam/status`. It ends once the pose is current again.
- **Time going backwards.** A scan that is not newer than the newest used one is never matched. After a clock step back, mapping goes on when the stamps pass that scan. It stays off for the rest of the session if the odometry jumped as well during a replay (looped bag), or if the odometry comes from TF, where such a jump cannot be seen. Deactivate and activate the node to start a new session at once.

## Limits

- No relocalization, no localization mode and no extension of a loaded map. With a prior map loaded (`map.load_path` or `slam/load_map`) the activation fails with an "Invalid configuration" error. A session can be saved as an Eidos `.map` file and viewed.
- The occupancy grid, the interactive tools and the multi-robot mode of slam_toolbox are not implemented.
- Every activation starts a new session with a new graph.

## Differences from slam_toolbox

- **Back end.** Eidos' ISAM2, updated every SLAM tick. slam_toolbox solves with Ceres after a loop closure only.
- **Sequential match.** The second search at the window border, the wider covariance there and the fallback to the prediction are not in slam_toolbox, which takes every match as it is.
- **Loop closures.** Huber kernel on loop edges by default (slam_toolbox has none), and the options above. A match that cannot be linked leaves the pose unchanged.
- **Extra factors.** Other Eidos factor plugins can add constraints to the same states.
- **Reading order.** Scans from lasers that are mounted upside down or publish a negative `angle_increment` are put in counter-clockwise order, because the culling of back-facing surfaces needs that order.

## Results

Map error on two F1TENTH bags against the building's prior map, with `eidos_slam_f1tenth_scan2d.yaml`. slam_toolbox: best of 10 tuned runs. Scan2DFactor, multi_loop_closure: median / worst of 45 offline replays of the matcher and the graph that start at different scans; double_loop_test: three replays of the node from different start scans.

| Bag | Scan2DFactor | slam_toolbox |
|---|---|---|
| double_loop_test (235 s) | 0.099 - 0.103 m | 0.101 m |
| multi_loop_closure (482 s) | 0.140 / 0.216 m | 0.112 m |

On multi_loop_closure the result depends mostly on one loop closure at the last keyframes of the bag: runs that make it score about 0.12-0.15 m, runs that miss it 0.15-0.22 m.

Settings of that YAML that differ from the defaults, and why:

- `robust_kernel: huber`, `robust_k: 2.0` and `isam2.update_iterations: 5` lowered the error on both bags.
- `keyframe_gate: two_stage`: the denser keyframes of the `slam_toolbox` gate let the matches slide along corridors (0.19 m instead of 0.10 m median on double_loop_test).
- `loop_match_maximum_variance_coarse: 1.7320508` (3 m²): 9 m² accepts wrong corridors.
- `distance_variance_penalty: 0.70710678` (0.5 m²) and both corridor options above.

## Parameters

Parameters are under `<plugin name>.` (e.g. `scan2d_factor.scan_topic`). Defaults are those of slam_toolbox's `mapper_params_online_sync.yaml` where it has the parameter.

| Parameter | Type | Default | Description |
|---|---|---|---|
| `scan_topic` | string | `/scan` | Input `sensor_msgs/LaserScan`. |
| `odom_topic` | string | `""` | `nav_msgs/Odometry` used for prediction (child frame must be `frames.base_link`). Empty = use TF. |
| `odom_frame` | string | `odom` | TF odometry frame when `odom_topic` is empty. |
| `laser_frame` | string | `""` | Laser frame for the base ← laser TF lookup. Empty = the scan's `header.frame_id`. |
| `max_laser_range` | double | 20.0 | Longest reading used (m); clipped into the scan's [`range_min`, `range_max`]. |
| `transform_timeout` | double | 0.2 | How long to wait for odometry covering a scan (s, wall clock); then the scan is skipped. |
| `minimum_time_interval` | double | 0.5 | Minimum time between keyframes (s). |
| `minimum_travel_distance` | double | 0.5 | Keyframe distance (m); see step 1 for the actual spacing. |
| `minimum_travel_heading` | double | 0.5 | Keyframe heading change (rad). Only `two_stage` uses it, as an alternative to `minimum_travel_distance`. |
| `keyframe_gate` | string | `slam_toolbox` | `slam_toolbox` or `two_stage`, see step 1. |
| `scan_buffer_size` | int | 10 | Keyframes in the running buffer. |
| `scan_buffer_maximum_scan_distance` | double | 10.0 | Maximum span of the running buffer (m). |
| `sequential_match_minimum_response` | double | 0.3 | Below this response the keyframe keeps the odometry prediction, with a covariance as wide as the search window. 0 disables. Not in slam_toolbox. |
| `sequential_match_minimum_points` | int | 20 | Scans with fewer usable readings are skipped (at least 1 is always needed). Not in slam_toolbox. |
| `sequential_research_maximum_response` | double | 0.9 | A match on the border of the search window is searched again around it only below this response. 0 = never, > 1 = always. Not in slam_toolbox. |
| `link_match_minimum_response_fine` | double | 0.1 | Minimum response to link to a near chain. |
| `link_scan_maximum_distance` | double | 1.5 | Maximum distance between linked keyframes (m). |
| `do_loop_closing` | bool | true | Enable loop closure. |
| `loop_search_maximum_distance` | double | 3.0 | Loop candidate search radius (m). |
| `loop_match_minimum_chain_size` | int | 10 | Minimum keyframes in a loop (or near) chain. |
| `loop_match_maximum_variance_coarse` | double | 3.0 | Coarse loop-match variance limit, given as its square root (m): 3.0 accepts variances below 9 m². |
| `loop_match_minimum_response_coarse` | double | 0.35 | Minimum coarse loop-match response. |
| `loop_match_minimum_response_fine` | double | 0.45 | Minimum fine loop-match response. |
| `use_scan_barycenter` | bool | true | Measure keyframe distances between scan barycentres. |
| `loop_match_anti_aliasing` | bool | false | Make the coarse loop match independent of where the drift falls between two search steps (see [Loop-closure options](#loop-closure-options)). Not in slam_toolbox. |
| `loop_edge_coarse_covariance` | bool | false | Widen the loop edge with the ambiguity of the coarse match (see [Loop-closure options](#loop-closure-options)). Not in slam_toolbox. |
| `loop_by_sensor_position` | bool | false | Measure loop distances between sensor positions instead of barycentres (see [Loop-closure options](#loop-closure-options)). Not in slam_toolbox. |
| `correlation_search_space_dimension` | double | 0.5 | Sequential search window (m). |
| `correlation_search_space_resolution` | double | 0.01 | Sequential grid resolution (m). |
| `correlation_search_space_smear_deviation` | double | 0.1 | Sequential grid blur (m). |
| `loop_search_space_dimension` | double | 8.0 | Loop search window (m). |
| `loop_search_space_resolution` | double | 0.05 | Loop grid resolution (m). |
| `loop_search_space_smear_deviation` | double | 0.03 | Loop grid blur (m). |
| `distance_variance_penalty` | double | 0.5 | Penalty scale for moving away from the prediction, a sigma (m): squared internally, as slam_toolbox does. |
| `angle_variance_penalty` | double | 1.0 | Penalty scale for turning away from the prediction, a sigma (rad): squared internally, as slam_toolbox does. |
| `minimum_distance_penalty` | double | 0.5 | Floor of the distance penalty. |
| `minimum_angle_penalty` | double | 0.9 | Floor of the angle penalty. |
| `coarse_search_angle_offset` | double | 0.349 | Half-width of the coarse heading search (rad). |
| `coarse_angle_resolution` | double | 0.0349 | Coarse heading step (rad). |
| `fine_search_angle_offset` | double | 0.00349 | Fine heading step (rad). |
| `use_response_expansion` | bool | true | Widen the heading search by 20° (up to 3×) when nothing matched. |
| `planar_sigma` | double | 0.001 | Sigma on z, roll and pitch of every link (m, rad). |
| `robust_kernel` | string | `none` | `none`, `huber` or `cauchy` on the sequential, running-buffer and near-chain links. |
| `robust_k` | double | 1.0 | Robust kernel parameter. |
| `loop_robust_kernel` | string | `huber` | `none`, `huber` or `cauchy` on the loop-closure links. Not in slam_toolbox (`none` there). |
| `loop_robust_k` | double | 2.0 | Loop-closure robust kernel parameter. |
| `max_queue` | int | 400 | Scans queued for the worker before the oldest are dropped. |
| `graph_sync_timeout` | double | 0.5 | Wait up to this long (s) for the previous keyframe's optimised pose before matching; 0 disables. |
| `tracking_lost.timeout` | double | 2.0 | Report tracking lost after this long (s, node time) without scans, odometry or a used scan. `0` = never. |
| `debug_edges_file` | string | `""` | If set, every keyframe and link is written to this CSV (for offline analysis). |
| `debug_loops_file` | string | `""` | If set, every loop-closure match tried is written to this CSV, with its responses, covariances and outcome. For calibrating the loop gate. |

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
