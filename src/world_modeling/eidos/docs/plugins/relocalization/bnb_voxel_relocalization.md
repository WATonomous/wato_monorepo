# BnbVoxelRelocalization

**Class:** `eidos::BnbVoxelRelocalization`
**XML:** `relocalization_plugins.xml`

Global relocalization without GPS. From a prior `.map` file, one LiDAR scan and the IMU's gravity direction, it finds the map-frame pose with no position prior:

1. It builds a multi-resolution voxel pyramid (sparse hash) from the prior map's keyframe clouds.
2. A best-first branch-and-bound search covers `(x, y, z, yaw)`, with a small roll and pitch range.
3. `small_gicp` GICP refines the winner to a full 6-DOF pose.

Use it where `GpsIcpRelocalization` cannot run.

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `lidar_topic` | string | `"/lidar/points"` | Input LiDAR PointCloud2 topic. |
| `imu_topic` | string | `"/imu/data"` | Input IMU topic (for roll/pitch). |
| `lidar_frame` | string | `"lidar"` | TF frame of the LiDAR sensor. |
| `imu_frame` | string | `"imu_link"` | TF frame of the IMU sensor, for roll and pitch. |
| `imu_heading_frame` | string | `""` | TF frame of the INS heading (`use_imu_heading`); empty = `imu_frame`. Must equal the `gps_factor.imu_frame` the map was built with. |
| `pointcloud_from` | string | `"liso_factor/cloud"` | MapManager data key prefix for retrieving prior map keyframe point clouds. |
| `min_voxel_size` | double | `1.0` | Finest voxel pyramid resolution (meters). |
| `num_levels` | int | `4` | Number of pyramid levels; coarsest level is `min_voxel_size * 2^(num_levels-1)`. |
| `score_mode` | string | `"distance_field"` | `"distance_field"` or `"occupancy"` (the ternary hit/unknown/free score, kept to compare the two scorers on the same map and scan). An unknown value logs a WARN and uses `"distance_field"`. See [The distance-field score](#the-distance-field-score). |
| `df_sigma` | double | `1.0` | Distance-field falloff sigma (meters); level-0 cell value is `round(255 * exp(-d^2 / (2*sigma^2)))`. Set it to about the registration offset the field should absorb (measured ~1 m on `ring_road.map`). |
| `df_truncation_voxels` | int | `2` | Distance-field kernel radius, in level-0 voxels. Cells farther than `df_truncation_voxels * min_voxel_size` from the nearest map point are not stored (score 0). |
| `max_score_voxels` | int | `40000000` | Limit on the distance-field grid size. Above it, the pyramid falls back to occupancy scoring for the session and the plugin logs a WARN. |
| `min_height` | double | `0.6` | Lower bound of the **body-frame** height band. It applies to the prior map, the live scan (raw `base_link` z, before levelling), and, as `Config::free_min_height`, the free-space channel. It removes ground returns, which match almost anywhere and would make the score measure map coverage instead of alignment. `0` disables. |
| `max_height` | double | `6.0` | Upper bound of the same body-frame height band, also used as `Config::free_max_height`. `0` disables. |
| `max_voxels_per_level` | int | `8000000` | Above this voxel count, neighbourhoods are probed on the fly instead of dilating the level. |
| `max_query_range` | double | `40.0` | Discard query points beyond this horizontal range. Also caps the coarsest yaw-bin count, which sets how many seed nodes the search expands. `<= 0` disables. |
| `target_query_points` | int | `400` | Live scan downsample target for the branch-and-bound query. |
| `min_range` | double | `0.0` | Drop live-scan points closer than this to the LiDAR (m); `0` keeps all. Set it and `max_range` to LISO's values, so the scan is cut like the map's keyframe clouds. |
| `max_range` | double | `0.0` | Drop live-scan points farther than this from the LiDAR (m); `0` keeps all. |
| `rp_search_range` | double | `0.02` | Roll/pitch half-range searched around the IMU gravity estimate (radians). |
| `rp_search_steps` | int | `1` | Roll/pitch outer grid steps per axis. |
| `prefer_downsampled_source` | bool | `false` | Prefer the pre-downsampled `liso_factor/gicp_cloud` sibling key when rasterizing the prior map. Faster to build, and loses little at a 1 m finest voxel. |
| `use_imu_heading` | bool | `false` | Search only yaws near the IMU heading, turned into the map frame with the map's `gps_factor/utm_to_map` anchor and the UTM grid convergence. Only correct if that heading is absolute (GNSS/INS) and the anchor holds the offset. Not used without an anchor or if the last IMU sample is older than 0.5 s. After a failed attempt the next one uses the map-heading prior, then they alternate. |
| `imu_heading_tolerance_deg` | double | `10.0` | Half-width of the INS heading window (deg). |
| `use_heading_prior` | bool | `true` | Map-heading prior, used when the INS window does not apply: search each root only around the headings driven near it while mapping. Roots without a keyframe nearby are searched at every yaw. `false` = every yaw everywhere. |
| `heading_tolerance_deg` | double | `30.0` | Half-width of the map-heading window (deg). |
| `allow_reverse_heading` | bool | `true` | Also search the opposite of each driven heading (map-heading prior only). |
| `root_prefilter_points` | int | `128` | Size of the query subsample that scores roots before the full search. |
| `prefilter_fine` | bool | `true` | Rank roots by sampled level-0 poses inside each root cell (see [Known limitations](#known-limitations)). `false` ranks at the coarsest level, which saturates on dense maps. |
| `prefilter_xy_step` | double | `2.0` | Horizontal sampling step inside a root cell (m). |
| `prefilter_z_step` | double | `4.0` | Vertical sampling step (m), used only where no keyframe height is known near the root. |
| `prefilter_yaw_step_deg` | double | `10.0` | Yaw sampling step of the fine prefilter (deg). |
| `root_prefilter_keep` | int | `256` | Number of highest-scoring roots passed into full branch-and-bound. `<= 0` keeps every root; `max_search_nodes` still bounds the search. |
| `search_corridor` | double | `30.0` | Search radius (meters) around the prior map's driven trajectory. |
| `z_margin` | double | `5.0` | Vertical search margin about the trajectory height (meters). |
| `max_search_nodes` | int | `200000` | Total branch-and-bound node budget per search, split evenly across the tasks. The search stops at this budget with its best result so far, so that it ends within `relocalization_timeout`. Raise it for a more exhaustive, slower search. Must be `> 0`. |
| `prune_slack` | double | `0.8` | Relaxes branch-and-bound pruning so that runners-up at other places survive for the uniqueness gate. |
| `nms_radius` | double | `5.0` | Minimum separation (meters) between hypotheses that count as different places. |
| `min_match_score` | double | `0.45` | Minimum **normalized** branch-and-bound score (`raw / max_possible`, in both score modes) to accept a hypothesis. Under `score_mode: occupancy` this is the ternary score (`max_possible = hit_weight * n`); a pose where every point is unknown scores `1/hit_weight` (0.33 at the default), not 0. Under `score_mode: distance_field` it is the **mean per-point cell value scaled to [0,1]** (`max_possible = 255 * n`), not a hit fraction: the same default means something different. `Hypothesis::hit_fraction`, logged next to `normalized`, is the hit rate in both modes. |
| `min_score_ratio` | double | `1.20` | Uniqueness gate: the winner's excess over the chance floor must be this many times the runner-up's. The chance floor is the mean score of random poses near the mapped route; a runner-up at or below it does not count. The runner-up is the best hypothesis at another place or the best admissible heading at least 45 deg off at the same place. |
| `min_score_margin` | double | `0.06` | Uniqueness gate, second condition: the winner's normalized score must also lead by this much, because the ratio grows without bound as the floor approaches the runner-up. `0` disables. |
| `num_gicp_candidates` | int | `5` | Number of top branch-and-bound hypotheses handed to GICP refinement. Once GICP has run on a candidate, its place counts with the polished score, so a place GICP did not confirm no longer blocks the next one. |
| `gicp_seed_step` | double | `1.0` | GICP also starts this far (m) ahead of, behind and to either side of the hypothesis, because the search resolves poses only to about a cell. The run with the lowest error wins, but the hypothesis's own run gives way only to more than 10 % less error. `0` = the hypothesis only. |
| `min_inlier_ratio` | double | `0.30` | Minimum inlier ratio of the polished pose, over the points the search scores (height band and `max_query_range`), so that ground returns cannot carry it. |
| `acceptance_inlier_distance` | double | `1.0` | A scan point is an inlier for `min_inlier_ratio` if a submap point lies within this distance (m). |
| `max_polish_shift` | double | `2.0` | Reject a polished pose more than this far (m) from its hypothesis. |
| `max_polish_yaw_deg` | double | `5.0` | Same, for yaw (deg). |
| `scan_ds_resolution` | double | `0.5` | Voxel downsample resolution for the live LiDAR scan before GICP (meters). |
| `submap_radius` | double | `40.0` | Radius for assembling the prior map submap used in GICP refinement (meters). |
| `submap_leaf_size` | double | `0.4` | Voxel downsample leaf size for the GICP submap (meters). |
| `max_correspondence_distance` | double | `2.0` | GICP max correspondence distance (meters). |
| `max_icp_iterations` | int | `100` | GICP max iterations. |
| `num_threads` | int | `16` | Thread count for GICP and preprocessing. The branch-and-bound loop itself uses `max(num_threads, omp_get_max_threads())` threads over `search_chunks` tasks. |
| `num_neighbors` | int | `10` | Number of neighbors for normal/covariance estimation. |
| `search_chunks` | int | `64` | Parallel search tasks per roll/pitch offset. Fixed, so the result does not depend on the machine. `0` falls back to `search_task_multiplier` x the search thread count. |
| `search_task_multiplier` | int | `4` | Only used when `search_chunks: 0`: root chunks per roll/pitch offset as a multiple of the search thread count. |
| `use_trajectory_reanchor` | bool | `true` | Move the lock onto the newest scan, so that the returned pose describes the vehicle *now* and not when its scan was taken. See [Re-anchoring a lock onto the current scan](#re-anchoring-a-lock-onto-the-current-scan). |
| `reanchor_search_radius` | double | `250.0` | How far along the prior trajectory, either side of the lock, to look for the vehicle's current position (m). Must cover the distance travelled during the search. |
| `reanchor_max_nodes` | int | `40000` | Node budget for the restricted re-anchor search. Small because the corridor is a few hundred metres of route, not the whole map. |
| `reanchor_min_gap` | double | `0.5` | Skip the re-anchor when the searched scan is less than this many seconds old. |
| `reanchor_warn_distance` | double | `25.0` | WARN when the re-anchor moves the lock more than this (m). |
| `reanchor_max_speed_mps` | double | `30.0` | Fastest plausible vehicle speed (m/s). The re-anchor searches and accepts only within `min(reanchor_search_radius, reanchor_max_speed_mps × gap)` of the lock. `<= 0` uses the radius alone. |
| `abandon_timeout` | double | `5.0` | Stop the search and free the pyramid after this many seconds without a `tryRelocalize()` poll. A later poll re-arms it. `<= 0` disables. |
| `publish_debug_grid` | bool | `true` | Whether to publish a latched debug OccupancyGrid of the voxel pyramid. |
| `debug_grid_topic` | string | `"slam/visualization/reloc_voxel_grid"` | Topic for the published debug voxel grid. |
| `debug_probe_pose` | double[] | `[]` | Diagnostic: `[x, y, z, yaw_deg]` of a known pose, scored on every attempt (see [Diagnosing a failed lock](#diagnosing-a-failed-lock)). Empty = off. |
| `debug_band_sweep` | bool | `false` | Diagnostic: with `debug_probe_pose`, compare height bands. |
| `debug_res_sweep` | bool | `false` | Diagnostic: with `debug_probe_pose`, compare resolutions and score modes (slow). |
| `debug_self_test` | bool | `false` | Diagnostic: score a keyframe's own cloud at its own pose. |
| `debug_use_self_query` | bool | `false` | Diagnostic: search with a keyframe's cloud instead of the live scan. Never enable in operation. |
| `use_free_space` | bool | `false` | Switch for the free-space scoring channel (see [The ternary score](#the-ternary-score)). Only used under `score_mode: occupancy`. Under `score_mode: distance_field` the channel is never built or raycast, because a distance field already scores a point far from all structure at ~0. `false` gives the binary hit-count ranking bit for bit. Off by default: its only measurement was inconclusive (see [Root cause](#root-cause-occupancy-has-no-alignment-signal-on-this-map)). |
| `free_rays_per_keyframe` | int | `2000` | Stride each keyframe's cloud down to about this many free-space rays. `<= 0` uses every point. |
| `free_max_range` | double | `40.0` | Clamp free-space ray length (meters); bounds raycast cost. |
| `free_end_margin` | double | `1.0` | Stop each ray this many metres short of its endpoint, so the surface itself is never marked free. |
| `free_clear_near_occupied` | bool | `true` | When the pyramid is finished, delete every level-0 free voxel that is occupied or 26-adjacent to an occupied voxel, so that registration jitter and vegetation near real structure are not penalised. |
| `max_free_voxels` | int | `20000000` | Limit on the free-voxel set. Above it, free space is dropped for the session (all free sets cleared). The bound stays sound, because free space only tightens it. |
| `free_ray_origin_height` | double | `2.0` | Free-space ray origin height (meters) above `base_link`, used only until the `base_link<-lidar` TF has resolved. Then the rays start at the TF's translation, because the LiDAR sits well above `base_link` (`base_footprint`, at ground level). |
| `hit_weight` | int | `3` | Per-point weight `W` for an occupied hit in the ternary score. Raw score is in `[0, W*n]`; `unknown` contributes `1`, `known-free` contributes `0`. |

## Notes

- The search runs on a background worker thread. `tryRelocalize()` returns `std::nullopt` until a result is ready and never blocks the SLAM loop.
- **The scan is latched once per attempt.** The live scan and query buffers keep advancing at sensor rate during a search of several seconds. So the worker copies them when the search starts, and both the search and `gicpPolish()` use that one scan. The re-anchor below measures the lock's age from this scan's stamp.
- The pyramid is built on the first attempt from the clouds that `loadMap` put in memory, so it needs no change to the `.map` format. The build takes seconds.
- **The plugin frees the pyramid's memory** after a lock, when tracking begins in any other way (`onRelocalizationEnd()`), after `abandon_timeout`, on `deactivate()`, and in the destructor. It calls `VoxelPyramid::releaseMemory()`, not `clear()`, because freed heap normally stays in glibc's arena; `releaseMemory()` also calls `malloc_trim()`. Each release logs the process RSS before and after (`pyramid released (<context>): RSS X MB -> Y MB`), so a field log shows whether the memory came back. Deactivation also resets the build flags, so a later `activate()` builds a new pyramid.
- **Relocalization can begin again within an activation** (`tracking_lost_relocalize_after`). The plugin then drops the earlier lock and scans and rebuilds the pyramid. The search stays global: the last trusted pose does not narrow it.
- **The pyramid is built from one snapshot of the map.** If the map changes afterwards, the pyramid is rebuilt and a lock found across the change is discarded.
- The prior map must be gravity-aligned. Maps built by Eidos are, because LISO aligns with gravity during the IMU warm-up. Imported maps may not be.
- The search covers only a corridor around the prior map's driven trajectory (`search_corridor`), because the vehicle can only be near where the map was recorded.
- Level 0 of the pyramid is exact. For occupancy, coarser levels are dilated by their 26-neighbourhood, which makes them a valid branch-and-bound upper bound. For the distance field they are max-dilated with the kernel, which gives the same kind of bound (see [The distance-field score](#the-distance-field-score)).
- With `use_free_space` under `score_mode: occupancy`, free-space rays are cast in the same serial pass that inserts the occupancy. They start at the resolved `base_link<-lidar` TF translation, or at `free_ray_origin_height` above `base_link` until that TF has resolved. Under `score_mode: distance_field` the build skips the raycast. [Why free space is only active at pyramid levels 0-1](#why-free-space-is-only-active-at-pyramid-levels-0-1) explains the levels.
- Acceptance requires all of: the uniqueness gate (`min_score_ratio`, `min_score_margin`); `min_match_score`; GICP convergence; and for the polished pose `min_inlier_ratio`, `max_polish_shift`, `max_polish_yaw_deg`, its own score against `min_match_score`, and the uniqueness gate again.
- **Hypotheses are ranked on refined scores.** Leaves and prefilter samples lie on a grid, so the best places are first refined by a local level-0 search, then ranked.
- **A search cut off by its node budget** returns the best leaves found so far and logs a WARN. If it found a single hypothesis, that one is rejected, because no runner-up was reached.
- The plugin is for the initial lock only. Once the node reaches TRACKING it is not polled again unless tracking is lost and the node relocalizes. In TRACKING, LISO tracks by scan-to-submap matching.
- To check that the pyramid lines up with the map, set `publish_debug_grid` and view `debug_grid_topic` in RViz over `slam/visualization/map`.

## Re-anchoring a lock onto the current scan

A branch-and-bound result describes where the vehicle was **when the scan it searched was taken**.
`InitSequencer` applies it as the vehicle's *current* pose: `LisoFactor::onTrackingBegin()` rebuilds
its submap around it and sets `last_matched_pose_` to it. After a search of tens of seconds these
are different places. At 5 m/s, a 90 s search hands the tracker a pose hundreds of metres behind
the vehicle, and scan-to-submap matching against a submap built there does not converge.

**Odometry cannot supply this motion.** Both odometry producers wait for `TRACKING`:

- `LisoFactor::lidarCallback()` returns early when it has no submap. In localization
  (`submap_source: prior_map`) it gets one only from `onTrackingBegin()`, which cannot run before
  relocalization has returned.
- `ImuFactor::imuCallback()` returns early unless the state is already `TRACKING`.

So nothing publishes an odom-frame pose during `RELOCALIZING`, and a carry-forward based on
odometry finds no samples. What the plugin has is the prior map's driven trajectory and a new scan.

`reanchorToCurrent()` first aligns the **current** scan with GICP at the locked pose. That pose is
taken if it passes the post-GICP checks, moved at most `reach` (at least 0.25 m), and scores about as
well as the searched scan did at the lock. `reach` is the smaller of `reanchor_search_radius` and
`reanchor_max_speed_mps` times the time between the two scans. This covers a vehicle that stood still.
On a repetitive road a scan taken further on can also align near the lock, but it scores lower.

Otherwise it runs the branch-and-bound again, on the current scan, over the roots within `reach` of
the lock. The vehicle drove along the mapped route during the search, so this is a few hundred
metres of route instead of the whole map. The winner must pass **the same checks as the original
lock**, so a re-anchor is never accepted on weaker evidence than the pose it replaces.

It runs before `releasePyramidMemory()`, because it searches the same pyramid. On success it logs
the correction:

```
re-anchored onto a scan 57.3 s fresher: vehicle moved 184.2 m along the trajectory since the
searched scan; lock (-282.8,-790.1,-8.8) -> (-421.3,-668.9,-11.2), inliers=7734 (83%)
```

**Catching up.** The re-anchor itself takes seconds. The plugin buffers the scans that arrive
meanwhile and then follows them with scan-to-map GICP, in hops of about 0.5 s from a
constant-velocity guess, until the pose is at most 0.15 s behind the newest scan. Each step must
pass the post-GICP checks, with bounds that grow with the hop. Three failed scans in a row discard
the lock.

The result carries the stamp of the scan it describes. If that scan is more than 1 s old, the plugin
waits up to 2 s for a newer one and discards the lock if none arrives.

If the re-anchor fails, the plugin discards the lock with a WARN and a later tick starts a new
search. A vehicle that travels further than `reanchor_search_radius` during the search leaves the
corridor, and the re-anchor starts to fail. The `reanchor_warn_distance` WARN comes before that.

## Search latency

`relocalization_timeout` is 180 s in the example config, because the search does not complete within
30 s on a 1.4 km × 1.3 km map. Each attempt logs where its time went:

```
[bnb_voxel_relocalization] attempt timing: build 12.3 s + search 9.8 s + gicp 1.1 s = 23.2 s total (locked)
```

Four design points keep the search fast:

- **Per-scan preprocessing is minimal.** `lidarCallback` only voxel-downsamples each scan, on at most
  2 threads, and does nothing once relocalization is over. `gicpPolish()` computes covariances once,
  for the one scan that reaches it. At most one scan per search is used, so building a KD-tree and
  covariances for every scan at 10 Hz would take cores from the search.
- **Search tasks are scheduled dynamically.** The roots are cut into `search_chunks` tasks per
  roll/pitch offset. The cost of a chunk varies by a factor of ten with the structure under its roots,
  and with `rp_search_steps: 1` the chunks are the whole search. Cutting by `num_threads` gave 16
  tasks and left half of a 32-core machine idle.
- **Distance-field lookups are prefetched.** Level 0 is an open-addressed table of about 144 MB, so
  scoring a pose costs one cache miss per query point. `scorePoseAtLevel()` issues the miss for the
  next point while it scores the current one. The results are bit-identical: prefetching does not
  change values, and the early-exit test runs in the same order.
- **The root prefilter uses every core.** `scoreRootsFine()` and `prefilterRoots()` use
  `searchThreads()`, `max(num_threads, omp_get_max_threads())`, like the search.

Measured on `ring_road.map` (992 keyframes, 1.4 km × 1.3 km) against the
`may_30_ring_road_test_2` bag, 20 attempts on a 32-core machine, with 128 search tasks and before
the dynamic scheduling:

| Phase | Time |
|---|---|
| Pyramid build (once, first attempt only) | 4.2 s |
| Root prefilter (11613 → 256 roots) | ~2.5 s |
| Branch-and-bound proper (128 tasks) | ~1.2 s |
| GICP polish | 0.0 s (never reached, see below) |
| **First attempt, total** | **8.0 s** |
| **Each subsequent attempt** | **~3.6–4.0 s** |

Before the per-scan preprocessing was cut down and the task count was raised from 16, an attempt
took 23 s or more.

The pyramid build is the remaining fixed cost: a serial rasterization over every prior keyframe. A
parallel build needs per-thread grids merged at the end, because `VoxelPyramid::insert` is not
thread-safe. It is not implemented.

**A second run on a loaded machine** took build 33.4 s, prefilter 19.2 s, branch-and-bound 36.5 s,
90.1 s in total, for *the same work*: `nodes_expanded=199936` and `point_tests=1.28e9`, within 0.3%
of the run above. The same work at 8x (build, prefilter) to 30x (search) the wall-clock time means
less throughput: other processes used the cores, or there were fewer. Take the table above for a
quiet 32-core machine, and the phase *ratios*, not the absolute seconds, for other machines. If you
see the 90 s profile, check what else is running before you tune anything here.

**Another run on this map locked:**

```
RELOCALIZED (BnB): pos=(-282.8,-790.1,-8.8) rpy=(-0.4,2.7,165.7) inliers=7983 (85%)
bnb_score=0.773 (hit_fraction=1.000)
```

It is the first recorded lock on this map, and it passed the uniqueness gate that rejected all 20
attempts of the quiet run. `hit_fraction=1.000` shows that the score is still saturated, as
[Results on ring_road.map](#results-on-ring_roadmap) describes: every query point lands on structure
at almost every pose. The lock came from the longer search reaching a hypothesis whose *excess over
the chance floor* separated it from the runner-up, not from a scorer that tells poses apart. Expect
locks on this map to be fragile until the scoring problem is solved.

## Known limitations

- **Geometrically degenerate environments do not lock.** Examples are long tunnels and highway straights (the travel along the axis is unobservable), open fields and large empty lots (no structure to score), and symmetric parking structures and warehouse aisles (many equally good hypotheses). No single-scan method resolves these. The plugin then returns `std::nullopt` and lets `relocalization_timeout` expire instead of locking onto an arbitrary hypothesis; the `min_score_ratio` uniqueness gate enforces that. This is a deliberate trade: a missed lock is visible in `slam/status` (`relocalization_timed_out` or `INIT_TIMEOUT_IDENTITY`), while a wrong lock looks like a correct one until tracking is lost.
- **Requires reliable IMU gravity.** A roll or pitch error beyond `rp_search_range` prevents a lock.
- **Requires point clouds in the map.** A `.map` with poses but no `pointcloud_from` blobs cannot be rasterized.
- **Scale ceiling.** The 3D-BBS paper validated the method on up to about 430 x 400 m. This plugin targets about 1 km squared of driven area. Larger maps would need a place-recognition descriptor to prefilter candidates.
- **Long-term map change.** Construction, seasonal foliage and rearranged sites lower the scores. `min_match_score` is the parameter to adjust, and a new map is the fix.
- **Dynamic occlusion.** Large vehicles close to the sensor occlude the scan, lower the score and lengthen the search. Later scans cover the short-lived case.
- **Vegetated routes do not lock reliably in either score mode.** On `ring_road.map` a randomly rotated scan already hits 76% of its query points at +/-1 voxel, because the 0.6-6.0 m height band is almost space-filling along that tree-lined route, so occupancy carries almost no alignment signal there. `score_mode: distance_field` did not help on this map (true-yaw rank 7-14 of 36, against 5 of 36 for occupancy). Before you rely on the plugin on a new map, run `debug_probe_pose` there and check the true yaw's rank among 36 sampled yaws in the active score mode's chance baseline. A rank far from 1/36 means that the mode does not tell poses apart on that map.
- **The root prefilter is a heuristic.** To keep the search inside its time budget on large maps, every root cell is first scored at sampled level-0 poses: on an xy grid, at the keyframe heights near the root, and at yaws inside its heading window. Only the best `root_prefilter_keep` roots go to the full branch-and-bound, and the best sampled poses also become hypotheses. This can discard the true pose. A wrong candidate that survives must still pass the GICP checks and the uniqueness gate. `root_prefilter_keep: 0` keeps every root; raise `max_search_nodes` with it.
- **Search cost grows with map size.** On a 1.4 km x 1.3 km map (992 keyframes) the pyramid build takes tens of seconds, and the search does not complete within a 30 s budget. That is why the example config sets `relocalization_timeout` to 180 s. After a timeout the node keeps trying or, with `relocalization_timeout_action: identity`, starts at the map origin, which is almost certainly wrong. Check `init_source == INIT_RELOCALIZED` in `slam/status` to confirm a real lock. The parameters with the largest effect, in order, are `root_prefilter_keep`, `search_corridor`, `target_query_points` and `min_voxel_size`.
- **Free space is approximate near occlusion boundaries.** It comes from a subsampled raycast per keyframe (`free_rays_per_keyframe`), not a dense scan, so thin gaps behind occluding structure can be missed or rounded off. `free_clear_near_occupied` removes free voxels right next to real structure, which is the worst case, but not all errors.

## Results on ring_road.map

**Distance-field scoring does not fix the lock on this map.** Measured with `debug_probe_pose` at
the verified ground-truth pose, 10 samples:

| Statistic | `occupancy` | `distance_field` |
|---|---|---|
| True yaw's rank among 36 sampled yaws | 5 / 36 | 7-14 / 36 |
| `true / mean` normalized score | 1.166 | 1.052 - 1.117 |
| Mean normalized score over 36 yaws | 0.328 (hit fraction) | 0.583 |

The distance field is slightly worse on both statistics. It saturates like binary occupancy: a
randomly rotated scan already reaches 58% of the maximum score, because in this scene almost every
query point lands within 1-2 m of some structure at any pose. Grading the match by distance instead
of thresholding it does not create a peak at the true pose.

Two different scoring functions fail the same way on this map. This points at the scene, not the
scorer: within the searched height band the route does not have enough distinctive 3D structure for
single-scan global localization at these resolutions. `debug_self_test` runs the control experiment
that tells the two apart: it scores a prior-map keyframe's own cloud at its own pose. That query comes
from the map itself, so it has no calibration error, sensor difference or dynamic object. If its
true-yaw rank is 1/36, the scorer is sound and the problem is in the live-query path. If it is still
mid-pack, the map lacks the structure and no scoring function will recover it. No result of this
test is recorded here.

**Memory.** The pyramid is 241 MB on this map (level 0 distance field: 5.34 M cells, 144 MB).
`releaseMemory()` on lock, `deactivate()` and destruction brought the RSS from 2040 MB down to
1646 MB in a live run, confirmed by reading `/proc/<pid>/status`, not only the plugin's own log.

**Occupancy scoring did not lock on this map.** The pipeline runs end to end: the pyramid builds
from a real prior map, the corridor prune and prefilter work, the search completes within budget,
and GICP and the uniqueness gates evaluate candidates. But on the 1.4 km x 1.3 km ring-road map
(992 keyframes) the correct pose scored slightly *below* a wrong one under the binary hit-count
score. The uniqueness gate therefore refused to commit, and relocalization timed out. Measured with
a reference pose from `GpsIcpRelocalization`:

| Configuration | Score at true pose | Best wrong pose |
|---|---|---|
| downsampled map source, 40 m query | 0.385 | 0.470 |
| full-resolution map source, 25 m query | 0.453 | 0.475 |
| full-resolution + ground band | 0.393 | 0.430 |

Three causes were suspected first, in order of expected impact:

1. The search stops before it reaches the true optimum, because the bound is weak on this map.
2. The hit score tells little apart: a query point with no map nearby scores the same as one that lands in a real gap. The [ternary score](#the-ternary-score) addresses this.
3. Long-range returns match poorly against a map rasterized from voxel-downsampled keyframe clouds. `max_query_range` addresses this.

The analysis below found the cause before all three: the occupancy signal itself does not tell
poses apart on this map, at any leaf tolerance.

### Root cause: occupancy has no alignment signal on this map

Measured on `ring_road.map` against the `may_30_ring_road_test_2` bag, at a ground-truth pose from
`GpsIcpRelocalization` (`(42.90, -511.55, -6.26)`, yaw `-150.64°`). The vehicle stays within 0.8 m
of that pose for the first 30 s of the bag, so the probe scan and the probe pose correspond.

**The map contains the structure.** A leaf-test tolerance sweep at the true pose, consistent across
7 scans:

| Leaf test | Overall | 0-10 m | 10-20 m | 20-30 m | 30-40 m |
|---|---|---|---|---|---|
| exact containment | 34-41% | 41-55% | 33-40% | 40-55% | 22-32% |
| +/-1 voxel | 80-83% | 92-100% | 75-78% | 92-95% | 71-79% |
| +/-2 voxels | 94-96% | 98-100% | 91-95% | 98-100% | 91-95% |

The query sits about one voxel off the map's structure, not off the map. This is an offset between
rasterization and registration, not missing map coverage.

**A looser leaf test does not separate the poses.** Scoring 36 yaws at 10° steps at the true
translation:

| Test | mean over 36 yaws | true yaw | true/mean | true yaw's rank |
|---|---|---|---|---|
| exact | 0.328 | 0.383 | 1.166 | 11 of 36 |
| +/-1 voxel | 0.763 | 0.820 | 1.075 | 5 of 36 |

The looser test improves the true yaw's rank but *worsens* the true/mean ratio, and a yaw 70° from
the truth still wins (91% against 82% at +/-1 voxel). The tolerance raises every pose by about the
same amount instead of producing a peak at the true pose.

**The map is almost space-filling in the query band.** A *randomly rotated* scan already hits 76%
of its query points at +/-1 voxel. In the 0.6-6.0 m height band along this tree-lined route, the map
occupancy at 1 m resolution is almost space-filling. So whether a point lands on occupied space
carries almost no information, at any leaf tolerance and at any resolution that the ~1 m
query-to-map offset permits. The true pose is barely above the noise floor of a random one (76%
random against 82% true at +/-1 voxel).

The finer sweeps confirm it. The fine yaw sweep (+/-10° at 1° steps) is flat at 35-41%. The x and y
sweeps (+/-3 m at 0.5 m steps) are flat at 33-43%. There is no local maximum at the true pose. This
also explains the score table above: 0.453 against 0.475 measured local map density, not alignment,
and the wrong pose lies somewhere denser.

**What this means for the free-space channel.** The free-space channel refines the occupancy hits,
which carry no alignment signal on this map, so it could not help here. Its measurement on this map
is therefore inconclusive, not negative. The channel is tested (`use_free_space: false` reproduces
the binary ranking bit for bit, see [The ternary score](#the-ternary-score)), but it stays off by
default until a score that tells poses apart is available to evaluate it.

**What this means for the plugin.** Binary occupancy matching suits structured environments: 3D-BBS,
the method this plugin follows, validated it on buildings and urban scenes. It does not suit a
vegetated open route, and `ring_road.map` is one.

The distance-field score below replaces the binary occupancy score with a truncated
`exp(-d^2/sigma^2)`-style grid, the kind of score with which GICP succeeds on the same data. A
distance field still admits a sound branch-and-bound bound by max-pooling over children at coarse
levels, as Cartographer bounds its probability grid. So the search, the corridor pruning and the
uniqueness gate stay as they are, and only the scoring function changes.

### The distance-field score

`score_mode: distance_field` is the default. Per query point, the level-0 cell value is
`round(255 * exp(-d^2 / (2*sigma^2)))`, where `d` is the distance from the cell centre to the
nearest map point. The field is truncated: cells farther than `df_truncation_voxels * min_voxel_size`
are not stored and score 0. A pose's raw score is the sum of its query points' cell values, in
`[0, 255*n]`. `normalized = raw / (255*n)` is the mean per-point cell value scaled to `[0,1]`. That
is why the same defaults of `min_match_score` and `min_score_ratio` mean something different in this
mode. Unlike the ternary occupancy score, this value is *graded*. It keeps the difference between
landing on structure (`d ~ 0`) and landing near it (`d ~ 0.5-1.5 m`), which binary containment
loses. A vegetated scene needs that difference, because almost every point there is near structure
(see [Root cause](#root-cause-occupancy-has-no-alignment-signal-on-this-map)).

At this truncation `d` need not be computed exactly per cell. The field is built by
**max-dilation** with a precomputed kernel. For each occupied level-0 voxel, every offset within
`df_truncation_voxels` (Chebyshev distance) is max-inserted with `kernel[m] = round(255 *
exp(-(m*r0)^2 / (2*sigma^2)))`, where `m` is the Euclidean offset distance. Cartographer builds its
blurred probability grid the same way. Coarser pyramid levels are built like the occupancy levels:
each coarse cell is the max over its 8 children, then max-dilated over its 26-neighbourhood.

**Why the branch-and-bound bound stays sound.** A child node's representative pose moves a query
point by at most one cell at that level. This is the cell-centre and bin-centre invariant that also
makes the occupancy dilation sound (see `bnbCellCentre()`). So the point stays inside the 3x3x3
block over which a coarse cell's stored value is the max. The stored value is therefore an upper
bound on every descendant's exact level-0 value, and the sum over query points is an upper bound on
the descendant's total score. The argument is the one for occupancy dilation with `max` in place of
set union, and it is simpler, because there is no eroded free-space channel.

**`score_mode: occupancy` is kept on purpose.** It reproduces the ternary score bit for bit (see
[The ternary score](#the-ternary-score)), so the two scorers can be compared on the same map and the
same scan. Under `distance_field` the free-space channel (`use_free_space`) is never built or raycast,
because a distance field already scores a point far from all structure at ~0, which the free-space
channel approximates with a hard boundary.

**Memory.** The distance-field grid is larger than the occupancy set. `max_score_voxels` limits it,
with a fall-back to occupancy above the limit. Every place where the pyramid is no longer needed
calls `VoxelPyramid::releaseMemory()`, not `clear()`, and logs the process RSS before and after (see
[Notes](#notes)).

### The ternary score

Under `score_mode: occupancy`, each query point contributes, with the integer `hit_weight` `W`
(default `3`):

| Point lands in | contributes |
|---|---|
| occupied (level 0) / bound-occupied (level > 0) | `W` |
| known-free | `0` |
| unknown (neither) | `1` |

The raw score is the sum over the query points, in `[0, W*n]`, and `normalized = raw / (W*n)` is what
`min_match_score` and `min_score_ratio` gate on. A pose with no map coverage nearby (all points
unknown) scores `1/W` (0.33 at the default), not 0. A pose that lands in known-free space scores
lower. A point in known-free space is evidence against the pose, so the uniqueness gate can tell "no
data here" from "nothing is here". `Hypothesis::hit_fraction` (`hits / n`) is the binary hit rate, and
every log line with `normalized` also has `hit_fraction`.

`use_free_space: false` disables the channel and gives the binary ranking bit for bit. With no free
space, the score is `W*h + (n-h) = (W-1)*h + n`, which strictly increases with the hit count `h` for
any `W > 1`.

### Why free space is only active at pyramid levels 0-1

The height band (`min_height`/`max_height`) makes the known-free volume only a few metres thick. A
coarse cell is free only if ALL 8 of its children are fully free, which keeps the branch-and-bound
bound sound (see the soundness argument in `bnb_search.hpp`). A fully free 4 m cell needs 64 stacked
free 1 m voxels, which a thin height band almost never produces. So free space exists only at level 0
(the exact leaf) and level 1. This is expected. Do not weaken the fully-free test, because that would
break the bound. The coarse levels' bound stays as loose as without free space, and the free space
acts where it is needed: in the leaf score and in the acceptance and uniqueness gates.

### Diagnosing a failed lock

`debug_probe_pose: [x, y, z, yaw_deg]` scores a known pose with the scorer the search uses. Its
output follows the `score_mode` that actually ran (`active_score_mode_`, logged as
`PROBE active score_mode=...`), so the numbers compare directly with the measurements above. The
exception is the exact / +/-1 / +/-2 voxel tolerance sweep and its rank checks, which always use
occupancy, because they are the reference measurement.

At the probe pose it logs:

- the full breakdown: `hits`, `unknown`, `free`, `raw`, `max_possible`, `normalized`, `hit_fraction` and `mean_cell_score`,
- a table of the hit fraction by query range (0-10, 10-20, 20-30 and 30-40 m), with the height band on and off,
- yaw, x, y and z sweeps with `normalized%/hit_fraction%` at each step,
- a **36-yaw chance baseline in the active score mode** with `mean_norm`, `max_norm`, `true_norm`, `true/mean` and the true yaw's **rank** among the 36 yaws (`true_yaw_rank=N/36`).

The rank decides whether a score mode fixes the lock. Under occupancy it was 5/36 (no peak at the
true pose). A working fix moves it to 1/36.

The range table separates the two failure modes, which look the same from the outcome but need
opposite fixes:

- Near-range points hit at ~90% and far-range points at ~20%: the map density falls off with range.
- The hit rate is flat across all ranges: a systematic misalignment of frame, TF or timing.

If the probe scores well above the search's best, the search or the prefilter is at fault. If it
scores about the same, the scoring or the frames are. The table without the height band shows whether
`min_height`/`max_height` discards the matching structure. It shows this for the query only, because
the map is rasterized with the band applied.

Until a lock under `score_mode: distance_field` is measured and validated, list
`gps_icp_relocalization` before this plugin wherever a GPS-anchored map is available.

## Mapping vs localization

Only `config/example_localization.yaml` lists this plugin, not `example_slam.yaml`. Without a prior map it returns at once, because `hasPriorMap()` is false. If `gps_icp_relocalization` is listed too, put it first: plugins are polled in order, so GPS wins when it is available.
