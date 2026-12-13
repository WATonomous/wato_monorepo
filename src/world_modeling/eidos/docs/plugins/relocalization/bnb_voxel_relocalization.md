# BnbVoxelRelocalization

**Class:** `eidos::BnbVoxelRelocalization`
**XML:** `relocalization_plugins.xml`

GPS-free global relocalization. Given only a prior `.map` file, one LiDAR scan, and IMU gravity, it recovers the map-frame pose with no positional prior. It builds a multi-resolution sparse-hash voxel pyramid from the prior map's keyframe clouds, runs a best-first branch-and-bound search over 4-DOF `(x, y, z, yaw)` with a small roll/pitch range, and refines the winner with `small_gicp` GICP for a full 6-DOF pose. It is the fallback for when `GpsIcpRelocalization` cannot run.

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
| `score_mode` | string | `"distance_field"` | `"distance_field"` (new default) or `"occupancy"` (today's ternary hit/unknown/free score, retained to A/B the two scorers against the same map and scan). An unrecognised value WARNs and falls back to `"distance_field"` rather than throwing. See "The distance-field score" below. |
| `df_sigma` | double | `1.0` | Distance-field falloff sigma (meters); level-0 cell value is `round(255 * exp(-d^2 / (2*sigma^2)))`. Set to roughly the registration offset the field should absorb (measured ~1 m on `ring_road.map`). |
| `df_truncation_voxels` | int | `2` | Distance-field kernel radius, in level-0 voxels. Cells farther than `df_truncation_voxels * min_voxel_size` from the nearest map point are not stored (score 0). |
| `max_score_voxels` | int | `40000000` | Guard on the distance-field grid size. On overflow, the pyramid falls back to occupancy-equivalent scoring for the session and the plugin WARNs. |
| `min_height` | double | `0.6` | Lower bound of the **body-frame** height band applied identically to the prior map, the live scan (raw `base_link` z, before levelling), and (via `Config::free_min_height`) the free-space channel below. Removes ground returns, which match almost anywhere and otherwise make the score reflect map coverage rather than alignment. `0` disables. |
| `max_height` | double | `6.0` | Upper bound of the same body-frame height band, also reused as `Config::free_max_height`. `0` disables. |
| `max_voxels_per_level` | int | `8000000` | Above this voxel count, neighbourhoods are probed on the fly instead of dilating the level. |
| `max_query_range` | double | `40.0` | Discard query points beyond this horizontal range. Also caps the coarsest yaw-bin count, which controls how many seed nodes the search must expand. `<= 0` disables. |
| `target_query_points` | int | `400` | Live scan downsample target for the branch-and-bound query. |
| `min_range` | double | `0.0` | Drop live-scan points closer than this to the LiDAR (m); `0` keeps all. Set it and `max_range` to LISO's values, so the scan is cut like the map's keyframe clouds. |
| `max_range` | double | `0.0` | Drop live-scan points farther than this from the LiDAR (m); `0` keeps all. |
| `rp_search_range` | double | `0.02` | Roll/pitch half-range searched around the IMU gravity estimate (radians). |
| `rp_search_steps` | int | `1` | Roll/pitch outer grid steps per axis. |
| `prefer_downsampled_source` | bool | `false` | Prefer the pre-downsampled `liso_factor/gicp_cloud` sibling key when rasterizing the prior map. Much faster to build and loses little at a 1 m finest voxel. |
| `use_imu_heading` | bool | `false` | Search only yaws near the IMU heading, turned into the map frame with the map's `gps_factor/utm_to_map` anchor and the UTM grid convergence. Only correct if that heading is absolute (GNSS/INS) and the anchor holds the offset. Not used without an anchor or if the last IMU sample is older than 0.5 s. After a failed attempt the next one uses the map-heading prior, then they alternate. |
| `imu_heading_tolerance_deg` | double | `10.0` | Half-width of the INS heading window (deg). |
| `use_heading_prior` | bool | `true` | Map-heading prior, used when the INS window does not apply: search each root only around the headings driven near it while mapping. Roots without a keyframe nearby are searched at every yaw. `false` = every yaw everywhere. |
| `heading_tolerance_deg` | double | `30.0` | Half-width of the map-heading window (deg). |
| `allow_reverse_heading` | bool | `true` | Also search the opposite of each driven heading (map-heading prior only). |
| `root_prefilter_points` | int | `128` | Query subsample size used to cheaply score roots before full search. |
| `prefilter_fine` | bool | `true` | Rank roots by sampled level-0 poses inside each root cell (see Known Limitations). `false` ranks at the coarsest level, which saturates on dense maps. |
| `prefilter_xy_step` | double | `2.0` | Horizontal sampling step inside a root cell (m). |
| `prefilter_z_step` | double | `4.0` | Vertical sampling step (m), used only where no keyframe height is known near the root. |
| `prefilter_yaw_step_deg` | double | `10.0` | Yaw sampling step of the fine prefilter (deg). |
| `root_prefilter_keep` | int | `256` | Number of highest-scoring roots passed into full branch-and-bound. `<= 0` keeps every root; `max_search_nodes` still bounds the search. |
| `search_corridor` | double | `30.0` | Search radius (meters) around the prior map's driven trajectory. |
| `z_margin` | double | `5.0` | Vertical search margin about the trajectory height (meters). |
| `max_search_nodes` | int | `200000` | Total branch-and-bound node budget per search, split evenly across the tasks. Makes the search anytime so it terminates within `relocalization_timeout`; raise for a more exhaustive (slower) search. Must be `> 0`. |
| `prune_slack` | double | `0.8` | Relaxes branch-and-bound pruning so spatially distinct runners-up survive for the uniqueness gate. |
| `nms_radius` | double | `5.0` | Minimum separation (meters) between hypotheses considered spatially distinct. |
| `min_match_score` | double | `0.45` | Minimum **normalized** branch-and-bound score (`raw / max_possible`, in both score modes) required to accept a hypothesis. Under `score_mode: occupancy` this is the ternary score (`max_possible = hit_weight * n`); an all-unknown pose floors at `1/hit_weight` (0.33 at the default) rather than 0 -- see the free-space parameters below. Under `score_mode: distance_field`, `normalized` is instead the **mean per-point cell value scaled to [0,1]** (`max_possible = 255 * n`), not a hit fraction -- the default value is unchanged but means something different; see `Hypothesis::hit_fraction`, logged alongside `normalized` everywhere, for the mode-independent hit-rate figure. |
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
| `use_trajectory_reanchor` | bool | `true` | Re-anchor the lock onto the newest scan so the returned pose describes the vehicle *now* rather than when its scan was taken. See "Re-anchoring a lock onto the current scan" below. |
| `reanchor_search_radius` | double | `250.0` | How far along the prior trajectory, either side of the lock, to look for the vehicle's current position (m). Must cover the distance travelled during the search. |
| `reanchor_max_nodes` | int | `40000` | Node budget for the restricted re-anchor search. Small because the corridor is a few hundred metres of route, not the whole map. |
| `reanchor_min_gap` | double | `0.5` | Skip the re-anchor when the searched scan is less than this many seconds old. |
| `reanchor_warn_distance` | double | `25.0` | WARN when the re-anchor moves the lock more than this (m). |
| `reanchor_max_speed_mps` | double | `30.0` | Fastest plausible vehicle speed (m/s). The re-anchor searches and accepts only within `min(reanchor_search_radius, reanchor_max_speed_mps × gap)` of the lock. `<= 0` uses the radius alone. |
| `abandon_timeout` | double | `5.0` | Stop the search and free the pyramid after this many seconds without a `tryRelocalize()` poll. A later poll re-arms it. `<= 0` disables. |
| `publish_debug_grid` | bool | `true` | Whether to publish a latched debug OccupancyGrid of the voxel pyramid. |
| `debug_grid_topic` | string | `"slam/visualization/reloc_voxel_grid"` | Topic for the published debug voxel grid. |
| `debug_probe_pose` | double[] | `[]` | Diagnostic: `[x, y, z, yaw_deg]` of a known pose, scored on every attempt (see "Diagnosing which failure mode you're looking at"). Empty = off. |
| `debug_band_sweep` | bool | `false` | Diagnostic: with `debug_probe_pose`, compare height bands. |
| `debug_res_sweep` | bool | `false` | Diagnostic: with `debug_probe_pose`, compare resolutions and score modes (slow). |
| `debug_self_test` | bool | `false` | Diagnostic: score a keyframe's own cloud at its own pose. |
| `debug_use_self_query` | bool | `false` | Diagnostic: search with a keyframe's cloud instead of the live scan. Never enable in operation. |
| `use_free_space` | bool | `false` | Master switch for the free-space scoring channel (see Status below). Only meaningful under `score_mode: occupancy`; under `score_mode: distance_field` the channel is never built or raycast at all, because a distance field already scores a point far from all structure at ~0, continuously, which is what this channel was approximating. `false` reproduces today's binary hit-count score exactly -- ranking is bit-identical. Off by default: the measurement that would validate it turned out to be inconclusive rather than negative -- see Status. |
| `free_rays_per_keyframe` | int | `2000` | Stride each keyframe's cloud down to about this many free-space rays. `<= 0` uses every point. |
| `free_max_range` | double | `40.0` | Clamp free-space ray length (meters); bounds raycast cost. |
| `free_end_margin` | double | `1.0` | Stop each ray this many metres short of its endpoint, so the surface itself is never marked free. |
| `free_clear_near_occupied` | bool | `true` | At pyramid finalize, delete every level-0 free voxel that is occupied or 26-adjacent to an occupied voxel, so registration jitter and vegetation near real structure are not penalised. |
| `max_free_voxels` | int | `20000000` | Budget guard on the free-voxel set. On overflow, free space is abandoned entirely for the session (all free sets cleared) -- sound, since it only loosens the branch-and-bound bound. |
| `free_ray_origin_height` | double | `2.0` | Fallback free-space ray origin height (meters) above `base_link`, used only until the `base_link<-lidar` TF has resolved. The real ray origin is the resolved TF's translation (the LiDAR sits well above `base_link`, which is `base_footprint` at ground level) -- see Status below. |
| `hit_weight` | int | `3` | Per-point weight `W` for an occupied hit in the ternary score. Raw score is in `[0, W*n]`; `unknown` contributes `1`, `known-free` contributes `0`. |

## Notes

- Runs on a background worker thread; `tryRelocalize()` returns `std::nullopt` until a result is ready and never blocks the SLAM loop.
- **The scan is latched once per attempt.** The live scan/query buffers keep advancing at sensor rate while a multi-second search runs, so the worker snapshots them at search start and both the search and `gicpPolish()` use that one scan. Previously GICP refined against `latest_scan_` — a cloud captured seconds later, from a different place, than the one the hypotheses being refined were derived from, which registers the wrong data against the right guess. The re-anchor below measures the lock's age from this scan's stamp.
- The pyramid is built once on the first attempt from clouds already resident in memory after `loadMap`, so there is no map schema change and existing `.map` files work unmodified. Build cost is seconds.
- **Pyramid memory is recovered, not just dropped, once the plugin is done with it** -- after a successful lock, when tracking begins by any other way (`onRelocalizationEnd()`), after `abandon_timeout`, on `deactivate()`, and in the destructor. `VoxelPyramid::releaseMemory()` is used rather than `clear()`: it additionally `malloc_trim()`s under glibc, because freeing the pyramid's buffers does not by itself guarantee the OS reclaims that memory (freed heap normally stays in the allocator's arena). Each release logs process RSS immediately before and after (`pyramid released (<context>): RSS X MB -> Y MB`), so the recovery is checkable in a field log rather than assumed -- this was an explicit condition of accepting the distance field's larger memory footprint (see below). Deactivating also resets the build flags, so a later `activate()` rebuilds a fresh pyramid rather than searching an emptied one.
- **Relocalization can begin again within an activation** (`tracking_lost_relocalize_after`): the plugin drops the earlier lock and scans and rebuilds the pyramid. The search stays global; the last trusted pose does not narrow it.
- **The pyramid is built from one snapshot of the map.** If the map changes afterwards, the pyramid is rebuilt and a lock found across the change is discarded.
- Requires the prior map to be gravity-aligned. Maps built by eidos satisfy this because LISO gravity-aligns during IMU warmup; imported maps may not.
- Search is restricted to a corridor around the prior map's driven trajectory (`search_corridor`), since the vehicle can only be near where the map was recorded.
- Level 0 of the pyramid is exact; coarser levels are dilated by their 26-neighbourhood to form a valid branch-and-bound upper bound (occupancy), or max-dilated with the distance-field kernel to form the same kind of upper bound (distance field) -- see "The distance-field score" below.
- When `use_free_space` is enabled (only meaningful under `score_mode: occupancy`), free-space rays are cast in the same serial pass as occupancy insertion, from the resolved `base_link<-lidar` TF translation (falling back to `free_ray_origin_height` above `base_link` if that TF has not resolved yet) -- see "The ternary score" under Status for why this exists and why it is only active at pyramid levels 0-1. Under `score_mode: distance_field` this raycast is skipped entirely at build time, not merely built and unused.
- Acceptance requires all of: the uniqueness gate (`min_score_ratio`, `min_score_margin`); `min_match_score`; GICP convergence; and for the polished pose `min_inlier_ratio`, `max_polish_shift`, `max_polish_yaw_deg`, its own score against `min_match_score`, and the uniqueness gate again.
- **Hypotheses are ranked on refined scores.** Leaves and prefilter samples lie on a grid, so the best places are first refined by a local level-0 search, then ranked.
- **A search cut off by its node budget** returns the best leaves found so far and logs a WARN. With a single hypothesis it is rejected, because no runner-up was reached.
- This is initial-lock only: once the node reaches TRACKING the plugin is not polled again unless tracking is lost and the node relocalizes (see above); steady-state localization is LISO scan-to-submap matching.
- Set `publish_debug_grid` and view `debug_grid_topic` in RViz overlaid on `slam/visualization/map` to confirm the pyramid aligns with the map.

## Re-anchoring a lock onto the current scan

A branch-and-bound result describes where the vehicle was **when the scan it searched was taken**.
`InitSequencer` applies it as the vehicle's *current* pose — `LisoFactor::onTrackingBegin()` rebuilds
its submap around it and seeds `last_matched_pose_` from it. On a search that takes tens of seconds
those are not the same place: at 5 m/s a 90 s search hands the tracker a pose hundreds of metres
behind the vehicle, and scan-to-submap matching against a submap built there does not converge.

**Odometry cannot supply this delta.** Both odometry producers are gated on `TRACKING`:

- `LisoFactor::lidarCallback()` returns early when it has no submap, and in localization mode
  (`submap_source: prior_map`) it only gets one from `onTrackingBegin()` — which cannot fire until
  relocalization has already returned.
- `ImuFactor::imuCallback()` returns early unless the state is already `TRACKING`.

So nothing publishes an odom-frame pose during `RELOCALIZING`, and an odometry-based carry-forward
silently finds no samples. What *is* available is the prior map's own driven trajectory and a fresh
scan.

`reanchorToCurrent()` first aligns the **current** scan with GICP at the locked pose. That pose is
taken if it passes the post-GICP checks, moved at most `reach` (at least 0.25 m), and scores about as
well as the searched scan did at the lock; `reach` is the smaller of `reanchor_search_radius` and
`reanchor_max_speed_mps` times the time between the two scans. This covers a vehicle that stood still.
On a repetitive road a scan taken further on can align near the lock too, but scores lower.

Otherwise it re-runs the branch-and-bound against the current scan over the roots within `reach` of
the lock. The vehicle drove along the mapped route while the search ran, so this is a few hundred
metres of route rather than the whole map. The winner must pass **the same checks the original lock
had to pass**, so a re-anchor can never be accepted on weaker evidence than the pose it replaces.

It runs before `releasePyramidMemory("lock")`, since it searches the same pyramid. On success it
logs the correction:

```
re-anchored onto a scan 57.3 s fresher: vehicle moved 184.2 m along the trajectory since the
searched scan; lock (-282.8,-790.1,-8.8) -> (-421.3,-668.9,-11.2), inliers=7734 (83%)
```

**Catching up.** The re-anchor itself takes seconds. Scans that arrive meanwhile are buffered and then
followed with scan-to-map GICP, in hops of about 0.5 s from a constant-velocity guess, until the pose
is at most 0.15 s behind the newest scan. Each step must pass the post-GICP checks, with bounds that
grow with the hop. Three failed scans in a row discard the lock.

The result carries the stamp of the scan it describes. If that scan is more than 1 s old, the plugin
waits up to 2 s for a newer one and discards the lock if none arrives.

If the re-anchor fails, the lock is **discarded** with a WARN and a later tick starts a new search. If
the vehicle travels further than `reanchor_search_radius` during the search it outruns the corridor
and the re-anchor starts failing — the `reanchor_warn_distance` WARN is the early signal for that.

## Search latency

`relocalization_timeout` is 180 s in the example config because the search does not complete inside
30 s on a 1.4 km × 1.3 km map. Each attempt now logs its own breakdown:

```
[bnb_voxel_relocalization] attempt timing: build 12.3 s + search 9.8 s + gicp 1.1 s = 23.2 s total (locked)
```

so which phase is spending the budget is readable off the log rather than inferred. Three costs were
removed from that path:

- **Per-scan preprocessing.** `lidarCallback` ran `small_gicp::preprocess_points` on *every* incoming
  scan at sensor rate — building a KD-tree that was then discarded outright, plus all-cores
  covariance estimation — while at most one scan per search is ever used. At 10 Hz that competed for
  the same cores as the search running alongside it. The callback now only voxel-downsamples, on at
  most 2 threads; `gicpPolish()` derives covariances once, for the one scan that reaches it. It does
  nothing once relocalization is over.
- **Search task granularity.** Roots were cut into `num_threads` chunks, and with the default
  `rp_search_steps: 1` (one roll/pitch offset) that chunk count *is* the whole search's task count —
  16 tasks on a 32-core box left half the machine idle. `search_chunks` tasks are now scheduled
  dynamically, since chunk cost varies by an order of magnitude with how much structure each root's
  subtree holds. (The measurements below predate this and used 128.)
- **Distance-field lookup latency.** Level 0 is a ~144 MB open-addressed table, so scoring a pose is
  bound by one cache miss per query point. `scorePoseAtLevel()` now runs a short software pipeline,
  issuing the miss for a point ahead while scoring the current one. Results are bit-identical —
  prefetching is advisory and the early-exit test is evaluated in the same order.

- **Idle cores in the root prefilter.** `scoreRootsFine()` and `prefilterRoots()` scored roots under
  `num_threads(num_threads_)`, the same 16-on-32 cap as the search. These loops now use
  `searchThreads()` — `max(num_threads, omp_get_max_threads())` — like the search itself.

Measured on `ring_road.map` (992 keyframes, 1.4 km × 1.3 km) against the
`may_30_ring_road_test_2` bag, 20 attempts on a 32-core box:

| Phase | Time |
|---|---|
| Pyramid build (once, first attempt only) | 4.2 s |
| Root prefilter (11613 → 256 roots) | ~2.5 s |
| Branch-and-bound proper (128 tasks) | ~1.2 s |
| GICP polish | 0.0 s (never reached — see below) |
| **First attempt, total** | **8.0 s** |
| **Each subsequent attempt** | **~3.6–4.0 s** |

against the 23+ s the plugin previously took. The `128 tasks` in the search log line confirms the
chunking fix (it was 16).

**A second run on a loaded machine measured very different absolute numbers** — build 33.4 s,
prefilter 19.2 s, branch-and-bound 36.5 s, 90.1 s total — while reporting *the same work*:
`nodes_expanded=199936` and `point_tests=1.28e9`, within 0.3% of the run above. Identical work at
roughly 8x (build, prefilter) to 30x (search) the wall-clock is a throughput difference, not an
algorithmic one: contention for cores, or fewer of them. Treat the table above as the figure for a
quiet 32-core box and the phase *ratios*, not the absolute seconds, as the portable result. If you
see the 90 s profile, check what else is running before tuning anything here.

The remaining structural cost is the pyramid build, a serial rasterization over every prior
keyframe. Parallelizing it requires per-thread grids merged at the end, because `VoxelPyramid::insert`
is not thread-safe — not attempted here.

**The plugin does now lock on this map.** Measured:

```
RELOCALIZED (BnB): pos=(-282.8,-790.1,-8.8) rpy=(-0.4,2.7,165.7) inliers=7983 (85%)
bnb_score=0.773 (hit_fraction=1.000)
```

This is the first recorded lock, and it clears the uniqueness gate that rejected all 20 attempts in
the quieter run above. Note what did *not* change: `hit_fraction=1.000` means the score is still
saturated exactly as the Status section describes — every query point still lands on structure at
essentially every pose. The lock came from the longer search reaching a hypothesis whose *excess
over the chance floor* separated it from the runner-up, not from the scorer becoming
discriminative. So the Status analysis stands, and locks on this map should be expected to be
fragile rather than reliable until the scoring problem itself is addressed.

## Known Limitations

- **Geometrically degenerate environments will not lock.** Long tunnels and highway straights (translation along the axis is unobservable), featureless open fields or large empty lots (no structure to score), and symmetric parking structures or warehouse aisles (many equally good hypotheses). No single-scan method resolves these. The plugin is designed to return `std::nullopt` and let `relocalization_timeout` expire rather than lock onto an arbitrary hypothesis; the `min_score_ratio` uniqueness gate is what enforces that. Note the deliberate trade: a missed lock is visible in `slam/status` (`relocalization_timed_out` or `INIT_TIMEOUT_IDENTITY`), whereas a wrong lock looks like a correct one until tracking is lost.
- **Requires reliable IMU gravity.** Roll/pitch error beyond `rp_search_range` prevents a lock.
- **Requires point clouds in the map.** A `.map` with poses but no `pointcloud_from` blobs cannot be rasterized.
- **Scale ceiling.** Validated in the literature to roughly 430 x 400 m; targeted here to about 1 km squared of driven area. Beyond that a place-recognition descriptor prefilter would be needed to generate candidates.
- **Long-term map change.** Construction, foliage seasonality, or site rearrangement degrades scores; `min_match_score` is the knob and a map rebuild is the fix.
- **Dynamic occlusion.** Large nearby vehicles occluding the scan reduce the score and increase search time; retrying on later scans covers the transient case.
- **Not currently expected to lock on vegetated or otherwise geometrically saturated routes under `score_mode: occupancy`.** Measured on `ring_road.map`: a randomly rotated scan already hits 76% of its query points at +/-1 voxel, because the 0.6-6.0 m height band is very nearly space-filling along that tree-lined route -- binary occupancy carries almost no alignment signal there (see Status). `score_mode: distance_field` was implemented as the candidate fix and MEASURED NOT TO HELP on this map (true-yaw rank 7-14 of 36 versus occupancy's 5 of 36; see Status). Before relying on the plugin on a new map, run `debug_probe_pose` there and check the active-score-mode chance baseline's true-yaw rank among 36 sampled yaws; a rank far from 1/36 means that mode is not discriminating poses on that map either.

- **The root prefilter is a heuristic.** To keep the search inside its time budget on large maps, every root cell is first scored at sampled level-0 poses: on an xy grid, at the keyframe heights near the root, and at yaws inside its heading window. Only the best `root_prefilter_keep` roots are passed to the full branch-and-bound, and the best sampled poses also become hypotheses. This can in principle discard the true pose; any surviving wrong candidate must still pass the GICP checks and the uniqueness gate. `root_prefilter_keep: 0` keeps every root; raise `max_search_nodes` with it.
- **Search cost grows with map size.** Measured on a 1.4 km x 1.3 km map (992 keyframes): pyramid build tens of seconds, and the search does not complete within a 30 s budget. `relocalization_timeout` is set to 180 s in the example config for this reason. After a timeout the node keeps trying or, with `relocalization_timeout_action: identity`, starts at the map origin, which is almost certainly wrong -- check `init_source == INIT_RELOCALIZED` in `slam/status` to confirm a real lock. The levers, in order of effect, are `root_prefilter_keep`, `search_corridor`, `target_query_points`, and `min_voxel_size`.
- **Free space is approximate near occlusion boundaries.** It is derived from a subsampled raycast (`free_rays_per_keyframe`) per keyframe rather than a dense per-pixel scan, so thin gaps behind occluding structure can be missed or coarsely rounded off. `free_clear_near_occupied` mitigates the worst case (free voxels butting directly against real structure) but does not eliminate it.

## Status

**Distance-field scoring is IMPLEMENTED AND MEASURED NOT TO FIX THE LOCK on this map.**

Measured with `debug_probe_pose` at the verified ground-truth pose, 10 samples:

| Statistic | `occupancy` | `distance_field` |
|---|---|---|
| True yaw's rank among 36 sampled yaws | 5 / 36 | 7-14 / 36 |
| `true / mean` normalized score | 1.166 | 1.052 - 1.117 |
| Mean normalized score over 36 yaws | 0.328 (hit fraction) | 0.583 |

The distance field is slightly WORSE on both statistics. It saturates the same way binary occupancy
does: a randomly rotated scan already reaches 58% of the maximum possible score, because in this
scene almost every query point lands within 1-2 m of some structure regardless of pose. Grading the
match by distance rather than thresholding it did not recover a peak at the true pose.

Two independent scoring functions now fail identically on this map. That is evidence the limitation
is not the scoring function but the scene: within the searched height band this route does not carry
enough distinctive 3D structure for single-scan global localization at these resolutions. The
outstanding control experiment -- not yet run -- is to score a prior-map keyframe's OWN cloud at its
OWN pose. That query is drawn from the map itself, so it is free of calibration error, sensor
differences and dynamic objects. If its true-yaw rank is 1/36 the scorer is sound and the problem
lies in the live-query path; if it is still mid-pack, the map lacks the structure and no scoring
function will recover it.

**Memory** is recoverable, as required and as measured: the pyramid is 241 MB on this map
(level 0 distance field 5.34 M cells / 144 MB), and `releaseMemory()` on lock, `deactivate()` and
destruction returned RSS from 2040 MB to 1646 MB in a live run, confirmed independently by reading
`/proc/<pid>/status` rather than trusting the plugin's own log. The root-cause investigation below
found that binary occupancy carries almost no alignment signal on `ring_road.map`; `score_mode:
distance_field` (see "The distance-field score" below) is the identified fix, and it is now wired
in end to end -- the pyramid builds the distance field, the branch-and-bound bound is sound over it,
and the search, GICP, and gates all score against it by default. **No measurement exists yet with
this scorer.** Do not read the presence of this feature as evidence that the lock is fixed; the
occupancy measurements below remain the only validated numbers, and are exactly what
`score_mode: occupancy` exists to reproduce for a controlled before/after comparison once that
measurement is taken (`debug_probe_pose`'s active-score-mode chance baseline reports the true
yaw's rank among 36 sampled yaws for whichever mode is running -- under occupancy that rank was
measured at 5/36; a fixed lock should move it decisively toward 1/36).

**Not yet validated to produce a lock on a large map (as measured under occupancy scoring).** The full pipeline runs end to end -- the
pyramid builds from a real prior map, the corridor prune and prefilter work, the search completes
within budget, and the GICP and uniqueness gates evaluate candidates -- but on a 1.4 km x 1.3 km
ring-road map (992 keyframes) the correct pose has so far scored slightly *below* an incorrect one
under the old binary hit-count score, so the uniqueness gate correctly refused to commit and
relocalization timed out. Measured on that map with a known-good reference pose from
`GpsIcpRelocalization`:

| Configuration | Score at true pose | Best wrong pose |
|---|---|---|
| downsampled map source, 40 m query | 0.385 | 0.470 |
| full-resolution map source, 25 m query | 0.453 | 0.475 |
| full-resolution + ground band | 0.393 | 0.430 |

This was originally attributed to three contributing factors, in order of estimated impact: the
search truncating before reaching the true optimum on this map's weak bound; the occupancy-hit
score being weakly discriminative because a point landing in occupied space is the only signal, so
a query point with no map coverage nearby is scored identically to one that lands in a real gap; and
long-range returns matching poorly against a map rasterized from voxel-downsampled keyframe clouds
(`max_query_range` exists for this reason). The ternary score above was built to address the second
factor. A follow-up investigation, below, isolated the actual root cause, and it is upstream of that
change: the occupancy signal itself does not discriminate poses on this map, at any leaf tolerance.

### Root cause: occupancy has no alignment signal on this map

Measured on `ring_road.map` against the `may_30_ring_road_test_2` bag, at a ground-truth pose taken
from `GpsIcpRelocalization` (`(42.90, -511.55, -6.26)`, yaw `-150.64°`) and validated against the
vehicle's motion profile (it stays within 0.8 m of that pose for the first 30 s of the bag, so the
probe scan and the probe pose genuinely correspond).

**The map does contain the structure.** A leaf-test tolerance sweep at the true pose, consistent
across 7 independent scans:

| Leaf test | Overall | 0-10 m | 10-20 m | 20-30 m | 30-40 m |
|---|---|---|---|---|---|
| exact containment | 34-41% | 41-55% | 33-40% | 40-55% | 22-32% |
| +/-1 voxel | 80-83% | 92-100% | 75-78% | 92-95% | 71-79% |
| +/-2 voxels | 94-96% | 98-100% | 91-95% | 98-100% | 91-95% |

The query sits about one voxel off the map's structure, not off the map entirely -- this is a
rasterization/registration offset, not missing map coverage.

**But relaxing the leaf test does not create discrimination.** Scoring 36 yaws at 10° steps at the
true translation:

| Test | mean over 36 yaws | true yaw | true/mean | true yaw's rank |
|---|---|---|---|---|
| exact | 0.328 | 0.383 | 1.166 | 11 of 36 |
| +/-1 voxel | 0.763 | 0.820 | 1.075 | 5 of 36 |

Loosening the leaf test improves the true yaw's rank but *worsens* the true/mean ratio, and a yaw
70° from truth still wins outright (91% vs 82% at +/-1 voxel). Tolerance lifts every pose roughly
equally instead of producing a peak at the true pose.

**Why: the map is nearly space-filling in the query band.** A *randomly rotated* scan already hits
76% of its query points at +/-1 voxel. In the 0.6-6.0 m height band along this tree-lined route, map
occupancy at 1 m resolution is very nearly space-filling, so "does this point land on occupied
space" carries almost no information -- at any leaf tolerance, and at any resolution the ~1 m
query-to-map registration offset permits. This is the mean-over-yaws figure in the table above (76%
random vs. 82% true at +/-1 voxel): the true pose is barely above the noise floor set by a random
one.

The finer sweeps confirm it directly: the fine yaw sweep (+/-10° at 1° steps) is flat at 35-41%; the
x and y sweeps (+/-3 m at 0.5 m steps) are flat at 33-43%. There is no local maximum at the true pose
at all. This retroactively explains the score table above -- 0.453 vs. 0.475 was never measuring
alignment, it was measuring local map density, and the incorrect pose simply sits somewhere denser.

**What this means for the free-space channel.** The free-space channel could not have helped here:
it refines a statistic (occupancy hits) that has no alignment signal in it on this map. That makes
the earlier free-space measurement **inconclusive**, not negative -- it was never exercised under
conditions where the underlying score could discriminate poses in the first place. The channel ships
sound and tested (`use_free_space: false` reproduces the old ranking bit-for-bit; see "The ternary
score" below), but stays off by default until it can be evaluated against a score that discriminates.

**Implication for the plugin.** Binary occupancy matching is a good fit for structured environments
-- 3D-BBS, the method this plugin follows, validated it on buildings and urban scenes -- and a poor
fit for a vegetated open route. `ring_road.map` is the latter.

The path forward -- now implemented, see below -- replaces the binary occupancy score with a
**distance-field** score (a truncated `exp(-d^2/sigma^2)`-style grid), which is what lets GICP
succeed on this same data where occupancy does not. A distance field still admits a sound
branch-and-bound bound by max-pooling over children at coarse levels, the same way Cartographer
bounds its probability grid, so the search machinery, corridor pruning, uniqueness gate, and overall
plugin structure are all reusable -- it was only the scoring function that needed replacing.

### The distance-field score

`score_mode: distance_field` is the new default. Per query point, the level-0 cell value is
`round(255 * exp(-d^2 / (2*sigma^2)))`, where `d` is the distance from the cell centre to the
nearest map point, truncated: cells farther than `df_truncation_voxels * min_voxel_size` are not
stored (absent means score 0). A pose's raw score is the sum of per-query-point cell values, in
`[0, 255*n]`; `normalized = raw / (255*n)` is the mean per-point cell value scaled to `[0,1]` -- see
`min_match_score`/`min_score_ratio` above for why this changes what those thresholds mean without
changing their default values. Unlike the ternary occupancy score, this is a *graded* value: it
keeps the distinction between "landed exactly on structure" (`d ~ 0`) and "landed near structure but
not on it" (`d ~ 0.5-1.5 m`) that binary containment throws away -- exactly the distinction a
vegetated scene needs, per the Root cause section above, since almost every point there is "near
structure" under a binary test.

Computing `d` exactly per cell is unnecessary at this truncation. The field is built by
**max-dilation** with a precomputed kernel: for each occupied level-0 voxel, every offset within
`df_truncation_voxels` (Chebyshev distance) is max-inserted with `kernel[m] = round(255 *
exp(-(m*r0)^2 / (2*sigma^2)))`, `m` the Euclidean offset distance -- the same blurred-probability-grid
construction Cartographer uses. Coarser pyramid levels are built the same way occupancy always was:
each coarse cell is the max over its 8 children, then max-dilated over its 26-neighbourhood. **Why
the branch-and-bound bound stays sound:** a child node's representative pose displaces a query point
by at most one cell at that level (the existing cell-centre / bin-centre invariant that already
makes occupancy dilation sound -- see `bnbCellCentre()`), so the point always stays inside the
3x3x3 block a coarse cell's stored value maxes over; therefore the stored value upper-bounds every
descendant's exact level-0 value, and the sum over query points upper-bounds the descendant's total
score. This is the same argument as the occupancy dilation, with `max` replacing set union, and it
is strictly simpler because there is no eroded free-space channel to reason about.

**`score_mode: occupancy` is retained deliberately, not left over.** It reproduces today's ternary
score bit-for-bit (see "The ternary score" below) and exists specifically to A/B the two scorers
against the same map and the same scan -- which is exactly the evidence that was missing when the
occupancy score was originally assumed to work. Under `distance_field` the free-space channel
(`use_free_space`) is inactive: it is never built or raycast, because a distance field already
scores a point far from all structure at ~0, continuously, which is what the free-space channel was
approximating with a hard boundary.

**Memory.** The distance-field grid is larger than the occupancy set it augments (`max_score_voxels`
guards it, falling back to occupancy on overflow), so `VoxelPyramid::releaseMemory()` -- not
`clear()` -- is used everywhere the pyramid's job is done, and every release is logged with the
process RSS immediately before and after, so the memory is verifiably recovered rather than assumed
to be. See the Notes section above.

### The ternary score

The score is no longer a binary hit count. Per query point, with integer `hit_weight` `W` (default
`3`):

| Point lands in | contributes |
|---|---|
| occupied (level 0) / bound-occupied (level > 0) | `W` |
| known-free | `0` |
| unknown (neither) | `1` |

The raw score is `sum` over query points, always in `[0, W*n]`, and `normalized = raw / (W*n)` --
this is what `min_match_score` and `min_score_ratio` now gate on. A pose with zero map coverage
nearby (all points "unknown") no longer scores 0; it floors at `1/W` (0.33 at the default), which is
the point: previously that pose and a pose that lands cleanly in known-free space scored the same
(0), so the score could not tell "no data here" apart from "there is definitely nothing here." Now a
point in known-free space is explicitly negative evidence relative to unknown, which is what gives
the uniqueness gate something real to discriminate on. `Hypothesis::hit_fraction` (`hits / n`)
carries the old binary signal forward unchanged, and every place `normalized` is logged also logs
`hit_fraction` right next to it, so the two are never confused when reading a field log.

`use_free_space: false` disables the channel entirely and reproduces today's ranking bit-for-bit:
with no free space built, the score reduces to `W*h + (n-h) = (W-1)*h + n`, strictly monotone in the
hit count `h` for any `W > 1`.

### Why free space is only active at pyramid levels 0-1

The free-space band (`min_height`/`max_height`) makes the known-free volume only a few metres thick.
Building a coarse level's free set requires ALL 8 children of a cell to be fully free (this is what
keeps the branch-and-bound bound sound -- see the soundness argument in `bnb_search.hpp`), and a
fully free 4 m cell needs 64 stacked free 1 m voxels, which a thin height band essentially never
produces. So free space is only ever populated at level 0 (the exact leaf) and level 1. This is
expected and fine, not a bug to "fix" by weakening the fully-free test (that would break the bound):
the coarse levels' bound stays exactly as loose as it always was, and the discrimination this change
buys happens where it needs to -- at the leaf score and in the acceptance/uniqueness gates.

### Diagnosing which failure mode you're looking at

Use `debug_probe_pose: [x, y, z, yaw_deg]` to score a known pose with the exact scorer the search
uses. Every diagnostic it logs reports under whichever `score_mode` actually ran (see
`active_score_mode_`/`PROBE active score_mode=...`), so the numbers are directly comparable to the
occupancy measurements recorded above -- **except** the exact / +/-1 / +/-2 voxel occupancy
tolerance sweep and its accompanying rank/discrimination checks, which stay fixed to occupancy
regardless of `score_mode`, since those are the reference measurement that motivated this work. It
logs, at the probe pose: the full breakdown (`hits`/`unknown`/`free`/`raw`/`max_possible`/
`normalized`/`hit_fraction`/`mean_cell_score`); a hit-fraction table bucketed by query range (0-10 /
10-20 / 20-30 / 30-40 m), both with the height band on and with it disabled; yaw/x/y/z sweeps
reporting `normalized%/hit_fraction%` at each step; and a **36-yaw chance baseline under the active
score mode** reporting `mean_norm`/`max_norm`/`true_norm`/`true/mean` and, critically, the true
yaw's **rank** among the 36 sampled yaws (`true_yaw_rank=N/36`) -- this is the statistic that
decides whether the distance field actually fixed the lock: under occupancy it was measured at
5/36 (no peak at the true pose); a working fix should move it decisively toward 1/36. The
range-bucket table is the one that actually separates "the search cannot find the true pose" from
"the true pose does not score well" -- the two failure modes are indistinguishable from the outcome
alone and need opposite fixes. If near-range points hit at ~90% and far-range at ~20%, the cause is
map density falling off with query range; if the hit rate is flat across every bucket, the cause is
a systematic misalignment (frame, TF, or timing) instead. If the probe scores well above the
search's best, the search or prefilter is at fault; if it scores comparably, the scoring/frames are.
The height-band-disabled bucket table additionally shows whether `min_height`/`max_height` is what
is discarding the matching structure (query-side only -- see the free-space limitation above about
the map side already being rasterized with the band applied).

Until a lock is measured and validated under `score_mode: distance_field` (see Status above), list
`gps_icp_relocalization` before this plugin wherever a GPS-anchored map is available.

## Mapping vs Localization

This plugin is listed only in `config/example_localization.yaml`, not `example_slam.yaml`. Even if loaded in mapping mode it no-ops immediately because `hasPriorMap()` is false. If `gps_icp_relocalization` is listed too, put it first: plugins are polled in order, so GPS wins when available.
