# EuclideanDistanceLoopClosureFactor

**Class:** `eidos::EuclideanDistanceLoopClosureFactor`
**Type:** Factor (sources recorded in `latchFactor`, closures delivered from `produceFactor`)
**XML:** `factor_plugins.xml`

Detects loop closures: it searches for keyframes that are close in space but far apart in time and travel, and verifies them with GICP. 3D clouds are registered against a submap, flat 2D-scan clouds scan against scan.

## How it runs

1. **Search.** Every new keyframe (the source) is tested right after the optimisation of its SLAM tick. The candidate is the nearest keyframe within `search_radius` that is also at least `search_time_diff` older and `search_path_diff` of travel away, with headings in between that span at least `min_heading_span`.
2. **Target.** Up to `search_num` keyframes around the candidate, taken outward along its own stretch of trajectory. The stretch ends at `submap_radius`, or where it gets within `search_time_diff` / `search_path_diff` of the source, so the source is never registered against its own lap.
3. **Job.** Keys, poses and the initial guess are copied on the SLAM thread, all from the same optimised values. The worker reads the clouds from MapManager, because evicted clouds (`map.memory_budget_mb`) come back from disk.
4. **Registration.** One background worker runs the jobs in order. At most 16 wait; beyond that the oldest is dropped with a warning. With `deterministic: true` the registration runs inline on the SLAM thread.
5. **Delivery.** An accepted closure is returned by `produceFactor()` on the next SLAM tick in TRACKING, as a `BetweenFactor<Pose3>` without a timestamp. It does not wait for another keyframe. It is also stored in MapManager as `<plugin name>/loop_target` on the source key.
6. **Flush.** Before a map save EidosNode calls `flush()`, which waits for the worker (at most `flush_timeout`), and then runs one tracking step, so the closures of the last keyframes are in the map.

Only keyframes of the current graph take part, not those of a loaded prior map. Jobs and results are dropped when the tracking session ends or MapManager's `generation()` changes (`clearSession()`, `loadMap()`, `reset()`).

## Acceptance

GICP's `converged` only means that the last step was small. The source is therefore associated again with the target at the returned pose and must pass, in this order: `min_inlier_ratio`, `min_inliers`, `min_overlap_ratio`, `max_fitness_rms`, `degeneracy_threshold`, `min_constraining_points`, and the correction caps if set. The first failed gate is logged as `rejected (<gate>)`.

One registration cannot reject a place that looks like the true one (repeated corridors). The robust kernel limits the damage of such a closure.

## Scan-pair verification (flat 2D scans)

Against a submap of many keyframes a 2D scan finds neighbours anywhere along a corridor, so GICP confirms a guess that is metres off. One scan overlaps one other scan tightly only when both were taken from nearly the same pose. So for flat clouds:

1. The source is registered against every target keyframe alone, from the odometry guess and from "the source is at this keyframe" (`scan_pair_start_offset`, `scan_pair_start_yaw`: 10 starts). A result counts if it puts the source within `scan_pair_max_distance` of that keyframe.
2. The keyframe with the highest `scan_overlap` is chosen. It must pass the gates above (except the two information gates), then `min_scan_overlap`, and must have no rival (`rival_overlap_ratio`).
3. Below `confirmed_scan_overlap` the closure is held until a closure of a source at most `pair_window` keyframes away agrees with it.
4. The factor goes to the chosen keyframe, not to the candidate. A translation direction with `f` facing points gets its variance multiplied by `min(100, max(1, min_constraining_points / f))`.

Every registration logs one `scan pair:` line with the chosen keyframe, its overlap, the rival and the outcome.

Limits: only revisits in the same direction close, because a scanner with a limited field of view sees little of the same scene on the way back. Rivals are looked for only among the target keyframes, not elsewhere on the map.

## Closures along a revisit

Every keyframe of a revisit that has a candidate is registered, and every accepted closure is added. Neighbouring closures share target keyframes, so their errors are correlated, while the graph treats them as independent. Two options reduce this at the cost of accuracy:

- `min_closure_spacing` skips sources that are within that much travel of the last accepted closure. Use it where the odometry drifts metres onto look-alike places, so that a wrong match does not arrive as a cluster (F1TENTH config: `-1`).
- `correlated_noise_inflation` multiplies `loop_closure_cov` by `(1 + rho) / (1 - rho)`, at most x19. `rho` is the number of target keyframes shared with the previous accepted closure, divided by the geometric mean of the two target sizes. It is 0 when the two sources are more than `search_path_diff` of travel apart. Use it when the closure covariances themselves matter, for example for fusion with GPS.

## Noise

Every closure gets `loop_closure_cov`, wrapped in the robust kernel. The kernel acts on the whitened error, so it needs realistic sigmas: with 1 cm, a right closure that corrects 30 cm of drift is 30 sigma out and is weighted down to almost nothing. Do not set it tighter than GICP is accurate or than the odometry factors.

The GICP Hessian is not used as a covariance. It comes from small_gicp's regularised point covariances, is not metric, and counts thousands of correlated points as independent.

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `search_radius` | double | `15.0` | Maximum distance between source and candidate keyframe (meters). |
| `search_time_diff` | double | `30.0` | Minimum time difference (seconds) between source and candidate keyframes. |
| `search_path_diff` | double | `-1.0` | Minimum distance travelled (m, along the optimised trajectory) between candidate and source. Without it a slow or parked vehicle closes on its own recent trail. `< 0`: 2 x `search_radius`. `0` disables. |
| `min_heading_span` | double | `90.0` | Minimum range (deg) of the headings between candidate and source. A vehicle that drives forward has to turn to come back; a "return" with less turning is odometry sliding back along a corridor. Set `0` for platforms that come back by reversing or moving sideways. |
| `min_closure_spacing` | double | `0.0` | Minimum distance travelled (m) between the sources of two accepted closures; sources in between are not registered. `0` registers every keyframe that has a candidate. `< 0`: `search_radius`. |
| `correlated_noise_inflation` | bool | `false` | Widen the noise of a closure that shares target keyframes with the previous one (see [Closures along a revisit](#closures-along-a-revisit)). |
| `significant_correction_translation` | double | `0.1` | A closure sets the `loop_closure` flag (extra `isam2.loop_closure_iterations`, LISO submap resync) only if its correction is at least this translation (m) or at least `significant_correction_rotation`. |
| `significant_correction_rotation` | double | `1.0` | Rotation threshold of the same test (deg). |
| `search_num` | int | `25` | Maximum number of keyframes in the candidate submap. |
| `min_inlier_ratio` | double | `0.3` | Minimum share of source points with a target neighbour within `max_correspondence_distance`, counted at the registered pose. |
| `verify_max_distance` | double | `-1.0` | Tight re-association distance for the acceptance test (m). `<= 0`: 2 x `submap_leaf_size`. |
| `min_overlap_ratio` | double | `0.25` | Minimum share of source points with a target neighbour within `verify_max_distance`. |
| `max_fitness_rms` | double | `-1.0` | Maximum RMS distance of those neighbours (m). `<= 0`: `submap_leaf_size`. Raise it for vegetation-heavy scenes. |
| `min_inliers` | int | `50` | Minimum absolute number of source points with a neighbour within `verify_max_distance`. |
| `degeneracy_threshold` | double | `2.0` | Minimum information of the weakest translation direction, per inlier. About `0.5 + 500 x` the share of points whose surface faces that direction; a featureless corridor gives about 0.5 along its axis. `0` disables. Not applied to scan-pair closures. |
| `min_constraining_points` | double | `10.0` | The same information as an absolute number of fully facing points. Needed on sparse scans, where one or two facing points pass the per-inlier gate. `0` disables. For scan-pair closures not a gate but the reference of the directional noise (see [Scan-pair verification](#scan-pair-verification-flat-2d-scans)). |
| `max_correction_translation` | double | `0.0` | Reject a closure whose GICP result is further than this from the initial guess (m). `0` disables. Off by default, because right corrections after a long drift are metres. |
| `max_correction_rotation` | double | `0.0` | Same for the rotation (deg). `0` disables. |
| `submap_leaf_size` | double | `0.4` | Voxel downsample leaf size for submap preprocessing (meters). |
| `submap_radius` | double | `25.0` | Maximum distance of a candidate-submap keyframe from the candidate (meters). |
| `max_correspondence_distance` | double | `2.0` | GICP max correspondence distance (meters). |
| `max_iterations` | int | `100` | GICP max iterations. |
| `num_threads` | int | `4` | Thread count for GICP and preprocessing. |
| `num_neighbors` | int | `10` | Number of neighbors for normal/covariance estimation. |
| `loop_closure_cov` | double[6] | `[0.04, 0.04, 0.04, 1.0e-3, 1.0e-3, 1.0e-3]` | Noise variances [x, y, z, roll, pitch, yaw] (m², rad²): 20 cm and 1.8° sigma. Exactly 6 finite values > 0, else configure fails. Values below 1e-4 m² (1 cm) or 1e-6 rad² (0.06°) give a warning (see [Noise](#noise)). |
| `robust_kernel` | string | `"huber"` | Robust kernel around the loop-closure noise: `none`, `huber` or `cauchy`. |
| `robust_k` | double | `1.345` | Kernel threshold in whitened units (multiples of the sigmas above). |
| `covariance_model` | string | `"auto"` | Point covariances for GICP. `3d`: surface model. `planar`: line model for flat 2D-scan clouds. `auto`: `planar` when the source scan lies within 5 mm RMS of a plane, else `3d`. |
| `deterministic` | bool | `false` | Run each registration inline on the SLAM thread, single-threaded, so the same keyframe sequence gives the same closures and the same delivery tick. Blocks the SLAM tick for the GICP time; meant for offline evaluation. |
| `flush_timeout` | double | `5.0` | Longest time `flush()` waits for queued and running registrations before a map save (s). `0` does not wait. No effect with `deterministic: true`. |
| `scan_pair_verification` | string | `"auto"` | `auto`: for flat clouds (as `covariance_model: auto`). `on`: always (untested on 3D clouds; needed for a 2D scan replicated at several heights). `off`: never. |
| `min_scan_overlap` | double | `0.85` | Scan pair: minimum share of source points with a point of the chosen keyframe scan within `submap_leaf_size`. |
| `confirmed_scan_overlap` | double | `0.90` | Scan pair: a closure at or above this is delivered alone; one below it waits for an agreeing closure of a nearby source. `<= min_scan_overlap`: every closure stands alone. |
| `pair_window` | int | `3` | Scan pair: two closures may confirm each other if their sources are at most this many keyframes apart. A held closure without a partner within this window is dropped. |
| `pair_max_translation` | double | `0.3` | Scan pair: two closures agree if, carried to one source with the graph's odometry between the sources, they differ by at most this (m) ... |
| `pair_max_rotation` | double | `3.0` | ... and this (deg). |
| `scan_pair_max_distance` | double | `1.5` | Scan pair: a keyframe's registration counts only if it puts the source within this horizontal distance of that keyframe (m). |
| `rival_overlap_ratio` | double | `0.9` | Scan pair: the closure is ambiguous, and rejected, if a keyframe `rival_min_keyframe_gap` or more places from the chosen one reaches this share of its `scan_overlap`. `<= 0` disables. |
| `rival_min_keyframe_gap` | int | `4` | Scan pair: keyframes this many places or more from the chosen one are rivals (nearer ones see the same scene). |
| `scan_pair_start_offset` | double | `0.5` | Scan pair: besides the odometry guess, GICP starts with the source at -offset / 0 / +offset along each keyframe's heading (m) ... |
| `scan_pair_start_yaw` | double | `10.0` | ... and at the guessed relative yaw -step / 0 / +step (deg): 10 starts per keyframe. |
| `pointcloud_from` | string | `""` | MapManager data key for PCL point clouds (fallback source). |
| `gicp_pointcloud_from` | string | `""` | MapManager data key for small_gicp point clouds (preferred source). |

## Notes

- Only runs while in TRACKING state.

## Mapping vs Localization

This plugin is **only loaded in mapping mode**. It is not listed in the localization config's `factor_plugins` list. In localization mode, no new factors are added to the graph, so loop closure detection is not needed.
