# Quirks of the behaviour spec: what the scan matcher and scan graph do with them

`scan_matcher_2d.cpp` and `scan_graph_2d.cpp` were written from a behaviour spec of the mapping front end. The spec lists odd behaviours of the original (Q1-Q42) and open points (U1-U5). This table says, for each, whether the new code copies it, changes it, or whether it does not apply here, and why.

Rule used: a quirk that shapes results (scores, kernels, penalties, covariances, gates, tie handling, ordering) is copied, unless [scan2d_factor.md](scan2d_factor.md) describes a deliberate difference. Undefined or memory-unsafe behaviour is never copied.

| Quirk | Decision | Why / how |
|---|---|---|
| Q1 inversion test with (0, 0, 1 + z_off) | not applicable | The plugin reads the full base ← laser rotation and orders readings counter-clockwise from the sign of its z axis and of `angle_increment` (`scanToPoints`). |
| Q2 only the readings of an inverted laser are reversed | not applicable | Each reading is placed with its own angle through the full 3D mounting, then the order is reversed when the sweep is clockwise; correct for any angle range. |
| Q3 range limits do not filter matching | changed | `scanToPoints` keeps only finite readings within [`range_min`, threshold] (and > 0), as the plugin doc describes ("usable readings", `sequential_match_minimum_points`). The matcher uses every point it is given. |
| Q4 zero and short readings become points | changed | Readings ≤ 0 or below `range_min` are dropped by `scanToPoints`. |
| Q5 default gate ignores rotation, opens at √0.8 · dmin | copied | Both keyframe gates start with this travel and time gate (doc step 1). |
| Q6 (a) gate state never refreshed | changed | The gate state lives in `ScanGraph2D`, which the plugin rebuilds for every session. |
| Q6 (b) calls 2-4 always rejected | changed | Not in the doc's gate; the existing tests need scans 2-4 to be eligible (e.g. `SequentialMatchSurvivesAnOdometryJump`). |
| Q6 (c) gate reference moves even when the second stage rejects | copied, `two_stage` only | The doc's `two_stage` spacing (every second candidate below 1 m/s) depends on it. The default gate (`keyframe_gate: slam_toolbox`) has no second stage, so nothing is rejected after the reference moved. |
| Q7 `minimum_time_interval` defaults to `transform_timeout` | not applicable | The plugin declares its own default (0.5 s). |
| Q8 fixed 3600 s rule | copied, `two_stage` only | Part of the second stage, which only `keyframe_gate: two_stage` runs. With the default gate (`slam_toolbox`) the rule does not exist: a scan needs the travel of the first stage however much time has passed. |
| Q9 travel gate on the robot pose, second stage on the sensor pose | copied, `two_stage` only | As in the spec when `keyframe_gate: two_stage` is set; it matters for an offset laser (turning in place, and by a few mm on every curve). The default gate (`slam_toolbox`) only has the first stage, on the robot pose. |
| Q10 `use_scan_matching` false | not applicable | The plugin has no such switch; it always matches. |
| Q11 both matchers built at the first scan | changed | Both matchers are built with the scan graph, and the plugin validates both configurations when it is configured (`validateGraphConfig`), so a bad loop setting fails at start-up. |
| Q12 reported covariance is the sequential one | not applicable | The plugin reports no per-scan covariance; every edge carries its own. |
| Q13 buffer compares oldest and newest only, drops at exactly the limit | copied | |
| Q14 odd window / resolution not checked | changed | Rejected at start-up with `std::invalid_argument` (the spec asks for this). |
| Q15 square kernel with non-zero corners | copied | |
| Q16 a cell at 100 is skipped, even from a neighbour's blur | copied | The drawn grid depends on point order at σ = 10 · res, as in the original. |
| Q17 culling drops the tail, works checkpoint to checkpoint, IEEE rules for non-finite points | copied | The side value uses the spec's formula form. The plugin never passes non-finite points. |
| Q18 clockwise scans are culled | not applicable | `scanToPoints` always delivers counter-clockwise order (doc: "Reading order"). `findValidPoints` itself still culls a clockwise list. |
| Q19 beam offsets through absolute coordinates | copied | Same rounding as the original near half cells. |
| Q20 divisor counts all beams | copied | Non-finite points count in the divisor and score 0. The plugin's points are all finite, so the divisor is the number of usable readings. |
| Q21 off-grid test on the flat storage index | changed | Memory-unsafe neighbour-row reads are not reproduced: a beam is off the grid when its row or column is outside, and adds 0. Rows have no padding. Differs only for beams longer than the range threshold. |
| Q22 beam offset and candidate cell rounded separately | copied | |
| Q23 rounded heading counts, lopsided widened sets | copied | Tested: the averaged heading of a no-overlap match moves by -0.000198 rad after three expansions. |
| Q24 penalties from the running pass's centre, none for responses within TOL of 0 | copied | Extension: `match(..., penalty_centre)` measures both passes from a given pose; only the border re-search uses it (doc step 3). |
| Q25 all candidates within TOL of the best are averaged | copied | |
| Q26 coarse lattice from the window corner, centre skipped when (S - 1)/2 is odd | copied | |
| Q27 `fine_search_angle_offset` is the fine step | copied | |
| Q28 positional covariance (floor before 1/best, no xy floor, θθ = 4 r_a², ~0 → 500, penalised best) | copied | |
| Q29 heading variance (raw vs penalised best, divided by the response sum, r_a² substitution, 1000 r_a² fallback) | copied | |
| Q30 sequential result always taken | changed | Doc: below `sequential_match_minimum_response` (or with fewer than `sequential_match_minimum_points` points) the keyframe keeps the prediction with a window-sized covariance; a border optimum is searched once more (`sequential_research_maximum_response`) and a result still on the border gets at least the window's variance on both position axes. |
| Q31 an existing edge is kept, the new match dropped | copied | |
| Q32 no lever-arm correction of the edge covariance | copied | |
| Q33 meeting the new scan invalidates a chain but uses up its scans | copied | |
| Q34 walk "≤ d² − TOL" vs chain "< d² + TOL" | copied | |
| Q35 near chains use `loop_match_minimum_chain_size`, fused without an edge | copied | Keyframes placed by the prediction (fallback) are not matched against near chains. |
| Q36 unweighted circular mean of headings, fusion with one entry | copied | |
| Q37 failed inversion uses the unscaled adjugate | changed | Positions are weighted with the 2 × 2 position blocks (the same result, since match covariances have no position-heading terms); an entry whose block cannot be inverted is left out. If none can, the pose is not changed. |
| Q38 last run not length-checked, a linked scan resets a run, excluded set recomputed per call | copied | |
| Q39 (a) coarse gate ">" vs fine gate "≥" | copied | |
| Q39 (b) accepted loop moves the scan even without an edge | changed | Doc: "A match that cannot be linked leaves the pose unchanged." The attempt is reported as `kUnlinked`. There is no solver run inside the front end; the plugin's ISAM2 uses the new edge. |
| Q39 (c) view point of the coarse and fine loop matches | copied | |
| Q40 solver gets the pre-fusion pose | not applicable | The plugin inserts the keyframe after process() has finished, with its final pose. |
| Q41 three parameters squared | copied | `setSlamToolboxVariances`. |
| Q42 node default of `minimum_distance_penalty` 0.05 | changed | The doc's default is 0.5 (library and shipped file value). |
| U1 non-finite point cells | changed (as the spec advises) | Non-finite points are skipped explicitly when drawing and scoring. |
| U2 culling with ±∞ readings | not applicable | The plugin never passes non-finite points; the formula form is kept anyway. |
| U3 bit-exact agreement | noted | Formulas and summation orders follow the spec; barycentres are computed as the sensor pose applied to the mean point in the sensor frame, which can differ in the last bits. |
| U4 nanosecond conversion of the time interval | noted | Stamps and the interval are compared as integer nanoseconds. The plugin passes the message stamp as an integer (`Scan::stamp_ns`); a stamp that went through double seconds first is 238 ns coarse at today's epoch, which lets scans 0.499 999 8 s apart pass a 0.5 s interval. The interval parameter is rounded to the nearest nanosecond. |
| U5 localization, lifelong, several lasers | not applicable | Single laser, mapping only, as the plugin doc states. |

## Our extensions (from scan2d_factor.md), for reference

- `keyframe_gate`: `slam_toolbox` (the default) runs the travel and time gate only, so the spec's second stage and its quirks (Q6 (c), Q8, Q9) do not apply to it. `two_stage` runs the travel and time gate, then the spec's motion gate against the last keyframe (sensor poses from odometry, `minimum_travel_distance` − TOL or `minimum_travel_heading`, or 3600 s).
- `loop_match_anti_aliasing`: the loop matcher scores against its grid max-filtered over 3 × 3 cells (half a coarse step on each side), and the coarse loop match runs the fine heading pass on that grid as well. Its position covariance then comes from a second coarse pass (addendum 1 below).
- `loop_edge_coarse_covariance`: `loopEdgeCovariance(fine, coarse)` raises the fine position variance to the coarse one along each principal axis of the coarse covariance.
- `loop_by_sensor_position`: every distance test of loop closure (graph walk, candidate runs, link to the closest chain keyframe) uses sensor positions.
- Robust kernels on loop links and graph sync are in the plugin (`noiseFor`, `applyPoses`).

## Spec addenda

| Addendum | Status | Where / why |
|---|---|---|
| 1 refined loop match with anti-aliasing | implemented | `ScanMatcher2D::match`: with `max_pool_grid` and `refine`, the pose, the response and the heading variance are the fine pass's. The position (x, y) covariance comes from one more coarse pass: same window, lattice, heading extent and step, penalty setting and penalty centre as the first, centred at the guess's position with the refined heading. The heading extent is the one the first pass ended with (widened if the heading widening ran); the extra pass is not widened again. Cross terms with the heading are zero. The variance gate of the coarse loop match and `loopEdgeCovariance` both see this block. Without `max_pool_grid` or without `refine` nothing changes. Test: `Scan2DSpec.AntiAliasedRefinedMatchTakesItsPositionSpreadAtTheRefinedHeading`. Cost: one more coarse pass per coarse loop match. |

## Checks added on top of the spec

- Range threshold (spec 1.1): `rangeThreshold()` takes `max_laser_range`, or `range_max` if that is shorter, and clips it into [`range_min`, `range_max`].
- Configuration (spec 10.2): `validateMatcherConfig` also rejects `minimum_distance_penalty` or `minimum_angle_penalty` above 1, a `coarse_angle_resolution` that is no whole multiple of `fine_search_angle_offset`, more than 3600 headings in a pass, more than 2e7 poses in the coarse pass, and a grid of more than 2^29 cells (the spec has no size limit; a 100 m range at 2 mm cells would need 10 GB).
- Edge covariances: `conditionedCovariance()` floors the eigenvalues at 1e-8 before the plugin builds the noise model, so that a singular covariance never reaches the solver. Match covariances of the spec are far above the floor.
- Empty scan (spec 5.3): the result has the three diagonal entries of the spec and zero elsewhere. The spec keeps "whatever the caller passed in" off the diagonal; here the matcher returns the covariance instead of writing into a caller's matrix, so there is nothing to keep.
