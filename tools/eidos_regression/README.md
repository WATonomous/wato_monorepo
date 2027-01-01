# eidos factor regression suite

This suite protects one design property of eidos: **adding a factor plugin to a graph must not make the graph worse.** Every plugin carries its own information, and the optimizer should be able to use it or ignore it. If adding one raises the error, the plugin is wrong, its noise model is wrong, or something it shares with others (extrinsics, time stamps, keyframing) is wrong. Each of those is a bug worth finding before it ships.

The suite replays one recorded drive through eidos in many factor configurations and checks the rule on every pair of configurations that differ by exactly one plugin:

```
error(A + plugin) <= error(A) + tolerance
```

The tolerance is the run-to-run noise. Two runs of the same configuration differ because the pose service's timing changes which keyframes get measured. In Nov 2026 two such runs differed by 0.15–0.2 m in live median, so the default tolerance is 0.2 m.

It grew out of the Nov 2026 factor ablation. The ablation measured the configurations; this suite turns that into a pass/fail rule.

## Files

| File | What it does |
|---|---|
| `suite.py` | The configurations and the edges the rule checks. `suite.py list` prints them; `suite.py write` writes `bags/eidos_regression/{params/, runs.tsv, suite.json}`. |
| `run_suite.sh` | Runs the configurations one after another through `tools/eidos_visual_eval.sh`, then runs `check.py`. |
| `check.py` | Scores every configuration's run against the INS (`tools/eidos_visual_eval.py`'s ablation metrics) and applies the rule. Exit status 1 if an edge fails. |

## The drive and the configurations

- **The drive:** July 7 2026, `bags/jul7_2026_07_07/sensors_2026_07_07-23_01_24_2_with_eidos.mcap`. It is 306 s and 3.1 km, parked for the first 31 s, with 8 panorama cameras, the Velodyne `lidar_cc` and the Novatel INS.
- **Extrinsics:** every run replays the corrected static TF `tf/jul7_fixed.yaml` (`TF_STATIC`; the bag's static TF with the overrides in `tf/jul7_overrides.yaml`) instead of the bag's.
- **Reference:** the INS (`/novatel/oem7/odom`). It is single-point GNSS blended with the INS, so about 1 m absolute and much better over seconds.

There are two keyframe sources. A configuration is a keyframe source plus a set of plugins:

| Keyframes | Plugins that can be added | Notes |
|---|---|---|
| `camera`: `MultiViewOdometryFactor` in create mode | `cam` (its factors; without it the keyframes are made in shadow mode), `imu`, `gps` | MapAnything with 8 cameras, lidar depth and bias states. Variants `nobias`, `nodepth` and `plain` are reported, not checked. |
| `liso`: `LisoFactor`, with `reacquire.gap: 1.0` | `cam` (`MultiViewOdometryFactor` in latch mode), `imu`, `gps` | The full lattice of {cam, imu, gps}. The variant `noreacquire` is reported, not checked. |

Outages are simulated with `tools/outage_relay.py`. Both use the window 130–200 s after the bag start: 700 m, an 80° turn, slowing to a crawl.

- `out_*`: no GPS for `gps_factor`. Camera keyframing keeps its GPS timing, so keyframes do not change.
- `lout_*`: no lidar for LISO and for the camera plugin's depth.

GPS fixes are thinned to one per 20 m (`gps_factor.min_radius`) in every configuration.

`suite.py list` prints the 25 configurations and 22 checked edges. Configuration names are the ablation's (`abl_<name>`), so the ablation's runs can stand in for configurations not yet rerun (see below).

## Running it

Prerequisites, all on the eval host:

1. `./watod -m world_modeling:dev -m perception:dev up`.
2. In the world_modeling container: `colcon build --packages-up-to eidos eidos_transform wato_lifecycle_manager`.
3. In the perception container: `colcon build --packages-up-to map_anything`, after `docker cp`-ing `src/world_modeling/eidos_msgs/.` into `/ws/src/eidos_msgs/`. The perception image copies `eidos_msgs` at build time, and with mismatched types the service calls hang silently.
4. The MapAnything checkpoint `facebook/map-anything` (CC-BY-NC) in `models/map_anything`.

Then:

```bash
python3 tools/eidos_regression/suite.py write        # params for the current code
tools/eidos_regression/run_suite.sh                  # all configurations, then the check
tools/eidos_regression/run_suite.sh liso_cam_imu_gps lout_liso_cam_imu_gps   # only some
python3 tools/eidos_regression/check.py              # check again without running
```

- **Run names:** runs land in `bags/eidos_visual_eval/<PREFIX><config>` (default `reg_`). A run that saved a map is not repeated; delete its directory to rerun it.
- **Stand-ins:** `check.py` uses `reg_<config>` if it exists, else `abl_<config>` (`--prefix`, `STAND_INS=""` for none).
- **Duration:** each run plays the 306 s drive at 0.2× (camera factors with depth: a pose request takes about 1.05 s), 0.3× (camera without depth) or 0.5× (LISO only). That is 27, 19 or 12 minutes plus about 2 minutes of start-up. The whole suite takes about 7 hours.
- **Sharing the harness:** the harness is single-tenant. `run_suite.sh` waits while another `eidos_visual_eval.sh` runs, while `bags/eidos_regression/PAUSE` exists, or while the load average is above 14. A loaded CPU slows the pose service and thins the camera keyframes, which changes the result.

## What is measured

Every run is scored against the INS after one rigid alignment fitted on its final keyframes. A constant INS time offset and an INS-to-body rotation are fitted first.

The time offset belongs to the recording, so `check.py` fits it once, on a run without the camera (`--offset-from`, default `liso_imu_gps`), and uses it for every run. Until 2026-12-25 it was fitted per run (`--offset-per-run` does that still). A camera factor that changes the step lengths a little then moved the offset: on the 2026-12-24 runs `liso_cam_imu_gps` got -70 ms and `liso_imu_gps` -25 ms. The edge between them failed on that difference alone (final ATE 0.41 -> 0.67 m); with the shared offset it is 0.41 -> 0.41 m. No edge that passed before fails with the shared offset. The numbers in the tables below are from the per-run fit.

**Checked by the rule** (tolerance per metric, `--tolerance live_median=0.2,final_ate_rmse=0.2`):

| Metric | Meaning |
|---|---|
| `live_median` | Median position error of the pose eidos published when each keyframe was first optimized: what a consumer saw at the time. |
| `final_ate_rmse` | RMS position error of the final (fully optimized) keyframes: the quality of the map. |

**Reported, not checked:** live p95 and max, 1 km drift, keyframe step error, and these outage metrics:

| Metric | Meaning |
|---|---|
| `outage_130_200_states` | Number of states inside the window. |
| `outage_130_200_max_gap_s` | Longest time between consecutive states from 30 s before to 30 s after the window. |
| `outage_130_200_stale_max` | Worst error of the held pose, from the window's start to 20 s after its end. The held pose is the newest state's live position, carried at the last two states' velocity for at most 1 s, then held. At 10 Hz this sees stretches without states, which the keyframe-time live error cannot. |
| `outage_130_200_stale_after` | Median held-pose error 10–20 s after the window: did the graph recover? |
| `reacquisitions` | How often LISO re-acquired, from `eidos.log`. |
| `camera_own_keyframes` | Keyframes the latched camera plugin made itself, from `eidos.log`. |

**LISO after a lidar outage** (`--liso-back`, 5 s): in every `lout_*` configuration LISO must make a state again within 5 s of the scans' return. The errors above do not notice when it never does, because the camera carries the graph alone. That happened until 2026-12-25: with the latched camera, LISO's submap was rebuilt around the camera's own keyframes, which have no LiDAR cloud, came out empty, and LISO stayed off for the rest of the drive (`lout_liso_cam_imu_gps`, `test_liso_submap`). `noreacquire` is reported, not checked.

## Verdicts

| Verdict | When |
|---|---|
| PASS | Every checked metric holds the rule. |
| FAIL | A checked metric rose by more than its tolerance; or the run with the plugin crashed (no saved map); or it covered less than 95 % of the drive (eidos hung or died part way). |
| SKIP | A run of either configuration is missing. Reported; does not fail the check. |
| NOT JUDGED | The base run crashed or is incomplete, and the run with the plugin is whole: there is nothing to compare with. Does not fail the check. |

Until 2026-12-25 such an edge counted as PASS. The rule was changed after the runs of that day.

## Test plan

### Phase 1: smoke test of the latched camera factor and LISO re-acquire

**Goal:** the new code paths run end to end before hours of runs are spent.

**Status:** done 2026-11-21.

The run `smoke_lout_liso_cam_imu_gps` played 0–80 s at 0.2× with the lidar cut at 45–60 s.

**Pass criteria and outcome:**

- Latched factors on LISO states: met, 76 states latched and measured with lidar depth.
- Own keyframes start within a second of the cut: met, first at 45.4 s; 46 in all, none dropped.
- LISO re-acquires once and tracks after: met, re-acquired 15.1 s after the last match from a 0.94 s old graph pose, then BetweenFactors again.
- No out-of-order states (`not after the previous one`) and no gtsam exception: met.

Result: final ATE 0.44 m; live max in the outage 2.34 m.

### Phase 2: what was asked for

**Goal:** the camera factor latched to LISO in LISO+IMU+GPS, and the lidar outage.

| Run | Question it answers |
|---|---|
| `liso_cam_imu_gps` | Does the latched camera factor help or hurt LISO+IMU+GPS? Edge from `liso_imu_gps`. |
| `lout_liso_imu_gps` | LISO+IMU+GPS with the lidar out for 70 s and re-acquire on. With nothing to make states during the outage, the graph stalls for 70 s. |
| `lout_liso_cam_imu_gps` | The same with the latched camera: its own keyframes carry the graph through the outage. Edge from `lout_liso_imu_gps`. |
| `lout_liso_imu_gps_noreacquire` | Today's LISO: does it ever recover after the outage? Variant of `lout_liso_imu_gps`. |
| `lout_liso_gps` | Base of the edge `+imu` under the lidar outage. |

**Acceptance criteria:**

- The two edges pass.
- In `lout_liso_cam_imu_gps`: about 140 states in the window (one per 5 m of 700 m), `max_gap_s` about 1 s, `stale_max` below 5 m, and `stale_after` back at the no-outage level (about 0.6 m).
- In `lout_liso_imu_gps`: `reacquisitions` = 1 and `stale_after` back to normal.

**Status:** done 2026-11-21. Both edges pass.

| Run | live median | final ATE | live max | outage: states / max gap / held-pose max | LISO re-acq. / own cam kf |
|---|---|---|---|---|---|
| `liso_imu_gps` (stand-in `abl_`) | 0.61 | 0.41 | 1.32 | no outage | 0 / - |
| `liso_cam_imu_gps` | 0.62 | 0.37 | 1.16 | no outage | 0 / 0 |
| `lout_liso_gps` | 0.51 | 0.42 | 23.09 | 0 / 70.3 s / 663 m | 1 / - |
| `lout_liso_imu_gps` | 0.57 | 0.37 | 23.29 | 0 / 70.4 s / 663 m | 2 / - |
| `lout_liso_cam_imu_gps` | 0.60 | 0.44 | 2.35 | 149 / 1.7 s / 5.86 m | 1 / 149 |
| `lout_liso_imu_gps_noreacquire` | 8.00 | 86.78 | 619 | 0 / 79.6 s / 1567 m | 0 / - (stopped at 2.2 km) |

Errors are in m against the INS.

Edges:
- `liso_imu_gps` + cam: live median +0.01 m, final ATE −0.04 m.
- `lout_liso_imu_gps` + cam: +0.03 m and +0.08 m.
- `lout_liso_gps` + imu: +0.05 m and −0.06 m.

Against the criteria:
- **Latched camera through the outage:** 149 states in the window, met. The max gap is 1.7 s, against about 1 s. The held-pose max is 5.86 m, against below 5 m: the first own keyframe needs `fallback_distance` (10 m) of travel, then a measurement. The live error in the outage stays under 2.35 m, and the final ATE ends 0.07 m above the no-outage run.
- **LISO re-acquires after the outage:** met in both LISO-only runs. The first three keyframes after it reach 7.9, 15.4 and 23.5 m live error before GPS pins the heading. After 70 s without states, the re-acquire prior keeps the old heading with a 1.5 rad sigma, and one GPS fix does not give heading. A full-pose re-acquire, e.g. through `GpsIcpRelocalization` against the map, would remove this; not done.
- `lout_liso_imu_gps` re-acquired a second time after a 1.01 s GICP failure streak at 2.2 km, with no harm (final ATE 0.37 m). `reacquire.gap: 1.0` is close to normal failure streaks.
- **Without re-acquire,** LISO never recovers after the outage: the run stops at 2.2 km with a final ATE of 87 m. Re-acquire is needed.

**Repeated 2026-12-25** (C++ pose service, 0.5x, shared INS time offset; the first four rows on the build with the LISO fix):

| Run | live median | final ATE | live max | outage: states / max gap / held-pose max | LISO re-acq. / own cam kf | LISO back after |
|---|---|---|---|---|---|---|
| `lout_liso_cam_imu_gps` | 0.61 | 0.47 | 2.18 | 150 / 1.7 s / 5.89 m | 1 / 150 | 0.0 s |
| `lout_liso_imu_gps` | 0.53 | 0.37 | 1.19 | 0 / 70.4 s / 663 m | 1 / - | 0.0 s |
| `liso_cam_imu_gps` | 0.62 | 0.42 | 1.17 | no outage | 0 / 0 | |
| `liso_gps` | 0.47 | 0.35 | 1.05 | no outage | 0 / - | |
| `liso_imu_gps` | 0.58 | 0.41 | 1.42 | no outage | 0 / - | |
| `lout_liso_gps` | 0.51 | 0.34 | 1.15 | 0 / 70.6 s / 663 m | 1 / - | 0.0 s |
| `lout_liso_cam_imu_gps` before the fix | 0.60 | 0.43 | 2.27 | 150 / 1.2 s / 4.08 m | 0 / 357 | never |

The other configurations, same day and settings. Every row with `imu` here and above is from before the changes of 2027-01-01 to the IMU factor's noise, buffer and velocity prior and to LISO's heading variance:

| Run | live median | final ATE | live max |
|---|---|---|---|
| `cam_imu_gps` | 0.58 | 0.43 | 1.93 |
| `imu_gps` | 0.47 | 0.39 | 12.13 |
| `cam_imu` | 21.51 | 17.64 | 84.76 |
| `cam_gps` | 1.39 | 0.60 | 4.07 |
| `out_cam_imu_gps` | 0.69 | 1.11 | 12.69 |
| `out_imu_gps` | 0.82 | 1.03 | 51.24 |
| `liso` | 3.13 | 3.68 | 7.82 |
| `liso_imu` | 50.81 | 17.38 | 148.87 |
| `liso_cam` | 97.48 | 135.45 | 348.95 |
| `liso_cam_gps` | 0.93 | 0.50 | 2.82 |
| `liso_cam_imu` | 35.29 | 23.72 | 70.99 |
| `out_liso_gps` | 0.57 | 1.29 | 2.97 |
| `out_liso_imu_gps` | 0.67 | 0.86 | 6.31 |
| `out_liso_cam_imu_gps` | 0.66 | 0.69 | 6.54 |
| `imu` | eidos stopped after 213 s (see Known failures) | | |

**All 22 edges: 16 pass, 4 fail, 2 are not judged,** the same ones with either way of fitting the time offset. The two (`imu` + gps, `imu` + cam) have no base to compare with, because `imu` crashed. They counted as passed when the runs were scored; the rule was changed afterwards. The four failures are under Known failures. With GPS and IMU next to LISO, the camera passes, with and without an outage.

**Bugs the test found, both fixed:**
- **The runner put the lidar window into the GPS-outage slot.** Bash `read` with a tab IFS merges empty fields. `runs.tsv` now writes `-`.
- **ImuFactor bridged the 70 s outage with one CombinedImuFactor built from its last 40 s of samples.** Its buffer held 5000 samples then (`max_buffer` is 120000 now). The factor turned the first state after the outage 72° from LISO+GPS, and `lout_liso_gps` + imu failed (final ATE 0.42 → 0.95 m). ImuFactor now starts a new chain when the data has a hole longer than `max_data_gap` (1 s; see `docs/plugins/factors/imu_factor.md`). No other run had a hole over 1 s.

### Phase 3: the noise floor

The 0.2 m tolerance rests on one pair of runs and on `live_median` only. Before the rule gates anything, measure it properly:

1. Run three twins each of `liso_imu_gps` (12 min each), `cam_imu_gps` and `liso_cam_imu_gps` (27 min each). Use `PREFIX=twin1_`, `twin2_` and `twin3_`; about 3.3 h.
2. For each metric, take the largest difference between twins (with four runs per configuration counting `reg_`) over the three configurations.
3. Set that metric's tolerance to this, rounded up to 0.05 m, and to at least 0.15 m. Put the result in `check.py`'s `DEFAULT_TOLERANCE` with the date.
4. Decide whether `final_ate_rmse` stays gated or becomes reported only. It should stay gated only if its twin spread is below about 0.3 m.

### Phase 4: the whole suite on current code

1. `STAND_INS="" tools/eidos_regression/run_suite.sh`: about 7 h, no ablation stand-ins.
2. Read `bags/eidos_regression/check.txt`. Each failure must either be fixed or explained in the Known failures table below.
3. Also check that the create-mode refactor of `MultiViewOdometryFactor` (2026-11-21) changed nothing: `reg_cam_imu_gps` against `abl_cam_imu_gps`, within the noise floor.

### Phase 5: keeping it a regression test

**When to run:**

- **Every change to eidos core, a factor plugin, `eidos_slam.yaml`, the URDF extrinsics or the map_anything server:** run the configurations that contain the changed plugin, plus their edges' bases. `suite.py list` shows which.
- **Before a release or a merge to main:** run the whole suite.

**Adding a plugin to the suite:**

1. Give it a short name in `PLUGIN_ORDER`.
2. Build its parameters in `liso_params` / `camera_params`.
3. Add every configuration "existing config + new plugin" to `CONFIGS`. The edges follow by themselves.

**Adding a second drive:**

The May 30 two-lap bag (`recording_20260530_144049`, 3 front cameras) has same-direction revisits for loop closure. MapAnything's bias also has the opposite sign there (+3.8 % long, against −3.7 % short on July 7). Without it, the suite cannot catch a plugin that only works on one bag. Adding it needs `suite.py` to take the bag and camera set per configuration.

## Known failures

| Edge | Since | Cause |
|---|---|---|
| `liso` + imu → `liso_imu` (live median 3.22 → 50.18 m, final ATE 3.95 → 17.67 m) | Nov 2026 ablation | `base_footprint`←`imu_link` yaw in the TF is +1.23°; the data says about −0.5°. The optimizer turns the 1.7° misalignment into gyro z bias, and without GPS nothing corrects the heading. Found 2026-11-21, not fixed: needs the URDF IMU yaw (or a looser gyro-bias prior / tighter LISO yaw sigma). With GPS (`liso_gps` + imu) the edge passes. |
| `liso` + cam → `liso_cam` (live median 3.13 → 97.48 m, final ATE 3.68 → 135.45 m) | first run 2026-12-25 | MapAnything turns 0.13° per step too far to one side on this drive, 76° over the 3 km. Its yaw sigma (0.008 rad) is a quarter of LISO's (0.032 rad), so the graph follows the camera (70°). The bias states that would absorb this need the IMU and are off here. Do not latch the camera to LISO without IMU and GPS. |
| `liso_gps` + cam → `liso_cam_gps` (live median 0.47 → 0.93 m; final ATE 0.35 → 0.50 m is within the tolerance) | first run 2026-12-25 | The same yaw error (82° summed), without bias states; GPS pulls the graph back, but late. With the IMU as well (`liso_cam_imu_gps`) the live median is 0.62 m. |
| `liso_imu` + cam → `liso_cam_imu` (final ATE 17.38 → 23.72 m; live median improves, 50.81 → 35.29 m) | first run 2026-12-25 | The base is already wrong by the IMU yaw above. How much of the rest is the camera's yaw error was not separated. |

The `camera` keyframed `imu` run (IMU-only states) crashes: an IndeterminantLinearSystem at 178 s in November 2026 and at 213 s on 2026-12-25, from an uncompensated 0.022 m/s² gravity mismatch. It is the base of two edges, which are therefore not judged.

## Limitations

- **One drive.** See phase 5.
- **Keyframe-time live error.** `live_median` is sampled at keyframes. A configuration that makes no states during an outage is not penalized by it; the held-pose metrics show that instead.
- **Playback rate matters.** A camera run that cannot keep up measures fewer keyframes, and its result changes. The rates in `suite.py` keep up on an RTX 4090 with the CPU unloaded.
- **No GPU or CPU isolation.** Another job on the host (a training run, a 24-worker ingest) slows the pose service. The runner waits for low load but cannot see GPU contention.
