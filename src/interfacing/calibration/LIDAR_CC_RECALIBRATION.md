# lidar_cc (VLS-128) recalibration runbook

The center roof lidar `lidar_cc` is now a VLS-128. It replaced the VLP-32C on 2026-11-22 and was bolted on without calibration. Every node that puts lidar points into `base_link` uses its extrinsics, and LISO/eidos also uses `lidar_cc → imu_link`. A 1° yaw error moves a point about 0.9 m at 50 m. A wrong `lidar_cc → imu_link` stops eidos from tracking.

This runbook covers what to record, what to run, where to run it, and where each result goes. The sensor set is the 8 pano cameras, `lidar_cc`, the Novatel GPS/INS and CAN. The mirror lidars `lidar_ne` / `lidar_nw` are not used for now: `record_session.sh` does not launch them, and their calibration is skipped.

## Current state (2026-11-29)

| Transform | Where it lives | Status |
|---|---|---|
| `base_link → lidar_cc` | `eve_description/urdf/eve_roof_mount.xacro`, joint `lidar_cc_mount_yaw` | Measured in PR #629 on the 2026-11-24 12:49 drive: roll 0.01°, pitch 0.71°, yaw −45.74°. The 18:06 drive agrees within 0.2°. Roll is limited by road camber. The translation was not measured (nominal `0 0 0.35`). |
| `lidar_cc → imu_link` | `eve_description/urdf/eve_kia_soul_ev.xacro`, `imu_xyz` / `imu_rpy` | Not measured against the VLS-128. PR #629 re-derived it so that the IMU kept its old `base_link` pose. |
| `lidar_cc → lidar_ne / lidar_nw` | `eve_kia_soul_ev.xacro`, mirror mount origins | Skipped: the mirror lidars are not used yet. Re-derived in PR #629, not measured. |
| Cameras | children of `base_link` | Not affected by a lidar recalibration. |

## Checklist

- [ ] 0. Get the calibration tools: branch `bzheng/vls128_calib_tools`.
- [ ] 1. Bring up the drivers and check the sensors.
- [ ] 2. Record two takes: straights and figure-8s.
- [ ] 3. Measure `base_link → lidar_cc` (host).
- [ ] 4. If it changed, write it into the URDF (host).
- [ ] 5. Calibrate `lidar_cc → imu_link` (container).
- [ ] 6. ~~Calibrate the mirror lidars~~ (skipped for now, see the end).
- [ ] 7. Rebuild and verify.
- [ ] 8. Open a PR with the new values and the measurement numbers.

## Conventions used below

**Host** means a shell on eve in the repo. Run this block in every new host terminal:

```bash
cd ~/brianzheng/wato_monorepo
export BAG_DIRECTORY=/mnt/data/bags   # record_session.sh uses this too
C=$(. ./watod-config.sh; . ./watod-config.local.sh 2>/dev/null; echo "${COMPOSE_PROJECT_NAME:-watod_$USER}")-interfacing_bringup_dev-1
echo $C                               # e.g. watod_bzheng-interfacing_bringup_dev-1
```

**Container** means a shell in the interfacing dev container. `docker exec` skips the entrypoint, so source ROS yourself:

```bash
docker exec -it $C bash
source /opt/ros/$ROS_DISTRO/setup.bash && source /ws/install/setup.bash
```

The container only mounts `src/interfacing` (at `/ws/src/interfacing`) and `$BAG_DIRECTORY` (at `/ws/bags`). So `tools/` scripts run on the host, and the bags live in `/mnt/data/bags` on the host, which is `/ws/bags` in the container. Write any output you want to keep under `/ws/bags`. Everything else in the container is lost when it is recreated.

## 0. Get the calibration tools

**What:** branch `bzheng/vls128_calib_tools` adds `tools/lidar_extrinsic/` and fixes the lidar-IMU calibrator. It also makes `record_session.sh` launch exactly the 8 pano cameras and `lidar_cc`.

**Why:** on `main`:

- the lidar-IMU calibrator reads `imu/data`, which has gravity removed;
- the calibrator drops most IMU messages and cannot keep up with VLS-128 clouds;
- Ctrl+C does not stop it, and it crashes on exit;
- its seeded mode (`skip_init`, which every iterative pass after the first uses) applied the extrinsic twice and assumed the first lidar frame is level, so those passes were invalid;
- it never wrote its result file;
- its iterative script holds VLP-32C values;
- `record_session.sh` launches only 6 pano cameras and both mirror lidars.

```bash
git switch bzheng/vls128_calib_tools   # or main, once it is merged
```

## 1. Bring up the drivers

**What:** starts the interfacing drivers (GPS/INS, `lidar_cc`, CAN, TF) and the 8 pano cameras in the dev containers, without recording. It does not start the mirror lidars, the lidar aggregator or the lower cameras.

**Why:** both takes in step 2 need `lidar_cc`, the INS solution and the raw IMU.

The sensors accept one driver stack at a time. First check that nobody else's stack is running:

```bash
docker ps --format '{{.Names}}' | grep -E '(perception|interfacing)_bringup' | grep -v "^${C%-interfacing_bringup_dev-1}-"
```

If this prints anything, `record_session.sh up` refuses to start ("Another stack is running sensor drivers"). Ask that container's owner to stop it; do not stop someone else's containers. On 2026-11-29 `ryanl26-interfacing_bringup_dev-1` and `ryanl26-perception_bringup_dev-1` were running.

Host:

```bash
./record_session.sh up       # starts infrastructure + drivers, builds the workspace (no recording)
./record_session.sh status   # publish rates of the used sensors, and a check that the unused ones are silent
```

`status` should show about 20 Hz for each of the 8 cameras, about 10 Hz for `/lidar_cc/velodyne_points`, rates for the INS, the raw IMU and CAN (these need the car on), and "all silent" for the mirror lidars and lower cameras. After the car is powered on, the sensor rack takes about a minute to boot.

## 2. Record the calibration takes

**What:** two takes with `record_session.sh record`. It records the `pano_cameras_lidar_cc` profile: 8 cameras, `lidar_cc`, the Novatel topics (including `inspva` and `imu/data_raw`), CAN and TF.

**Why:**

- Step 3 needs straight driving, since it reads the direction of travel.
- Step 5 needs rotation about all three axes.

Keep the figure-8 take short: the step 5 iterative script replays the whole take for every pass.

Host, with the step 1 stack still up. Each command first checks that the 8 cameras, `lidar_cc`, the INS, the raw IMU and CAN are publishing, then records until Ctrl+C. Bags land in `/mnt/data/bags/<take>_<timestamp>/`:

```bash
TAKE_NAME=lidar_calib_straight ./record_session.sh record
TAKE_NAME=lidar_calib_fig8 ./record_session.sh record
```

| Take | How to drive | Length |
|---|---|---|
| `lidar_calib_straight` | Straight streets above 8 m/s (30 km/h), several streets, both directions. A scan pair 0.4 s apart is used only if the heading changes less than 0.2° between them. | 3+ min of straights (3.6 min gave 60 pairs) |
| `lidar_calib_fig8` | Figure-8s and S-curves in an empty lot. Roll and pitch are the hard part for a car: add hard braking and accelerating, speed bumps and ramps. A normal city drive reached only 19% roll / 18% pitch excitation. | 3–5 min; see the live check in step 5 |

## 3. Measure base_link → lidar_cc

**What:** `lidar_vehicle_extrinsic_v2.py` fits the road plane (roll and pitch) and the direction of travel (yaw and pitch) in the lidar frame. The INS fixes the distance between scans. The direction is searched over the full circle, and the scans are deskewed. It prints the measured `base_link → lidar_cc` next to the one recorded in the bag's `/tf_static`.

**Why:** this is the lidar mount itself. The search does not start from the recorded TF, so it works when the mount is far off. The old v1 script returned −6° for a true −45.7°.

Host (needs `rosbags`, `numpy` and `scipy`, already on eve; takes 3–8 minutes):

```bash
B=$(ls -d /mnt/data/bags/lidar_calib_straight_* | tail -1); echo $B   # newest straight take
python3 tools/lidar_extrinsic/lidar_vehicle_extrinsic_v2.py $B --out $B.v2.npz
```

Read the result:

- **`to use` row:** the values to put in the URDF. Roll and yaw are as measured; pitch is the travel elevation in the lidar xy-plane, as in PR #629. Roll is biased by road camber.
- **Good fit:** per-pair std about 0.2–0.5°, bootstrap std of the median about 0.1° or less, the four "per-quarter" medians agree, and the stage 0 minimum is well below the next-best direction.
- **Height check:** "lidar height" should be near the URDF 2.11 m. Nov 24 gave 2.04–2.09 m.
- **Last line:** the step 4 command with these values filled in.

**Decision:** if every value in the `to use - recorded` row is below about 0.2°, keep the current values and skip step 4. The two Nov 24 drives agree with PR #629 to that level.

## 4. Write it into the URDF

**What:** `rederive_lidar_children.py` sets the new `lidar_cc` rotation and re-expresses `imu_link` and both mirror mounts so their `base_link` poses do not change. With `--write` it edits both xacros, and also keeps the `lidar_lidar_calib` initial guesses equal to the mirror origins.

**Why:** `imu_link` and the mirror mounts are children of `lidar_cc` in the URDF. A change to the `lidar_cc` joint alone would move them too.

Host. Paste the command that step 3 printed on its last line (a dry run), check the table, then run it again with `--write`:

```bash
python3 tools/lidar_extrinsic/rederive_lidar_children.py <roll> <pitch> <yaw>           # as printed by step 3
python3 tools/lidar_extrinsic/rederive_lidar_children.py <roll> <pitch> <yaw> --write   # edit the files
git diff src/interfacing/eve_description src/interfacing/calibration
```

Step 5 then replaces the IMU joint with a measured value.

## 5. Calibrate lidar_cc → imu_link

**What:** `li_init` (LI-Init) runs lidar-only odometry and matches its rotation against the IMU gyro. It estimates the lidar-IMU rotation, translation and time lag, then refines them for 60 s with lidar-inertial odometry. The iterative script repeats it to get a mean and a spread.

**Why:** the current IMU joint was never measured against the VLS-128. LISO uses this transform for gravity and IMU integration.

**The config reads `/novatel/oem7/imu/data_raw`.** `imu/data` has no gravity, and LI-Init needs gravity. `data_raw` is in the IMU's own axes (`imu_link = Rz(-90°) · data_raw`), so what `li_init` prints as "imu" is that raw frame. Convert it before you use it; the iterative script converts its recommended line for you.

`record_session.sh up` already built everything. Only after editing `lidar_imu_calib/config/velodyne.yaml`, rebuild in the container (the node reads the installed copy):

```bash
cd /ws && colcon build --base-paths src --packages-select lidar_imu_calib --cmake-args -DCMAKE_BUILD_TYPE=Release
source /ws/install/setup.bash
```

**Live check while recording the figure-8 take** (recommended). Run this in a container shell while you drive. The `[Initialization] Rotation around Lidar X / Y / Z Axis` bars show how much excitation the drive has collected; keep driving until all three reach 100%. It then initializes, refines for 60 s and prints `[Final Result]`, which is already a usable single-run result:

```bash
ros2 run lidar_imu_calib li_init --ros-args \
  --params-file /ws/install/lidar_imu_calib/share/lidar_imu_calib/config/velodyne.yaml
```

**Stop the live drivers before any replay below.** They publish the same `/lidar_cc/velodyne_points` and `/novatel/oem7/imu/data_raw` topics in the same ROS domain, so with the car on, li_init would get live and bag data mixed together. Host:

```bash
docker exec $C pkill -INT -f "[i]nterfacing_bringup interfacing.launch"
docker exec $C bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash; ros2 topic info /lidar_cc/velodyne_points'   # Publisher count: 0
```

`./record_session.sh up` starts them again later.

**Single run from the bag** (two container shells):

```bash
# shell 1
ros2 run lidar_imu_calib li_init --ros-args \
  --params-file /ws/install/lidar_imu_calib/share/lidar_imu_calib/config/velodyne.yaml
# shell 2
ros2 bag play $(ls -d /ws/bags/lidar_calib_fig8_* | tail -1) --rate 0.75 \
  --topics /lidar_cc/velodyne_points /novatel/oem7/imu/data_raw
```

What you see in shell 1:

- At the start, "`... doesn't exist`" (an optional debug file) and one "`LI-Init not ready, no points stored.`" are normal.
- Then "`Movement detected, data accumulation starts`" and the three excitation bars.
- Then "`Data accumulation finished`", the initialization result, a refinement progress bar, and `[Final Result]`.

When `[Final Result]` is printed, stop the node with Ctrl+C. If the bag ends with a bar below 100%, the take did not have enough motion. Stopping then prints "Online refinement not finished yet" with zeros, and the result is not valid.

Take the `parent=lidar_link, child=imu_link` xyz/rpy and convert the rpy on the host (replace `ROLL,PITCH,YAW`; translation stays the same):

```bash
python3 -c "from scipy.spatial.transform import Rotation as R; print((R.from_euler('xyz',[ROLL,PITCH,YAW])*R.from_euler('z',90,degrees=True)).as_euler('xyz'))"
```

**Iterative** (recommended for the final value). Container; run it in `tmux` or `screen`. Each pass replays the whole take at 0.75x plus up to 5 min of refinement, so 20 passes of a 4 min take run for about 3 h:

```bash
OUT_DIR=/ws/bags/lidar_imu_calib_$(date +%Y%m%d_%H%M%S) \
  /ws/src/interfacing/calibration/lidar_imu_calib/scripts/iterative_calibration.sh 20 $(ls -d /ws/bags/lidar_calib_fig8_* | tail -1)
```

- Pass 1 runs the full LI-Init. Each later pass starts from the previous result, time lag included.
- Passes that did not finish are skipped, and their logs are kept in `$OUT_DIR/logs`. If every pass is skipped, the script ends with "No results": the take needs more roll/pitch motion.
- To skip the full init on pass 1, add `INIT_RPY="r p y" INIT_XYZ="x y z" INIT_LAG=t` before the command, using a single run's `parent=imu_link, child=lidar_link` line and time lag. If the full init never finishes on your take (a car rarely gives enough roll/pitch), seed with the current URDF instead: `INIT_RPY="0.006761 0.019464 0.751072" INIT_XYZ="-0.114752 1.021411 1.275485" INIT_LAG=-0.0055`. These are the URDF `imu_xyz`/`imu_rpy` in li_init's raw IMU axes; the lag is from a forced init on the Nov 24 drive.
- Start each take with the car parked for at least 7 s. The seeded passes (`skip_init`) take gravity and the gyro bias from the IMU at rest before the car moves, and print `IMU before the movement: ... -> at rest`. If it says `not at rest`, they fall back to a level first frame, which was 2.2° off on Nov 24.
- The summary skips the first passes (up to 10) as burn-in. Good result: rotation std < 0.5°, translation std < 1 cm, time lag std < 5 ms.
- Use the "Recommended URDF" line. It is already in `imu_link` axes.

**Sanity check:** if the IMU has not moved, expect about xyz `-0.588 -0.834 -1.282`, rpy `-0.019 -0.008 0.820` (yaw ≈ +47°). A raw single-run yaw is about −43° before conversion. A result far from this means the IMU moved or the run failed.

**How far to trust it (tested 2026-11-29 on the Nov 24 12:49 drive):**

- **Translation:** not observable from a car drive. During a 10 min refinement it drifted from z 1.28 to 2.8 m, and a forced full init was 0.6 m off. Keep the URDF `imu_xyz`, and ignore the translation columns of the summary.
- **Rotation:** the URDF seed and a seed 2°/2°/3° off converge to the same estimate. That estimate still moves by about ±1° (std 0.5–0.7°) as the drive goes on, so a single 60 s run is only good to about 1°. Use the mean of many passes. A lever arm 0.35 m wrong shifts roll by about 1.3°.
- **Yaw cross-check without the lidar:** on straight driving, the raw IMU's longitudinal acceleration gives the IMU yaw relative to the direction of travel: −0.13° ± 0.29° on Nov 24. INS azimuth minus course gives −0.4°. The URDF chain gives +1.24° (`base_link → lidar_cc` yaw −45.74 plus `imu_rpy` yaw 46.98). This suggests the URDF IMU yaw is about 1.5° too large, i.e. `lidar_cc → imu_link` yaw ≈ 45.4°. Compare your li_init yaw with this before applying it.

**Apply:** put the values in `imu_xyz` / `imu_rpy` of `xacro:roof_mount` in `src/interfacing/eve_description/urdf/eve_kia_soul_ev.xacro`.

## 7. Rebuild and verify

**What:** regenerate the URDF, restart the drivers so `robot_state_publisher` loads it, and check the result.

**Why:** the xacro only becomes `/tf_static` after `eve_description` is rebuilt and relaunched.

Host, restart the drivers (`up` rebuilds the workspace, including the URDF):

```bash
./record_session.sh down && ./record_session.sh up
```

Container:

```bash
check_urdf /ws/install/eve_description/share/eve_description/urdf/eve_kia_soul_ev.urdf | head -3
ros2 run tf2_ros tf2_echo base_link lidar_cc     # rpy must match the new joint; Ctrl+C to stop
ros2 run tf2_ros tf2_echo lidar_cc imu_link
```

Checks:

1. **Re-measure:** record a new short straight take (`TAKE_NAME=lidar_calib_check ./record_session.sh record`). Rerun step 3 on it with `B=$(ls -d /mnt/data/bags/lidar_calib_check_* | tail -1)`. Every value in `to use - recorded` should be below about 0.2°.
2. **Ground:** in Foxglove, show `/lidar_cc/velodyne_points` in fixed frame `base_link` while parked on level ground. The road must be flat and level.

## 8. Open a PR

**What:** commit the xacro changes with the numbers that justify them.

**Why:** the next person needs to know how each value was measured and how good it is.

Include in the PR description:

- the take names;
- the step 3 output (`to use` vs recorded, per-pair std, quarters);
- the step 5 summary table;
- the step 7 checks.

PR #629 is an example. Push over HTTPS on eve (no SSH key there):

```bash
git -c remote.origin.pushurl=https://github.com/WATonomous/wato_monorepo.git \
    -c credential.helper='!gh auth git-credential' push --set-upstream origin <branch>
```

## Skipped for now: the mirror lidars

`lidar_ne` / `lidar_nw` are not used yet, so `record_session.sh` launches interfacing with `enable_side_lidars:=false`. That skips both drivers and the lidar aggregator, whose merged cloud needs them. With `--b`, ground removal reads `/lidar_cc/velodyne_points` instead of `/lidar/all/points_merged`. Their joints stay as PR #629 re-derived them.

When they are needed:

1. Launch with `enable_side_lidars:=true`.
2. Record a parked take near structure that includes `/lidar_ne/velodyne_points` and `/lidar_nw/velodyne_points`.
3. Run `ros2 launch lidar_lidar_calib lidar_lidar_calib.yaml`. Its initial guesses in `config_ne.yaml` / `config_nw.yaml` must equal the xacro mirror origins (step 4 `--write` keeps them equal).
4. Copy each `DIRECT (T_lidar_cc_lidar_ne/nw): <origin .../>` line into the matching mirror mount origin in `eve_kia_soul_ev.xacro`.

On a 32 s April bag, this reproduced the April values within about 1–2.5 cm (NW z within 6 cm) and 0.5°. While it runs, the node broadcasts a static TF that conflicts with `robot_state_publisher`, so stop it before recording. `eve_mirror_mount_ne.xacro` defines the `nw` macro and `eve_mirror_mount_nw.xacro` defines the `ne` macro, so edit the origins in `eve_kia_soul_ev.xacro`.

## Known traps

- **xacro comments reach the TF launch.** xacro copies comments into the URDF, and `tf_publish.yaml` passes the URDF text as a parameter, which is parsed as YAML. A colon followed by a space, or a space followed by `#`, in any xacro comment stops the TF launch ("Failed to convert '<?xml ..."). Run step 7's `check_urdf` and TF check after any xacro edit.
- **`imu/data` has no gravity.** Use `imu/data_raw` for anything that needs gravity, and convert its axes.
- **A car gives little roll and pitch.** LI-Init only starts once all three rotation axes have enough excitation. Watch the bars live (step 5) rather than finding out after the drive.
- **v1 is biased.** `lidar_vehicle_extrinsic.py` (v1, free ICP) is pulled toward the recorded TF when the mount is far off. Use v2.
- **Roll vs camber.** One drive cannot separate lidar roll from road camber. A level parking lot gives a better roll.
- **`rederive_lidar_children.py` is only for a moved lidar.** It keeps the IMU and mirror lidars fixed in `base_link`, which is right only if they did not move. Measure the IMU (step 5) if in doubt.
- **The lidar translation is not measured by these tools.** Step 3 checks the height only. A roof-bar check on Nov 24 put the VLS-128 about 1 cm behind and 1 cm above the old VLP-32C (±3 cm). Left-right is not observable from it.
- **The camera-lidar check needs a fix.** `tools/camera_lidar_calibrate.py` is on branch `bzheng/mapanything` and assumes a 20 Hz lidar (`SWEEP = 0.05`). Set it to 0.1 for the VLS-128 at 600 rpm.
- **The rotation rate is capped.** The VLS-128 firmware caps it at 600 rpm (10 Hz). `orig_odom_freq` in `lidar_imu_calib/config/velodyne.yaml` must match the scan rate.
