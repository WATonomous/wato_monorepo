# lidar_extrinsic

Host tools for the `base_link → lidar_cc` extrinsic (the center roof lidar's mount on the vehicle). They need `rosbags`, `numpy` and `scipy`, but not ROS or eidos.

| Script | What it does |
|--------|--------------|
| `lidar_vehicle_extrinsic_v2.py` | Measures `base_link → lidar_cc` roll/pitch/yaw from a recorded drive. Use this one. |
| `lidar_vehicle_extrinsic.py` | v1 (free scan-to-scan ICP). It is biased toward the recorded TF when the mount is far off. Kept as a cross-check, and because v2 imports its helpers. |
| `rederive_lidar_children.py` | Writes a new `lidar_cc` rotation into the URDF. It keeps `imu_link` and the mirror lidars where they are in `base_link`. |

The other lidar calibrations are ROS packages: `src/interfacing/calibration/lidar_imu_calib` (`lidar_cc → imu_link`) and `src/interfacing/calibration/lidar_lidar_calib` (`lidar_cc → lidar_ne / lidar_nw`).

## 1. Record a drive

`lidar_vehicle_extrinsic_v2.py` reads these topics:

- `/lidar_cc/velodyne_points`, with the per-point `time` field used for deskewing;
- `/novatel/oem7/inspva`, so the INS solution must be up;
- `/tf_static`, optional, used only to print the recorded transform for comparison.

Drive straight stretches faster than 8 m/s. A pair of scans 0.4 s apart is used only when the heading changes by less than 0.2° between them. A 3.6 min drive with several straights gave 60 pairs.

## 2. Measure

```bash
python3 tools/lidar_extrinsic/lidar_vehicle_extrinsic_v2.py <bag.mcap | bag dir> --out curves.npz
```

The script finds the travel direction in the lidar frame. It scans the full circle, so it does not depend on the recorded TF. It also fits the road plane. It prints the recorded and measured `base_link → lidar_cc` rpy, with:

- **yaw:** the measured yaw. It is good when the per-pair std is about 0.2°, the bootstrap std of the median is about 0.03°, and the four quarters of the drive agree.
- **pitch:** "travel elevation in the lidar xy-plane".
- **roll:** "road-plane tilt ... roll-like". Road camber biases it, so a level parking lot gives a better roll.
- **lidar height above the road:** a check on the URDF z (2.11 m).

Validation: on the July 7 2026 VLP-32C bag it returned yaw +7.20° (the earlier calibration). On the Nov 24 2026 VLS-128 drive it returned -45.74°, with an independent wall-direction check giving 45.5–46.5°.

## 3. Write it into the URDF

```bash
python3 tools/lidar_extrinsic/rederive_lidar_children.py <roll_deg> <pitch_deg> <yaw_deg>           # dry run
python3 tools/lidar_extrinsic/rederive_lidar_children.py <roll_deg> <pitch_deg> <yaw_deg> --write   # edit files
```

`imu_link` and the two mirror mounts are children of `lidar_cc`, so changing only the `lidar_cc` joint would move them. The script reads the current joints from `eve_roof_mount.xacro` and `eve_kia_soul_ev.xacro`. It sets the new `lidar_cc` rotation and re-expresses the three child joints so that their `base_link` poses are unchanged. It checks that they are unchanged before writing. `--write` also copies the new mirror origins into the `lidar_lidar_calib` initial guesses, since GICP only converges from a nearby guess.

This is right when only the lidar moved. If the IMU or a mirror lidar was re-measured as well, run `lidar_imu_calib` / `lidar_lidar_calib` afterwards. They give poses relative to `lidar_cc`, which go straight into those joints.

## 4. Check

- Rebuild `eve_description` and run `ros2 launch eve_description tf_publish.yaml`. Then check `ros2 run tf2_ros tf2_echo base_link lidar_cc`.
- Run `lidar_vehicle_extrinsic_v2.py` on a drive recorded after the change. "measured - recorded" should be about 0.
