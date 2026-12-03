# Developing lidar_imu_calib

## Messages

### Pose6D.msg

Preintegrated LiDAR state between two keyframes.

| Field | Type | Description |
|-------|------|-------------|
| `offset_time` | `float32` | Time offset from frame start |
| `acc` | `float32[3]` | Acceleration vector |
| `gyr` | `float32[3]` | Angular velocity vector |
| `vel` | `float32[3]` | Velocity |
| `pos` | `float32[3]` | Position |
| `rot` | `float32[9]` | Rotation matrix (row-major) |

### States.msg

Estimated state at the end of a LiDAR frame.

| Field | Type | Description |
|-------|------|-------------|
| `rot` | `float32[9]` | Rotation matrix |
| `pos` | `float32[3]` | Position |
| `vel` | `float32[3]` | Velocity |
| `bg` | `float32[3]` | Gyroscope bias |
| `ba` | `float32[3]` | Accelerometer bias |
| `grav` | `float32[3]` | Gravity vector |
| `cov` | `float32[23]` | State covariance |

## Build

```bash
colcon build --packages-select lidar_imu_calib
```

## Dependencies

- Ceres Solver
- PCL
- ikd-Tree (included under `include/ikd-Tree/`)

## Usage

### Single run

```bash
ros2 run lidar_imu_calib li_init \
  --ros-args --params-file install/lidar_imu_calib/share/lidar_imu_calib/config/velodyne.yaml
```

Then play a bag file or drive the vehicle:

```bash
ros2 bag play <bag_file> --topics /lidar_cc/velodyne_points /novatel/oem7/imu/data_raw --rate 0.75
```

The node accumulates data until it has enough rotational excitation, then prints the result (it keeps running; stop it once `[Final Result]` is printed).

**IMU topic and axes.** The config uses `/novatel/oem7/imu/data_raw` because `/novatel/oem7/imu/data` has gravity removed from its acceleration, and LI-Init needs gravity. `data_raw` is in the IMU's own axes (forward = +y), not `imu_link` axes: `imu_link = Rz(-90°) · data_raw`. Every "IMU" frame the node prints is that raw frame, so a printed `parent=lidar_link, child=imu_link` rpy is not yet the URDF `imu_rpy`. Multiply it by Rz(+90°) on the right (translation is unchanged):

```bash
python3 -c "from scipy.spatial.transform import Rotation as R; print((R.from_euler('xyz',[ROLL,PITCH,YAW])*R.from_euler('z',90,degrees=True)).as_euler('xyz'))"
```

`iterative_calibration.sh` applies this rotation to its recommended values.

### Iterative calibration (recommended for accuracy)

Run the iterative script to refine the estimate over many passes of the same bag (paths inside the container):

```bash
src/interfacing/calibration/lidar_imu_calib/scripts/iterative_calibration.sh 100 /ws/bags/<bag>   # 100 iterations
```

Pass 1 runs the full initialization, which also estimates the time lag. Each later pass runs `skip_init`, seeded with the previous pass's rotation, translation and time lag. `skip_init` does not re-estimate the time lag. A pass whose refinement did not finish is skipped and its log is kept. To seed pass 1 instead of running the full initialization, set `INIT_RPY="r p y" INIT_XYZ="x y z" INIT_LAG=t` (the `parent=imu_link, child=lidar_link` line and the time lag of an earlier run). The script edits a copy of the config, never the installed one. Results, logs and that copy go to `OUT_DIR` (default `./calibration_<date>_<time>`). The script prints a convergence summary at the end.

## Internal Architecture

**RILI algorithm:** Operates in two phases. In the *initialization* phase, IMU preintegration is aligned with LiDAR odometry to estimate rotation and time lag. In the *refinement* phase, Ceres-based optimization jointly refines rotation, translation, and time lag using point-to-plane residuals from an ikd-Tree. Translation is only observable once enough rotation excitation is present — straight-line driving will not produce a valid translation estimate.

**Iterative calibration:** `iterative_calibration.sh` re-runs `li_init` repeatedly, each time seeding the initial guess from the previous result. Convergence is reached when the standard deviation of reported transforms across iterations drops below the thresholds in the Good Result table.

## After Launching

1. **Drive pattern** — drive in a figure-8 or repeated S-curves. The algorithm requires excitation in all three rotational axes (roll, pitch, yaw). Driving in a straight line provides yaw only and will not fully constrain the rotation.

2. **Watch the log** — the node prints progress. Wait for:

```
   Initialization result:
   Translation LiDAR to IMU (meter) = X Y Z
   Time Lag IMU to LiDAR (second)   = X
   ```

Then, after refinement:

```
   Refinement result:
   ```

Results are also written to `Initialization_result.txt` in the node's working directory (parameter `result_file`; the node prints the full path) and printed as a ready-to-paste URDF `<origin>` block.

1. **Apply the result** — the result is `lidar_cc → imu_link`: `imu_xyz` / `imu_rpy` of `xacro:roof_mount` in `eve_description/urdf/eve_kia_soul_ev.xacro`. Convert a single run's printed rpy to `imu_link` axes first (see **IMU topic and axes**). The iterative script's "Recommended URDF" line is already converted. This calibrates the IMU against the lidar only. The lidar's own mount (`base_link → lidar_cc`) comes from `tools/lidar_extrinsic/lidar_vehicle_extrinsic_v2.py`; don't move the IMU's roll/pitch onto the lidar joint.

## Definition of Good Result

**Single run:**
- The node reaches "Refinement result" (not just "Initialization result") — refinement requires enough motion to constrain translation in addition to rotation
- Point-to-plane residual `res_mean_last` (logged during refinement) should be < 0.05 m

**Iterative calibration (recommended):**

After running `iterative_calibration.sh 100`, the summary table shows mean and std dev across iterations (skipping 10 burn-in). A well-converged calibration satisfies:

| Quantity | Good | Poor |
|----------|------|------|
| Rotation std dev | < 0.5 deg | > 1.0 deg |
| Translation std dev | < 0.01 m | > 0.03 m |
| Time lag std dev | < 0.005 s | > 0.015 s |

If std devs are high, the bag does not have enough rotational excitation — record a new bag with more aggressive figure-8 maneuvers.

Once converged, use the "Recommended URDF (mean values)" line printed at the end of the script as the final transform.
