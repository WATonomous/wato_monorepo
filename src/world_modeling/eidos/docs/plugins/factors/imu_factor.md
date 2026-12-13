# ImuFactor

**Class:** `eidos::ImuFactor`
**Type:** Factor (latching via `latchFactor`)
**XML:** `factor_plugins.xml`

Adds IMU preintegration between consecutive states that another plugin (e.g. LISO) creates, and publishes an IMU odometry.

Factors are off by default (`add_factors: false`), and no shipped configuration turns them on: next to a healthy LISO they have not been shown to improve the trajectory. Without them the plugin only warms up and publishes its odometry. Before turning them on, set `gravity`, check the yaw estimate it logs, and compare a replay with and without it.

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `imu_topic` | string | `"/imu/data"` | Input IMU topic (`sensor_msgs/Imu`). |
| `imu_frame` | string | `"imu_link"` | TF frame of the IMU sensor. |
| `add_factors` | bool | `false` | Add factors and velocity/bias states to the graph. `false`: only the warm-up and the odometry output. |
| `odom_topic` | string | `"imu_factor/odometry"` | Published odometry topic (`nav_msgs/Odometry`). Contains preintegrated pose and body-frame twist. |
| `odom_frame` | string | `"odom"` | `frame_id` of that odometry. |
| `acc_cov` | double[3] | `[3e-2, 3e-2, 3e-2]` | Accelerometer noise ((m/s^2)^2/Hz). About 100 times a good sensor's, so that the accelerometer does not move the positions of a creator that matches scans against a map. Use the sensor's value next to a dead-reckoning creator. |
| `gyr_cov` | double[3] | `[1e-6, 1e-6, 1e-6]` | Gyro noise ((rad/s)^2/Hz). |
| `integration_cov` | double[3] | `[1e-4, 1e-4, 1e-4]` | Integration uncertainty. |
| `gravity` | double | `9.80511` | Gravity (m/s^2). `0.0` for an IMU that publishes gravity-compensated acceleration. |
| `default_imu_dt` | double | `0.002` | Default IMU dt (seconds) used for the first message before a dt can be computed. |
| `velocity_sigma` | double | `3.0` | Prior on the velocity where a chain starts (m/s). Loose, as a session may start while driving. |
| `gyr_bias_sigma` | double | `1e-3` | Prior on the gyro bias where a chain starts (rad/s). |
| `acc_bias_sigma` | double | `0.1` | Prior on the accelerometer bias where a chain starts (m/s^2). |
| `gyr_bias_rw` | double | `3e-5` | Gyro bias random walk (rad/s/sqrt(s)). With 1e-4 the estimate can swing by 1e-3 rad/s within seconds. |
| `acc_bias_rw` | double | `1e-3` | Accelerometer bias random walk (m/s^2/sqrt(s)). |
| `extrinsic.yaw_correction` | double | `0.0` | Rotation (rad) about base_link z on top of the TF, for a TF whose IMU yaw is off. |
| `extrinsic.yaw_sigma` | double | `0.05` | Standard deviation (rad) of the yaw given by the TF and `yaw_correction`, at most 0.5. `0.0`: the yaw is exact. |
| `extrinsic.estimate_yaw` | bool | `true` | Refine the yaw online. |
| `creator_rotation.sigma` | double | `0.003` | Sigma (rad) of the anchor on the state creator's relative rotation, at most 0.5. `0.0`: no anchor, the gyro decides. |
| `creator_rotation.gate` | double | `0.05` | Where creator and gyro differ by more than this (rad) there is no anchor. |
| `sample_burst_ratio` | double | `1.5` | A window with more than this many times the usual number of samples gets no factor. `0`: off. |
| `initialization.warmup_samples` | int | `200` | Window of the warm-up (samples). |
| `initialization.stationary_gyr_threshold` | double | `0.005` | The IMU is still when the RMS of its gyro norm is below this (rad/s). |
| `initialization.max_still_wait` | double | `1.0` | How long to wait for a still window (s) before estimating while moving. `< 0`: wait for ever. |

Malformed noise values and sigmas fail configure.

## What it adds to the graph

For every pose state `x<k>` there are a velocity `v<k>` (world frame) and a bias `b<k>`. Between states `i` and `j`:

- `gtsam::ImuFactor(x_i, v_i, x_j, v_j, b_i)`. Gravity is removed inside the factor at the optimised attitude.
- `BetweenFactor(b_i, b_j)`, the bias random walk.
- A rotation-only factor with the creator's relative rotation, see below.

Where a chain starts there are also priors on `v_i` and `b_i`: at a session's first state, after a window without a usable factor, and after a factor the core dropped.

A window gets no factor, and the chain starts again at the new state, when the samples cover less than 90 % of it (a gap of up to 0.1 s is always allowed), when it holds fewer than two samples, or when it holds far too many. The last happens when late samples are stamped on arrival: their readings belong to other moments.

The code is in `include/eidos/utils/imu_chain.hpp`, free of ROS and tested by `test_imu_chain`.

## Extrinsics

Readings are rotated into base_link and moved to its origin (an IMU away from the origin feels extra acceleration whenever the body turns).

The **yaw** of the IMU's axes matters most. An error of 3 degrees turns 2 m/s^2 of braking into 0.1 m/s^2 sideways, with the same sign in every window, and the stiff IMU chain bends the trajectory. Therefore the plugin

- estimates the yaw online by comparing the IMU's velocity changes with the creator's motion. One turn or one hard stop is enough for a few tenths of a degree.
- adds the remaining uncertainty to each factor's covariance.

Once the estimate is clearly off zero a WARN names the value for `extrinsic.yaw_correction`. Set it, and the first windows of the next run are right as well.

## Whose rotation

LISO's positions are good in the map, while its yaw per keyframe carries a few mrad of noise. Each of its steps is expressed in the frame of the previous state. If the much tighter gyro sets the rotation of the states, every step is turned by the difference, and the error accumulates in the position.

So the gyro only confirms the creator's rotation. Within `creator_rotation.gate` the states are tied by the creator's relative rotation, and the rotation part of the `ImuFactor` is loosened to observe just the gyro bias. Beyond the gate the creator's match is taken as failed and the gyro decides (WARN).

For a creator that dead-reckons instead of matching against a map, set `creator_rotation.sigma: 0` and `acc_cov` to the sensor's noise.

## Warmup and `isReady()`

ImuFactor overrides `isReady()` to return `false` until warmup is complete. This gates the `InitSequencer` state machine: the system stays in `WARMING_UP` until **all** factor plugins report `isReady() == true`.

Warmup finds roll, pitch and the gyro bias:

1. Samples count once the TF to `imu_frame` resolves.
2. With a still window, roll and pitch come from the IMU's orientation output if it has one, else from the accelerometer, else base_link is taken as level. The mean gyro reading is the bias prior.
3. After `max_still_wait` without a still window they are estimated while moving, with a zero bias prior.

`notReadyReason()` says what it is waiting for. The result is kept for later sessions.

## Odometry Output

After warmup, each IMU callback integrates the measurement and publishes odometry with:
- **Pose:** preintegrated position and orientation in the odom frame
- **Twist:** body-frame linear velocity (from preintegration) and angular velocity (from raw gyro)

## Dual Integrators

ImuFactor maintains two separate `PreintegratedImuMeasurements` instances:

- **`integrator_`** -- used by `latchFactor()` for the graph factors.
- **`odom_integrator_`** -- used by the IMU callback for live odometry output. After each optimisation it restarts from the last state's optimised pose, velocity and bias, and integrates the samples received since again.

## Notes

- Up to 5000 IMU samples are buffered, so a longer wait between two states gets no factor.
- With `tick_mode: on_data` the latch waits until the IMU samples up to the new state have arrived.

## Mapping vs Localization

| Parameter | Mapping | Localization |
|---|---|---|
| `add_factors` | `false` (or `true` after a comparison on the platform) | `false` |
