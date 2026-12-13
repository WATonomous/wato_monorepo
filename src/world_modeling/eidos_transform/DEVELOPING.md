# eidos_transform -- Developer Guide

## EKFModelPlugin base class

All EKF models inherit from `eidos_transform::EKFModelPlugin` (defined in `include/eidos_transform/ekf_model_plugin.hpp`) and are loaded at runtime via `pluginlib`.

### Interface

```cpp
class EKFModelPlugin {
public:
  // Called once by the framework. Stores name/node, then calls onInitialize().
  void initialize(const std::string & name, LifecycleNode::SharedPtr node);

  // Lifecycle hooks (pure virtual).
  virtual void onInitialize() = 0;
  virtual void activate() = 0;
  virtual void deactivate() = 0;

  // Propagate state forward by dt seconds.
  virtual void predict(double dt) = 0;

  // Fuse a 6-DOF pose measurement. Only DOFs where mask[i]==true are used.
  // options.outlier_threshold > 0 enables a Huber-type robust update (see UpdateOptions); options.pose_only
  // corrects the pose only; options.reinitialize resets the fused pose DOFs' covariance first.
  // Must leave the state unchanged if the update would make it non-finite.
  virtual void updatePose(
    const gtsam::Pose3 & meas,
    const std::array<bool, 6> & mask,
    const gtsam::Vector6 & noise,
    const UpdateOptions & options) = 0;

  // Fuse a 6-DOF twist measurement (body-frame velocity). Same masking and options.
  virtual void updateTwist(
    const gtsam::Vector6 & meas,
    const std::array<bool, 6> & mask,
    const gtsam::Vector6 & noise,
    const UpdateOptions & options) = 0;

  // Integrate a gravity-compensated body-frame acceleration (control input) over dt.
  // Default implementation is a no-op. Override to support IMU acceleration.
  virtual void updateAcceleration(
    const Eigen::Vector3d & accel,
    const Eigen::Vector3d & noise,
    double dt);

  // Current estimated pose.
  virtual gtsam::Pose3 pose() const = 0;

  // Current estimated body-frame velocity (6-DOF).
  virtual gtsam::Vector6 velocity() const = 0;

  // Current accelerometer bias estimate. Default: zero.
  virtual Eigen::Vector3d accelBias() const;

  // Pose covariance, right (body-frame) perturbation [rx, ry, rz, tx, ty, tz]. Default: zero (not
  // estimated). The node sums its growth in predict for PredictRelativeTransform's covariance.
  virtual gtsam::Matrix6 poseCovariance() const;

  // Stop dead-reckoning on the masked velocity DOFs (their sources timed out):
  // zero them and reset their covariance, uncorrelated with the rest of the state.
  virtual void resetVelocity(const std::array<bool, 6> & mask) = 0;

  // Hard-reset to a known pose, zero velocity, default covariance.
  virtual void reset(const gtsam::Pose3 & initial) = 0;

  // Capture/restore full internal state for rewind-replay.
  virtual StateSnapshot snapshot(double time) const = 0;
  virtual void restore(const StateSnapshot & snap) = 0;

protected:
  std::string name_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
};
```

`name_` and `node_` are set before `onInitialize()` is called. Use `node_` to declare and read plugin-specific parameters, access the logger, etc.

### StateSnapshot

Used by the rewind-replay system. Captures the full EKF state at a point in time:

```cpp
struct StateSnapshot {
  double time = 0.0;
  gtsam::Pose3 pose;
  gtsam::Vector6 velocity = gtsam::Vector6::Zero();
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();
  Eigen::MatrixXd P;  // Covariance (size depends on plugin)
};
```

### 6-DOF ordering

All 6-element vectors and masks follow the convention:

```
[rx, ry, rz, tx, ty, tz]
```

Rotation first (Lie algebra), then translation. This matches gtsam's convention.

## HolonomicEKF

Located in `plugins/holonomic_ekf.hpp` / `src/holonomic_ekf.cpp`.

### 15-state model

State layout (`kStateDim = 15`):

| Indices | Name | Storage | Description |
|---|---|---|---|
| 0--5 | Pose | `gtsam::Pose3 pose_` | 6-DOF pose: rx, ry, rz, tx, ty, tz (Lie algebra, stored as Pose3) |
| 6--11 | Velocity | `gtsam::Vector6 velocity_` | Body-frame velocity: angular_x, angular_y, angular_z, linear_x, linear_y, linear_z |
| 12--14 | Accel bias | `Eigen::Vector3d accel_bias_` | Accelerometer bias: bias_ax, bias_ay, bias_az |

### Full 15x15 covariance

The covariance matrix `P_` is a full 15x15 dense matrix (`Eigen::Matrix<double, 15, 15>`). Cross-covariance terms between pose, velocity, and accel bias are maintained and updated by the Kalman gain. This means:

- A pose correction propagates to velocity and bias via cross-covariance.
- A twist correction propagates to pose and bias via cross-covariance.
- An acceleration step couples velocity with bias (and angular velocity) uncertainty.

### Predict step

Constant-velocity model with random-walk bias:

```
pose = pose * Expmap(velocity * dt)    // integrate velocity into pose
velocity = velocity                     // unchanged by prediction
bias = bias                             // random walk (grows via process noise)
```

Above 100 m/s (a velocity spike) the pose is not integrated and the covariance only grows by `Q * dt`.

**State transition Jacobian F (15x15):**

```
F = [I_6   dt*I_6   0_6x3]    (pose depends on velocity)
    [0_6      I_6    0_6x3]    (velocity unchanged)
    [0_3x6   0_3x6   I_3  ]    (bias random walk)
```

The off-diagonal `dt*I_6` block couples velocity uncertainty into pose uncertainty during propagation.

**Covariance propagation:**

```
P = F * P * F^T + Q * dt
```

where `Q` is the 15x15 diagonal process noise matrix.

### updatePose: full Kalman gain with sequential DOF updates

For each DOF `i` where `mask[i]` is true, a scalar update is applied using the full cross-covariance:

```
innovation = Logmap(pose^{-1} * measurement)    // 6-DOF error in Lie algebra
R_i = noise(i)^2                                 // scalar measurement variance
S_i = P(i, i) + R_i                              // scalar innovation variance

K = P.col(i) / S_i                               // full 15x1 Kalman gain vector

// Apply correction to ALL states via cross-covariance:
pose_delta    = K[0..5]  * innovation(i)    -> pose = pose * Expmap(pose_delta)
velocity     += K[6..11] * innovation(i)
accel_bias   += K[12..14] * innovation(i)

// Covariance update:
P -= K * P.row(i)
P = (P + P^T) / 2                                // enforce symmetry
```

After each DOF update, the innovation is **recomputed** from the corrected pose (`re-innovation`). This handles nonlinear coupling between rotation and translation -- correcting one DOF changes the innovation for subsequent DOFs.

The `UpdateOptions` change this as follows (the first also applies to `updateTwist`):

- `outlier_threshold = c`: if `d = |innovation(i)| / sqrt(S_i)` exceeds `c`, `S_i` is scaled by `d / c` (Huber weight), which caps the correction.
- `pose_only`: the velocity and bias rows of `K` are zeroed. `K` is then not the optimal gain, so `P` is updated in Joseph form.
- `reinitialize`: the covariance of the fused pose DOFs is first reset to 1, uncorrelated, so that the state takes the measured pose.

If any update (or `predict`) leaves a non-finite pose, velocity, bias or covariance, the pre-update state is restored and a throttled warning is logged.

### updateTwist: full Kalman gain with sequential DOF updates

Same structure as updatePose, but the observation maps to velocity states (indices 6..11):

```
innovation = measurement - velocity
R_i = noise(i)^2
S_i = P(i+6, i+6) + R_i

K = P.col(i+6) / S_i                             // full 15x1 Kalman gain

// Apply correction to ALL states:
pose_delta    = K[0..5]  * innovation(i)    -> pose = pose * Expmap(pose_delta)
velocity     += K[6..11] * innovation(i)
accel_bias   += K[12..14] * innovation(i)

P -= K * P.row(i+6)
P = (P + P^T) / 2
```

Re-innovation is recomputed after each DOF update (`innovation = measurement - velocity`).

### updateAcceleration: control input with the rotating-frame transport term

The accelerometer drives the velocity; it is not a measurement of the state. Over the IMU sample interval `dt`, with `omega` the EKF's angular velocity and `v` its linear body velocity:

```
v += ((a - b) - omega x v) * dt        // body frame: dv/dt = a - b - omega x v

F (15x15) = I except the linear-velocity rows (9..11):
  F[v, v]     = I - [omega]x * dt
  F[v, omega] = [v]x * dt              // -omega x v = v x omega
  F[v, b]     = -I * dt
P = F * P * F^T
P[v, v] += diag(noise^2) * dt^2        // accelerometer noise
```

The transport term keeps the centripetal acceleration of a turn out of the lateral velocity and the bias. The bias becomes observable through the `-I*dt` block when pose and twist updates correct the velocity. The node removes gravity and the lever-arm term `omega x (omega x r)` before the call.

### Process noise

Read from `<ekf_name>.process_noise` as a 15-element vector. Stored as the diagonal of `Q_` (15x15 diagonal matrix):

```
[1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4,   # pose (indices 0..5)
 1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2,    # velocity (indices 6..11)
 1e-6, 1e-6, 1e-6]                        # accel bias (indices 12..14)
```

### Reset

Sets pose to the given value, velocity to zero, accel bias to zero, and covariance `P` to 15x15 identity, except the bias variances, which become `<ekf_name>.initial_bias_sigma` squared (default 1.0).

### snapshot / restore

`snapshot(time)` captures `pose_`, `velocity_`, `accel_bias_`, and the full `P_` matrix into a `StateSnapshot`. `restore(snap)` writes them back, with a dimension check on P.

## Node source files

| File | Content |
|---|---|
| `src/eidos_transform_node.cpp` | Parameters, lifecycle, tick, replay, fusion of a record, TF and topic output, services |
| `src/record_decisions.cpp` | What a new record means: new segment, confirmed jump, re-initialisation, who drives the global velocity |
| `src/source_liveness.cpp` | Stale motion, velocity holds, map outages, resets |
| `source_checks.hpp` | Limits and predicates on sources that these files share |
| `measurement_utils.hpp`, `pose_history.hpp` | Helpers without node state, unit tested on their own |

## MeasurementSource

Defined in `eidos_transform_node.hpp`. The unified struct supports both odom and IMU sources:

```cpp
struct MeasurementSource {
  std::string name;
  std::string type = "odom";   // "odom" or "imu"
  std::string topic;

  // Common: per-DOF masks and noise (odom type)
  std::array<bool, 6> pose_mask;
  std::array<bool, 6> twist_mask;
  gtsam::Vector6 pose_noise;
  gtsam::Vector6 twist_noise;

  // Odom-type state
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
  nav_msgs::msg::Odometry::SharedPtr latest_odom;

  // IMU-type config
  std::string imu_frame = "imu_link";
  bool use_orientation = true;
  bool use_angular_velocity = true;
  bool use_linear_acceleration = false;
  bool use_absolute_yaw = false;            // fuse IMU yaw too (else roll/pitch only)
  double gravity = 9.80511;
  bool gravity_compensated = false;
  gtsam::Vector6 orientation_noise;
  gtsam::Vector6 angular_velocity_noise;
  gtsam::Vector6 linear_velocity_noise;     // deprecated fallback for linear_acceleration_noise
  Eigen::Vector3d linear_acceleration_noise;

  // IMU-type state
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
  sensor_msgs::msg::Imu::SharedPtr latest_imu;
  Eigen::Matrix3d R_base_imu;      // cached imu_frame->base_link rotation
  Eigen::Vector3d t_base_imu;      // IMU position in base_link (lever arm)
  bool has_imu_tf = false;
  double last_imu_time = 0.0;

  // Common state
  bool has_new_data = false;
  bool logged_first_msg = false;
};
```

The header documents the remaining fields, which track outliers, new segments and unset twists.

Sources are configured from the `odom_sources` and `map_sources` parameter lists. The `parseSources` function reads parameters, creates subscriptions, and populates the source vector. Subscriber callbacks store the latest message and set `has_new_data = true` under the sources mutex. The odometry callback also drops messages faster than `kMaxLinearSpeed` and notes new segments, because a message may be replaced before a tick reads it.

## MeasurementRecord and measurement history

Every fused message (from both `odom_sources` and `map_sources`) is recorded as a `MeasurementRecord`, which is replayable into either EKF:

```cpp
struct MeasurementRecord {
  double time;                              // measurement timestamp (from msg header)
  const MeasurementSource * src;            // source config (masks, noise, IMU params); nullptr: a velocity hold
  bool odom_frame;                          // from odom_sources: global EKF skips odom-frame pose/yaw
  bool pose_drives_motion;                  // map source: pose fused with full gain (no twist/gyro live)
  bool ungated;                             // re-initialises the state: fuse without outlier_threshold
  bool rereference;                         // the pose starts a new segment: fit the source's odom_ref first
  // ... and other decisions taken at arrival
  nav_msgs::msg::Odometry::SharedPtr odom;  // exactly one of odom/imu is set
  sensor_msgs::msg::Imu::SharedPtr imu;
  double imu_dt;                            // time since previous IMU message (acceleration integration)
};
```

`makeRecord` builds a record from a source's latest message and drops unusable or repeated ones; `applyMeasurement(ekf, rec, global, latency, odom_ref)` applies it. Every decision that depends on the arrival is stored in the record, so that a replay repeats it.

| | Local EKF | Global EKF |
|---|---|---|
| Odom source, pose | yes, through the source's `odom_ref` | no: an odom-frame quantity |
| Odom source, twist | yes | yes |
| IMU gyro, acceleration | yes | yes |
| IMU roll and pitch | yes | only if it removes gravity with its own attitude |
| Map source, pose | -- | `pose_only`, or full gain if `pose_drives_motion` |

- **Re-initialising records** (`ungated`) are fused twist first, so that the pose is carried over its latency by the measured velocity, and with `reinitialize`.
- **Re-referenced poses** (`rereference`) fit `odom_ref` with `yawTranslationOffset`, so the innovation in position and yaw is zero. That is no evidence for the velocity, so they do not count as an observation of the motion.
- **Connected poses without a twist** (`connected_pose`) keep the pose-velocity covariance even when ungated, because their innovation has to correct the velocity.

Records and state snapshots are kept in `global_measurement_history_` / `global_state_history_`, bounded to the last `history_window` seconds. A snapshot at time `t` includes every measurement stamped at or before `t`. The first snapshot is dated `history_window` back, because the first messages are stamped before the first tick.

## Rewind-replay algorithm

Each tick, new records stamped at or before the latest snapshot trigger a rewind; records older than `history_window` are dropped with a throttled warning and counted. Otherwise records are applied immediately and a snapshot is taken.

1. **Find restore point:** Pop snapshots from the back of `global_state_history_` until the latest one is strictly before `delayed_time`.
2. **Restore:** Call `global_ekf_->restore(restore_point)` to reset to that state.
3. **Collect measurements:** Gather all records from `global_measurement_history_` with `time > restore_point.time`.
4. **Sort:** Order collected measurements by timestamp.
5. **Replay:** For each measurement, predict the EKF forward by `(rec.time - last_time)`, call `applyMeasurement`, and push a new snapshot after each distinct timestamp.
6. **Final predict:** Predict from the last replayed measurement to `global_ekf_time_` and snapshot.

A velocity hold is recorded too (a record with `src == nullptr`), or a replay would bring the stale velocity back. A late record that observes the motion clears the holds after its stamp (`releaseRecordedHolds`).

## Liveness and map output

`MotionLiveness` stores when an EKF last fused something that observes its linear and its angular motion, both by arrival and by stamp. Holds go by arrival; whether the velocity is known when `map -> odom` (re)starts goes by stamp, because a twist delivered late does not tell the velocity now.

There are three: `local_liveness_`, `global_liveness_`, and `global_rate_liveness_`, which counts only twists and gyros and decides whether map poses have to drive the global velocity.

While `map -> odom` is withheld, `noteMapPoses` counts the fresh map poses. If no twist is available, `velocityFromMapPoses` gives the second pose the mean velocity since the first.

## Motion covariance

Each tick, the growth of the local pose covariance in `predict` is moved into the odom frame and added to `motion_cov_`:

```text
motion_cov += Ad(pose) * psdPart(P_after - P_before) * Ad(pose)^T
```

`PoseHistory` stores the sum with each pose. The predict service returns its difference between the two timestamps, in the frame at `timestamp_from`.

## Threading model

- **Tick timer:** Runs in its own `MutuallyExclusive` callback group (`tick_callback_group_`). This guarantees the tick loop never runs concurrently with itself.
- **Subscriber callbacks** (odom, IMU, UTM): Run in the default callback group. They acquire `sources_mutex_` to write `latest_odom`/`latest_imu` and set `has_new_data`.
- **Tick loop:** Acquires `sources_mutex_` while predicting/updating the local EKF and iterating over sources; global EKF work runs outside the lock. All EKF predict/update, TF broadcasting, and odometry publishing happen inside the tick callback, so they are serialized.
- **PredictRelativeTransform service:** Runs in its own `MutuallyExclusive` callback group (`predict_callback_group_`), so its answer does not queue behind the subscriber callbacks. Acquires `sources_mutex_` to read the local pose history, so it may run concurrently with the tick and the subscribers.
- **Lifecycle transitions:** `on_deactivate`, `on_cleanup` and `on_shutdown` take `tick_mutex_`, which the tick holds throughout, so that they do not destroy what a tick in flight still uses. Lock it before `sources_mutex_`.

Key synchronization:

| Resource | Guard | Writers | Readers |
|---|---|---|---|
| `odom_sources_[*].latest_odom/imu` | `sources_mutex_` | Subscriber callbacks | Tick loop |
| `odom_sources_[*].has_new_data` | `sources_mutex_` | Subscriber callbacks | Tick loop |
| `map_sources_[*].latest_odom/imu` | `sources_mutex_` | Subscriber callbacks | Tick loop |
| `local_ekf_` state, `local_liveness_`, `pose_history_`, `motion_cov_` | `sources_mutex_` (predict + updates) | Tick loop | PredictRelativeTransform |
| `global_ekf_` state, `global_liveness_`, `global_rate_liveness_` | Tick callback group serialization | Tick loop | -- |
| `active_` | atomic | on_activate / on_deactivate | PredictRelativeTransform |

## Writing a new EKF model plugin

Example: creating an `AckermannEKF`.

### Step 1: Create the header

`include/eidos_transform/plugins/ackermann_ekf.hpp`:

```cpp
#pragma once
#include "eidos_transform/ekf_model_plugin.hpp"

namespace eidos_transform {

class AckermannEKF : public EKFModelPlugin {
public:
  void onInitialize() override;
  void activate() override;
  void deactivate() override;

  void predict(double dt) override;
  void updatePose(const gtsam::Pose3 & meas,
                  const std::array<bool, 6> & mask,
                  const gtsam::Vector6 & noise,
                  const UpdateOptions & options) override;
  void updateTwist(const gtsam::Vector6 & meas,
                   const std::array<bool, 6> & mask,
                   const gtsam::Vector6 & noise,
                   const UpdateOptions & options) override;
  void updateAcceleration(const Eigen::Vector3d & accel,
                          const Eigen::Vector3d & noise,
                          double dt) override;

  gtsam::Pose3 pose() const override;
  gtsam::Vector6 velocity() const override;
  Eigen::Vector3d accelBias() const override;
  void resetVelocity(const std::array<bool, 6> & mask) override;
  void reset(const gtsam::Pose3 & initial) override;

  StateSnapshot snapshot(double time) const override;
  void restore(const StateSnapshot & snap) override;

private:
  // Your state variables, covariance, etc.
};

}  // namespace eidos_transform
```

### Step 2: Implement and register

`src/ackermann_ekf.cpp`:

```cpp
#include "eidos_transform/plugins/ackermann_ekf.hpp"
#include <pluginlib/class_list_macros.hpp>

namespace eidos_transform {

void AckermannEKF::onInitialize() {
  // Use node_->declare_parameter / get_parameter for plugin-specific config.
  // Parameters are namespaced under name_ (e.g., "ackermann_ekf.wheelbase").
}

// ... implement all methods ...

}  // namespace eidos_transform

PLUGINLIB_EXPORT_CLASS(eidos_transform::AckermannEKF, eidos_transform::EKFModelPlugin)
```

### Step 3: Add to CMakeLists.txt

Add the `.cpp` file to the `eidos_transform_plugins` library target.

### Step 4: Register in ekf_plugins.xml

```xml
<class name="eidos_transform::AckermannEKF"
       type="eidos_transform::AckermannEKF"
       base_class_type="eidos_transform::EKFModelPlugin">
  <description>Ackermann kinematic EKF</description>
</class>
```

### Step 5: Configure

Set `ekf.plugin` and `ekf.name` in the config YAML. Both the local and global EKF will use the same plugin class but with separate instances and parameter namespaces (`<name>` and `<name>_global`).

### Important notes for plugin authors

- The node calls `initialize(name, node)` once during `on_configure`, then `activate()`/`deactivate()` on lifecycle transitions.
- The tick loop calls `predict(dt)` once per tick, then `updatePose`/`updateTwist`/`updateAcceleration` for each source with new data. A replay calls `predict()` additionally, so it must accept any `dt` from 0 to 1 s and must not count ticks.
- `snapshot()` and `restore()` must capture and restore the complete internal state (pose, velocity, bias, covariance, any other state). The rewind-replay system depends on this for correctness.
- `updateAcceleration` has a default no-op implementation. Override it only if your model supports acceleration/bias estimation.
- `accelBias()` has a default that returns zero. Override if your model tracks bias.
- No update or `predict` may leave a non-finite state behind. As a backstop the node resets such an EKF.
- `resetVelocity(mask)` is called every tick while the masked velocity DOFs are stale: the filter must stop extrapolating them.

## Process noise tuning guide

The 15-element process noise vector controls how fast uncertainty grows during prediction:

| Indices | States | Effect of increasing | Effect of decreasing |
|---|---|---|---|
| 0--5 | Pose (rx, ry, rz, tx, ty, tz) | EKF trusts measurements more, faster correction but more jitter | EKF trusts its own prediction more, smoother but slower correction |
| 6--11 | Velocity (angular, linear) | Velocity estimates change faster in response to measurements | Velocity is more damped, slower to track changes |
| 12--14 | Accel bias (ax, ay, az) | Bias estimate adapts faster (good for changing bias, risky for noise) | Bias estimate is more stable (good for constant bias) |

General guidelines:

- **Pose noise** should be small (1e-4 to 1e-3) since the constant-velocity model is reasonable over short time steps.
- **Velocity noise** should be larger (1e-2 to 1e-1) to allow the EKF to track velocity changes from measurements.
- **Bias noise** should be very small (1e-6 to 1e-5) since accelerometer bias changes slowly.
- The local and global EKFs can have different process noise. The global EKF may need higher pose noise to accommodate map-frame corrections arriving at lower rates.
- Process noise is scaled by `dt` in the propagation (`P = F*P*F^T + Q*dt`), so the values are per-second rates.
