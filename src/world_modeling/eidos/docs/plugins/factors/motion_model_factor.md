# MotionModelFactor

**Class:** `eidos::MotionModelFactor`
**Base class:** `eidos::FactorPlugin`
**Header:** `include/eidos/plugins/factors/motion_model_factor.hpp`

Adds a `BetweenFactor<Pose3>` between every pair of consecutive SLAM states, whichever
plugin created them.

It subscribes to no sensor data. It calls `eidos_transform`'s `PredictRelativeTransform`
service, which answers with the motion its local EKF estimated between the two timestamps.

**The EKF must not use the state creator's odometry.** If it fuses LISO (`liso_odom` in
`odom_sources`), the same motion enters the graph twice and a LISO slide is reinforced instead
of corrected. The plugin cannot check this. Feed the EKF from other sources, e.g. wheel
odometry and gyro.

No shipped configuration loads the plugin. On the F1TENTH car the wheel odometry helped more in
LISO's guess (`liso_factor.guess.odom_topic`) than here. Do not use it for both.

## How it works

MotionModelFactor implements `latchFactor()`, not `produceFactor()`. It never creates states. It
only attaches factors to states that other plugins created.

On each call to `latchFactor(key, timestamp)`:

1. If this is the first state of a tracking session, record it and return empty.
2. If dt < 0.01s since the last state, skip (timestamps too close).
3. Call `eidos_transform`'s `PredictRelativeTransform` service with `(timestamp_from, timestamp_to)`.
4. If the service refuses, or the answer is not finite or faster than `max_speed`, add no
   factor and log a throttled warning.
5. Otherwise add the `BetweenFactor<Pose3>`. Its sigmas grow with the distance driven `d`:
   `sigma + sigma_per_m * d`. Compare them with the state creator's (LISO: 0.1 m per keyframe).

A robust kernel cannot tell which of two disagreeing factors is wrong. It only weakens its own.
Turn it on where this motion source is the one that fails, such as wheels that slip. GTSAM compares
`robust_k` with the norm of the 6-D whitened error, which is about 2.3 for a correct factor, so
values below 3 weaken correct factors too.

## Parameters

| Parameter | Default | Description |
|---|---|---|
| `motion_model_factor.plugin` | `"eidos::MotionModelFactor"` | Plugin class name |
| `motion_model_factor.predict_service` | `"transform/predict_relative"` | Service name for `eidos_transform`'s PredictRelativeTransform (its `topics.predict_service`) |
| `motion_model_factor.rot_sigma` | `0.01` | Rotation sigma (rad), > 0 |
| `motion_model_factor.rot_sigma_per_m` | `0.01` | Added rotation sigma per metre driven |
| `motion_model_factor.trans_sigma` | `0.05` | Translation sigma (m), > 0 |
| `motion_model_factor.trans_sigma_per_m` | `0.05` | Added translation sigma per metre driven |
| `motion_model_factor.use_service_covariance` | `false` | Use the covariance in the service's answer, if it is valid, instead of the sigmas. It is tuned for the TF and usually far too tight for the graph |
| `motion_model_factor.robust_kernel` | `"none"` | `none`, `huber` or `cauchy` |
| `motion_model_factor.robust_k` | `3.5` | Kernel threshold (sigmas) |
| `motion_model_factor.max_dt` | `0.0` | Intervals longer than this (s) get no factor. `0`: no limit |
| `motion_model_factor.max_speed` | `50.0` | Largest plausible mean speed (m/s). `0`: no check |
| `motion_model_factor.predict_timeout` | `0.05` | How long the SLAM tick waits for the answer (s) |

Malformed sigmas fail configure.

## Configuration example

```yaml
# eidos_node
factor_plugins:
  - "liso_factor"
  - "motion_model_factor"

motion_model_factor:
  plugin: "eidos::MotionModelFactor"
  predict_service: "transform/predict_relative"
  rot_sigma: 0.01
  rot_sigma_per_m: 0.01
  trans_sigma: 0.05
  trans_sigma_per_m: 0.05

# eidos_transform_node: no liso_odom here
odom_sources:
  - "wheel_odom"
  - "imu_raw"
wheel_odom:
  type: odom
  topic: "/hal/odom"
  # [ang_x, ang_y, ang_z, lin_x, lin_y, lin_z]
  pose_mask: [false, false, false, false, false, false]
  twist_mask: [false, false, false, true, true, true]
```

## Relationship to eidos_transform

The plugin needs a running `eidos_transform`. If the predict service is not available, or does
not answer within `predict_timeout`, the plugin logs a warning and adds no factor for that pair
of states.

The service answers from a history of the EKF's poses (`predict_history`, 120 s by default).
It refuses when a timestamp lies outside that history, or when the history has a gap or stale
sources inside the interval. Long intervals that it covers (parked, stop-and-go) get a factor.
