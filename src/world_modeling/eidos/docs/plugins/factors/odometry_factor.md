# OdometryFactor

**Class:** `eidos::OdometryFactor`
**Type:** Factor (latching via `latchFactor`)
**XML:** `factor_plugins.xml`

Constrains consecutive states with the motion of an external odometry source that publishes `nav_msgs/Odometry`, such as visual or wheel odometry. For every pair of states that another plugin (usually LISO) created, it adds a `BetweenFactor<Pose3>` with the source's motion between the two timestamps.

## How it works

1. **Buffer.** The source's poses are kept for `buffer_duration` seconds. Its `child_frame_id` is looked up in TF once, relative to `frames.base_link`.
2. **Wait.** A new pair of states is queued until the odometry covers it and both states have an optimized estimate. The source usually lags the LiDAR, so the factor is added with the next state.
3. **Measure.** The source's poses are interpolated at the two stamps and the motion is converted to base_link. There is no factor when the interval contains
   - a gap longer than `max_gap`: the source lost tracking, or
   - a jump: the source reset its frame. A step between two samples is a jump when it is faster than `max_speed` / `max_angular_speed`, or differs from both neighbouring steps by more than `max_jump` / `max_jump_angle`. The second test works at any speed.
4. **Gate.** The motion is compared with the graph's. The difference is published on `<name>/residual`, and the pair is rejected above `gate_trans` / `gate_rot`.
5. **Factor.** The sigmas grow with the distance between the states: `sigma + sigma_per_m * d`. The robust kernel limits the pull of outliers.

A log line every 10 s counts the pairs by outcome.

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `odom_topic` | string | `"/perception/visual_odometry/odometry"` | Input `nav_msgs/Odometry`. Messages in another `header.frame_id` than the first one are ignored. The source should publish nothing while it is lost. |
| `add_factors` | bool | `true` | `false`: shadow mode, which measures, gates and publishes residuals but adds no factors. |
| `time_offset` | double | `0.0` | Seconds added to the message stamps, e.g. for cameras that stamp at arrival instead of exposure. |
| `max_gap` | double | `0.15` | Longest time (s) between samples that is interpolated across. Use 3-5 x the source period, so that one lost message does not cost a pair. |
| `max_speed` | double | `50.0` | A faster step (m/s) is a jump. Set it to about twice the platform's top speed. `0`: off. |
| `max_angular_speed` | double | `10.0` | Same for the rotation (rad/s). |
| `max_jump` | double | `0.5` | A step that differs by more than this (m) from both neighbouring steps is a jump. Keep it above the source's noise. `0`: off. |
| `max_jump_angle` | double | `0.2` | Same for the rotation (rad). |
| `max_pending_age` | double | `3.0` | Drop a pair the odometry has not covered after this many seconds of newer state time. |
| `buffer_duration` | double | `30.0` | Seconds of odometry history kept. |
| `rot_sigma` | double | `0.005` | Rotation sigma floor (rad). |
| `rot_sigma_per_m` | double | `0.002` | Added rotation sigma per metre between the states (rad/m). |
| `trans_sigma` | double | `0.05` | Translation sigma floor (m). |
| `trans_sigma_per_m` | double | `0.03` | Added translation sigma per metre between the states. |
| `robust_kernel` | string | `"huber"` | `none`, `huber` or `cauchy`. |
| `robust_k` | double | `1.345` | Robust kernel parameter. |
| `gate_trans` | double | `1.0` | Reject a pair that disagrees with the graph by more than this (m). `0`: off. |
| `gate_rot` | double | `0.1` | Same for the rotation (rad). |

Reads the global `frames.base_link` (eidos' body frame, e.g. `base_footprint`).

## Topics

| Topic | Type | Description |
|---|---|---|
| `<odom_topic>` (sub) | `nav_msgs/Odometry` | External odometry. |
| `<name>/residual` (pub) | `geometry_msgs/PoseStamped` | Per measured pair: `rel_measured^-1 * rel_graph`. Stamped at the later state and expressed in `frames.base_link`. |

## Limits

- Only relative motion is used. The message covariance is ignored.
- The gate compares with the graph, which is mostly LISO. Where LISO itself fails, a correct measurement can be gated. Set the gates to `0` there and rely on the robust kernel.

## Example

```yaml
factor_plugins:
  - "gps_factor"
  - "liso_factor"
  - "visual_odometry_factor"

visual_odometry_factor:
  plugin: "eidos::OdometryFactor"
  odom_topic: "/perception/visual_odometry/odometry"
  max_gap: 0.15        # 3 x the 20 Hz period: one lost message is interpolated across
  max_speed: 30.0      # about twice the car's top speed
  add_factors: false   # shadow mode first: inspect visual_odometry_factor/residual
```
