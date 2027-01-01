# MultiViewOdometryFactor

**Class:** `eidos::MultiViewOdometryFactor`
**Type:** Factor: state-creating via `produceFactor` (`mode: create`), or latching via `latchFactor` with its own keyframes only while no other plugin makes any (`mode: latch`)
**XML:** `factor_plugins.xml`

Keyframes and odometry from camera images alone. The motion between keyframes is measured by a multi-view model (MapAnything, served by `src/perception/map_anything`) from the images of all configured cameras, which also returns each keyframe's dense coloured point cloud. It needs no lidar: with `ImuFactor` and `GpsFactor` it makes a camera + IMU + GPS graph.

This is an **experiment**: MapAnything's odometry is about 5–7 % per step, against 1.5 % for LISO. See `src/perception/map_anything/README.md`.

## How It Works

1. **Choose.** A worker thread picks keyframes at camera frame times:
   - the first one as soon as tracking begins;
   - then the first time the GPS (`gps_topic`) shows `keyframe_distance` of travel since the previous keyframe, or `keyframe_max_interval` after it, whichever comes first.

   The GPS only times the keyframes; it does not enter this plugin's factors. With `keyframe_trigger: camera` no GPS is read: the speed of the last accepted measurement predicts when `keyframe_distance` is covered. A keyframe is skipped if a camera has no image within `frame_tolerance` of it; the next frame is tried.
2. **Measure.** The pose service returns the rig's motion from the previous keyframe's images to the new one's, and with `cloud.enabled` the new keyframe's points in the rig frame (one per `cloud.voxel`, up to `cloud.max_range` from their camera). One request takes about 0.7 s for two sets of 8 images on an RTX 4090, 3.5 s with the points.
3. **Check.** A measurement is rejected when fewer than `min_cameras` cameras contributed, or when they disagree by more than `max_trans_spread` / `max_rot_spread`.
4. **Create.** `produceFactor()` creates the state at the images' time with:
   - a `BetweenFactor<Pose3>` from the previous keyframe, `Diagonal::Sigmas([rot_sigma ×3, σt ×3])`, `σt = trans_sigma + trans_sigma_per_m · distance`, in a robust kernel;
   - the previous keyframe's optimized pose composed with the measured motion as the initial value.

   The points are stored under `<name>/cloud` (format `pcl_xyzrgb_binary`); point `KeyframeMapVisualization.pointcloud_from` at it to see a map that grows and follows the graph's corrections.

**Lidar depth (optional, `depth.enabled`).** MapAnything also accepts metric depth per image. With it, the plugin keeps the recent scans of a spinning lidar (`depth.lidar_topic`) and the vehicle's body twist from an odometry topic of eidos' own (`depth.odometry_topic`, e.g. `ImuFactor`'s). For each image, the points fired within `depth.window` of the image's time are moved to that time and into the camera's frame, and sent with the images; the server turns them into sparse depth maps.
- The image's time is its stamp + `time_offset`.
- Each row of an organized scan is one firing, in time order over `depth.sweep_period`, with the scan stamped at the end of the revolution (velodyne driver).
- Motion between firing and image is a constant twist over at most a few tens of ms.
- Extrinsics come from TF: `base_link` <- lidar and camera <- `base_link`. Projected depth is only as good as both; see `tools/camera_lidar_calibrate.py`.

On the July 7 2026 drive, lidar depth halved MapAnything's per-step translation error (6.5 % to 3.7 %) but not its rotation error; see the map_anything README.

**Bias states (optional, `bias.enabled`).** MapAnything's errors are not zero-mean. On the July 7 2026 drive with lidar depth:
- distances were 3.7 % short, drifting from 2 % to 5 % over the drive;
- yaw leaned left by 0.027° per metre travelled (none while stopped);
- turns were reported about 4 % too small.

A plain BetweenFactor treats such errors as noise, and the graph bends its other states to fit them; with the IMU, the yaw lean ended up in the gyro bias. With `bias.enabled`, every state i also gets a bias vector `c<i>` (translation scale, yaw per metre, rotation scale), and the measurement becomes a `BiasedRelativePoseFactor` (`include/eidos/utils/biased_relative_pose_factor.hpp`):

`measured = Pose3(Rz(yaw_per_m * |t|) * Exp((1 + rotation_scale) * Log(R)), (1 + scale) * t)` for the true relative pose (R, t).

The first bias has a zero-mean prior (`bias.prior_sigma`); each later one follows a random walk from the previous (`bias.random_walk` per √s). The biases are only observable with other sensors: the gyro sees rotation errors, and the IMU and GPS see the scale. The estimate is published on `<name>/bias`.

A measurement that failed or was rejected adds no factor:
- with `create_without_measurement: true`, the state is still created, and other plugins (e.g. `ImuFactor`) must constrain it;
- otherwise the keyframe is dropped and the next one is measured from the previous keyframe.

**A new anchor.** The images of two keyframes get harder to match the further apart they are. After 3 failed measurements in a row from a previous keyframe at least 2 s old, the plugin therefore measures between newer images. Once that works, the older of the two becomes a state, and the chain goes on from there. Nothing measured the motion over the gap, so that state only gets a loose link to the previous one: the speed after the gap held over all of it, with 1 rad and 10 m plus 30 m per second as sigmas. Without other sensors the map is only roughly right across such a gap. While nothing can be measured, no state is made. This also applies to own keyframes in latch mode, and not with `create_without_measurement`, where every keyframe becomes a state anyway. With `keyframe_trigger: camera` in latch mode, taking over from another plugin always needs a measurement, so there it applies with `create_without_measurement` too. It then starts after the first measurement that is rejected (a failed service call does not count), whatever the age of the previous state, and makes a state once the travel reaches `fallback_distance`: the last measurement from that state that worked, plus the speed after it. A step no longer than the disagreement between the cameras counts as standing still. With one camera there is no such disagreement, and this check does nothing.

**Slower than the keyframes.** When a due keyframe is more than `max_lag` behind the newest images, the plugin skips to those and warns with the lag, so states are at most about `max_lag` plus two measurements old. In latch mode it skips to the newest waiting state once the waiting states span more than `max_lag`; the measurement then goes across the skipped states, which keep the factors of the plugin that made them. A shorter lag, e.g. after one slow answer, is caught up without skipping. If the warning keeps coming, use fewer cameras, a faster server or a larger `keyframe_distance`.

With `add_factors: false` (shadow mode) every keyframe becomes a state without a visual factor, so other plugins can be scored on the same keyframes, and the measurements are still published.

**The model service.** In create mode `isReady()` waits until the pose service is up and every camera has sent images, but at most `ready_timeout` (30 s of node time since activation, not counted before `/clock` runs). After that it logs one warning with what is missing and eidos starts anyway, so a missing camera never keeps e.g. LISO from tracking. Latch mode never waits. What happens without the service:
- **The camera is the only plugin that creates states** (also with `ImuFactor` and `GpsFactor`): tracking begins, but no state is made until the service is up. The first state is then the map's origin. In a prior map it would sit at the pose found by relocalization, which the vehicle has left by then: if it comes more than 1 s after the start of tracking, the plugin makes no state and logs an error, and eidos has to be restarted.
- **Another plugin creates states too** (e.g. `LisoFactor`): that plugin tracks alone, and the camera joins when the service is up.
- **The service disappears later:** states go on without measurements if `create_without_measurement` or shadow mode allows it, otherwise no camera states are made meanwhile. Measuring starts again when it is back.

**Create mode next to another creating plugin** (e.g. `LisoFactor`) needs `ImuFactor`, `state_reorder_delay` above the usual time from an image to its measured keyframe, so that states enter the graph in time order (a model slower than the keyframes makes that up to `max_lag` plus two measurements), and `imu_factor.min_position_sigma: 0.001`, because states of two plugins can be less than a millisecond apart. A state that still comes too late and has no measurement, such as the camera's first one, gets a loose tie to the latest state (see the eidos README). Our replays used 0.5 s.

**Known limit:** with two creating plugins, the live position can drift while the car stands, because only the camera adds states there, and it jumps back at LISO's next state (by up to 0.54 m, 1.09 m and 1.14 m on three Boreas drives, in stops of up to 50 s); the final path does not show this.

An answer that is not a finite pose counts as failed.

**Cameras.** Every configured camera is needed: while one sends nothing, nothing is measured and a warning names it. `min_cameras` is about the cameras the service could use, not about missing images. Remove a dead camera from `cameras`.

**Dense points.** `cloud.enabled` needs the Python server (`server:=python`). The C++ node returns none, and the plugin warns.

States are created about one pose-service call after their time. `GpsFactor` and `ImuFactor` match states by their timestamp, so this delay does not change what they attach.

## Latch mode

**Latch to LISO only together with the IMU and GPS factors, with `bias.enabled: true`.** MapAnything's yaw has a constant error (0.13° per step on the July 7 2026 drive), and with the default sigmas it outweighs LISO's. Without IMU and GPS the final error of that drive rose from 3.7 to 135 m; with both it did not change (`tools/eidos_regression`). In latch mode the plugin logs a warning at activation when `bias.enabled` is false or no `eidos::GpsFactor` is loaded.

With `mode: latch` the keyframes are the states another plugin creates, e.g. `LisoFactor`'s, and the plugin adds camera factors between them:

1. **Queue.** `latchFactor()` queues every new state of another plugin.
2. **Measure.** The worker takes the images nearest to the state's time (once every camera has delivered a later image, or has been silent for `max_frame_wait`) and measures the motion from the previous keyframe's images, with lidar depth if enabled.
3. **Move to the states' times.** The images are not taken at the states' times. Both ends of the measurement are moved from the images' times to the states' times at constant velocity along the neighbouring keyframes (`motionSinceKeyframe()`, as `VisualLoopClosureFactor` does).
4. **Deliver.** The checked measurement becomes a `BetweenFactor` (or `BiasedRelativePoseFactor`) between the two states, added on a later `latchFactor()` call. It arrives one or more states late, because a measurement takes about a second.

**Own keyframes when nobody else makes states.** When no plugin has created a state while the GPS shows `fallback_distance` of travel (e.g. the lidar is out and LISO makes none), the plugin creates keyframes itself, as in create mode. It measures the first from the last state of the chain, then makes one every `keyframe_distance` or `keyframe_max_interval`. As soon as another plugin creates a state again, it is measured from the last own keyframe. One chain of keyframes, and one bias chain, runs through both kinds.

An own keyframe is measured before it becomes a state. If another plugin created a newer state while it was being measured, the SLAM loop drops it, and that state is measured instead, so states stay in time order. With `create_without_measurement`, an own keyframe whose measurement failed is still created; `ImuFactor` must then constrain it.

Own keyframes do not work with `state_reorder_delay` above 0, and the plugin refuses that combination at start-up. It learns of a state when the state enters the graph, so during the delay it would take over from a healthy LISO and not hand back. Set `state_reorder_delay` or `fallback_distance` to 0.

While parked, LISO creates no states but the GPS shows no travel either, so the plugin adds nothing. Without a `gps_topic` it never creates states, unless `keyframe_trigger` is `camera`: then it measures the motion since the last state when the last measured speed makes `fallback_distance` (and a tenth more), but not within 0.5 s and at least once every `keyframe_max_interval`, and makes a keyframe once the measured motion reaches `fallback_distance`. LISO must therefore make its states well within that time. After rejected looks the way since the last state is not measured: the speed of the first look that works counts for it only if it is at most 2 s long. Otherwise 0.3 m of noise at a parked car became many metres after a minute, and the camera took over. If that is short of `fallback_distance` and the car moves, the next looks go on from the newest images and add up as vectors, so slow driving gets there too. Steps below 0.2 m/s do not count: looks at a standing car drift by a few centimetres a second, always the same way. Every rejected look is logged with its reason, length and the disagreement between the cameras.

**Lidar outages.** The camera worker waits for the lidar to fire past each image's time only while the lidar keeps up; a lidar more than 0.5 s behind the images is taken to be out. Images then go without depth instead of holding up every measurement for 2 s.

**LISO after the outage** needs `liso_factor.reacquire.gap`; see [LisoFactor](liso_factor.md).

On the July 7 2026 drive, see `tools/eidos_regression/README.md` for the configurations it is tested in.

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `mode` | string | `"create"` | `create`: the plugin makes the keyframes. `latch`: camera factors between other plugins' states, own keyframes only while there are none (see Latch mode). |
| `fallback_distance` | double | `10.0` | Latch mode: GPS travel without any new state before the plugin makes keyframes itself (m). `0`: never. With LISO making one every 5 m, 10 m means two are missing. Needs `state_reorder_delay: 0`. |
| `max_frame_wait` | double | `0.5` | Latch mode: a camera silent this long (s) after a state no longer delays measuring it. |
| `cameras` | string[] | `[]` | Camera names. A keyframe's time is its first camera's image stamp. |
| `image_topic` | string | `"/{camera}/image_rect_compressed"` | `sensor_msgs/CompressedImage` per camera; `header.frame_id` must be the camera's optical frame. |
| `frame_tolerance` | double | `0.06` | Largest time between a keyframe and each camera's image (s). |
| `buffer_duration` | double | `2.0` | Seconds of images kept per camera. Must cover the time one measurement takes. |
| `pose_service` | string | `"/perception/map_anything/estimate_relative_pose"` | `eidos_msgs/srv/EstimateRelativePose`. |
| `service_timeout` | double | `10.0` | Seconds to wait for a response. |
| `send_image_refs` | bool | `false` | Send camera + stamp only, and the images only if the server answers `need_images`. Needs the C++ map_anything node with live frames (`ros2 launch map_anything map_anything.launch.yaml container:=perception_container`); saves the JPEG transfer and decode (about 50 ms per request). |
| `time_offset` | double | `0.0` | An image was taken at its stamp + this (s). States are created at that time, and lidar depth is moved to it. |
| `gps_topic` | string | `"/novatel/oem7/fix"` | `sensor_msgs/NavSatFix` timing the keyframes. Empty: by time only. |
| `keyframe_trigger` | string | `"gps"` | What tells the distance travelled: `gps` (`gps_topic`), or `camera`, the plugin's own measurements (`gps_topic` is then not read; needs `keyframe_max_interval`). |
| `keyframe_distance` | double | `5.0` | GPS travel between keyframes (m); in latch mode, between own keyframes. |
| `keyframe_max_interval` | double | `1.0` | Longest time between keyframes (s), e.g. when stopped; in latch mode, between own keyframes. `0`: none (needs `gps_topic`). |
| `add_factors` | bool | `true` | `false` = shadow mode: create the states, measure and publish, add no factors. |
| `create_without_measurement` | bool | `false` | Create the state when its measurement failed or was rejected. Another plugin should constrain every state; one that none does gets a loose tie to the latest state (see the eidos README). |
| `cloud.enabled` | bool | `true` | Ask for and store each keyframe's dense points. |
| `cloud.voxel` | double | `0.2` | One point per voxel of this size (m). |
| `cloud.max_range` | double | `40.0` | Drop points farther than this from their camera (m). |
| `cloud.every_n` | int | `1` | Ask for the points on every n-th keyframe only. A request with points takes about 3× as long (3.5 s against 0.7 s for 2 × 8 images). |
| `depth.enabled` | bool | `false` | Send lidar points as metric depth with the images. |
| `depth.lidar_topic` | string | `"/lidar_cc/velodyne_points"` | Organized `sensor_msgs/PointCloud2` of a spinning lidar. |
| `depth.odometry_topic` | string | `"imu_factor/odometry"` | `nav_msgs/Odometry` whose twist (body frame) moves points to the image's time. |
| `depth.sweep_period` | double | `0.05` | Seconds per revolution; rows of a scan are its firings in time order, stamped at the end. `0`: all points at the stamp. |
| `depth.window` | double | `0.03` | Use points fired this close to the image's time (s); with a 50 ms revolution each direction is fired once. |
| `depth.min_range` | double | `1.0` | Closest point used (m). |
| `depth.max_range` | double | `60.0` | Farthest point used (m). |
| `depth.buffer_duration` | double | `2.0` | Seconds of scans and twist kept. |
| `min_cameras` | int | `2` | Reject a measurement averaged over fewer cameras. |
| `max_trans_spread` | double | `1.0` | Reject if the cameras' estimates disagree by more (m, RMS). |
| `max_rot_spread` | double | `0.05` | Same for rotation (rad). |
| `rot_sigma` | double | `0.008` | Rotation sigma (rad). |
| `trans_sigma` | double | `0.05` | Translation sigma floor (m). |
| `trans_sigma_per_m` | double | `0.07` | Added translation sigma per metre measured. |
| `robust_kernel` | string | `"huber"` | `none`, `huber` or `cauchy`. |
| `bias.enabled` | bool | `false` | Estimate the measurement biases as graph states (needs other plugins that observe them, e.g. `ImuFactor`, `GpsFactor`). |
| `bias.prior_sigma` | double[3] | `[0.1, 0.002, 0.1]` | First state's bias prior: translation scale, yaw per metre (rad/m), rotation scale. |
| `bias.random_walk` | double[3] | `[0.002, 2e-5, 0.002]` | Bias change per √s between states, same order. |
| `robust_k` | double | `1.345` | Robust kernel parameter. |
| `ready_timeout` | double | `30.0` | Create mode: longest time to hold back the start of tracking while the pose service or a camera is missing (s, node time). `0`: do not wait. |
| `max_lag` | double | `1.0` | Skip keyframes when further behind the newest images than this (s). `0`: never skip. |
| `max_queue` | int | `30` | Create mode: measured keyframes waiting for the SLAM loop before the worker pauses. Latch mode: states waiting to be measured before the oldest is skipped (the next measurement then spans it). |

Reads the global `frames.base_link`; the pose service is asked for the motion of that frame, so TF must connect it to the camera frames.

## Topics and Services

| Name | Type | Description |
|---|---|---|
| `<image_topic>` (sub) | `sensor_msgs/CompressedImage` | One per camera. |
| `<gps_topic>` (sub) | `sensor_msgs/NavSatFix` | Keyframe timing. |
| `<depth.lidar_topic>`, `<depth.odometry_topic>` (sub) | `sensor_msgs/PointCloud2`, `nav_msgs/Odometry` | Lidar depth, if enabled. |
| `<name>/measurement` (pub) | `eidos_msgs/LoopClosureMeasurement` | Every measurement (`candidate_source: consecutive`), with the graph's relative pose of the same two states once optimized. |
| `<name>/bias` (pub) | `geometry_msgs/Vector3Stamped` | With `bias.enabled`: the newest state's bias estimate (x = translation scale, y = yaw per metre in rad/m, z = rotation scale). |
| `<pose_service>` (client) | `eidos_msgs/srv/EstimateRelativePose` | Rig motion between two image sets, and the second set's points. |

## Map Data

| Data key | Format | Content |
|---|---|---|
| `<name>/cloud` | `pcl_xyzrgb_binary` | The keyframe's dense points in `base_link` (x, y, z, rgb). |

## Example

```yaml
factor_plugins: ["multiview_odometry_factor", "imu_factor", "gps_factor"]

multiview_odometry_factor:
  plugin: "eidos::MultiViewOdometryFactor"
  cameras: ["camera_pano_nn", "camera_pano_ne", "camera_pano_ee", "camera_pano_se",
            "camera_pano_ss", "camera_pano_sw", "camera_pano_ww", "camera_pano_nw"]
  buffer_duration: 4.0
  create_without_measurement: true   # ImuFactor constrains every state

keyframe_map_visualization:
  pointcloud_from: "multiview_odometry_factor/cloud"
```

Latch mode, on LISO's states, with IMU and GPS:

```yaml
factor_plugins: ["liso_factor", "imu_factor", "gps_factor", "multiview_odometry_factor"]

liso_factor:
  reacquire:
    gap: 1.0                     # start a new chain after a lidar outage

multiview_odometry_factor:
  plugin: "eidos::MultiViewOdometryFactor"
  mode: "latch"
  fallback_distance: 10.0        # own keyframes while LISO makes none
  create_without_measurement: true
  cameras: ["camera_pano_nn", "camera_pano_ne", "camera_pano_ee", "camera_pano_se",
            "camera_pano_ss", "camera_pano_sw", "camera_pano_ww", "camera_pano_nw"]
  depth:
    enabled: true
  bias:
    enabled: true
  cloud:
    enabled: false
```
