# Lanelets

Detects lane geometry from the camera rig and LiDAR using
[wato-SemVecNet](https://github.com/WATonomous/wato-SemVecNet) (`CUDA-SemVecNet`).

## How it works

1. Pair each multi-camera image with the closest LiDAR cloud, and use the latest camera calibration.
2. Look up TF at the cloud timestamp.
3. Run `SemVecNet::forward`, which returns labelled polylines (divider, boundary, crossing, centerline).
4. Publish the polylines, a top-down preview, and the lanelets built from them.

| Output topic | Type | Contents |
| --- | --- | --- |
| `/perception/semvecnet_polyline_markers` | `visualization_msgs/MarkerArray` | Every polyline, in `map` |
| `/perception/semvecnet_preview/compressed` | `sensor_msgs/CompressedImage` | PNG: semantic input map and top-down polylines |
| `/perception/detected_lanelets` | `lanelet_msgs/MapVisualization` | Lanelets, in `map` |

Each centerline becomes one lanelet, bounded by the nearest boundary or divider on each side
(0.5 to 3.5 m away on average). A centerline missing either side is skipped, and nothing is
published if no lanelets remain. IDs change every frame. This is geometry only, not a routable
map: there is no topology or traffic rules.

**Inputs:** compressed images and camera info from `multi_camera_sync`, plus
`/lidar_cc/velodyne_points` (override with `cloud_topic:=...`).

**TF needed:** cloud frame to each camera frame, cloud frame to `map`, and `rear_axle` to `map`.
A frame with missing calibration, TF, or LiDAR points is skipped.

Parameters are documented in [`config/params.yaml`](config/params.yaml).

## Models

Put these in `models/semvecnet/` on the host (mounted at `/opt/watonomous/models`):

- `hrnet_ocrnet_mapillary_b8_s1.plan`: build with `CUDA-SemVecNet/tool/export_hrnet_batched.sh`.
  It must match the container's TensorRT version and your GPU.
- `semvecnet.onnx`

## Run (deployment)

First create `watod-config.local.sh` in the repo root. Use the version that matches where your
sensor data comes from.

**On the car, with real cameras:**

```sh
export ACTIVE_MODULES="perception"  # add any other modules you are running
export CUDASM=89                    # the car's GPU: 86 Ampere, 89 Ada
```

Don't set `PERCEPTION_LIVE_CAMERAS` or `PERCEPTION_USE_SIM_TIME` here. The defaults start the
camera drivers and use the system clock. Remove any bag replay settings left over from local
testing, or the cameras won't start.

**Locally, replaying a bag:**

```sh
export ACTIVE_MODULES="perception"
export CUDASM=89                      # your GPU: 86 Ampere, 89 Ada
export PERCEPTION_LIVE_CAMERAS=false  # don't start camera drivers; images come from the bag
export PERCEPTION_USE_SIM_TIME=true   # follow the bag's clock
```

Then build and start:

```sh
./watod -m perception build
./watod up -d
```

The image build fetches SemVecNet from wato-SemVecNet at the commit pinned in
`modules/docker-compose.yaml` (`semvecnet_source`). **After merging SemVecNet changes, update
that commit.** To build from a local clone instead, set `SEMVECNET_SOURCE_DIR` to its
`CUDA-SemVecNet` folder. Set `CUDASM` for your GPU (`86` Ampere, `89` Ada; default `89`).

Lanelets is on by default. Disable it with `PERCEPTION_ENABLE_LANELETS=false` in
`watod-config.local.sh`.

## Run (development)

The dev image does not include SemVecNet, so build it yourself. Set
`ACTIVE_MODULES="perception:dev"` in `watod-config.local.sh`, run `./watod up`, then open a shell
with `./watod -t perception_bringup_dev`. Clone wato-SemVecNet somewhere the container can see,
and after the other ROS dependencies are built:

```sh
source /ws/install/local_setup.bash
ORT=/ws/install/onnxruntime_gpu_vendor

cmake -S /path/to/wato-SemVecNet/CUDA-SemVecNet -B /tmp/semvecnet-build \
  -DCMAKE_INSTALL_PREFIX=/ws/semvecnet-install \
  -DCMAKE_CUDA_ARCHITECTURES=89 \
  -DONNXRUNTIME_ROOT=$ORT \
  -DCMAKE_INSTALL_RPATH=$ORT/lib \
  -DBUILD_TESTING=OFF
cmake --build /tmp/semvecnet-build
cmake --install /tmp/semvecnet-build

colcon build --packages-select lanelets --cmake-args \
  -Dsemvecnet_DIR=/ws/semvecnet-install/lib/cmake/semvecnet \
  -DONNXRUNTIME_ROOT=$ORT
colcon build --packages-select perception_bringup

source /ws/install/local_setup.bash
export LD_LIBRARY_PATH="$ORT/lib:${LD_LIBRARY_PATH:-}"
ros2 launch perception_bringup perception.launch.yaml \
  live_cameras:=false enable_lanelets:=true use_sim_time:=true
```

To launch only this node (with `multi_camera_sync` running or its outputs in the bag):
`ros2 launch lanelets lanelets.launch.yaml use_sim_time:=true`.

## Replay a bag

1. Use the bag replay config and start as in [Run (deployment)](#run-deployment).
2. Wait for `Lanelets preprocessing ready`, then run `./watod bag play <bag> --clock`.
3. In Foxglove, connect to the URL printed by `watod up` and import
   `config/foxglove_config/Panorama_SemVecNet.json` (cameras and preview), or use
   `track_testing.json` (3D polylines, fixed frame `map`).

Polyline colors: red boundary, green centerline, gold divider, blue pedestrian crossing.

### Without localization

The node needs a `map` frame, which localization normally provides. When you run only the
perception container, nothing publishes it and every frame would be skipped.
`scripts/odom_to_map_tf.py` fills that gap by publishing `map -> base_footprint` from
`/novatel/oem7/odom`.

It only takes effect when localization is absent. The lanelets launch always starts it, but it
waits for 5 s of odometry, stays quiet if another source already provides the transform, and
stops if one appears later. It also needs the static transform from the odometry child frame to
`base_footprint`.

It is for testing, not localization: the `map` origin is wherever it started. Disable it with
`odom_tf_fallback:=false` on the lanelets launch.
