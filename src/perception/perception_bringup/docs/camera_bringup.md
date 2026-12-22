# Camera Bringup

The Hikrobot cameras are NITROS nodes and run inside the perception component
container. They are launched as part of the perception stack:

```sh
ros2 launch perception_bringup perception.launch.yaml
```

When testing not directly on the car (e.g. with a rosbag), disable the live cameras as follows:

```sh
ros2 launch perception_bringup perception.launch.yaml live_cameras:=false
```

To load the cameras into an existing component container on their own (e.g. for
debugging or bag recording), use the camera launch directly:

```sh
ros2 launch perception_bringup all_cameras_composed.yaml container_name:=<container>
```

> NOTE: Because ROS2 does serialization/deserialization regardless of middleware (even with Zenoh SHM), using 12 cameras at once is not possible without having them inside the same component container alongside any nodes that require camera data. As a result, cameras are launched inside the perception docker container alongside any perception nodes. This makes it so that all nodes that require camera do not do any serialization/deserialization to get images.

> NOTE: The camera pipeline runs on NVIDIA Isaac ROS (NITROS): frames are GPU-rectified (`isaac_ros_image_proc`) and the rectified stream is NVENC-encoded to H.264 on `image_rect_h264`, with an optional JPEG stream on `image_rect_compressed` (toggle via the `enable_jpeg` launch arg, which is CPU-bound).

## NITROS lifecycle fork compatibility

The lifecycle fork pinned in `docker/perception.Dockerfile` changes the NITROS
C++ binary interface, including format callbacks from `rclcpp::Node&` to
`NitrosNodeInterfaces`. Its core library cannot be combined with NVIDIA's
prebuilt NITROS type libraries or image processing nodes, even when both report
version 4.5.0. The Dockerfile therefore also includes source builds of the image,
camera info, tensor list, and compressed image types, plus the rectifier and
H.264 encoder, against the same fork.

If the fork's core library ends up loading NVIDIA's prebuilt type libraries
instead of the fork-built ones, the component container crashes right after
`Successfully allocated 3 CUDA streams`, and lifecycle service timeouts follow.
The timeouts are a side effect of the crash: the fork is
calling NVIDIA's packaged libraries in `/opt/ros/jazzy/lib` instead of its own.

To prevent this, the image does not install NVIDIA's apt packages for these
components (`ros-jazzy-isaac-ros-nitros`, `-image-proc`, `-h264-encoder`,
`-cvcuda-utils`), only their binary dependencies. Do not add them back, directly
or through a package that depends on them; doing so puts the incompatible
libraries in `/opt/ros/jazzy`.

These packages are built with `BUILD_TESTING=OFF` and are not covered by
`watod test perception`. When changing the pin, check lifecycle behavior,
rectification, and H.264 encoding on a GPU machine.

## Computer specific

The cameras are plugged into a switch that is connected to the main computer.

Type `ipconfig` to see network interfaces.

The switch is on `enp8s0f1` (the port of SFP network card closer to the motherboard), where:

en = Ethernet
p8 = PCI bus 7
s0 = slot 0
f1 = function 1

Key things to check for:
- Default and max recieve buffer size of 10485760
- Maximum Transmission Unit (MTU) value is 9000 for the interface:

## Hikrobot Camera Specific

To configure permanent settings for cameras, use the MVS tool located at:

```sh
/opt/MVS/bin/MVS.sh
```

We use [camera_aravis2](https://github.com/FraunhoferIOSB/camera_aravis2) to communicate with Hikrobot cameras throught the GenICam standard interface.

The config file located at perception_bringup/config/MV-CU013-80GC_master_config.mfs can be loaded in the MVS software to ensure camera settings are consistent.

## Image settings

`config/hikrobot_camera_config.yaml` is applied to every camera on each launch, so it overrides
whatever is saved on the camera for the features it sets. camera_aravis2 only reads a fixed set of
keys in `AcquisitionControl` and `AnalogControl`. Every other GenICam feature (exposure/gain limits,
gamma, the metering AOI, the brightness target) must go under `BEGIN:` or `END:`, where it is applied
in alphabetical order. A feature placed anywhere else is silently ignored.

What the config sets on every camera:

- `GammaSelector: sRGB` with `GammaEnable: true`. Without it the output is linear and looks dark.
- Auto-exposure and auto-gain meter on an AOI, not the whole frame. Pano cameras use rows 0-831, which
  leaves out the roof rail and hood. Lower cameras leave out the ego-vehicle wedge.
- Exposure is between 31 and 15000 µs, and gain is at most 15 dB.
- Hardware trigger from the camera trigger board (`src/perception/camera_trigger`): trigger input
  on Line0 (rising edge), strobe output on Line1 (high while exposing). `TriggerMode` is `"On"`, so
  each camera takes one frame per board pulse (20 Hz), with `AcquisitionFrameRateEnable: false`.
  To free-run instead, set `TriggerMode: "Off"` and `AcquisitionFrameRateEnable: true`. With
  trigger on, a camera sends **no frames** while the board
  isn't pulsing. The selectors (`LineSelector`, `TriggerSelector`) must be written before the
  features they select, so these keys use the driver's `#N_` prefix (`"#1_TriggerSelector"`): `BEGIN`
  and `END` are applied alphabetically, the prefix sets the order and is stripped before writing.
  Quote these keys (an unquoted `#` starts a YAML comment) and use one digit (`#10_` sorts before `#2_`).

To check what a camera is actually running, read it while no driver is using it:

```sh
arv-tool-0.8 -n <guid> control GammaEnable AutoExposureTimeUpperLimit AutoGainUpperLimit Brightness TriggerMode TriggerSource StrobeEnable
```

## Timestamps

The Hikrobot cameras do not support PTP. By default, each image is stamped with the time its
first packet reached the computer, which includes exposure, readout, network and driver delay
(varies per frame by tens of ms).

With `device_clock_stamp_enable: true` (in `config/hikrobot_camera_config.yaml`), the driver
instead stamps each image with the camera's internal capture timestamp, mapped onto the computer
clock per camera using the minimum of `arrival - device` over a sliding window:

| Parameter | Default | Meaning |
|---|---|---|
| `device_clock_stamp_enable` | `false` | Use the device clock. `false` keeps the arrival-time stamps |
| `device_clock_window_s` | `10.0` | Offset estimation window. Arrival time is used for the first window after start-up |
| `device_clock_latency_ms` | `0.0` | Constant transfer latency subtracted from stamps. Calibrate before changing |

When enabled, every camera logs a summary every 5 s:

```text
(camera_pano_nn) device clock: converged=1 offset=... s (change +0.012 ms) arrival-stamp min/mean/max=7.90/9.40/31.20 ms clamped=0 resets=0 frames=100
```

`change` should stay well under 1 ms, `arrival-stamp min` must be >= 0, and `clamped` and
`resets` should be 0. To measure stamp jitter for all cameras, run
`camera_aravis2/scripts/stamp_jitter.py` from the `camera_aravis2_nitros` repository.

### Trigger stamps

With the cameras in trigger mode, `trigger_stamp_enable: true` stamps each image with the time
of the trigger pulse that captured it, as reported by `camera_trigger` on `/camera_trigger`. All
cameras then get the same stamp for the same pulse.

Needs `device_clock_stamp_enable: true`, the `camera_trigger` node running and the computer clock
synced to GPS (chrony).

| Parameter | Default | Meaning |
|---|---|---|
| `trigger_stamp_enable` | `false` | Use trigger pulse times. `false` keeps the device clock stamps |
| `trigger_topic` | `/camera_trigger` | Topic the pulses come in on |
| `trigger_period_s` | `0.05` | Trigger period (20 Hz) |
| `trigger_latency_ms` | `9.0` | Pairing only: expected delay (ms) from pulse to device clock stamp (0–18 ms) |
| `trigger_pair_tolerance_ms` | `15.0` | Pairing only: max distance (ms) between a frame and a pulse |
| `trigger_tolerance_ms` | `1.0` | Once paired: max distance (ms) between the predicted capture time and a pulse for a match |
| `trigger_holdover_s` | `10.0` | Time (s) without a matched frame before dropping lock and re-pairing |
| `trigger_stale_s` | `0.5` | No valid pulses for this long = round stamps to the 50 ms grid |

A frame only gets a pulse if one was reported within the tolerance. Otherwise it keeps its device
clock stamp. When enabled, every camera adds a line to the 5 s summary:

```text
(camera_pano_nn) trigger: matched=100 rounded=0 unmatched=0 not_yet=0 no_clock=0 large_round=0 dropped=0 residual min/max=0.31/1.12 ms
```

- `matched`: stamped with the pulse time. Should be every frame.
- `rounded`: no valid pulses (trigger node down or clock not synced), rounded onto the 50 ms grid.
- `unmatched`: pulses are coming in but none is close enough. If most frames are unmatched,
  `trigger_latency_ms` probably needs tuning (check `residual`).
- `not_yet`: the frame was stamped before its pulse report arrived.
- `no_clock`: device clock not converged yet (first `device_clock_window_s` after start-up).
- `dropped`: frames missing, from gaps in the device clock.

With `device_clock_stamp_enable: true`, every camera also publishes a status named
`<camera>: timestamps` on `/diagnostics` once per second (Foxglove's diagnostics panel shows it).
ERROR means no frames for 2 s (in trigger mode: the board is not pulsing), or more than half of the
frames matching no pulse while pulses arrive (`trigger_latency_ms` / `trigger_tolerance_ms` wrong,
or `TriggerMode` not `"On"`). WARN covers rounded stamps, a few unmatched frames, dropped frames
and the device clock converging.
