# EVE closed loop on Ring Road

Run WATO’s ROS 2 Jazzy perception, localization, behaviour, planning and controller processes against the simulated EVE. This is a headless Linux x86-64 test. The browser’s **Drive** button still uses the local simulator. You can review a recorded EVE drive in the browser or Foxglove.

Use Docker, the Ring Road Drive Pack and, for the eight-camera run, a compatible NVIDIA GPU with container support. The test container requires only loopback. It refuses to start on a host network. It launches no vehicle drivers.

## Build the base and GPU images

Run these commands from the monorepo root with the simulator changes committed. Using a Git archive keeps local models, recordings, credentials and build products outside both Docker contexts.

```bash
git archive HEAD src/action src/perception src/infrastructure src/world_modeling \
  tools/watosim/CMakeLists.txt tools/watosim/watosim tools/watosim/tools/eve.Dockerfile \
  | docker build --progress=plain -t watosim:eve26 -f tools/watosim/tools/eve.Dockerfile -

git archive HEAD src/perception/bevfusion tools/watosim/tools/eve-bev.Dockerfile \
  | docker build --progress=plain --build-arg CUDA_ARCH=89 -t watosim:eve26-gpu \
      -f tools/watosim/tools/eve-bev.Dockerfile -
cd tools/watosim
mkdir -p runs
```

The second command targets an L40. Set CUDA_ARCH to the GPU’s compute capability without the decimal point. The GPU image uses CUDA 13, TensorRT 11 and WATO’s BEVFusion vendor. The first image alone is sufficient for the LiDAR profile.

The base image also builds and loads `libwatosim_trajectory.so` for the separate `watosim drive --stack` and `--eve` bridge modes. It links the installed WATO trajectory planner component. When building a custom Jazzy image, source the EVE workspace, configure `tools/watosim` with `-DWATOSIM_BUILD_TRAJECTORY=ON` and install the library into that workspace’s library path. The headless loop below uses the ROS planner node directly.

## Run the eight-camera stack

Extract the drive pack under `tools/watosim/ring-road`. Set `EVE_MODEL_DIR` to the absolute path of the team’s `resnet50_trt11_int8_8cam` export. It must contain `camera_export.json` and the five ONNX files named in that manifest. WATOSim verifies their SHA-256 digests. The manifest must match the six- or eight-camera export. Keep the model folder private and use a separate, initially empty engine cache per model export, GPU and TensorRT build.

```bash
test -f "${EVE_MODEL_DIR:?Set EVE_MODEL_DIR}/camera_export.json"
mkdir -p .eve-engines
docker run --rm --network none --shm-size=2g --gpus all \
  -e WATOSIM_ISOLATED_TEST=1 -e OMP_NUM_THREADS=2 -e OPENBLAS_NUM_THREADS=1 \
  -v "$PWD/ring-road:/tile:ro" -v "$PWD/runs:/runs" \
  -v "$EVE_MODEL_DIR:/models/resnet50_trt11_int8:ro" \
  -v "$PWD/.eve-engines:/models/resnet50_trt11_int8/build" \
  watosim:eve26-gpu /tile --model-dir /models/resnet50_trt11_int8 \
  --controller pure-pursuit --traffic lead --seconds 10 --mcap --out /runs/eve-lead
```

The model directory name includes `int8` because WATO selects the sparse backbone precision from that name. The first run builds four TensorRT engines. Each run needs a new output directory. Missing models, missing ROS packages or failed startup abort the GPU run. There is no automatic switch to a different detector.

## Run with LiDAR alone

```bash
docker run --rm --network none --shm-size=2g \
  -e WATOSIM_ISOLATED_TEST=1 -e OMP_NUM_THREADS=2 -e OPENBLAS_NUM_THREADS=1 \
  -v "$PWD/ring-road:/tile:ro" -v "$PWD/runs:/runs" \
  watosim:eve26 /tile --controller pure-pursuit --barrier 48 --seconds 20 --out /runs/barrier
```

This profile clusters Patchwork++ returns against the static map and sends boxes to WATO’s tracker. It exercises the downstream stack without testing BEVFusion. The barrier sits at tile coordinate x = 48 m, about 21 m ahead of the initial vehicle reference point.

## Follow the feedback

1. WATOSim generates one finite Lanelet2 corridor and publishes a destination. The [world model](../../../src/world_modeling/world_model) loads the map and serves route requests. The [main behaviour tree](../../../src/world_modeling/behaviour/behaviour/trees/main_tree.xml) requests a route and controls virtual stop walls.
2. The simulator supplies the clock, a 60 Hz IMU and 10 Hz LiDAR exposures. Each exposure adds seeded 1 cm radial noise so consecutive stationary observations differ. Eidos matches scans to a submap. Eidos Transform filters the incremental odometry and gyro readings. Map and odometry share a fixed origin at spawn. The adapter uses vehicle truth to compute error metrics, never to correct Eidos.
3. The GPU profile renders synchronized 704 × 256 cropped camera images with individual intrinsics and extrinsics. [BEVFusion](../../../src/perception/bevfusion) fuses the images with the roof-frame point cloud. WATO’s tracker, prediction, world model, ground removal and costmap feed behaviour and planning. The LiDAR-only detector uses a separate topic.
4. Lattice planning supplies a path. The trajectory planner assigns speeds. Only the selected EVE controller can move the simulated vehicle on `/action/ackermann`. The adapter checks publisher identity, active route, behaviour, recent sensor and planner messages, and the controller’s status or prediction. An interlock requests zero speed and fails the run. The simulator never publishes a substitute trajectory.
5. Pure pursuit uses WATO’s unmodified node and EVE axle transforms. The optional `--controller mpc` build recreates the OSQP solver at each sample in the simulator image because the stock solver failed during a change in matrix sparsity at standstill. This changes solver reuse. Vehicle source and launch files are untouched.

## Verify and inspect

Check `report.json` for publisher names, detections, holds, position error and distance. A replay mismatch sets `passed` and `replay_verified` to false and records the first mismatch in `failures`. A successful replay also writes `replay.json`. To verify it independently, use the same image and host architecture.

```bash
docker run --rm --network none --entrypoint python3 \
  -v "$PWD/ring-road:/tile:ro" -v "$PWD/runs:/runs:ro" \
  watosim:eve26 -m watosim.replay_drive /tile /runs/eve-lead
```

For a read-only Reality View replay, combine the recorded states and config into a browser drive file. Run this from `tools/watosim`, then choose **File → Import scene or run** and select `runs/eve-lead/drive.json`.

```bash
python3 - <<'PYTHON'
import json
from pathlib import Path

run = Path("runs/eve-lead")
data = {"version": 1, "config": json.loads((run / "config.json").read_text())}
with (run / "states.jsonl").open() as source:
    data["states"] = [json.loads(row) for row in source]
(run / "drive.json").write_text(json.dumps(data, separators=(",", ":")))
PYTHON
```

With `--mcap`, open `runs/eve-lead/rosbag/rosbag_0.mcap` in Foxglove. Use `map` as the fixed frame. Add `/lidar_cc/velodyne_points`, `/perception/detections_3d_bev`, `/action/lattice_planning/path` and `/camera_pano_nn/image_rect_compressed`. Plot `/action/ackermann.drive.speed` alongside `/world_modeling/slam/odometry.twist.twist.linear.x`. The recorder includes warmup and samples costmaps at up to 2 Hz. Message counts include repeat publications by wall timers while camera rendering holds the simulation clock.

Replay checks simulated poses, traffic and ideal scan digests under saved commands. The recorded ROS stream contains noisy measurements. Replay does not establish deterministic ROS scheduling. The eight-view run extrapolates five views outside the original camera training coverage. Relative localization, a short generated lane corridor and a working detector do not establish perception accuracy, city-scale routing, traffic-light recognition or real-vehicle readiness.

## Ring Road integration results

A 10 s lead-vehicle run on an NVIDIA L40 covered 33.59 m. The unmodified pure pursuit controller supplied all 600 simulation ticks. No interlock fired and the simulator recorded no contacts. Eidos position RMSE against simulator truth was 5.25 cm. Each of 100 exposure timestamps had eight camera images, a LiDAR scan, incremental odometry, BEVFusion output and tracker output in the MCAP. The drive took 81.24 s of wall time after warmup.

Replaying saved commands in the Linux x86-64 image reproduced the ego trajectory, traffic and all 100 scan hashes. The simulator checks the exact bytes of each ideal point cloud. On an Apple silicon Mac the scan hashes differed, although the point counts matched on all 100 scans and the largest coordinate difference across 1,671,355 returns was under 0.04 mm. The browser can display the recorded states without regenerating any scans.

In a separate 20 s LiDAR-only barrier test, the car travelled 16.15 m, finished at 0 m/s and registered no contacts. This test uses the map-based detector. It does not measure BEVFusion’s response to the barrier.
