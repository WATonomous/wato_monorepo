# Exposure latch test (run on the car)

Instructions for a Claude Code session on the car computer. Goal: find out **when the Hikrobot
cameras latch their device timestamp**, at exposure start or at exposure end. The answer decides how
the camera driver pairs frames with trigger pulses in low light (the "exposure lag" problem in
camera trigger stamping, #564).

- **START** → the driver can calibrate each camera's clock from the pulses ("fix C").
- **END** → the driver has to learn the lag statistically ("fix B"), or read each frame's exposure.

You report one word (START / END / UNCLEAR) plus the numbers. Do not change any code or config in
the repo.

## How the test works

`tools/exposure_latch_test.py` takes one camera, puts it in trigger mode on the trigger board's 20 Hz
pulses, and switches `ExposureTime` between 1 ms and 10 ms every 4 s **without stopping the stream**.
Pulses are exactly 50 ms apart, so the device timestamps sit on a 50 ms grid:

| Latched at | Grid when exposure goes 1 → 10 ms | `arrival - device` |
|---|---|---|
| exposure start | does not move | grows by ~9 ms |
| exposure end | shifts by ~9 ms | stays the same |

It does not need GPS, chrony or `camera_trigger_node`. It restores the camera's settings at the end.

## Before you start (ask the human if any of these is not true)

1. The car is parked. Nobody needs the cameras for the next ~15 minutes.
2. The trigger board is powered, running firmware, and wired to the cameras' trigger input (Line0).
3. You are on the `camera-trigger` branch of the monorepo (it has the script):
   `git -C <monorepo> status -sb` and `git pull` if needed.

## Steps

### 1. Stop the camera driver

Only one program can control a GigE camera. Stop the perception container:

```bash
cd <monorepo>
./watod down perception_bringup
docker ps --format '{{.Names}}' | grep -i perception   # should print nothing
```

### 2. Check the aravis Python bindings

```bash
python3 -c "import gi; gi.require_version('Aravis', '0.8'); from gi.repository import Aravis; print('ok')"
```

If this fails, **ask the human before installing anything**. The packages are
`python3-gi gir1.2-aravis-0.8` (`sudo apt install ...`). If installing on the host is not
allowed, run steps 3-5 inside a container that has them instead.

### 3. Check the script and find a camera

```bash
python3 src/perception/camera_trigger/tools/exposure_latch_test.py --selftest   # must print "selftest PASSED"
arv-tool-0.8                                                                     # lists the cameras
```

Pick one camera, preferably a pano camera (`Hikrobot-MV-CU013-80GC-...`). The GUIDs and names are in
`src/perception/perception_bringup/launch/all_cameras_composed.yaml`.

### 4. Run the test

```bash
cd /tmp
python3 <monorepo>/src/perception/camera_trigger/tools/exposure_latch_test.py \
  --guid <GUID> --csv latch_<camera_name>.csv
```

It takes about 30 s. Expected output: `GevTimestampTickFrequency = ... Hz`, six steps that alternate
1000 / 10000 us, one line per step, then `VERDICT: ...`.

Run it on **a second camera** as well (all cameras are the same model, so the two should agree).

### 5. If it stops early

| Message | What to do |
|---|---|
| `no frames for 2 s` | The board is not pulsing into Line0. Ask the human to check board power, firmware (UDP reports on port 5800: `nc -ul 5800` should print `TRG,...` lines 20 times a second) and the trigger wiring. Try `--trigger-source Line2` only if the human says the trigger is wired there. |
| `Tick frequency is 0` | The camera gives no usable device timestamp. Report this: it is the answer (neither fix C nor the device clock mapper can work). |
| `VERDICT: UNITS` | Device deltas are not 50 ms: missed pulses, or the camera is not triggered. Check that `TriggerMode` reads `On` during the run (`arv-tool-0.8 -n <GUID> control TriggerMode` in another terminal) and that the board runs at 20 Hz. |
| `VERDICT: UNCLEAR` | Do not guess. Run it once more with `--step-s 6 --steps 8`. If still unclear, report both outputs. |
| `camera reports` differs from the set exposure | Report it: the camera clamps or ignores the exposure (e.g. still in auto exposure). |
| Device busy / cannot open | Something still controls the camera. Check `docker ps` and that no `camera_driver_gv` process is running. |

### 6. Restart the driver

```bash
cd <monorepo>
./watod up -d perception_bringup     # or however the stack is normally started on this car
```

Check that images come back: `ros2 topic hz /camera_pano_nn/image_rect` (about 20 Hz, only while the
board is pulsing, because the cameras are in trigger mode).

## What to report back

Paste this for each camera tested:

1. The full script output: the step lines and the `VERDICT` line.
2. `GevTimestampTickFrequency`.
3. The CSV path (keep the file. It may be asked for).
4. Anything unusual (dropped frames, exposure not applied, errors).

Example of a clear result:

```text
step 1: exposure 10.00 ms, frames 77, device delta 50.000 ms, grid phase +0.004 ms (spread 0.003), arrival-device 13.120 ms
...
VERDICT: START: exposure change 9.00 ms -> grid phase change +0.002 ms, (arrival - device) change +9.010 ms: device timestamp latched at exposure START (fix C works)
```
