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

`tools/exposure_latch_test.py` takes one camera and switches `ExposureTime` between 1 ms and 10 ms
every 4 s **without stopping the stream**. In the default `--mode software`, the script triggers each
frame itself with the camera's `TriggerSoftware` command, so **nothing has to be wired to the
camera**. It checks two things when the exposure goes 1 → 10 ms:

| Latched at | `arrival - device` | `device - command time` |
|---|---|---|
| exposure start | grows by ~9 ms | stays the same |
| exposure end | stays the same | grows by ~9 ms |

Both checks have to agree for a START or END verdict. The command time has ~1 ms of network jitter;
the script uses medians over ~80 frames per step, which is far below the 9 ms it looks for.

Fallback `--mode freerun` (camera streams on its own at 20 Hz) only has the first check. `--mode
board` is for later, once the trigger board is wired to Line0. The script does not need GPS, chrony,
the trigger board or `camera_trigger_node`, and it restores the camera's settings at the end.

## Before you start (ask the human if any of these is not true)

1. The car is parked. Nobody needs the cameras for the next ~15 minutes.
2. You are on the `camera-trigger` branch of the monorepo (it has the script):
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
1000 / 10000 us, one line per step, then `VERDICT: ...` with both checks marked `(START)` or both
marked `(END)`.

Run it on **a second camera** as well (all cameras are the same model, so the two should agree).

If `--mode software` fails to produce frames (see below), run the same command with
`--mode freerun` and report that the verdict comes from one check only.

### 5. If it stops early

| Message | What to do |
|---|---|
| `no frames for 2 s: TriggerSoftware does not produce frames` | Rerun with `--mode freerun`. Report that software trigger did not work. |
| `no frames for 2 s: the camera does not stream` | Network or camera problem: check `arv-tool-0.8` still lists the camera and that the interface MTU and receive buffers match `perception_bringup/docs/camera_bringup.md`. |
| `Tick frequency is 0` | The camera gives no usable device timestamp. Report this: it is the answer (neither fix C nor the device clock mapper can work). |
| `VERDICT: UNCLEAR` | Do not guess. Run it once more with `--step-s 6 --steps 8`. If still unclear, report both outputs. |
| `camera reports` differs from the set exposure | Report it: the camera clamps or ignores the exposure (e.g. still in auto exposure). |
| Device busy / cannot open | Something still controls the camera. Check `docker ps` and that no `camera_driver_gv` process is running. |

### 6. Restart the driver

```bash
cd <monorepo>
./watod up -d perception_bringup     # or however the stack is normally started on this car
```

The camera config on `camera-trigger` has trigger mode on, and the board is not wired yet, so
**the cameras will send no images after the restart**. That is expected, not caused by this test.
Tell the human. To get images back before the board is wired, they can set `"#2_TriggerMode": "Off"`
and `AcquisitionFrameRateEnable: true` in `perception_bringup/config/hikrobot_camera_config.yaml`
(do not change it yourself).

## What to report back

Paste this for each camera tested:

1. The mode used and the full script output: the step lines and the `VERDICT` line.
2. `GevTimestampTickFrequency`.
3. The CSV path (keep the file. It may be asked for).
4. Anything unusual (dropped frames, exposure not applied, errors).

Example of a clear result:

```text
step 1: exposure 10.00 ms, frames 77, device delta 50.412 ms, arrival-device 13.120 ms, device_minus_command_ms +0.610
...
VERDICT: START: exposure change 9.00 ms -> (arrival - device) change +9.010 ms (START), (device - command) change +0.040 ms (START): device timestamp latched at exposure START (fix C works)
```
