#!/usr/bin/env python3
# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Find out when a Hikrobot camera latches its device timestamp: at exposure start or end.

The camera runs in trigger mode on the trigger board's 20 Hz pulses while this script switches
ExposureTime between two values (default 1 ms and 10 ms) without stopping the stream. Pulses are
exactly 50 ms apart, so the device timestamps sit on a 50 ms grid:

- latched at exposure START: the grid does not move when the exposure changes, and
  (arrival - device) grows by the exposure change.
- latched at exposure END: the grid shifts by the exposure change, and (arrival - device) stays.

Needs the trigger board pulsing into the camera's Line0, the camera driver stopped (only one
program can control a camera), and the aravis GObject bindings (python3-gi, gir1.2-aravis-0.8).
GPS, chrony and camera_trigger_node are NOT needed. The camera's settings are restored at the end
(the driver re-applies hikrobot_camera_config.yaml on its next start anyway).

  python3 exposure_latch_test.py --guid Hikrobot-MV-CU013-80GC-DA8386098
  python3 exposure_latch_test.py --guid ... --exposures-us 1000 10000 --step-s 4 --steps 6
  python3 exposure_latch_test.py --selftest    # check the analysis on simulated data
"""

import argparse
import csv
import statistics
import sys
import time

PERIOD_NS = 50_000_000  # 20 Hz trigger


def _wrap(x_ns, period_ns=PERIOD_NS):
    """Wrap into [-period/2, period/2)."""
    return (x_ns + period_ns // 2) % period_ns - period_ns // 2


def analyse(frames, period_ns=PERIOD_NS):
    """frames: list of (step, exposure_us, device_ns, arrival_ns). Returns (rows, verdict, text)."""
    if len(frames) < 10:
        return [], 'NO_DATA', 'fewer than 10 frames: is the trigger board pulsing into Line0?'

    ref = frames[0][2]
    steps = sorted({f[0] for f in frames})
    rows = []
    for s in steps:
        fs = [f for f in frames if f[0] == s]
        # skip the first 3 frames of a step: the new exposure may take a frame or two to apply
        fs = fs[3:] if len(fs) > 6 else fs
        if len(fs) < 3:
            continue
        devs = [f[2] for f in fs]
        deltas = [b - a for a, b in zip(devs, devs[1:])]
        phases = [_wrap(d - ref, period_ns) for d in devs]
        rows.append({
            'step': s,
            'exposure_ms': fs[0][1] / 1000.0,
            'frames': len(fs),
            'delta_median_ms': statistics.median(deltas) / 1e6 if deltas else float('nan'),
            'grid_phase_ms': statistics.median(phases) / 1e6,
            'phase_spread_ms': (max(phases) - min(phases)) / 1e6,
            'arrival_minus_device_ms': statistics.median(f[3] - f[2] for f in fs) / 1e6,
        })

    exposures = sorted({r['exposure_ms'] for r in rows})
    if len(exposures) < 2:
        return rows, 'NO_DATA', 'only one exposure value was captured'
    lo = [r for r in rows if r['exposure_ms'] == exposures[0]]
    hi = [r for r in rows if r['exposure_ms'] == exposures[-1]]
    d_exp = exposures[-1] - exposures[0]
    d_phase = (statistics.median(r['grid_phase_ms'] for r in hi)
               - statistics.median(r['grid_phase_ms'] for r in lo))
    d_lag = (statistics.median(r['arrival_minus_device_ms'] for r in hi)
             - statistics.median(r['arrival_minus_device_ms'] for r in lo))
    units_ok = all(abs(r['delta_median_ms'] - period_ns / 1e6) < 0.5 for r in rows)

    text = (f'exposure change {d_exp:.2f} ms -> grid phase change {d_phase:+.3f} ms, '
            f'(arrival - device) change {d_lag:+.3f} ms')
    if not units_ok:
        return rows, 'UNITS', text + ('; device deltas are not ~50 ms: wrong units, missed pulses '
                                      'or not triggered (check TriggerMode / GevTimestampTickFrequency)')
    tol = 0.2 * d_exp
    if abs(d_phase) < tol and abs(d_lag - d_exp) < tol:
        return rows, 'START', text + ': device timestamp latched at exposure START (fix C works)'
    if abs(abs(d_phase) - d_exp) < tol and abs(d_lag) < tol:
        return rows, 'END', text + (': device timestamp latched at exposure END (use fix B, '
                                    'or C with per-frame exposure from chunk data)')
    return rows, 'UNCLEAR', text + ': neither pattern; send the CSV and this output back'


def selftest():
    """Simulate both latch points and check analyse() tells them apart."""
    def simulate(latch_at_end):
        frames = []
        t = 1_000_000_000_000
        for step in range(6):
            exp_us = 1000 if step % 2 == 0 else 10000
            for _ in range(60):
                t += PERIOD_NS
                device = t + (exp_us * 1000 if latch_at_end else 0) + 3_000  # +3 us latch delay
                arrival = t + exp_us * 1000 + 2_000_000 + 7_000_000  # exposure + readout + clock offset
                frames.append((step, exp_us, device, arrival))
        return frames

    ok = True
    for latch_at_end, expected in [(False, 'START'), (True, 'END')]:
        _, verdict, text = analyse(simulate(latch_at_end))
        print(f'simulated latch at {"end" if latch_at_end else "start"}: {verdict} ({text})')
        ok &= verdict == expected
    print('selftest', 'PASSED' if ok else 'FAILED')
    return 0 if ok else 1


def run(args):
    """Trigger one camera, step its exposure, record timestamps and print the verdict."""
    import gi
    gi.require_version('Aravis', '0.8')
    from gi.repository import Aravis

    camera = Aravis.Camera.new(args.guid)
    device = camera.get_device()

    tick = device.get_integer_feature_value('GevTimestampTickFrequency')
    print(f'GevTimestampTickFrequency = {tick} Hz')
    if tick <= 0:
        print('Tick frequency is 0: device timestamps would be system time. Stop.', file=sys.stderr)
        return 2

    def get(name, kind):
        return getattr(device, f'get_{kind}_feature_value')(name)

    saved = {
        'TriggerMode': get('TriggerMode', 'string'),
        'ExposureAuto': get('ExposureAuto', 'string'),
        'ExposureTime': get('ExposureTime', 'float'),
        'AcquisitionFrameRateEnable': get('AcquisitionFrameRateEnable', 'boolean'),
    }
    print('saved settings:', saved)

    frames = []
    stream = None
    try:
        device.set_string_feature_value('TriggerSelector', 'FrameBurstStart')
        device.set_string_feature_value('TriggerMode', 'On')
        device.set_string_feature_value('TriggerSource', args.trigger_source)
        device.set_string_feature_value('TriggerActivation', 'RisingEdge')
        device.set_boolean_feature_value('AcquisitionFrameRateEnable', False)
        device.set_string_feature_value('ExposureAuto', 'Off')
        device.set_float_feature_value('ExposureTime', float(args.exposures_us[0]))

        stream = camera.create_stream(None, None)
        payload = camera.get_payload()
        for _ in range(20):
            stream.push_buffer(Aravis.Buffer.new_allocate(payload))
        camera.start_acquisition()

        for step in range(args.steps):
            exp_us = args.exposures_us[step % len(args.exposures_us)]
            device.set_float_feature_value('ExposureTime', float(exp_us))
            actual = get('ExposureTime', 'float')
            print(f'step {step}: ExposureTime set {exp_us} us, camera reports {actual:.0f} us')
            end = time.monotonic() + args.step_s
            last_frame = time.monotonic()
            while time.monotonic() < end:
                buf = stream.timeout_pop_buffer(200_000)  # 200 ms, in us
                if buf is None:
                    if time.monotonic() - last_frame > 2.0:
                        raise RuntimeError('no frames for 2 s: is the trigger board pulsing into '
                                           f'{args.trigger_source}?')
                    continue
                if buf.get_status() == Aravis.BufferStatus.SUCCESS:
                    frames.append((step, exp_us, buf.get_timestamp(), buf.get_system_timestamp()))
                    last_frame = time.monotonic()
                stream.push_buffer(buf)
    finally:
        try:
            camera.stop_acquisition()
        except Exception as e:  # noqa: BLE001
            print('stop_acquisition failed:', e, file=sys.stderr)
        device.set_string_feature_value('ExposureAuto', saved['ExposureAuto'])
        device.set_float_feature_value('ExposureTime', saved['ExposureTime'])
        device.set_boolean_feature_value('AcquisitionFrameRateEnable',
                                         saved['AcquisitionFrameRateEnable'])
        device.set_string_feature_value('TriggerMode', saved['TriggerMode'])
        print('restored settings')

    with open(args.csv, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['step', 'exposure_us', 'device_ns', 'arrival_ns'])
        w.writerows(frames)
    print(f'{len(frames)} frames written to {args.csv}')

    rows, verdict, text = analyse(frames)
    for r in rows:
        print(f"step {r['step']}: exposure {r['exposure_ms']:.2f} ms, frames {r['frames']}, "
              f"device delta {r['delta_median_ms']:.3f} ms, grid phase {r['grid_phase_ms']:+.3f} ms "
              f"(spread {r['phase_spread_ms']:.3f}), arrival-device {r['arrival_minus_device_ms']:.3f} ms")
    print(f'VERDICT: {verdict}: {text}')
    return 0 if verdict in ('START', 'END') else 1


def main():
    """Parse arguments and run the test or the selftest."""
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--guid', help='camera GUID, e.g. Hikrobot-MV-CU013-80GC-DA8386098')
    ap.add_argument('--exposures-us', type=int, nargs='+', default=[1000, 10000])
    ap.add_argument('--step-s', type=float, default=4.0, help='seconds per exposure step')
    ap.add_argument('--steps', type=int, default=6, help='number of steps (alternating exposures)')
    ap.add_argument('--trigger-source', default='Line0')
    ap.add_argument('--csv', default='exposure_latch_test.csv')
    ap.add_argument('--selftest', action='store_true')
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    if not args.guid:
        ap.error('--guid is required (or --selftest)')
    return run(args)


if __name__ == '__main__':
    sys.exit(main())
