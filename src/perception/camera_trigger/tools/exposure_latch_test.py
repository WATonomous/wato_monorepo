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

The script switches ExposureTime between two values (default 1 ms and 10 ms) while the camera
streams, and looks at what moves with the exposure:

- (arrival - device), all modes: the exposure happens between a START latch and the frame's
  arrival, so with a START latch this grows by the exposure change. With an END latch it stays.
- software trigger (--mode software, default): the script sends TriggerSoftware itself and notes
  the host time just before. (device - command time) stays with a START latch and grows by the
  exposure change with an END latch. Network delay adds ~1 ms of jitter, the medians remove it.
- trigger board (--mode board): pulses are exactly 50 ms apart, so device timestamps sit on a
  50 ms grid. The grid stays with a START latch and shifts with an END latch.

--mode software and --mode freerun need nothing wired to the camera. --mode board needs the
trigger board pulsing into Line0. All modes need the camera driver stopped (only one program can
control a camera) and the aravis GObject bindings (python3-gi, gir1.2-aravis-0.8). GPS, chrony
and camera_trigger_node are not needed. The camera's settings are restored at the end (the
driver re-applies hikrobot_camera_config.yaml on its next start anyway).

  python3 exposure_latch_test.py --guid Hikrobot-MV-CU013-80GC-DA8386098
  python3 exposure_latch_test.py --guid ... --mode freerun
  python3 exposure_latch_test.py --guid ... --mode board --exposures-us 1000 10000 --step-s 4
  python3 exposure_latch_test.py --selftest    # check the analysis on simulated data
"""

import argparse
import csv
import statistics
import sys
import time

PERIOD_NS = 50_000_000  # 20 Hz


def _wrap(x_ns, period_ns=PERIOD_NS):
    """Wrap into [-period/2, period/2)."""
    return (x_ns + period_ns // 2) % period_ns - period_ns // 2


def _change(rows, key, exposures):
    """Median of key at the highest exposure minus median at the lowest."""
    lo = [r[key] for r in rows if r['exposure_ms'] == exposures[0]]
    hi = [r[key] for r in rows if r['exposure_ms'] == exposures[-1]]
    return statistics.median(hi) - statistics.median(lo)


def analyse(frames, mode, period_ns=PERIOD_NS):
    """Classify the latch point.

    frames: list of (step, exposure_us, device_ns, arrival_ns, command_ns), command_ns 0 unless
    mode is 'software'. Returns (rows, verdict, text), verdict START, END, UNCLEAR, UNITS or NO_DATA.
    """
    if len(frames) < 10:
        return [], 'NO_DATA', 'fewer than 10 frames'

    ref = frames[0][2]
    rows = []
    for s in sorted({f[0] for f in frames}):
        fs = [f for f in frames if f[0] == s]
        # skip the first 3 frames of a step: the new exposure may take a frame or two to apply
        fs = fs[3:] if len(fs) > 6 else fs
        if len(fs) < 3:
            continue
        devs = [f[2] for f in fs]
        deltas = [b - a for a, b in zip(devs, devs[1:])]
        phases = [_wrap(d - ref, period_ns) for d in devs]
        row = {
            'step': s,
            'exposure_ms': fs[0][1] / 1000.0,
            'frames': len(fs),
            'delta_median_ms': statistics.median(deltas) / 1e6 if deltas else float('nan'),
            'arrival_minus_device_ms': statistics.median(f[3] - f[2] for f in fs) / 1e6,
        }
        if mode == 'board':
            row['grid_phase_ms'] = statistics.median(phases) / 1e6
        if mode == 'software':
            row['device_minus_command_ms'] = statistics.median(f[2] - f[4] for f in fs) / 1e6
        rows.append(row)

    exposures = sorted({r['exposure_ms'] for r in rows})
    if len(exposures) < 2:
        return rows, 'NO_DATA', 'only one exposure value was captured'
    d_exp = exposures[-1] - exposures[0]
    tol = 0.2 * d_exp

    # Each check votes START or END; anything else makes the result UNCLEAR.
    checks = []
    d_lag = _change(rows, 'arrival_minus_device_ms', exposures)
    checks.append(('(arrival - device)', d_lag, 'START' if abs(d_lag - d_exp) < tol
                   else 'END' if abs(d_lag) < tol else '?'))
    if mode == 'board':
        units_ok = all(abs(r['delta_median_ms'] - period_ns / 1e6) < 0.5 for r in rows)
        if not units_ok:
            return rows, 'UNITS', ('device deltas are not ~50 ms: missed pulses, not triggered, '
                                   'or wrong units (check TriggerMode / GevTimestampTickFrequency)')
        d_phase = _change(rows, 'grid_phase_ms', exposures)
        checks.append(('grid phase', d_phase, 'START' if abs(d_phase) < tol
                       else 'END' if abs(abs(d_phase) - d_exp) < tol else '?'))
    if mode == 'software':
        d_cmd = _change(rows, 'device_minus_command_ms', exposures)
        checks.append(('(device - command)', d_cmd, 'START' if abs(d_cmd) < tol
                       else 'END' if abs(d_cmd - d_exp) < tol else '?'))

    text = f'exposure change {d_exp:.2f} ms -> ' + ', '.join(
        f'{name} change {value:+.3f} ms ({vote})' for name, value, vote in checks)
    votes = {vote for _, _, vote in checks}
    if votes == {'START'}:
        return rows, 'START', text + ': device timestamp latched at exposure START (fix C works)'
    if votes == {'END'}:
        return rows, 'END', text + (': device timestamp latched at exposure END (use fix B, '
                                    'or C with per-frame exposure from chunk data)')
    return rows, 'UNCLEAR', text + ': checks disagree or fit neither pattern; send the CSV back'


def selftest():
    """Simulate both latch points in every mode and check analyse() tells them apart."""
    def simulate(latch_at_end, mode):
        frames = []
        t = 1_000_000_000_000
        clock_offset = 7_000_000  # device clock vs host clock
        for step in range(6):
            exp_us = 1000 if step % 2 == 0 else 10000
            for i in range(60):
                t += PERIOD_NS
                jitter = (i * 7919) % 1_000_000 if mode == 'software' else 0  # 0-1 ms command delay
                start = t + jitter  # exposure start (host time)
                device = start - clock_offset + 3_000 + (exp_us * 1000 if latch_at_end else 0)
                arrival = start + exp_us * 1000 + 2_000_000  # exposure + readout
                command = t if mode == 'software' else 0
                frames.append((step, exp_us, device, arrival, command))
        return frames

    ok = True
    for mode in ('software', 'freerun', 'board'):
        for latch_at_end, expected in [(False, 'START'), (True, 'END')]:
            _, verdict, text = analyse(simulate(latch_at_end, mode), mode)
            print(f'{mode}, latch at {"end" if latch_at_end else "start"}: {verdict} ({text})')
            ok &= verdict == expected
    print('selftest', 'PASSED' if ok else 'FAILED')
    return 0 if ok else 1


def run(args):
    """Stream one camera, step its exposure, record timestamps and print the verdict."""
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
        'TriggerSource': get('TriggerSource', 'string'),
        'ExposureAuto': get('ExposureAuto', 'string'),
        'ExposureTime': get('ExposureTime', 'float'),
        'AcquisitionFrameRateEnable': get('AcquisitionFrameRateEnable', 'boolean'),
        'AcquisitionFrameRate': get('AcquisitionFrameRate', 'float'),
    }
    print('saved settings:', saved)

    frames = []
    try:
        device.set_string_feature_value('TriggerSelector', 'FrameBurstStart')
        if args.mode == 'freerun':
            device.set_string_feature_value('TriggerMode', 'Off')
            device.set_boolean_feature_value('AcquisitionFrameRateEnable', True)
            device.set_float_feature_value('AcquisitionFrameRate', 20.0)
        else:
            device.set_string_feature_value('TriggerMode', 'On')
            device.set_string_feature_value(
                'TriggerSource', 'Software' if args.mode == 'software' else args.trigger_source)
            if args.mode == 'board':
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
            print(f'step {step}: ExposureTime set {exp_us} us, '
                  f'camera reports {get("ExposureTime", "float"):.0f} us')
            end = time.monotonic() + args.step_s
            last_frame = time.monotonic()
            while time.monotonic() < end:
                command_ns = 0
                if args.mode == 'software':
                    command_ns = time.time_ns()  # same clock as aravis system timestamps
                    device.execute_command('TriggerSoftware')
                buf = stream.timeout_pop_buffer(1_000_000 if args.mode == 'software' else 200_000)
                if buf is None:
                    if time.monotonic() - last_frame > 2.0:
                        hint = {'board': f'is the trigger board pulsing into {args.trigger_source}?',
                                'software': 'TriggerSoftware does not produce frames',
                                'freerun': 'the camera does not stream'}[args.mode]
                        raise RuntimeError(f'no frames for 2 s: {hint}')
                    continue
                if buf.get_status() == Aravis.BufferStatus.SUCCESS:
                    frames.append((step, exp_us, buf.get_timestamp(), buf.get_system_timestamp(),
                                   command_ns))
                    last_frame = time.monotonic()
                stream.push_buffer(buf)
                if args.mode == 'software':
                    time.sleep(0.03)  # about 20 frames/s, well above any exposure + readout
    finally:
        try:
            camera.stop_acquisition()
        except Exception as e:  # noqa: BLE001
            print('stop_acquisition failed:', e, file=sys.stderr)
        device.set_string_feature_value('ExposureAuto', saved['ExposureAuto'])
        device.set_float_feature_value('ExposureTime', saved['ExposureTime'])
        device.set_float_feature_value('AcquisitionFrameRate', saved['AcquisitionFrameRate'])
        device.set_boolean_feature_value('AcquisitionFrameRateEnable',
                                         saved['AcquisitionFrameRateEnable'])
        device.set_string_feature_value('TriggerSource', saved['TriggerSource'])
        device.set_string_feature_value('TriggerMode', saved['TriggerMode'])
        print('restored settings')

    with open(args.csv, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['step', 'exposure_us', 'device_ns', 'arrival_ns', 'command_ns'])
        w.writerows(frames)
    print(f'{len(frames)} frames written to {args.csv}')

    rows, verdict, text = analyse(frames, args.mode)
    for r in rows:
        extra = ''.join(f', {k} {r[k]:+.3f}' for k in ('grid_phase_ms', 'device_minus_command_ms')
                        if k in r)
        print(f"step {r['step']}: exposure {r['exposure_ms']:.2f} ms, frames {r['frames']}, "
              f"device delta {r['delta_median_ms']:.3f} ms, "
              f"arrival-device {r['arrival_minus_device_ms']:.3f} ms{extra}")
    print(f'VERDICT: {verdict}: {text}')
    return 0 if verdict in ('START', 'END') else 1


def main():
    """Parse arguments and run the test or the selftest."""
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--guid', help='camera GUID, e.g. Hikrobot-MV-CU013-80GC-DA8386098')
    ap.add_argument('--mode', choices=['software', 'freerun', 'board'], default='software',
                    help='software: script triggers (default, nothing wired); freerun: no '
                         'trigger; board: trigger board on --trigger-source')
    ap.add_argument('--exposures-us', type=int, nargs='+', default=[1000, 10000])
    ap.add_argument('--step-s', type=float, default=4.0, help='seconds per exposure step')
    ap.add_argument('--steps', type=int, default=6, help='number of steps (alternating exposures)')
    ap.add_argument('--trigger-source', default='Line0', help='input line for --mode board')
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
