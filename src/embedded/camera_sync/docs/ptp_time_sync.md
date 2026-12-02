# GPS-referenced PTP for camera synchronization

**Status: in progress** (firmware 1.2.0 locks the grid to PTP; see below). Replace the direct
GPS PPS input as the STM32's synchronization source with PTP from a GPS-referenced grandmaster.
The STM32 must synchronize its clock over Ethernet and schedule the common camera trigger grid
from that clock. The goal is for camera capture times to
be comparable with the host and other sensors, within a measured end-to-end error budget.
The final board is not decided yet, so the NUCLEO-F767ZI and NUCLEO-H753ZI builds keep the same
features; the PTP connection is Ethernet.

The team has set a **2.5 ms maximum pulse timestamp error**: when a pulse is marked time-valid,
its published timestamp must be within 2.5 ms of the physical trigger edge in the GPS-referenced
time domain. This bound applies to every pulse and includes synchronization, clock conversion and
output timestamping errors. At 20 Hz the trigger period is 50 ms; 5 ms corresponds to 200 Hz.
The 2.5 ms bound does not establish a camera-to-camera exposure-skew limit, which is still
undefined. The earlier 1 µs board-output skew criterion and PPS-specific timing criteria are
separate checks, not substitutes for the end-to-end timestamp requirement.

```text
GPS-referenced PTP grandmaster -- Ethernet / PTP --> STM32 synchronized clock
                 |                                      |
                 +-- Ethernet / PTP --> host clock      +--> timer --> camera trigger outputs
                                                        +--> pulse reports --> host --> frame stamps
```

The PwrPak7 supports PTP according to [NovAtel](https://docs.novatel.com/OEM7/Content/Configuration/PTP_Configuration.htm);
the installed receiver's firmware version, configuration and network path still need verification.
See the [implementation plan](../../../../docs/superpowers/plans/2026-11-26-camera-ptp.md)
for the proposed profile, acquisition path and acceptance gates. PPS is not the target
synchronization input to the STM32. A reference signal may still be useful for independent
measurement during validation.

## Existing implementation

The merged firmware builds for the NUCLEO-F767ZI and NUCLEO-H753ZI. Today TIM2 captures PPS
edges, estimates the timer rate and aligns a 20 Hz trigger grid to PPS. It holds the last rate on
PPS loss and reports `pps_locked=0`. See the [firmware README](../README.md) and
[scheduler](../app/include/cs/cs_sched.h). Firmware 1.2.0 feeds the same scheduler from PTP when
there is no PPS:

**PTP time for the trigger grid (F767 and H753, firmware 1.2.0).** Tasks 2 and 3 of the
[plan](../../../../docs/superpowers/plans/2026-11-26-camera-ptp.md) in a first form: the board
follows a PTP master with a servo, and without PPS the 20 Hz grid locks to the PTP clock's
seconds. Run on the F767 against the PwrPak7 (2026-11-29, indoors, master class 248); not yet on
an H753.

```text
Sync/Follow_Up --> hardware RX timestamp --> offset --> servo --> PTP clock (step, addend)
main loop: read PTP clock and TIM2 back to back --> cs_xmap --> TIM2 tick of each PTP second
  --> timer interrupt --> cs_sched (the PPS scheduler, unchanged) --> 20 Hz grid on PTP seconds
```

- **Servo** (`app/src/cs_servo.c`): PI on the clock's addend (linuxptp's default gains for a 1 s
  Sync interval), a step at acquisition, a re-step beyond 1 ms, holdover on the learned frequency
  when Syncs stop. LOCKED after 4 offsets in a row within 2 us.
- **PTP clock to TIM2** (`app/src/cs_xmap.c`): the two are separate counters, and no TIM2 channel
  is free for a hardware capture. The main loop reads TIM2, the PTP clock and TIM2 again many
  times per second (`cs_eth_ptp_cross`), and interpolates the TIM2 tick at which each PTP second
  began between the reads just before and after it. Same code on both chips, no wiring. The error
  is the read jitter of one pair (well under 1 us).
- **Grid** (`port/stm32/trigger.c`): each such tick is handed to the timer interrupt (never within
  0.5 ms of a pulse) and fed to the scheduler as a PPS edge, so lock, holdover and relock behave as
  with PPS. A present PPS signal wins. `pps_locked` is 1 on PTP only if the master's Announce
  says its time is traceable.
- **Reports**: a `SYNC` line per second gives the grid's source, the PTP second of pulse 0 and
  the servo state ([report protocol](report_protocol.md)).

Measured on the F767 after lock (105 s): pulse 0 vs PTP second mean -9 ns, rms 125 ns, worst
272 ns; board PTP clock vs master rms 217 ns, worst 540 ns; servo frequency +7.06 ppm (the board's
crystal is -7.2 ppm against the PwrPak7); no glitches, skipped pulses or dropped lines. These
figures come from the board's own reports, not from a scope against an independent reference,
and exclude the one-way network delay (below).

Not yet: Delay_Req/Delay_Resp (the board runs behind the master by the one-way network delay, a
few microseconds through one switch; `CS_PTP_PATH_DELAY_NS` can remove a measured value), best-
master selection (the board follows the first master it hears), measurement against an
independent reference, and host parsing of `SYNC` (the node ignores it).

The receive path from firmware 1.1.0:

- The Ethernet MAC's IEEE 1588 unit is on: a PTP clock at 20 ns resolution (fine-update mode,
  digital rollover, rate set from HCLK), and a hardware receive timestamp on every frame. The MAC
  passes multicast, so PTP messages to 224.0.1.129 reach software (`port/stm32/eth_port.c`).
- The two chips have different MACs, so `eth_port.c` maps register names per family. On the H753
  the timestamp arrives in a separate context descriptor after the frame. This HAL version reads
  it one frame late and re-arms it without restoring its buffer address (the next frame would be
  DMA'd to a garbage address), so the firmware reads the context descriptor itself and repairs it
  before the HAL re-arms it. The H753 uses 8 receive descriptors instead of 4 for that reason.
- To confirm on hardware: that the H753's PTP reference clock is HCLK (200 MHz). If not, the
  servo saturates (`SYNC` `freq_ppb` at +-500000) and never locks.
- Received PTP datagrams (`cs_net_ptp_datagram`) are decoded (`cs_ptp_decode`); each Sync is paired
  with its Follow_Up by master and sequence, and `offset = t2 - t1` is computed with the correction
  fields applied (`cs_ptp_rx_handle`, host-tested in `tests/test_ptp.c`).
- Every sample is reported as a `PTP` line ([report protocol](report_protocol.md)).

The host node currently interprets the version 1 report's `pps_count`, `pulse_idx` and
`pps_locked` as a PPS-based grid and reconstructs timestamps using the host clock. On PTP the
firmware sets `pps_locked` only for a traceable master, so `time_valid` keeps meaning "on real
seconds"; the node still relies on the host clock being within half a pulse period of UTC to name
the second, and does not read `SYNC`. Camera frame association and car
integration remain open; see the [host open items](../../../perception/camera_trigger/docs/open_items.md).

## Work required

1. **Establish the reference.** Confirm the grandmaster, GPS time-validity indication, PTP
   version/profile, transport, domain, network topology and time scale. Determine the accuracy
   and timestamping support of both STM32 board variants, the host and intervening network
   equipment. Define clock ownership on the host so time synchronization services do not conflict.
2. **Synchronize the STM32 clock.** Implement a PTP client and clock discipline appropriate to the
   chosen hardware and profile, including packet timestamping, offset and path-delay estimation,
   frequency/phase correction, reference loss, clock steps and recovery. Verify the mapping between
   the disciplined clock and TIM2: synchronizing an Ethernet timestamp clock alone does not
   synchronize the timer used for GPIO trigger outputs.
3. **Schedule triggers from synchronized time.** Generate the 20 Hz grid from the synchronized
   time reference, maintaining deterministic output timing. Define behavior at acquisition,
   corrections, timer wrap, late deadlines and loss of synchronization, including whether pulses
   continue in holdover and when their timing must be marked invalid.
4. **Update the report contract and host together.** Define a versioned representation for pulse
   time, time scale, synchronization state and timing quality, and account for boot, packet loss,
   reordering and wrap. Update both firmware and host parsers, tests, diagnostics and message
   semantics together. Do not reinterpret version 1's PPS fields as PTP lock; existing consumers
   depend on their current meaning. Specify UTC/ROS conversion and leap-second handling explicitly.
5. **Associate camera frames with pulses.** Update the camera driver to match each frame to its
   trigger, handle dropped or ambiguous frames and propagate invalid timing. Account for camera
   trigger-to-exposure delay and variation; simultaneous outputs alone do not prove simultaneous
   exposures. Cameras can use the common hardware trigger even if they do not support PTP.

## Validation and acceptance

Apply the 2.5 ms pulse timestamp error limit to every valid pulse; define numeric limits for
camera-to-camera exposure skew, drift in holdover, acquisition and recovery time before final
hardware acceptance. Measure clock
offsets and trigger/exposure timing against an independent reference on the actual boards, network
and cameras, with a valid GPS fix. Include trigger output latency, camera exposure delay, report
and frame association, and time-scale conversion in the error budget.

Test startup, loss and recovery of GPS and PTP, grandmaster changes, network delay or disconnection,
clock corrections, STM32 reboot, timer wrap, delayed or lost reports and dropped frames. Expose
reference quality, synchronization state, offset, synchronization age and association failures in
diagnostics; affected timestamps must be invalid whenever the agreed bounds cannot be established.
Record the setup, measurements and pass/fail results. Current PPS simulation results are not PTP
or hardware acceptance evidence.
