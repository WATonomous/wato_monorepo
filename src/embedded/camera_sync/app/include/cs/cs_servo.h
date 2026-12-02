// Copyright (c) 2025-present WATonomous. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// PTP clock servo: steers the board's PTP clock onto the master from one offset sample per Sync.
//
// Portable C, no hardware access: the caller applies the returned step and frequency to the clock
// (cs_eth_ptp_step, cs_eth_ptp_set_freq). The same code runs in the host tests on a simulated clock.
//
// A PI controller on the frequency, like linuxptp's default servo:
//   sample 1   step the clock onto the master if it is more than first_step_ns off
//   sample 2   estimate the crystal's frequency error from the drift since sample 1, and step again
//   then       drift -= ki * offset / dt;  freq = drift - kp * offset / dt   (ppb, dt in seconds)
// `offset` is board minus master; `freq` is the correction applied to the board clock (positive =
// faster), so `drift` converges to minus the crystal's error.
//
// States:
//   UNLOCKED   acquiring (samples 1 and 2), or restarted after a step
//   LOCKING    PI running, offset not yet small for lock_count samples in a row
//   LOCKED     PI running, every recent offset within lock_ns. Only now does the trigger grid follow
//              the PTP clock.
//   HOLDOVER   no sample for holdover_ms: the clock runs on with `drift` (the last good frequency)

#ifndef CS_SERVO_H_
#define CS_SERVO_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef enum
  {
    CS_SERVO_UNLOCKED = 0,
    CS_SERVO_LOCKING = 1,
    CS_SERVO_LOCKED = 2,
    CS_SERVO_HOLDOVER = 3,
  } cs_servo_state_t;

  typedef struct
  {
    int64_t first_step_ns;  // acquisition: step when further off than this
    int64_t step_ns;  // after acquisition: step and re-acquire when further off than this
    int64_t lock_ns;  // LOCKED after lock_count samples in a row within this
    int64_t unlock_ns;  // LOCKED -> LOCKING beyond this
    uint32_t lock_count;
    int32_t max_ppb;  // frequency correction limit
    uint32_t holdover_ms;  // -> HOLDOVER after this long without a sample
    double kp;  // proportional gain (per second)
    double ki;  // integral gain (per second)
  } cs_servo_cfg_t;

  // What the caller must do to the clock, in this order.
  typedef struct
  {
    bool step;
    int64_t step_ns;  // add this to the clock
    bool set_freq;
    int32_t freq_ppb;  // new frequency correction (absolute, not a change)
  } cs_servo_out_t;

  typedef struct
  {
    cs_servo_cfg_t cfg;
    cs_servo_state_t state;
    uint32_t count;  // samples since the last (re)start, saturates at 2
    int64_t ref_master_ns;  // master time of the previous sample
    int64_t ref_offset_ns;  // offset left after the previous sample's step
    double drift_ppb;
    double freq_ppb;
    uint32_t good;  // consecutive samples within lock_ns
    bool have_sample;
    uint32_t last_ms;
    int64_t last_offset_ns;
    uint32_t steps;  // total steps since init
  } cs_servo_t;

  void cs_servo_init(cs_servo_t * s, const cs_servo_cfg_t * cfg);

  // Re-acquire from scratch (new master). The frequency estimate is kept as a starting point.
  void cs_servo_restart(cs_servo_t * s);

  // One offset sample: `offset_ns` is board minus master, `master_ns` the master's send time of the
  // Sync it came from (spacing between samples), `now_ms` a millisecond clock for the holdover timer.
  void cs_servo_sample(cs_servo_t * s, int64_t offset_ns, int64_t master_ns, uint32_t now_ms, cs_servo_out_t * out);

  // Call regularly: enters HOLDOVER when samples stop. Returns true (and fills `out`) when the
  // frequency must change.
  bool cs_servo_poll(cs_servo_t * s, uint32_t now_ms, cs_servo_out_t * out);

  static inline cs_servo_state_t cs_servo_state(const cs_servo_t * s)
  {
    return s->state;
  }

  static inline int32_t cs_servo_freq_ppb(const cs_servo_t * s)
  {
    return (int32_t)s->freq_ppb;
  }

#ifdef __cplusplus
}
#endif

#endif  // CS_SERVO_H_
