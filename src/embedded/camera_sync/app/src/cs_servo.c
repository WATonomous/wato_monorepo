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

#include "cs/cs_servo.h"

#include <string.h>

#define NS_PER_S 1000000000.0
// Samples further apart than this restart acquisition (except when resuming from holdover).
#define MAX_DT_NS (16LL * 1000000000LL)

static int64_t abs64(int64_t v)
{
  return v < 0 ? -v : v;
}

static double clamp(double v, double limit)
{
  return v > limit ? limit : (v < -limit ? -limit : v);
}

static void set_freq(cs_servo_t * s, double ppb, cs_servo_out_t * out)
{
  s->freq_ppb = clamp(ppb, (double)s->cfg.max_ppb);
  out->set_freq = true;
  out->freq_ppb = (int32_t)(s->freq_ppb >= 0.0 ? s->freq_ppb + 0.5 : s->freq_ppb - 0.5);
}

static void step(cs_servo_t * s, int64_t offset_ns, cs_servo_out_t * out)
{
  out->step = true;
  out->step_ns = -offset_ns;
  s->steps++;
}

void cs_servo_init(cs_servo_t * s, const cs_servo_cfg_t * cfg)
{
  memset(s, 0, sizeof(*s));
  s->cfg = *cfg;
  if (s->cfg.lock_count == 0u) {
    s->cfg.lock_count = 1u;
  }
  s->state = CS_SERVO_UNLOCKED;
}

void cs_servo_restart(cs_servo_t * s)
{
  s->state = CS_SERVO_UNLOCKED;
  s->count = 0;
  s->good = 0;
}

// First sample after a (re)start: step if far off and remember where the clock was left. The
// frequency goes back to the best estimate so far, without a proportional term.
static void first_sample(cs_servo_t * s, int64_t offset_ns, int64_t master_ns, cs_servo_out_t * out)
{
  if (abs64(offset_ns) > s->cfg.first_step_ns) {
    step(s, offset_ns, out);
    s->ref_offset_ns = 0;
  } else {
    s->ref_offset_ns = offset_ns;
  }
  s->ref_master_ns = master_ns;
  s->count = 1;
  s->good = 0;
  s->state = CS_SERVO_UNLOCKED;
  set_freq(s, s->drift_ppb, out);
}

void cs_servo_sample(cs_servo_t * s, int64_t offset_ns, int64_t master_ns, uint32_t now_ms, cs_servo_out_t * out)
{
  memset(out, 0, sizeof(*out));
  s->have_sample = true;
  s->last_ms = now_ms;
  s->last_offset_ns = offset_ns;

  const int64_t dt_ns = master_ns - s->ref_master_ns;
  const bool resuming = s->state == CS_SERVO_HOLDOVER;
  if (s->count == 0u || dt_ns <= 0 || (dt_ns > MAX_DT_NS && !resuming)) {
    first_sample(s, offset_ns, master_ns, out);
    return;
  }
  const double dt_s = (double)dt_ns / NS_PER_S;

  if (s->count == 1u) {
    // The offset grew from ref_offset_ns with freq_ppb applied: the difference is the remaining
    // frequency error (nanoseconds per second = ppb).
    const double err_ppb = (double)(offset_ns - s->ref_offset_ns) / dt_s;
    s->drift_ppb = clamp(s->freq_ppb - err_ppb, (double)s->cfg.max_ppb);
    if (abs64(offset_ns) > s->cfg.first_step_ns) {
      step(s, offset_ns, out);
    }
    s->ref_master_ns = master_ns;
    s->count = 2;
    s->good = 0;
    s->state = CS_SERVO_LOCKING;
    set_freq(s, s->drift_ppb, out);
    return;
  }

  if (abs64(offset_ns) > s->cfg.step_ns) {
    first_sample(s, offset_ns, master_ns, out);  // steps, then re-estimates the frequency
    return;
  }

  const double rate_ppb = (double)offset_ns / dt_s;
  s->drift_ppb = clamp(s->drift_ppb - s->cfg.ki * rate_ppb, (double)s->cfg.max_ppb);
  set_freq(s, s->drift_ppb - s->cfg.kp * rate_ppb, out);
  s->ref_master_ns = master_ns;

  const int64_t err = abs64(offset_ns);
  if (s->state == CS_SERVO_LOCKED) {
    if (err > s->cfg.unlock_ns) {
      s->state = CS_SERVO_LOCKING;
      s->good = 0;
    }
    return;
  }
  s->state = CS_SERVO_LOCKING;  // also leaves HOLDOVER
  s->good = err <= s->cfg.lock_ns ? s->good + 1u : 0u;
  if (s->good >= s->cfg.lock_count) {
    s->state = CS_SERVO_LOCKED;
  }
}

bool cs_servo_poll(cs_servo_t * s, uint32_t now_ms, cs_servo_out_t * out)
{
  memset(out, 0, sizeof(*out));
  const bool running = s->state == CS_SERVO_LOCKING || s->state == CS_SERVO_LOCKED;
  if (!running || !s->have_sample || (uint32_t)(now_ms - s->last_ms) <= s->cfg.holdover_ms) {
    return false;
  }
  s->state = CS_SERVO_HOLDOVER;
  s->good = 0;
  set_freq(s, s->drift_ppb, out);
  return true;
}
