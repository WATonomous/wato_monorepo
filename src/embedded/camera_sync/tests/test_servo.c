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

// PTP servo against a simulated board clock: a crystal error, network jitter, one Sync per second.

#include <math.h>
#include <stdint.h>

#include "cs/cs_servo.h"
#include "cs_test.h"

#define S_NS 1000000000LL
#define MASTER_EPOCH (316035741LL * S_NS)  // the PwrPak7 without a fix counts from 1980

static const cs_servo_cfg_t kCfg = {
  .first_step_ns = 20000,
  .step_ns = 1000000,
  .lock_ns = 2000,
  .unlock_ns = 20000,
  .lock_count = 4,
  .max_ppb = 500000,
  .holdover_ms = 3000,
  .kp = 0.7,
  .ki = 0.3};

typedef struct
{
  int64_t true_ns;  // master time minus MASTER_EPOCH
  int64_t board_ns;  // board PTP clock
  double crystal_ppb;  // board crystal error
  double adj_ppb;  // servo frequency correction in force
  uint32_t seed;
  int32_t jitter_ns;  // +- uniform network/timestamp jitter
  uint32_t steps;
} sim_t;

static void sim_init(sim_t * c, double crystal_ppb, int32_t jitter_ns)
{
  memset(c, 0, sizeof(*c));
  c->board_ns = 5 * S_NS;  // board booted 5 s ago, clock not set
  c->crystal_ppb = crystal_ppb;
  c->jitter_ns = jitter_ns;
  c->seed = 12345u;
}

static void advance(sim_t * c, int64_t dt_ns)
{
  c->true_ns += dt_ns;
  c->board_ns += dt_ns + (int64_t)llround((double)dt_ns * (c->crystal_ppb + c->adj_ppb) / 1e9);
}

static int32_t jitter(sim_t * c)
{
  if (c->jitter_ns == 0) {
    return 0;
  }
  c->seed = c->seed * 1664525u + 1013904223u;
  return (int32_t)(c->seed % (uint32_t)(2 * c->jitter_ns + 1)) - c->jitter_ns;
}

static int64_t true_offset(const sim_t * c)
{
  return c->board_ns - (MASTER_EPOCH + c->true_ns);
}

static void apply(sim_t * c, const cs_servo_out_t * out)
{
  if (out->step) {
    c->board_ns += out->step_ns;
    c->steps++;
  }
  if (out->set_freq) {
    c->adj_ppb = out->freq_ppb;
  }
}

// One second, then one Sync sample.
static void tick(sim_t * c, cs_servo_t * s)
{
  advance(c, S_NS);
  const int64_t master = MASTER_EPOCH + c->true_ns;
  cs_servo_out_t out;
  cs_servo_sample(s, true_offset(c) + jitter(c), master, (uint32_t)(c->true_ns / 1000000), &out);
  apply(c, &out);
}

static int64_t abs64(int64_t v)
{
  return v < 0 ? -v : v;
}

static void check_converges(double crystal_ppb)
{
  sim_t c;
  sim_init(&c, crystal_ppb, 300);
  cs_servo_t s;
  cs_servo_init(&s, &kCfg);

  int lock_at = -1;
  for (int k = 0; k < 30; ++k) {
    tick(&c, &s);
    if (lock_at < 0 && cs_servo_state(&s) == CS_SERVO_LOCKED) {
      lock_at = k;
    }
  }
  CHECK(lock_at >= 0 && lock_at <= 15);
  CHECK(c.steps >= 1u && c.steps <= 2u);  // boot step, and a second one if the crystal is far off
  CHECK_EQ_INT(s.steps, c.steps);

  int64_t worst = 0;
  for (int k = 0; k < 300; ++k) {
    tick(&c, &s);
    CHECK(cs_servo_state(&s) == CS_SERVO_LOCKED);
    if (abs64(true_offset(&c)) > worst) {
      worst = abs64(true_offset(&c));
    }
  }
  CHECK(worst < 1000);  // within 1 us of the master with 300 ns jitter
  CHECK(fabs(s.drift_ppb + crystal_ppb) < 100.0);  // drift cancels the crystal
  CHECK(c.steps <= 2u);  // no steps once locked
}

static void test_converges(void)
{
  check_converges(37000.0);  // +37 ppm: the second sample steps again
  check_converges(-7213.0);  // the F767 on the bench against the PwrPak7
  check_converges(0.0);
}

static void test_steps_and_relocks_after_jump(void)
{
  sim_t c;
  sim_init(&c, 20000.0, 300);
  cs_servo_t s;
  cs_servo_init(&s, &kCfg);
  for (int k = 0; k < 30; ++k) {
    tick(&c, &s);
  }
  CHECK(cs_servo_state(&s) == CS_SERVO_LOCKED);
  const uint32_t steps = c.steps;

  c.board_ns += 5000000;  // 5 ms jump (e.g. the master's time moved)
  tick(&c, &s);
  CHECK_EQ_INT(c.steps, steps + 1u);
  CHECK(cs_servo_state(&s) == CS_SERVO_UNLOCKED);
  CHECK(abs64(true_offset(&c)) < 100000);

  int relock = -1;
  for (int k = 0; k < 30; ++k) {
    tick(&c, &s);
    if (relock < 0 && cs_servo_state(&s) == CS_SERVO_LOCKED) {
      relock = k;
    }
  }
  CHECK(relock >= 0 && relock <= 15);
  CHECK(abs64(true_offset(&c)) < 1000);
}

static void test_small_offset_slews_without_step(void)
{
  sim_t c;
  sim_init(&c, 10000.0, 0);
  cs_servo_t s;
  cs_servo_init(&s, &kCfg);
  for (int k = 0; k < 30; ++k) {
    tick(&c, &s);
  }
  const uint32_t steps = c.steps;
  c.board_ns += 200000;  // 200 us: beyond unlock, below the step threshold
  tick(&c, &s);
  CHECK(cs_servo_state(&s) == CS_SERVO_LOCKING);
  for (int k = 0; k < 40; ++k) {
    tick(&c, &s);
  }
  CHECK_EQ_INT(c.steps, steps);
  CHECK(cs_servo_state(&s) == CS_SERVO_LOCKED);
  CHECK(abs64(true_offset(&c)) < 1000);
}

static void test_holdover_and_resume(void)
{
  sim_t c;
  sim_init(&c, -15000.0, 300);
  cs_servo_t s;
  cs_servo_init(&s, &kCfg);
  for (int k = 0; k < 60; ++k) {
    tick(&c, &s);
  }
  CHECK(cs_servo_state(&s) == CS_SERVO_LOCKED);
  const uint32_t steps = c.steps;

  // Syncs stop. Before the timeout nothing changes; after it, holdover at the learned frequency.
  cs_servo_out_t out;
  advance(&c, 2 * S_NS);
  CHECK(!cs_servo_poll(&s, (uint32_t)(c.true_ns / 1000000), &out));
  advance(&c, 2 * S_NS);
  CHECK(cs_servo_poll(&s, (uint32_t)(c.true_ns / 1000000), &out));
  apply(&c, &out);
  CHECK(cs_servo_state(&s) == CS_SERVO_HOLDOVER);
  CHECK(out.set_freq);
  CHECK(abs64((int64_t)out.freq_ppb - (int64_t)llround(s.drift_ppb)) <= 1);
  CHECK(!cs_servo_poll(&s, (uint32_t)(c.true_ns / 1000000), &out));  // only once

  // 30 s without a master: the learned frequency keeps the clock within a few microseconds.
  advance(&c, 30 * S_NS);
  CHECK(abs64(true_offset(&c)) < 5000);

  // Syncs return: no step, locked again within a few samples.
  int relock = -1;
  for (int k = 0; k < 20; ++k) {
    tick(&c, &s);
    if (relock < 0 && cs_servo_state(&s) == CS_SERVO_LOCKED) {
      relock = k;
    }
  }
  CHECK_EQ_INT(c.steps, steps);
  CHECK(relock >= 0 && relock <= 8);
}

static void test_restart_keeps_frequency(void)
{
  sim_t c;
  sim_init(&c, 25000.0, 0);
  cs_servo_t s;
  cs_servo_init(&s, &kCfg);
  for (int k = 0; k < 40; ++k) {
    tick(&c, &s);
  }
  const double drift = s.drift_ppb;
  cs_servo_restart(&s);  // a new master, 0.3 s away
  c.board_ns += 300000000;
  tick(&c, &s);
  CHECK(cs_servo_state(&s) == CS_SERVO_UNLOCKED);
  CHECK(abs64(true_offset(&c)) < 1000);
  CHECK(fabs(c.adj_ppb - drift) <= 1.0);  // starts from the learned frequency
  for (int k = 0; k < 20; ++k) {
    tick(&c, &s);
  }
  CHECK(cs_servo_state(&s) == CS_SERVO_LOCKED);
}

static void test_frequency_limit(void)
{
  // 800 ppm: beyond the 500 ppm correction limit. The servo saturates and never claims lock.
  sim_t c;
  sim_init(&c, 800000.0, 0);
  cs_servo_t s;
  cs_servo_init(&s, &kCfg);
  bool locked = false;
  for (int k = 0; k < 60; ++k) {
    tick(&c, &s);
    locked = locked || cs_servo_state(&s) == CS_SERVO_LOCKED;
    CHECK(cs_servo_freq_ppb(&s) >= -500000 && cs_servo_freq_ppb(&s) <= 500000);
  }
  CHECK(!locked);
  CHECK_EQ_INT(cs_servo_freq_ppb(&s), -500000);
}

int main(void)
{
  RUN(test_converges);
  RUN(test_steps_and_relocks_after_jump);
  RUN(test_small_offset_slews_without_step);
  RUN(test_holdover_and_resume);
  RUN(test_restart_keeps_frequency);
  RUN(test_frequency_limit);
  TEST_MAIN_END();
}
