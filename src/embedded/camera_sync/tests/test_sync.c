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

// End to end without hardware: a PTP clock on the master's time, TIM2 on its own crystal, the main
// loop's back-to-back reads (cs_xmap) turning PTP seconds into TIM2 edges, and the scheduler
// locking the 20 Hz grid to them. Checks where the pulses land in master time.

#include <math.h>
#include <stdint.h>

#include "cs/cs_sched.h"
#include "cs/cs_xmap.h"
#include "cs_test.h"

#define S_NS 1000000000LL
#define EPOCH (316035741LL * S_NS)
#define N 20

typedef struct
{
  // Model
  uint32_t tick_hz;
  double tick_per_ns;  // TIM2 rate against the master
  uint64_t tick0;  // unwrapped TIM2 count at t = 0
  int64_t ptp0;  // PTP time at t = 0 (the servo keeps it on the master)
  uint32_t seed;
  uint32_t read_jitter;  // +- ticks of error in each back-to-back read (cs_eth_ptp_cross)
  // Firmware state
  cs_sched_t sched;
  cs_xmap_t xmap;
  bool feed;  // the servo is locked: PTP edges go to the scheduler
  // Results
  uint32_t locked_pulses;
  double worst_err_ns;  // locked pulse vs its slot on the master's grid
  int64_t sec_minus_count;  // master second minus pps_count, once locked
  bool have_sec_minus_count;
  uint32_t numbering_errors;
} sim_t;

static uint64_t tick64(const sim_t * s, double t)
{
  return s->tick0 + (uint64_t)llround(t * s->tick_per_ns);
}

static int64_t ptp_at(const sim_t * s, double t)
{
  const int64_t v = s->ptp0 + llround(t);
  return v - (v % 20);
}

static double next_gap(sim_t * s)
{
  s->seed = s->seed * 1664525u + 1013904223u;
  return 15000.0 + (double)(s->seed % 300000u);  // main loop: 15-315 us per iteration
}

static uint32_t read_error(sim_t * s)
{
  s->seed = s->seed * 1664525u + 1013904223u;
  return (s->seed >> 8) % (2u * s->read_jitter + 1u) - s->read_jitter;
}

static void sim_init(sim_t * s, uint32_t tick_hz, double tim_ppm, uint64_t tick0, int64_t ptp0)
{
  memset(s, 0, sizeof(*s));
  s->read_jitter = tick_hz / 4000000u;  // 0.25 us
  s->tick_hz = tick_hz;
  s->tick_per_ns = tick_hz * (1.0 + tim_ppm * 1e-6) / 1e9;
  s->tick0 = tick0;
  s->ptp0 = ptp0;
  s->seed = 7u;
  const cs_sched_cfg_t cfg = {
    .pulses_per_second = N,
    .tick_hz = tick_hz,
    .lock_count = 2,
    .lock_tol_ppm = 100,
    .acquire_tol_ppm = 20000,
    .pps_timeout_ms = 1500,
    .min_lead_us = 20,
    .reschedule_guard_us = 500};
  cs_sched_init(&s->sched, &cfg, (uint32_t)tick64(s, 0.0));
  cs_xmap_init(&s->xmap, tick_hz);
}

// Master time of a fired pulse, in ns after EPOCH (a whole second, so the grid is the same; a
// double holding the full time would only resolve 64 ns), from its 32-bit tick.
static double pulse_master_ns(const sim_t * s, uint32_t tick, uint64_t now64)
{
  const uint64_t t64 = now64 - (uint32_t)((uint32_t)now64 - tick);
  const double t = (double)(int64_t)(t64 - s->tick0) / s->tick_per_ns;
  return (double)(s->ptp0 - EPOCH) + t;
}

static void check_pulse(sim_t * s, const cs_pulse_t * p, uint64_t now64)
{
  if (!p->pps_locked) {
    return;
  }
  const double m = pulse_master_ns(s, p->tick, now64);
  const int64_t sec = (int64_t)floor((m + 25e6) / 1e9);  // nearest-slot second
  const double into = m - (double)sec * 1e9;  // ns after that second began
  const int64_t slot = llround(into / (1e9 / N));
  const double err = into - (double)slot * (1e9 / N);
  if (fabs(err) > s->worst_err_ns) {
    s->worst_err_ns = fabs(err);
  }
  if (slot != (int64_t)p->pulse_idx) {
    s->numbering_errors++;
  }
  const int64_t d = sec - (int64_t)p->pps_count;
  if (!s->have_sec_minus_count) {
    s->sec_minus_count = d;
    s->have_sec_minus_count = true;
  } else if (d != s->sec_minus_count) {
    s->numbering_errors++;
  }
  s->locked_pulses++;
}

// Runs the main loop and the timer interrupt from t0 to t1 (ns).
static void run(sim_t * s, double t0, double t1)
{
  for (double t = t0; t < t1; t += next_gap(s)) {
    const uint64_t now64 = tick64(s, t);
    const uint32_t now = (uint32_t)now64;
    // Timer interrupt: every pulse whose tick has passed.
    while ((int32_t)(cs_sched_pending_tick(&s->sched) - now) <= 0) {
      cs_pulse_t p;
      cs_sched_fired(&s->sched, now, &p);
      check_pulse(s, &p, now64);
    }
    // Main loop: one back-to-back read; a second boundary goes to the scheduler.
    uint32_t edge;
    int64_t sec;
    if (cs_xmap_add(&s->xmap, ptp_at(s, t), now + read_error(s), &edge, &sec) && s->feed) {
      cs_sched_pps(&s->sched, edge, now);
    }
  }
}

static void check_locks(uint32_t tick_hz, double tim_ppm, uint64_t tick0)
{
  sim_t s;
  sim_init(&s, tick_hz, tim_ppm, tick0, EPOCH + 600000000LL);
  s.feed = true;
  run(&s, 0.0, 5e9);
  CHECK(cs_sched_state(&s.sched) == CS_SYNC_LOCKED);
  s.locked_pulses = 0;
  s.worst_err_ns = 0.0;
  run(&s, 5e9, 65e9);
  CHECK(cs_sched_state(&s.sched) == CS_SYNC_LOCKED);
  CHECK(s.locked_pulses >= 60u * N - 2u);
  // Every locked pulse within 0.5 us of the master's 50 ms grid: 20 ns PTP resolution plus the
  // +-0.25 us read jitter of the one pair before each edge.
  CHECK(s.worst_err_ns < 500.0);
  CHECK_EQ_INT(s.numbering_errors, 0);
  CHECK_EQ_INT(s.sched.stats.pps_glitches, 0);
  CHECK_EQ_INT(s.sched.stats.realigns, 1);  // the single jump onto the PTP phase
}

static void test_grid_locks_to_ptp(void)
{
  check_locks(108000000u, 30.0, 1000u);  // F767
  check_locks(200000000u, -20.0, 0xFFFFFFFFull - 300000000ull);  // H753, counter wraps early
  check_locks(108000000u, 0.0, 0u);
}

static void test_holdover_and_rejoin(void)
{
  sim_t s;
  sim_init(&s, 108000000u, 15.0, 0u, EPOCH + 250000000LL);
  s.feed = true;
  run(&s, 0.0, 10e9);
  CHECK(cs_sched_state(&s.sched) == CS_SYNC_LOCKED);

  // The servo leaves LOCKED (master lost): no edges, so the grid holds over and stops claiming lock.
  s.feed = false;
  run(&s, 10e9, 20e9);
  CHECK(cs_sched_state(&s.sched) == CS_SYNC_HOLDOVER);

  // The servo locks again on the same master: the grid rejoins without renumbering.
  s.feed = true;
  s.locked_pulses = 0;
  s.worst_err_ns = 0.0;
  run(&s, 20e9, 40e9);
  CHECK(cs_sched_state(&s.sched) == CS_SYNC_LOCKED);
  CHECK(s.locked_pulses > 15u * N);
  CHECK(s.worst_err_ns < 500.0);
  CHECK_EQ_INT(s.numbering_errors, 0);
  CHECK_EQ_INT(s.sched.stats.realigns, 1);
}

int main(void)
{
  RUN(test_grid_locks_to_ptp);
  RUN(test_holdover_and_rejoin);
  TEST_MAIN_END();
}
