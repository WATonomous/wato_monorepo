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

// PTP <-> TIM2 map: second boundaries found from back-to-back reads of the two counters.

#include <math.h>
#include <stdint.h>

#include "cs/cs_xmap.h"
#include "cs_test.h"

#define S_NS 1000000000LL
#define EPOCH (316035741LL * S_NS)

// Both counters as functions of true time t (ns since the start of the test).
typedef struct
{
  uint32_t tick_hz;  // nominal
  double tick_per_ns;  // actual TIM2 rate
  double ptp_per_ns;  // actual PTP clock rate
  uint32_t tick0;
  int64_t ptp0;
  uint32_t seed;
} model_t;

static void model_init(model_t * m, uint32_t tick_hz, double tim_ppm, double ptp_ppm, uint32_t tick0, int64_t ptp0)
{
  m->tick_hz = tick_hz;
  m->tick_per_ns = tick_hz * (1.0 + tim_ppm * 1e-6) / 1e9;
  m->ptp_per_ns = 1.0 + ptp_ppm * 1e-6;
  m->tick0 = tick0;
  m->ptp0 = ptp0;
  m->seed = 99u;
}

static uint32_t tick_at(const model_t * m, double t)
{
  return m->tick0 + (uint32_t)(uint64_t)llround(t * m->tick_per_ns);
}

static int64_t ptp_at(const model_t * m, double t)
{
  const int64_t v = m->ptp0 + llround(t * m->ptp_per_ns);
  return v - (v % 20);  // the PTP clock advances in 20 ns steps
}

// TIM2 tick at which the PTP clock reads `sec` seconds exactly.
static double exact_edge(const model_t * m, int64_t sec)
{
  const double t = (double)(sec * S_NS - m->ptp0) / m->ptp_per_ns;
  return (double)m->tick0 + t * m->tick_per_ns;
}

// Main loop period: 20-400 us, irregular.
static double next_gap(model_t * m)
{
  m->seed = m->seed * 1664525u + 1013904223u;
  return 20000.0 + (double)(m->seed % 380000u);
}

static double tick_error(uint32_t got, double exact)
{
  const double wrapped = fmod(exact, 4294967296.0);
  double d = (double)got - wrapped;
  if (d > 2147483648.0) {
    d -= 4294967296.0;
  } else if (d < -2147483648.0) {
    d += 4294967296.0;
  }
  return d;
}

// Runs from t0 to t1, feeding pairs; checks every edge. Returns the number of edges.
static int run(cs_xmap_t * x, model_t * m, double t0, double t1, double max_err_ticks, int64_t * last_sec)
{
  int edges = 0;
  for (double t = t0; t < t1; t += next_gap(m)) {
    uint32_t edge;
    int64_t sec;
    if (cs_xmap_add(x, ptp_at(m, t), tick_at(m, t), &edge, &sec)) {
      CHECK(fabs(tick_error(edge, exact_edge(m, sec))) <= max_err_ticks);
      if (*last_sec != 0) {
        CHECK_EQ_INT(sec, *last_sec + 1);
      }
      *last_sec = sec;
      ++edges;
    }
  }
  return edges;
}

static void check_edges(uint32_t tick_hz, double tim_ppm, double ptp_ppm, uint32_t tick0)
{
  model_t m;
  model_init(&m, tick_hz, tim_ppm, ptp_ppm, tick0, EPOCH + 700000000LL);
  cs_xmap_t x;
  cs_xmap_init(&x, tick_hz);
  int64_t last = 0;
  // 20 ns of PTP resolution is 2-4 timer ticks; allow that plus rounding.
  const int edges = run(&x, &m, 0.0, 5.5e9, 5.0, &last);
  CHECK_EQ_INT(edges, 6);  // seconds begin at t = 0.3, 1.3, ... 5.3 s
  CHECK_EQ_INT(x.resets, 0);
}

static void test_edges(void)
{
  check_edges(108000000u, 30.0, 0.0, 1000u);  // F767 timer, +30 ppm crystal
  check_edges(200000000u, -45.0, 7.2, 5u);  // H753 timer
  check_edges(108000000u, 0.0, 0.0, 0xFFFFFFFFu - 20000000u);  // counter wraps after 0.19 s
  check_edges(64000000u, 9000.0, 0.0, 0u);  // HSI: 0.9 % off nominal
}

static void test_step_resets(void)
{
  model_t m;
  model_init(&m, 108000000u, 10.0, 0.0, 0u, EPOCH + 700000000LL);
  cs_xmap_t x;
  cs_xmap_init(&x, 108000000u);
  int64_t last = 0;
  CHECK_EQ_INT(run(&x, &m, 0.0, 2.5e9, 5.0, &last), 3);

  // The PTP clock is stepped 0.4 s forward, across a second boundary: no edge for the jump.
  m.ptp0 += 400000000LL;
  uint32_t edge;
  int64_t sec;
  CHECK(!cs_xmap_add(&x, ptp_at(&m, 2.5e9), tick_at(&m, 2.5e9), &edge, &sec));
  CHECK_EQ_INT(x.resets, 1);
  last = 0;
  CHECK_EQ_INT(run(&x, &m, 2.5e9 + 1e5, 5.5e9, 5.0, &last), 3);

  // An explicit reset (after the servo stepped) forgets the pairs: the next one starts over.
  cs_xmap_reset(&x);
  CHECK(!cs_xmap_add(&x, ptp_at(&m, 5.6e9), tick_at(&m, 5.6e9), &edge, &sec));
  CHECK_EQ_INT(x.resets, 1);
}

static void test_no_edge_across_a_gap(void)
{
  model_t m;
  model_init(&m, 108000000u, 0.0, 0.0, 0u, EPOCH + 990000000LL);
  cs_xmap_t x;
  cs_xmap_init(&x, 108000000u);
  uint32_t edge;
  int64_t sec;
  CHECK(!cs_xmap_add(&x, ptp_at(&m, 0.0), tick_at(&m, 0.0), &edge, &sec));
  // The main loop stalled 50 ms across the boundary at t = 10 ms: interpolating that far is not
  // trusted, so this second gets no edge (the scheduler copes with a missing one).
  CHECK(!cs_xmap_add(&x, ptp_at(&m, 5e7), tick_at(&m, 5e7), &edge, &sec));
  CHECK_EQ_INT(x.resets, 0);
  CHECK(!cs_xmap_add(&x, ptp_at(&m, 5.01e7), tick_at(&m, 5.01e7), &edge, &sec));
}

static void test_to_ptp(void)
{
  model_t m;
  model_init(&m, 108000000u, 25.0, -3.0, 77u, EPOCH + 123456789LL);
  cs_xmap_t x;
  cs_xmap_init(&x, 108000000u);
  int64_t ns;
  CHECK(!cs_xmap_to_ptp(&x, 0u, &ns));  // nothing yet

  // Before a measured ratio exists the nominal rate is used: close to a pair, still accurate.
  uint32_t edge;
  int64_t sec;
  cs_xmap_add(&x, ptp_at(&m, 0.0), tick_at(&m, 0.0), &edge, &sec);
  CHECK(cs_xmap_to_ptp(&x, tick_at(&m, 1e5), &ns));
  CHECK(llabs(ns - ptp_at(&m, 1e5)) < 100);

  int64_t last = 0;
  run(&x, &m, 1e5, 3.2e9, 5.0, &last);
  // A pulse 5 ms before the latest pair, as for the SYNC line: within tens of nanoseconds.
  const double t = x.last_ns - m.ptp0;  // close to the true time of the latest pair
  const double tq = t - 5e6;
  CHECK(cs_xmap_to_ptp(&x, tick_at(&m, tq), &ns));
  CHECK(llabs(ns - (m.ptp0 + llround(tq * m.ptp_per_ns))) < 60);

  // Too far from the latest pair.
  CHECK(!cs_xmap_to_ptp(&x, x.last_tick + 0x40000000u, &ns));
}

int main(void)
{
  RUN(test_edges);
  RUN(test_step_resets);
  RUN(test_no_edge_across_a_gap);
  RUN(test_to_ptp);
  TEST_MAIN_END();
}
