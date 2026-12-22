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

// Map between the PTP clock and the trigger timer (TIM2), built from cross-timestamps.
//
// The two are separate counters: PTP in the Ethernet MAC (nanoseconds, steered onto the master),
// TIM2 in the timer block (ticks). The main loop reads both back to back many times per second
// and feeds each pair here. From consecutive pairs this module finds the TIM2 tick at which each
// whole PTP second began, by interpolating between the pair just before and the pair just after
// it. Those ticks are handed to the scheduler as if they were PPS edges, so the trigger grid
// follows PTP time with the existing PPS logic. The pairs are microseconds apart, so the
// interpolation error is the read jitter of one pair (well under a microsecond), whatever the
// crystal or servo does.
//
// Portable C, no hardware access; host-tested.

#ifndef CS_XMAP_H_
#define CS_XMAP_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef struct
  {
    uint32_t tick_hz;  // nominal timer rate: used until a measured ratio exists, and for checks

    bool have_last;  // the latest pair
    int64_t last_ns;
    uint32_t last_tick;

    bool have_ref;  // an older pair, 1-2 s back, for the measured ratio
    int64_t ref_ns;
    uint32_t ref_tick;
    bool have_cand;  // becomes `ref` next
    int64_t cand_ns;
    uint32_t cand_tick;

    uint32_t resets;  // pairs inconsistent with the previous one (clock stepped)
  } cs_xmap_t;

  void cs_xmap_init(cs_xmap_t * x, uint32_t tick_hz);

  // Forget every pair: call after the PTP clock was stepped.
  void cs_xmap_reset(cs_xmap_t * x);

  // Adds a pair read back to back. Returns true when a whole PTP second began since the previous
  // pair: `edge_tick` is the TIM2 tick at that instant and `edge_sec` the PTP second that began.
  // Pairs must come at least every 10 ms for an edge to be found (the main loop runs far faster).
  bool cs_xmap_add(cs_xmap_t * x, int64_t ptp_ns, uint32_t tick, uint32_t * edge_tick, int64_t * edge_sec);

  // PTP time of a TIM2 tick near the latest pair (within about a second). False before any pair or
  // further away.
  bool cs_xmap_to_ptp(const cs_xmap_t * x, uint32_t tick, int64_t * ptp_ns);

#ifdef __cplusplus
}
#endif

#endif  // CS_XMAP_H_
