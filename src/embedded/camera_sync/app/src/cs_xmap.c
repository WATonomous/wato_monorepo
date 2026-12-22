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

#include "cs/cs_xmap.h"

#include <string.h>

#define NS_PER_S 1000000000LL
#define EDGE_MAX_GAP_NS 10000000LL  // interpolate a second boundary only between pairs this close
#define CHECK_MAX_GAP_NS (10LL * NS_PER_S)  // beyond this the tick difference may have wrapped
#define REF_MIN_NS 100000000LL  // the measured ratio needs pairs at least this far apart
#define MAX_EXTRAPOLATE_TICKS (1LL << 28)  // about 1.3 s at 200 MHz, 2.5 s at 108 MHz

static int64_t floor_sec(int64_t ns)
{
  return ns >= 0 ? ns / NS_PER_S : -((-ns + NS_PER_S - 1) / NS_PER_S);
}

void cs_xmap_init(cs_xmap_t * x, uint32_t tick_hz)
{
  memset(x, 0, sizeof(*x));
  x->tick_hz = tick_hz;
}

void cs_xmap_reset(cs_xmap_t * x)
{
  x->have_last = false;
  x->have_ref = false;
  x->have_cand = false;
}

static void set_last(cs_xmap_t * x, int64_t ns, uint32_t tick)
{
  x->have_last = true;
  x->last_ns = ns;
  x->last_tick = tick;
}

// Keeps `ref` between 1 and 2 seconds behind the latest pair.
static void update_ref(cs_xmap_t * x, int64_t ns, uint32_t tick)
{
  if (!x->have_ref) {
    x->have_ref = true;
    x->ref_ns = ns;
    x->ref_tick = tick;
    x->have_cand = false;
    return;
  }
  if (!x->have_cand && ns - x->ref_ns >= NS_PER_S) {
    x->have_cand = true;
    x->cand_ns = ns;
    x->cand_tick = tick;
  }
  if (x->have_cand && ns - x->ref_ns >= 2 * NS_PER_S) {
    x->ref_ns = x->cand_ns;
    x->ref_tick = x->cand_tick;
    x->have_cand = false;
  }
}

bool cs_xmap_add(cs_xmap_t * x, int64_t ptp_ns, uint32_t tick, uint32_t * edge_tick, int64_t * edge_sec)
{
  if (!x->have_last) {
    set_last(x, ptp_ns, tick);
    update_ref(x, ptp_ns, tick);
    return false;
  }
  const int64_t dp = ptp_ns - x->last_ns;
  const int64_t dc = (int64_t)(uint32_t)(tick - x->last_tick);

  // The pair must agree with the previous one at the nominal rate (2 %, more than HSI's error):
  // otherwise the PTP clock was stepped and the old pairs describe another time scale.
  bool consistent = dp > 0 && dp <= CHECK_MAX_GAP_NS;
  if (consistent) {
    const int64_t expect = (dc * NS_PER_S) / (int64_t)x->tick_hz;
    const int64_t diff = dp > expect ? dp - expect : expect - dp;
    consistent = diff <= expect / 50 + 2000;
  }
  if (!consistent) {
    x->resets++;
    cs_xmap_reset(x);
    set_last(x, ptp_ns, tick);
    update_ref(x, ptp_ns, tick);
    return false;
  }

  bool edge = false;
  const int64_t sec = floor_sec(ptp_ns);
  if (sec > floor_sec(x->last_ns) && dp <= EDGE_MAX_GAP_NS && dc > 0) {
    const int64_t boundary = sec * NS_PER_S;
    const int64_t into = boundary - x->last_ns;  // 0 < into <= dp
    *edge_tick = x->last_tick + (uint32_t)((into * dc + dp / 2) / dp);
    *edge_sec = sec;
    edge = true;
  }
  set_last(x, ptp_ns, tick);
  update_ref(x, ptp_ns, tick);
  return edge;
}

bool cs_xmap_to_ptp(const cs_xmap_t * x, uint32_t tick, int64_t * ptp_ns)
{
  if (!x->have_last) {
    return false;
  }
  int64_t num = NS_PER_S;  // nanoseconds per `den` ticks
  int64_t den = (int64_t)x->tick_hz;
  if (x->have_ref && x->last_ns - x->ref_ns >= REF_MIN_NS) {
    num = x->last_ns - x->ref_ns;
    den = (int64_t)(uint32_t)(x->last_tick - x->ref_tick);
  }
  if (den <= 0) {
    return false;
  }
  const int64_t d = (int64_t)(int32_t)(tick - x->last_tick);
  if (d > MAX_EXTRAPOLATE_TICKS || d < -MAX_EXTRAPOLATE_TICKS) {
    return false;  // also keeps d * num far from overflow (num is at most about 12 s)
  }
  *ptp_ns = x->last_ns + (d * num) / den;
  return true;
}
