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

#ifndef CS_PTP_H_
#define CS_PTP_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum
{
  CS_PTP_SYNC = 0,
  CS_PTP_FOLLOW_UP = 8,
  CS_PTP_DELAY_RESP = 9,
  CS_PTP_ANNOUNCE = 11
};

typedef struct
{
  uint8_t type;
  uint8_t domain;
  bool two_step;
  int64_t correction_scaled_ns;  // units of 2^-16 ns
  uint8_t source_clock[8];
  uint16_t source_port;
  uint16_t sequence;
  uint64_t seconds;
  uint32_t nanoseconds;
  uint8_t requesting_clock[8];
  uint16_t requesting_port;
  bool ptp_timescale;
  bool utc_offset_valid;
  bool time_traceable;  // Announce: the master's time is traceable to a primary reference (GPS fix)
  int16_t utc_offset;
  uint8_t grandmaster_clock_class;
  uint8_t grandmaster_identity[8];
} cs_ptp_message_t;

// Decode supported PTPv2 messages. The caller must validate the source, domain and sequence.
bool cs_ptp_decode(const uint8_t * data, size_t length, cs_ptp_message_t * out);

// ---- Listen-only offset measurement ---------------------------------------------------------
//
// Pairs each Sync with its Follow_Up (or takes a one-step Sync alone) and computes
//   offset = t2 - t1
// where t1 is the master's send time (origin timestamp plus correction fields) and t2 the board's
// hardware receive timestamp. The path delay is NOT removed: no Delay_Req is sent, so `offset` is
// the board clock minus the master clock plus the one-way network delay (tens of microseconds on
// the car's switch). Nothing here steers a clock; see docs/ptp_time_sync.md.

typedef struct
{
  uint8_t clock[8];
  uint16_t port;
} cs_ptp_port_id_t;

typedef struct
{
  uint16_t sequence;
  cs_ptp_port_id_t master;  // sender of the Sync
  int64_t t1_ns;  // master send time in its time scale (PTP/TAI for a standard master)
  int64_t t2_ns;  // board hardware receive timestamp
  int64_t offset_ns;  // t2 - t1
  bool announced;  // the fields below come from an Announce sent by `master`
  uint8_t clock_class;
  bool utc_offset_valid;
  int16_t utc_offset;
  bool time_traceable;
} cs_ptp_sample_t;

typedef struct
{
  uint8_t domain;

  bool pending;  // a two-step Sync is waiting for its Follow_Up
  cs_ptp_port_id_t pending_src;
  uint16_t pending_seq;
  int64_t pending_t2_ns;
  int64_t pending_correction;  // 2^-16 ns

  bool have_announce;
  cs_ptp_port_id_t announce_src;
  uint8_t clock_class;
  bool utc_offset_valid;
  int16_t utc_offset;
  bool time_traceable;

  uint32_t samples;
  uint32_t unmatched_follow_ups;  // no pending Sync with the same source and sequence
  uint32_t syncs_without_timestamp;  // the Ethernet MAC gave no usable receive timestamp
  uint32_t ignored;  // other domain, unused type or out-of-range time
} cs_ptp_rx_t;

void cs_ptp_rx_init(cs_ptp_rx_t * rx, uint8_t domain);

// Feeds one decoded message. `rx_ts_ns` is the hardware receive timestamp of the frame that
// carried it (only used for Sync). Returns true and fills `out` when a sample is complete.
bool cs_ptp_rx_handle(
  cs_ptp_rx_t * rx, const cs_ptp_message_t * msg, bool rx_ts_valid, int64_t rx_ts_ns, cs_ptp_sample_t * out);

#endif
