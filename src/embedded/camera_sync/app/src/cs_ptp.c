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

#include "cs/cs_ptp.h"

#include <string.h>

static uint64_t read_be(const uint8_t * data, size_t length)
{
  uint64_t result = 0;
  for (size_t i = 0; i < length; ++i) {
    result = (result << 8) | data[i];
  }
  return result;
}

bool cs_ptp_decode(const uint8_t * data, size_t length, cs_ptp_message_t * out)
{
  if (data == NULL || out == NULL || length < 44u || (data[1] & 0x0fu) != 2u || read_be(data + 2, 2) != length) {
    return false;
  }
  const uint8_t type = data[0] & 0x0fu;
  if (type != CS_PTP_SYNC && type != CS_PTP_FOLLOW_UP && type != CS_PTP_DELAY_RESP && type != CS_PTP_ANNOUNCE) {
    return false;
  }
  if ((type == CS_PTP_DELAY_RESP && length < 54u) || (type == CS_PTP_ANNOUNCE && length < 64u)) {
    return false;
  }
  const uint32_t nanoseconds = (uint32_t)read_be(data + 40, 4);
  if (type != CS_PTP_ANNOUNCE && nanoseconds >= 1000000000u) {
    return false;
  }
  cs_ptp_message_t decoded = {0};
  decoded.type = type;
  decoded.domain = data[4];
  decoded.two_step = (data[6] & 0x02u) != 0;
  const uint64_t correction = read_be(data + 8, 8);
  decoded.correction_scaled_ns = (correction >> 63) != 0u ? -(int64_t)(~correction) - 1 : (int64_t)correction;
  memcpy(decoded.source_clock, data + 20, sizeof(decoded.source_clock));
  decoded.source_port = (uint16_t)read_be(data + 28, 2);
  decoded.sequence = (uint16_t)read_be(data + 30, 2);
  decoded.seconds = read_be(data + 34, 6);
  decoded.nanoseconds = nanoseconds;
  if (type == CS_PTP_DELAY_RESP) {
    memcpy(decoded.requesting_clock, data + 44, sizeof(decoded.requesting_clock));
    decoded.requesting_port = (uint16_t)read_be(data + 52, 2);
  }
  if (type == CS_PTP_ANNOUNCE) {
    decoded.ptp_timescale = (data[7] & 0x08u) != 0;
    decoded.utc_offset_valid = (data[7] & 0x04u) != 0;
    decoded.time_traceable = (data[7] & 0x10u) != 0;
    const uint16_t offset = (uint16_t)read_be(data + 44, 2);
    decoded.utc_offset = (int16_t)(offset < 0x8000u ? (int32_t)offset : (int32_t)offset - 0x10000);
    decoded.grandmaster_clock_class = data[48];
    memcpy(decoded.grandmaster_identity, data + 53, sizeof(decoded.grandmaster_identity));
  }
  *out = decoded;
  return true;
}

// ---- Listen-only offset measurement ---------------------------------------------------------

#define NS_PER_S 1000000000LL
// Correction fields above one second are not a residence time: treat the message as unusable.
#define MAX_CORRECTION_SCALED (NS_PER_S * 65536LL)
// Largest seconds value whose nanosecond count fits in int64_t.
#define MAX_SECONDS ((uint64_t)(INT64_MAX / NS_PER_S) - 1u)

static cs_ptp_port_id_t source_of(const cs_ptp_message_t * msg)
{
  cs_ptp_port_id_t id;
  memcpy(id.clock, msg->source_clock, sizeof(id.clock));
  id.port = msg->source_port;
  return id;
}

static bool same_port(const cs_ptp_port_id_t * a, const cs_ptp_port_id_t * b)
{
  return a->port == b->port && memcmp(a->clock, b->clock, sizeof(a->clock)) == 0;
}

static bool correction_ok(int64_t scaled)
{
  return scaled <= MAX_CORRECTION_SCALED && scaled >= -MAX_CORRECTION_SCALED;
}

// t1 = origin timestamp + corrections, in nanoseconds.
static bool master_time_ns(const cs_ptp_message_t * msg, int64_t correction_scaled, int64_t * out)
{
  if (msg->seconds > MAX_SECONDS || !correction_ok(correction_scaled)) {
    return false;
  }
  *out = (int64_t)msg->seconds * NS_PER_S + (int64_t)msg->nanoseconds + correction_scaled / 65536;
  return true;
}

static void fill_sample(
  const cs_ptp_rx_t * rx, const cs_ptp_port_id_t * src, uint16_t seq, int64_t t1, int64_t t2, cs_ptp_sample_t * out)
{
  memset(out, 0, sizeof(*out));
  out->sequence = seq;
  out->master = *src;
  out->t1_ns = t1;
  out->t2_ns = t2;
  out->offset_ns = t2 - t1;
  if (rx->have_announce && same_port(&rx->announce_src, src)) {
    out->announced = true;
    out->clock_class = rx->clock_class;
    out->utc_offset_valid = rx->utc_offset_valid;
    out->utc_offset = rx->utc_offset;
    out->time_traceable = rx->time_traceable;
  }
}

void cs_ptp_rx_init(cs_ptp_rx_t * rx, uint8_t domain)
{
  memset(rx, 0, sizeof(*rx));
  rx->domain = domain;
}

bool cs_ptp_rx_handle(
  cs_ptp_rx_t * rx, const cs_ptp_message_t * msg, bool rx_ts_valid, int64_t rx_ts_ns, cs_ptp_sample_t * out)
{
  if (rx == NULL || msg == NULL || out == NULL) {
    return false;
  }
  if (msg->domain != rx->domain) {
    rx->ignored++;
    return false;
  }
  const cs_ptp_port_id_t src = source_of(msg);

  switch (msg->type) {
    case CS_PTP_ANNOUNCE:
      rx->have_announce = true;
      rx->announce_src = src;
      rx->clock_class = msg->grandmaster_clock_class;
      rx->utc_offset_valid = msg->utc_offset_valid;
      rx->utc_offset = msg->utc_offset;
      rx->time_traceable = msg->time_traceable;
      return false;

    case CS_PTP_SYNC:
      rx->pending = false;  // a newer Sync replaces any Sync still waiting for its Follow_Up
      if (!rx_ts_valid) {
        rx->syncs_without_timestamp++;
        return false;
      }
      if (!msg->two_step) {
        int64_t t1;
        if (!master_time_ns(msg, msg->correction_scaled_ns, &t1)) {
          rx->ignored++;
          return false;
        }
        fill_sample(rx, &src, msg->sequence, t1, rx_ts_ns, out);
        rx->samples++;
        return true;
      }
      if (!correction_ok(msg->correction_scaled_ns)) {
        rx->ignored++;
        return false;
      }
      rx->pending = true;
      rx->pending_src = src;
      rx->pending_seq = msg->sequence;
      rx->pending_t2_ns = rx_ts_ns;
      rx->pending_correction = msg->correction_scaled_ns;
      return false;

    case CS_PTP_FOLLOW_UP: {
      if (!rx->pending || rx->pending_seq != msg->sequence || !same_port(&rx->pending_src, &src)) {
        rx->unmatched_follow_ups++;
        return false;
      }
      rx->pending = false;
      int64_t t1;
      // Both corrections are bounded by correction_ok, so their sum cannot overflow.
      if (
        !correction_ok(msg->correction_scaled_ns) ||
        !master_time_ns(msg, rx->pending_correction + msg->correction_scaled_ns, &t1))
      {
        rx->ignored++;
        return false;
      }
      fill_sample(rx, &src, msg->sequence, t1, rx->pending_t2_ns, out);
      rx->samples++;
      return true;
    }

    default:
      rx->ignored++;
      return false;
  }
}
