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
#include "cs_test.h"

static void test_sync_and_follow_up(void)
{
  uint8_t msg[44] = {0};
  msg[1] = 2;
  msg[3] = sizeof(msg);
  msg[4] = 3;  // domain
  msg[6] = 2;  // two-step flag
  msg[15] = 7;  // correction in 2^-16 ns units
  msg[20] = 0x12;  // clock identity
  msg[29] = 5;  // source port
  msg[30] = 0x12;
  msg[31] = 0x34;
  msg[39] = 42;  // seconds
  msg[43] = 9;  // nanoseconds
  cs_ptp_message_t result;
  CHECK(cs_ptp_decode(msg, sizeof(msg), &result));
  CHECK_EQ_INT(result.type, CS_PTP_SYNC);
  CHECK_EQ_INT(result.domain, 3);
  CHECK(result.two_step);
  CHECK_EQ_INT(result.correction_scaled_ns, 7);
  CHECK_EQ_INT(result.source_clock[0], 0x12);
  CHECK_EQ_INT(result.source_port, 5);
  CHECK_EQ_INT(result.sequence, 0x1234);
  CHECK_EQ_INT(result.seconds, 42);
  CHECK_EQ_INT(result.nanoseconds, 9);

  memset(msg + 8, 0xff, 8);  // Signed correction field, in scaled nanoseconds.
  CHECK(cs_ptp_decode(msg, sizeof(msg), &result));
  CHECK_EQ_INT(result.correction_scaled_ns, -1);
  msg[0] = 8;
  CHECK(cs_ptp_decode(msg, sizeof(msg), &result));
  CHECK_EQ_INT(result.type, CS_PTP_FOLLOW_UP);
  CHECK(!cs_ptp_decode(msg, sizeof(msg) - 1, &result));
  msg[40] = 0x3b;
  msg[41] = 0x9a;
  msg[42] = 0xca;
  msg[43] = 0x00;  // 1,000,000,000 ns is not a valid fractional timestamp.
  CHECK(!cs_ptp_decode(msg, sizeof(msg), &result));
}

static void test_delay_response_identity_and_validation(void)
{
  uint8_t msg[54] = {0};
  msg[0] = 9;
  msg[1] = 2;
  msg[3] = sizeof(msg);
  msg[44] = 0xab;
  msg[53] = 7;
  cs_ptp_message_t result;
  CHECK(cs_ptp_decode(msg, sizeof(msg), &result));
  CHECK_EQ_INT(result.type, CS_PTP_DELAY_RESP);
  CHECK_EQ_INT(result.requesting_clock[0], 0xab);
  CHECK_EQ_INT(result.requesting_port, 7);
  msg[3] = 44;
  CHECK(!cs_ptp_decode(msg, sizeof(msg), &result));
  msg[3] = sizeof(msg);
  msg[1] = 1;
  CHECK(!cs_ptp_decode(msg, sizeof(msg), &result));
  msg[1] = 2;
  msg[0] = 0x0f;
  CHECK(!cs_ptp_decode(msg, sizeof(msg), &result));
}

static void test_announce_time_properties(void)
{
  uint8_t msg[64] = {0};
  msg[0] = 11;
  msg[1] = 2;
  msg[3] = sizeof(msg);
  msg[7] = 0x0c;  // PTP time scale and UTC offset valid.
  msg[45] = 37;
  msg[48] = 6;  // grandmaster clock class
  msg[53] = 0x34;
  cs_ptp_message_t result;
  CHECK(cs_ptp_decode(msg, sizeof(msg), &result));
  CHECK_EQ_INT(result.type, CS_PTP_ANNOUNCE);
  CHECK(result.ptp_timescale);
  CHECK(result.utc_offset_valid);
  CHECK_EQ_INT(result.utc_offset, 37);
  CHECK_EQ_INT(result.grandmaster_clock_class, 6);
  CHECK_EQ_INT(result.grandmaster_identity[0], 0x34);
  CHECK(!result.time_traceable);
  CHECK(!cs_ptp_decode(msg, sizeof(msg) - 1, &result));

  msg[7] = 0x10;  // timeTraceable only (a GPS master with a fix sets it)
  CHECK(cs_ptp_decode(msg, sizeof(msg), &result));
  CHECK(result.time_traceable);
  CHECK(!result.ptp_timescale);
  CHECK(!result.utc_offset_valid);
}

// ---- Listen-only offset measurement ---------------------------------------------------------

#define S_NS 1000000000LL

static cs_ptp_message_t message(uint8_t type, uint8_t clock0, uint16_t seq, uint64_t seconds, uint32_t ns)
{
  cs_ptp_message_t m;
  memset(&m, 0, sizeof(m));
  m.type = type;
  m.source_clock[0] = clock0;
  m.source_port = 1;
  m.sequence = seq;
  m.seconds = seconds;
  m.nanoseconds = ns;
  m.two_step = type == CS_PTP_SYNC;
  return m;
}

static void test_rx_two_step_pair(void)
{
  cs_ptp_rx_t rx;
  cs_ptp_rx_init(&rx, 0);
  cs_ptp_sample_t s;

  cs_ptp_message_t announce = message(CS_PTP_ANNOUNCE, 0xA, 0, 0, 0);
  announce.grandmaster_clock_class = 6;
  announce.utc_offset_valid = true;
  announce.utc_offset = 37;
  announce.time_traceable = true;
  CHECK(!cs_ptp_rx_handle(&rx, &announce, false, 0, &s));

  cs_ptp_message_t sync = message(CS_PTP_SYNC, 0xA, 10, 0, 0);  // two-step: no usable origin time
  sync.correction_scaled_ns = 2 * 65536;
  CHECK(!cs_ptp_rx_handle(&rx, &sync, true, 1000 * S_NS + 500, &s));

  cs_ptp_message_t follow = message(CS_PTP_FOLLOW_UP, 0xA, 10, 999, 999999000u);
  follow.correction_scaled_ns = 3 * 65536;
  CHECK(cs_ptp_rx_handle(&rx, &follow, false, 0, &s));
  CHECK_EQ_INT(s.sequence, 10);
  CHECK_EQ_INT(s.master.clock[0], 0xA);
  CHECK_EQ_INT(s.t1_ns, 999 * S_NS + 999999005);  // origin + both corrections
  CHECK_EQ_INT(s.t2_ns, 1000 * S_NS + 500);
  CHECK_EQ_INT(s.offset_ns, 1495);
  CHECK(s.announced);
  CHECK_EQ_INT(s.clock_class, 6);
  CHECK(s.utc_offset_valid);
  CHECK_EQ_INT(s.utc_offset, 37);
  CHECK(s.time_traceable);
  CHECK_EQ_INT(rx.samples, 1);

  // The same Follow_Up again has no pending Sync.
  CHECK(!cs_ptp_rx_handle(&rx, &follow, false, 0, &s));
  CHECK_EQ_INT(rx.unmatched_follow_ups, 1);
}

static void test_rx_follow_up_must_match(void)
{
  cs_ptp_rx_t rx;
  cs_ptp_rx_init(&rx, 0);
  cs_ptp_sample_t s;
  cs_ptp_message_t sync = message(CS_PTP_SYNC, 0xA, 20, 0, 0);
  CHECK(!cs_ptp_rx_handle(&rx, &sync, true, 5 * S_NS, &s));

  cs_ptp_message_t wrong_seq = message(CS_PTP_FOLLOW_UP, 0xA, 21, 4, 0);
  CHECK(!cs_ptp_rx_handle(&rx, &wrong_seq, false, 0, &s));
  cs_ptp_message_t wrong_master = message(CS_PTP_FOLLOW_UP, 0xB, 20, 4, 0);
  CHECK(!cs_ptp_rx_handle(&rx, &wrong_master, false, 0, &s));
  cs_ptp_message_t wrong_port = message(CS_PTP_FOLLOW_UP, 0xA, 20, 4, 0);
  wrong_port.source_port = 2;
  CHECK(!cs_ptp_rx_handle(&rx, &wrong_port, false, 0, &s));
  CHECK_EQ_INT(rx.unmatched_follow_ups, 3);

  // The right one still completes the pair, and a master without an Announce is not "announced".
  cs_ptp_message_t right = message(CS_PTP_FOLLOW_UP, 0xA, 20, 4, 0);
  CHECK(cs_ptp_rx_handle(&rx, &right, false, 0, &s));
  CHECK_EQ_INT(s.offset_ns, S_NS);
  CHECK(!s.announced);

  // A newer Sync replaces a pending one.
  cs_ptp_message_t sync_a = message(CS_PTP_SYNC, 0xA, 30, 0, 0);
  cs_ptp_message_t sync_b = message(CS_PTP_SYNC, 0xA, 31, 0, 0);
  CHECK(!cs_ptp_rx_handle(&rx, &sync_a, true, 7 * S_NS, &s));
  CHECK(!cs_ptp_rx_handle(&rx, &sync_b, true, 8 * S_NS, &s));
  cs_ptp_message_t old = message(CS_PTP_FOLLOW_UP, 0xA, 30, 7, 0);
  CHECK(!cs_ptp_rx_handle(&rx, &old, false, 0, &s));
}

static void test_rx_one_step_and_missing_timestamp(void)
{
  cs_ptp_rx_t rx;
  cs_ptp_rx_init(&rx, 0);
  cs_ptp_sample_t s;
  cs_ptp_message_t one_step = message(CS_PTP_SYNC, 0xA, 1, 100, 0);
  one_step.two_step = false;
  one_step.correction_scaled_ns = -4 * 65536;
  CHECK(cs_ptp_rx_handle(&rx, &one_step, true, 100 * S_NS + 10, &s));
  CHECK_EQ_INT(s.t1_ns, 100 * S_NS - 4);
  CHECK_EQ_INT(s.offset_ns, 14);

  // No hardware timestamp: no sample, and the following Follow_Up has nothing to pair with.
  cs_ptp_message_t sync = message(CS_PTP_SYNC, 0xA, 2, 0, 0);
  CHECK(!cs_ptp_rx_handle(&rx, &sync, false, 0, &s));
  CHECK_EQ_INT(rx.syncs_without_timestamp, 1);
  cs_ptp_message_t follow = message(CS_PTP_FOLLOW_UP, 0xA, 2, 101, 0);
  CHECK(!cs_ptp_rx_handle(&rx, &follow, false, 0, &s));
  CHECK_EQ_INT(rx.unmatched_follow_ups, 1);
}

static void test_rx_rejects_unusable(void)
{
  cs_ptp_rx_t rx;
  cs_ptp_rx_init(&rx, 0);
  cs_ptp_sample_t s;

  cs_ptp_message_t other_domain = message(CS_PTP_SYNC, 0xA, 1, 0, 0);
  other_domain.domain = 1;
  CHECK(!cs_ptp_rx_handle(&rx, &other_domain, true, S_NS, &s));
  CHECK(!rx.pending);

  cs_ptp_message_t delay_resp = message(CS_PTP_DELAY_RESP, 0xA, 1, 0, 0);
  CHECK(!cs_ptp_rx_handle(&rx, &delay_resp, false, 0, &s));

  // A correction over one second is not a residence time.
  cs_ptp_message_t sync = message(CS_PTP_SYNC, 0xA, 2, 0, 0);
  sync.correction_scaled_ns = 2 * S_NS * 65536;
  CHECK(!cs_ptp_rx_handle(&rx, &sync, true, S_NS, &s));

  // Seconds whose nanosecond count would overflow int64_t.
  cs_ptp_message_t sync_ok = message(CS_PTP_SYNC, 0xA, 3, 0, 0);
  CHECK(!cs_ptp_rx_handle(&rx, &sync_ok, true, S_NS, &s));
  cs_ptp_message_t huge = message(CS_PTP_FOLLOW_UP, 0xA, 3, 0xFFFFFFFFFFFFull, 0);
  CHECK(!cs_ptp_rx_handle(&rx, &huge, false, 0, &s));
  CHECK_EQ_INT(rx.ignored, 4);
  CHECK_EQ_INT(rx.samples, 0);
}

int main(void)
{
  RUN(test_sync_and_follow_up);
  RUN(test_delay_response_identity_and_validation);
  RUN(test_announce_time_properties);
  RUN(test_rx_two_step_pair);
  RUN(test_rx_follow_up_must_match);
  RUN(test_rx_one_step_and_missing_timestamp);
  RUN(test_rx_rejects_unusable);
  TEST_MAIN_END();
}
