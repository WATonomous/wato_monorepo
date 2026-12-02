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

// Report lines sent to the computer (protocol version 1), see docs/report_protocol.md:
//
//   BOOT,1,<fw_version>*XX
//   TRG,1,<seq>,<pps_count>,<pulse_idx>,<pps_locked>,<strobe_mask>*XX
//   STAT,1,<uptime_s>,<state>,<pps_err_ns>,<pps_glitches>,<skipped_pulses>,<stray_strobes>,<tx_drops>*XX
//   PTP,1,<seq>,<master>,<t1_s>,<t1_ns>,<offset_ns>,<clock_class>,<utc_offset>,<steps>*XX  (diagnostic)
//   SYNC,1,<pps_count>,<source>,<ptp_sec>,<pulse_err_ns>,<servo>,<offset_ns>,<freq_ppb>,<master>,
//          <clock_class>,<time_traceable>,<utc_offset>*XX  (one line, time base of a grid second)
//
// XX is the XOR of every byte between the start of the line and '*', as two uppercase hex digits.
// Every line ends with "\r\n" and is at most CS_REPORT_MAX_LINE bytes long.

#ifndef CS_REPORT_H_
#define CS_REPORT_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cs/cs_ptp.h"
#include "cs/cs_sched.h"
#include "cs/cs_servo.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define CS_REPORT_VERSION 1
#define CS_REPORT_MAX_LINE 256

  typedef struct
  {
    uint32_t uptime_s;
    cs_sync_state_t state;
    int32_t pps_err_ns;  // 0 when no locked edge has been measured yet
    uint32_t pps_glitches;
    uint32_t skipped_pulses;
    uint32_t stray_strobes;
    uint32_t tx_drops;
  } cs_stat_t;

  typedef enum
  {
    CS_RECORD_TRG = 0,
    CS_RECORD_STAT = 1,
  } cs_record_type_t;

  // What the interrupt side hands to the main loop. Formatting happens in the main loop.
  typedef struct
  {
    cs_record_type_t type;

    union
    {
      struct
      {
        cs_pulse_t pulse;
        uint16_t strobe_mask;  // bit k = strobe input STB(k+1) saw an edge for this pulse
        bool strobes_measured;  // false: the line carries "---"
      } trg;

      cs_stat_t stat;
    } u;
  } cs_record_t;

  // Each returns the line length including "\r\n" (no terminating NUL is counted, but one is
  // written), or 0 if `cap` is too small.
  size_t cs_report_boot(char * buf, size_t cap, const char * fw_version);
  size_t cs_report_trg(char * buf, size_t cap, const cs_pulse_t * p, bool strobes_measured, uint16_t strobe_mask);
  size_t cs_report_stat(char * buf, size_t cap, const cs_stat_t * st);
  size_t cs_report_record(char * buf, size_t cap, const cs_record_t * rec);
  // One PTP offset measurement. `steps` is the number of times the board's PTP clock has been
  // stepped onto the master so far. Returns 0 if t1 is negative.
  size_t cs_report_ptp(char * buf, size_t cap, const cs_ptp_sample_t * s, uint32_t steps);

  // What the trigger grid is locked to.
  typedef enum
  {
    CS_SOURCE_NONE = 0,  // nothing: free-running or in holdover
    CS_SOURCE_PPS = 1,  // the PPS input
    CS_SOURCE_PTP = 2,  // second boundaries of the board's PTP clock (servo locked)
  } cs_time_source_t;

  // Time base of one grid second (SYNC line), sent once per second.
  typedef struct
  {
    uint32_t pps_count;  // the grid second, as in TRG
    cs_time_source_t source;
    bool have_ptp_time;  // the board's PTP clock has been set from a master
    int64_t ptp_sec;  // whole PTP second nearest to pulse 0 of pps_count
    int32_t pulse_err_ns;  // pulse 0 minus ptp_sec
    bool ptp_on;  // PTP is built in and running (false: the servo fields read OFF / -)
    cs_servo_state_t servo;
    bool have_offset;
    int64_t offset_ns;  // last offset fed to the servo (board minus master, path delay removed)
    int32_t freq_ppb;
    bool have_master;
    uint8_t master[8];
    bool announced;  // the fields below come from the master's Announce
    uint8_t clock_class;
    bool time_traceable;
    bool utc_offset_valid;
    int16_t utc_offset;
  } cs_sync_t;

  size_t cs_report_sync(char * buf, size_t cap, const cs_sync_t * s);

  const char * cs_report_source_name(cs_time_source_t source);
  const char * cs_report_servo_name(cs_servo_state_t state);

  const char * cs_report_state_name(cs_sync_state_t state);

#ifdef __cplusplus
}
#endif

#endif  // CS_REPORT_H_
