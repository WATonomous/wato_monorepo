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

// Ethernet MAC + LAN8742A PHY, polled from the main loop (no Ethernet interrupt, so the network
// can never delay a trigger pulse). Same code for F7 and H7: both HALs have the same ETH API.

#ifndef ETH_PORT_H_
#define ETH_PORT_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cs/cs_net.h"

#ifdef __cplusplus
extern "C"
{
#endif

  bool cs_eth_init(const uint8_t mac[6]);
  // Checks the PHY link; starts or stops the MAC on a change. Returns true while the link is up
  // and the MAC is running.
  bool cs_eth_poll_link(void);
  bool cs_eth_send(const uint8_t * frame, size_t len);
  // Reads up to a few received frames and lets `net` answer them (ARP, ping). PTP datagrams go to
  // the callback set with cs_eth_set_ptp_rx instead.
  void cs_eth_poll_rx(cs_net_t * net);

  // ---- PTP (CS_PTP_ENABLE; the functions below are no-ops returning false otherwise) ----------

  // A received PTP message (UDP payload) and the MAC's hardware receive timestamp of its frame, on
  // the board's PTP clock, in nanoseconds. Called from cs_eth_poll_rx, in the main loop.
  typedef void (*cs_eth_ptp_rx_cb_t)(const uint8_t * msg, size_t len, bool ts_valid, int64_t ts_ns);
  void cs_eth_set_ptp_rx(cs_eth_ptp_rx_cb_t cb);
  // True once the PTP clock and receive timestamping are configured.
  bool cs_eth_ptp_ready(void);
  // Moves the board's PTP clock by `delta_ns` (coarse step: read, add, write back). The error is
  // the time between the read and the write, normally well under a microsecond.
  bool cs_eth_ptp_step(int64_t delta_ns);
  // Runs the PTP clock `ppb` parts per billion faster (negative: slower) than nominal.
  bool cs_eth_ptp_set_freq(int32_t ppb);
  // Reads the PTP clock and TIM2 back to back: `tick` is the TIM2 count at the instant the PTP
  // clock read `ptp_ns`, within about half a microsecond. False if no clean pair could be read.
  bool cs_eth_ptp_cross(int64_t * ptp_ns, uint32_t * tick);

#ifdef __cplusplus
}
#endif

#endif  // ETH_PORT_H_
