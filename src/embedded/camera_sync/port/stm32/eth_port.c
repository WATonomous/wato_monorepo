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

#include "eth_port.h"

#include <string.h>

#include "board.h"
#include "cs_config.h"
#include "cs_hw.h"

// Everything the Ethernet DMA reads or writes lives in .eth_dma, which each board's linker script
// places in RAM the DMA can reach (H7: D2 SRAM, not the DTCM; F7: SRAM2). The data cache stays
// off, so no cache maintenance is needed.
#define ETH_DMA_MEM __attribute__((section(".eth_dma"), aligned(32)))

#define RX_BUF_SIZE 1536u
#define RX_POOL (ETH_RX_DESC_CNT + 2u)

// LAN8742A registers
#define CS_PHY_BCR 0u
#define CS_PHY_BSR 1u
#define CS_PHY_SCSR 31u
#define CS_PHY_BCR_RESET 0x8000u
#define CS_PHY_BCR_AUTONEG 0x1000u
#define CS_PHY_BCR_RESTART_AN 0x0200u
#define CS_PHY_BSR_LINK 0x0004u
#define CS_PHY_SCSR_AUTODONE 0x1000u
#define CS_PHY_SCSR_SPEED_MASK 0x001Cu
#define CS_PHY_SCSR_10HD 0x0004u
#define CS_PHY_SCSR_100HD 0x0008u
#define CS_PHY_SCSR_10FD 0x0014u
#define CS_PHY_SCSR_100FD 0x0018u

static ETH_DMADescTypeDef g_rx_desc[ETH_RX_DESC_CNT] ETH_DMA_MEM;
static ETH_DMADescTypeDef g_tx_desc[ETH_TX_DESC_CNT] ETH_DMA_MEM;
static uint8_t g_rx_pool[RX_POOL][RX_BUF_SIZE] ETH_DMA_MEM;
static uint8_t g_tx_buf[CS_NET_MAX_FRAME + 2u] ETH_DMA_MEM;

static bool g_rx_used[RX_POOL];
static uint16_t g_rx_len[RX_POOL];
static bool g_rx_bad[RX_POOL];

static uint8_t g_reply[CS_NET_MAX_FRAME];
static uint8_t g_mac[6];
static ETH_HandleTypeDef g_heth;
static ETH_TxPacketConfigTypeDef g_txcfg;
static bool g_started;

#if CS_PTP_ENABLE
  #if !defined(HAL_ETH_USE_PTP)
    #error "CS_PTP_ENABLE needs HAL_ETH_USE_PTP in the board's HAL configuration"
  #endif
static bool g_ptp_ok;
static cs_eth_ptp_rx_cb_t g_ptp_cb;
static uint32_t g_ptp_addend;  // nominal addend: the PTP clock at exactly 1e9 ns per second
#endif

// ---- RX buffer pool (HAL callbacks) ---------------------------------------------------------

static int pool_index(const void * buf)
{
  const uint8_t * p = (const uint8_t *)buf;
  if (p < &g_rx_pool[0][0] || p >= &g_rx_pool[RX_POOL - 1u][0] + RX_BUF_SIZE) {
    return -1;
  }
  return (int)((size_t)(p - &g_rx_pool[0][0]) / RX_BUF_SIZE);
}

static void pool_free(const void * buf)
{
  const int i = pool_index(buf);
  if (i >= 0) {
    g_rx_used[i] = false;
  }
}

void HAL_ETH_RxAllocateCallback(uint8_t ** buff)
{
  for (unsigned i = 0; i < RX_POOL; ++i) {
    if (!g_rx_used[i]) {
      g_rx_used[i] = true;
      g_rx_bad[i] = false;
      g_rx_len[i] = 0;
      *buff = g_rx_pool[i];
      return;
    }
  }
  *buff = NULL;  // the HAL retries on the next read
}

void HAL_ETH_RxLinkCallback(void ** pStart, void ** pEnd, uint8_t * buff, uint16_t Length)
{
  const int i = pool_index(buff);
  if (*pStart == NULL) {
    *pStart = buff;
    if (i >= 0) {
      g_rx_len[i] = Length;
    }
  } else {
    // A frame spanning several buffers is larger than anything we handle: drop it.
    const int first = pool_index(*pStart);
    if (first >= 0) {
      g_rx_bad[first] = true;
    }
    pool_free(buff);
  }
  *pEnd = buff;
}

// ---- MSP ------------------------------------------------------------------------------------

#define CS__ETH_PIN_INIT(code, a) \
  cs_gpio_init((code), GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_VERY_HIGH, CS_ETH_AF);

void HAL_ETH_MspInit(ETH_HandleTypeDef * heth)
{
  (void)heth;
#if defined(CS_FAMILY_H7)
  __HAL_RCC_ETH1MAC_CLK_ENABLE();
  __HAL_RCC_ETH1TX_CLK_ENABLE();
  __HAL_RCC_ETH1RX_CLK_ENABLE();
#else
  __HAL_RCC_ETHMAC_CLK_ENABLE();
  __HAL_RCC_ETHMACTX_CLK_ENABLE();
  __HAL_RCC_ETHMACRX_CLK_ENABLE();
  #if CS_PTP_ENABLE
  __HAL_RCC_ETHMACPTP_CLK_ENABLE();  // clocks the PTP time-stamp unit
  #endif
#endif
  CS_ETH_PINS(CS__ETH_PIN_INIT, ~)
}

// ---- PHY ------------------------------------------------------------------------------------

static bool phy_read(uint32_t reg, uint32_t * value)
{
  return HAL_ETH_ReadPHYRegister(&g_heth, CS_ETH_PHY_ADDR, reg, value) == HAL_OK;
}

static bool phy_write(uint32_t reg, uint32_t value)
{
  return HAL_ETH_WritePHYRegister(&g_heth, CS_ETH_PHY_ADDR, reg, value) == HAL_OK;
}

static void phy_reset(void)
{
  if (!phy_write(CS_PHY_BCR, CS_PHY_BCR_RESET)) {
    return;
  }
  const uint32_t start = HAL_GetTick();
  uint32_t bcr = CS_PHY_BCR_RESET;
  while ((bcr & CS_PHY_BCR_RESET) != 0u && HAL_GetTick() - start < 500u) {
    if (!phy_read(CS_PHY_BCR, &bcr)) {
      return;
    }
  }
  phy_write(CS_PHY_BCR, CS_PHY_BCR_AUTONEG | CS_PHY_BCR_RESTART_AN);
}

// ---- PTP clock and receive timestamps ---------------------------------------------------------

#if CS_PTP_ENABLE
  #define CS_NS_PER_S 1000000000LL

  // The two MACs have the same time-stamp unit with different register names. F7: the Ethernet
  // MAC of RM0410 (PTPxxx registers). H7: the newer "QoS" MAC of RM0433 (MACxxx registers).
  #if defined(CS_FAMILY_H7)
    #define PTP_CTRL (ETH->MACTSCR)
    #define PTP_CMD_INIT ETH_MACTSCR_TSINIT  // overwrite the clock with the update registers
    #define PTP_CMD_UPDATE ETH_MACTSCR_TSUPDT  // add the update registers to the clock
    #define PTP_CMD_ADDEND ETH_MACTSCR_TSADDREG  // load a new addend
    #define PTP_SECONDS (ETH->MACSTSR)
    #define PTP_NANOSECONDS (ETH->MACSTNR)
    #define PTP_SECONDS_UPDATE (ETH->MACSTSUR)
    #define PTP_NANOSECONDS_UPDATE (ETH->MACSTNUR)
    #define PTP_ADDEND (ETH->MACTSAR)
    // MACSSIR holds the sub-second increment in bits 23:16 on this MAC (bits 7:0 on the F7).
    #define PTP_SSINC(ns) ((uint32_t)(ns) << 16)
  #else
    #define PTP_CTRL (ETH->PTPTSCR)
    #define PTP_CMD_INIT ETH_PTPTSCR_TSSTI
    #define PTP_CMD_UPDATE ETH_PTPTSCR_TSSTU
    #define PTP_CMD_ADDEND ETH_PTPTSCR_TSARU
    #define PTP_SECONDS (ETH->PTPTSHR)
    #define PTP_NANOSECONDS (ETH->PTPTSLR)
    #define PTP_SECONDS_UPDATE (ETH->PTPTSHUR)
    #define PTP_NANOSECONDS_UPDATE (ETH->PTPTSLUR)
    #define PTP_ADDEND (ETH->PTPTSAR)
    #define PTP_SSINC(ns) ((uint32_t)(ns))
  #endif

// Waits for PTP command bits to clear; the hardware finishes in a few PTP clock cycles.
static bool ptp_wait_clear(uint32_t bits)
{
  for (uint32_t i = 0; i < 100000u; ++i) {
    if ((PTP_CTRL & bits) == 0u) {
      return true;
    }
  }
  return false;
}

// Current PTP time. The seconds are read on both sides of the sub-seconds, so a rollover in between
// cannot give a time one second off.
static int64_t ptp_now_ns(void)
{
  uint32_t s;
  uint32_t ns;
  do {
    s = PTP_SECONDS;
    ns = PTP_NANOSECONDS;
  } while (PTP_SECONDS != s);
  return (int64_t)s * CS_NS_PER_S + (int64_t)(ns & 0x7FFFFFFFu);  // bit 31 is the sign
}

// A hardware timestamp is usable if it is a valid time and recent on the current clock: a stale
// or foreign value fails the age check.
static bool ptp_ts_ok(uint32_t seconds, uint32_t nanoseconds, int64_t * ts_ns)
{
  if (nanoseconds >= CS_NS_PER_S) {  // also rejects the HAL's "none yet" value, UINT32_MAX
    return false;
  }
  const int64_t t = (int64_t)seconds * CS_NS_PER_S + (int64_t)nanoseconds;
  const int64_t age = ptp_now_ns() - t;
  if (age < 0 || age > 100000000LL) {  // the main loop reads frames within milliseconds
    return false;
  }
  *ts_ns = t;
  return true;
}

  #if defined(CS_FAMILY_H7)
// ---- H7 receive context descriptors
//
// On the H7 MAC the receive timestamp is not in the frame's descriptor: the DMA writes it into
// the next descriptor of the ring, a "context descriptor" (CTXT set, timestamp in DESC0/DESC1).
// This HAL version (a) reads that descriptor only at the start of the *next* HAL_ETH_ReadData, so
// HAL_ETH_PTP_GetRxTimestamp returns the previous frame's timestamp, and (b) re-arms it without
// restoring DESC0, which the DMA overwrote with the timestamp: the following frame would be
// written by DMA to that "address". So:
//   - before every HAL_ETH_ReadData, the descriptor it starts at must be CPU-owned, and if it is a
//     context descriptor its buffer address is restored (h7_rx_prepare). The DMA never writes a
//     CPU-owned descriptor, so the HAL cannot meet an unrepaired context descriptor;
//   - a Sync frame's own timestamp is read from the context descriptor right after it
//     (h7_rx_context_timestamp).

// The descriptor HAL_ETH_ReadData will read next, or NULL if it is waiting to be re-armed.
static ETH_DMADescTypeDef * h7_next_rx_desc(void)
{
  if (g_heth.RxDescList.RxBuildDescCnt >= ETH_RX_DESC_CNT) {
    return NULL;
  }
  return (ETH_DMADescTypeDef *)g_heth.RxDescList.RxDesc[g_heth.RxDescList.RxDescIdx];
}

static bool h7_is_context(const ETH_DMADescTypeDef * d)
{
  const uint32_t d3 = d->DESC3;
  return (d3 & ETH_DMARXNDESCWBF_OWN) == 0u && (d3 & ETH_DMARXNDESCWBF_CTXT) != 0u;
}

// Returns false when there is nothing to read yet.
static bool h7_rx_prepare(void)
{
  ETH_DMADescTypeDef * d = h7_next_rx_desc();
  if (d == NULL) {
    return true;  // the HAL re-arms descriptors first and reads nothing
  }
  if ((d->DESC3 & ETH_DMARXNDESCWBF_OWN) != 0u) {
    return false;  // still owned by the DMA: nothing received
  }
  if (h7_is_context(d)) {
    d->DESC0 = d->BackupAddr0;  // the HAL re-arms with BackupAddr0 kept and DESC0 untouched
  }
  return true;
}

// Timestamp of the frame HAL_ETH_ReadData just returned, from the context descriptor after it.
// The DMA writes it right after the frame; wait a little if it has not yet.
static bool h7_rx_context_timestamp(int64_t * ts_ns)
{
  ETH_DMADescTypeDef * d = h7_next_rx_desc();
  if (d == NULL) {
    return false;
  }
  for (uint32_t i = 0; i < 2000u && (d->DESC3 & ETH_DMARXNDESCWBF_OWN) != 0u; ++i) {
  }
  if (!h7_is_context(d)) {
    return false;  // no timestamp for this frame (or not written in time)
  }
  const uint32_t nanoseconds = d->DESC0;
  const uint32_t seconds = d->DESC1;
  d->DESC0 = d->BackupAddr0;
  return ptp_ts_ok(seconds, nanoseconds, ts_ns);
}
  #endif

static bool ptp_init(void)
{
  // PTP messages go to the multicast group 224.0.1.129 (MAC 01:00:5e:00:01:81), which the MAC's
  // address filter drops by default. Pass multicast to software, where cs_net_ptp_datagram keeps
  // only PTP; the sensor network carries almost no other multicast.
  ETH_MACFilterConfigTypeDef filter;
  if (HAL_ETH_GetMACFilterConfig(&g_heth, &filter) != HAL_OK) {
    return false;
  }
  filter.PassAllMulticast = ENABLE;
  if (HAL_ETH_SetMACFilterConfig(&g_heth, &filter) != HAL_OK) {
    return false;
  }

  // The time-stamp unit runs from HCLK (216 MHz on the F767, 200 MHz on the H753). Fine update:
  // an accumulator gains `addend` every HCLK cycle and each overflow advances the clock by
  // CS_PTP_TICK_NS, so the clock rate is HCLK * addend / 2^32 = 1e9 / CS_PTP_TICK_NS ticks per
  // second. The servo adjusts `addend` around this value (one count is about 1 ppb).
  // TODO(hardware check): on the H753, confirm the PTP reference clock is HCLK. If it is not, the
  // servo hits its frequency limit (SYNC freq_ppb at +-500000) and never locks.
  const uint64_t hclk = HAL_RCC_GetHCLKFreq();
  const uint64_t tick_hz = 1000000000u / CS_PTP_TICK_NS;
  if (hclk <= tick_hz) {
    return false;
  }
  ETH_PTP_ConfigTypeDef cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.Timestamp = ENABLE;
  cfg.TimestampUpdateMode = ENABLE;  // fine (addend) correction
  #if defined(CS_FAMILY_H7)
  cfg.TimestampUpdate = DISABLE;  // on the H7 HAL this field issues an "add to clock" command
  #else
  cfg.TimestampUpdate = ENABLE;  // on the F7 HAL this field selects fine update (TSFCU)
  #endif
  cfg.TimestampAddendUpdate = ENABLE;
  cfg.TimestampAll = ENABLE;  // timestamp every received frame; only Sync timestamps are used
  cfg.TimestampRolloverMode = ENABLE;  // digital rollover: the sub-seconds count nanoseconds
  cfg.TimestampV2 = ENABLE;
  cfg.TimestampIPv4 = ENABLE;
  cfg.TimestampEvent = ENABLE;
  g_ptp_addend = (uint32_t)((tick_hz << 32) / hclk);
  cfg.TimestampAddend = g_ptp_addend;
  cfg.TimestampSubsecondInc = PTP_SSINC(CS_PTP_TICK_NS);
  if (HAL_ETH_PTP_SetConfig(&g_heth, &cfg) != HAL_OK) {
    return false;
  }
  // HAL_ETH_PTP_SetConfig ends with clock commands it does not wait for.
  return ptp_wait_clear(PTP_CMD_INIT | PTP_CMD_UPDATE | PTP_CMD_ADDEND);
}

// Hardware receive timestamp of the frame HAL_ETH_ReadData just returned. Only event messages
// (Sync, port 319) are timestamped for use.
static bool ptp_rx_timestamp(bool event, int64_t * ts_ns)
{
  if (!g_ptp_ok || !event) {
    return false;
  }
  #if defined(CS_FAMILY_H7)
  return h7_rx_context_timestamp(ts_ns);
  #else
  // F7: the MAC writes the timestamp into the frame's last descriptor (enhanced format, DESC6/7),
  // which the HAL copies while returning the frame.
  ETH_TimeStampTypeDef ts;
  if (HAL_ETH_PTP_GetRxTimestamp(&g_heth, &ts) != HAL_OK) {
    return false;
  }
  return ptp_ts_ok(ts.TimeStampHigh, ts.TimeStampLow, ts_ns);
  #endif
}

void cs_eth_set_ptp_rx(cs_eth_ptp_rx_cb_t cb)
{
  g_ptp_cb = cb;
}

bool cs_eth_ptp_ready(void)
{
  return g_ptp_ok;
}

bool cs_eth_ptp_step(int64_t delta_ns)
{
  if (!g_ptp_ok || !ptp_wait_clear(PTP_CMD_INIT | PTP_CMD_UPDATE)) {
    return false;
  }
  // Not HAL_ETH_PTP_SetTime: it uses the "update" command, which adds to the clock.
  // Interrupts stay enabled (the trigger interrupt must never wait), so a TIM2 interrupt between
  // the read and the write adds a few microseconds of error. Acceptable for a coarse step.
  const int64_t now = ptp_now_ns();
  if (delta_ns > INT64_MAX - now) {
    return false;
  }
  const int64_t target = now + delta_ns;
  if (target < 0 || target / CS_NS_PER_S > (int64_t)UINT32_MAX) {
    return false;
  }
  PTP_SECONDS_UPDATE = (uint32_t)(target / CS_NS_PER_S);
  PTP_NANOSECONDS_UPDATE = (uint32_t)(target % CS_NS_PER_S);  // bit 31 clear: positive value
  PTP_CTRL |= PTP_CMD_INIT;  // initialize: overwrite the clock with the update registers
  return ptp_wait_clear(PTP_CMD_INIT);
}

bool cs_eth_ptp_set_freq(int32_t ppb)
{
  if (!g_ptp_ok || !ptp_wait_clear(PTP_CMD_ADDEND)) {
    return false;
  }
  const int64_t base = (int64_t)g_ptp_addend;
  const int64_t addend = base + (base * (int64_t)ppb) / 1000000000LL;
  if (addend <= 0 || addend > (int64_t)UINT32_MAX) {
    return false;
  }
  PTP_ADDEND = (uint32_t)addend;
  PTP_CTRL |= PTP_CMD_ADDEND;  // the MAC loads it within a few clock cycles
  return true;
}

bool cs_eth_ptp_cross(int64_t * ptp_ns, uint32_t * tick)
{
  if (!g_ptp_ok) {
    return false;
  }
  // Read TIM2, the PTP clock, TIM2 again, and take the middle. Interrupts stay enabled (a pulse
  // must never wait): if one landed in between, the window is long and the pair is read again.
  static uint32_t max_window;  // 1 us of TIM2 ticks: the clean read takes a fraction of that
  if (max_window == 0u) {
    max_window = board_tim2_clock_hz() / 1000000u;
  }
  for (int tries = 0; tries < 4; ++tries) {
    const uint32_t before = TIM2->CNT;
    const int64_t now = ptp_now_ns();
    const uint32_t after = TIM2->CNT;
    if (after - before <= max_window) {
      *ptp_ns = now;
      *tick = before + (after - before) / 2u;
      return true;
    }
  }
  return false;
}
#else
void cs_eth_set_ptp_rx(cs_eth_ptp_rx_cb_t cb)
{
  (void)cb;
}

bool cs_eth_ptp_ready(void)
{
  return false;
}

bool cs_eth_ptp_step(int64_t delta_ns)
{
  (void)delta_ns;
  return false;
}

bool cs_eth_ptp_set_freq(int32_t ppb)
{
  (void)ppb;
  return false;
}

bool cs_eth_ptp_cross(int64_t * ptp_ns, uint32_t * tick)
{
  (void)ptp_ns;
  (void)tick;
  return false;
}
#endif

// ---- API ------------------------------------------------------------------------------------

bool cs_eth_init(const uint8_t mac[6])
{
  memcpy(g_mac, mac, sizeof(g_mac));
  memset(g_rx_desc, 0, sizeof(g_rx_desc));
  memset(g_tx_desc, 0, sizeof(g_tx_desc));
  g_heth.Instance = ETH;
  g_heth.Init.MACAddr = g_mac;
  g_heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
  g_heth.Init.RxDesc = g_rx_desc;
  g_heth.Init.TxDesc = g_tx_desc;
  g_heth.Init.RxBuffLen = RX_BUF_SIZE;
  if (HAL_ETH_Init(&g_heth) != HAL_OK) {
    return false;
  }
  memset(&g_txcfg, 0, sizeof(g_txcfg));
  g_txcfg.Attributes = ETH_TX_PACKETS_FEATURES_CRCPAD;
  g_txcfg.CRCPadCtrl = ETH_CRC_PAD_INSERT;
#if CS_PTP_ENABLE
  g_ptp_ok = ptp_init();  // on failure, reporting still works; PTP stays off
#endif
  phy_reset();
  return true;
}

bool cs_eth_poll_link(void)
{
  uint32_t bsr = 0;
  // The link bit latches low: the second read gives the current state.
  if (!phy_read(CS_PHY_BSR, &bsr) || !phy_read(CS_PHY_BSR, &bsr)) {
    return g_started;
  }
  const bool link = (bsr & CS_PHY_BSR_LINK) != 0u;

  if (link && !g_started) {
    uint32_t scsr = 0;
    if (!phy_read(CS_PHY_SCSR, &scsr) || (scsr & CS_PHY_SCSR_AUTODONE) == 0u) {
      return false;  // auto-negotiation still running
    }
    ETH_MACConfigTypeDef mac;
    HAL_ETH_GetMACConfig(&g_heth, &mac);
    const uint32_t speed = scsr & CS_PHY_SCSR_SPEED_MASK;
    mac.Speed = (speed == CS_PHY_SCSR_100FD || speed == CS_PHY_SCSR_100HD) ? ETH_SPEED_100M : ETH_SPEED_10M;
    mac.DuplexMode =
      (speed == CS_PHY_SCSR_100FD || speed == CS_PHY_SCSR_10FD) ? ETH_FULLDUPLEX_MODE : ETH_HALFDUPLEX_MODE;
    HAL_ETH_SetMACConfig(&g_heth, &mac);
    g_started = HAL_ETH_Start(&g_heth) == HAL_OK;
  } else if (!link && g_started) {
    HAL_ETH_Stop(&g_heth);
    g_started = false;
  }
  return g_started;
}

bool cs_eth_send(const uint8_t * frame, size_t len)
{
  if (!g_started || len > CS_NET_MAX_FRAME) {
    return false;
  }
  memcpy(g_tx_buf, frame, len);
  ETH_BufferTypeDef buf = {.buffer = g_tx_buf, .len = (uint32_t)len, .next = NULL};
  g_txcfg.Length = (uint32_t)len;
  g_txcfg.TxBuffer = &buf;
  // Blocking until the DMA has the frame: a few microseconds at 100 Mbit/s. A stuck MAC gives up
  // after 2 ms. Trigger timing is unaffected either way (interrupts stay enabled).
  const bool ok = HAL_ETH_Transmit(&g_heth, &g_txcfg, 2) == HAL_OK;
  HAL_ETH_ReleaseTxPacket(&g_heth);
  return ok;
}

void cs_eth_poll_rx(cs_net_t * net)
{
  if (!g_started) {
    return;
  }
  for (int n = 0; n < 4; ++n) {
#if CS_PTP_ENABLE && defined(CS_FAMILY_H7)
    if (!h7_rx_prepare()) {
      return;
    }
#endif
    void * buf = NULL;
    if (HAL_ETH_ReadData(&g_heth, &buf) != HAL_OK || buf == NULL) {
      return;
    }
    const int i = pool_index(buf);
    if (i >= 0 && !g_rx_bad[i]) {
      const uint8_t * frame = (const uint8_t *)buf;
      const size_t len = g_rx_len[i];
#if CS_PTP_ENABLE
      cs_net_ptp_datagram_t ptp;
      if (cs_net_ptp_datagram(net, frame, len, &ptp)) {
        if (g_ptp_cb != NULL) {
          int64_t ts_ns = 0;
          // Before the next HAL_ETH_ReadData. Port 319 carries the event messages (Sync).
          const bool ts_ok = ptp_rx_timestamp(ptp.port == 319u, &ts_ns);
          g_ptp_cb(ptp.data, ptp.length, ts_ok, ts_ns);
        }
        pool_free(buf);
        continue;
      }
#endif
      const size_t reply = cs_net_handle_frame(net, frame, len, g_reply, sizeof(g_reply));
      if (reply > 0u) {
        cs_eth_send(g_reply, reply);
      }
    }
    pool_free(buf);
  }
}
