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

// Camera trigger firmware entry point and main loop.
//
// Interrupts (by priority):
//   0  TIM2      trigger pulses, PPS capture, strobe windows (trigger.c)
//   1  EXTI      strobe inputs
//   15 SysTick   HAL millisecond tick
// Main loop: formats report lines and sends them (UART, UDP), runs the network and the LEDs, and
// measures the PTP offset (CS_PTP_ENABLE). Nothing in the main loop can delay a pulse.

#include <string.h>

#include "board.h"
#include "cs/cs_net.h"
#include "cs/cs_ptp.h"
#include "cs/cs_report.h"
#include "cs/cs_ring.h"
#include "cs/cs_servo.h"
#include "cs/cs_xmap.h"
#include "cs_config.h"
#include "cs_hw.h"
#include "eth_port.h"
#include "trigger.h"
#include "uart_tx.h"

#ifndef CS_RESET_ON_FAULT
  #define CS_RESET_ON_FAULT 1
#endif

static cs_ring_t g_ring;
static cs_net_t g_net;
static uint8_t g_frame[CS_NET_MAX_FRAME];
static char g_boot_line[CS_REPORT_MAX_LINE];
static size_t g_boot_len;
static bool g_boot_sent_udp;
static bool g_uart_ok;
static bool g_eth_ok;
static bool g_link;

// ---- Faults ---------------------------------------------------------------------------------

void cs_fatal(void)
{
  __disable_irq();
  cs_trigger_force_idle();
  cs_gpio_write(CS_LED_FAULT, true);
#if CS_RESET_ON_FAULT
  for (volatile uint32_t i = 0; i < 2000000u; ++i) {
  }
  NVIC_SystemReset();
#endif
  for (;;) {
  }
}

// Called by __libc_init_array from the startup file. Without crt0/crti (-nostartfiles) these hooks
// have nothing to do: this firmware has no C++ static constructors.
void _init(void);
void _fini(void);

void _init(void)
{}

void _fini(void)
{}

// HAL and CMSIS code calls this name on errors.
void Error_Handler(void)
{
  cs_fatal();
}

static void mpu_config(void)
{
  // Background region: no access outside code, SRAM, peripherals and the system space, so a
  // stray pointer faults instead of hitting external memory regions.
  MPU_Region_InitTypeDef r = {0};
  HAL_MPU_Disable();
  r.Enable = MPU_REGION_ENABLE;
  r.Number = MPU_REGION_NUMBER0;
  r.BaseAddress = 0x0;
  r.Size = MPU_REGION_SIZE_4GB;
  r.SubRegionDisable = 0x87;
  r.TypeExtField = MPU_TEX_LEVEL0;
  r.AccessPermission = MPU_REGION_NO_ACCESS;
  r.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  r.IsShareable = MPU_ACCESS_SHAREABLE;
  r.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  r.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&r);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

// ---- Reporting ------------------------------------------------------------------------------

static void send_udp(const char * line, size_t len)
{
  const size_t n = cs_net_build_udp(&g_net, (const uint8_t *)line, len, g_frame, sizeof(g_frame));
  if (n > 0u && !cs_eth_send(g_frame, n)) {
    cs_trigger_count_tx_drop();
  }
}

static void emit(const char * line, size_t len)
{
  if (g_uart_ok && !cs_uart_write(line, len)) {
    cs_trigger_count_tx_drop();
  }
  // UDP only once the computer's MAC is known; lines before that exist only on the UART.
  if (g_eth_ok && g_link && cs_net_ready(&g_net)) {
    send_udp(line, len);
  }
}

static void emit_sync(const cs_pulse_t * pulse0);

// One SYNC line per second, for the second of the last pulse 0: after its STAT line, or right after
// its TRG line when STAT is off.
static void drain_records(void)
{
  static cs_pulse_t pulse0;
  static bool have_pulse0;
  cs_record_t rec;
  char line[CS_REPORT_MAX_LINE];
  for (int n = 0; n < 8 && cs_ring_pop(&g_ring, &rec); ++n) {
    const size_t len = cs_report_record(line, sizeof(line), &rec);
    if (len > 0u) {
      emit(line, len);
    }
    const bool is_pulse0 = rec.type == CS_RECORD_TRG && rec.u.trg.pulse.pulse_idx == 0u;
    if (is_pulse0) {
      pulse0 = rec.u.trg.pulse;
      have_pulse0 = true;
    }
    if (CS_SYNC_REPORT_ENABLE && have_pulse0 && (rec.type == CS_RECORD_STAT || (is_pulse0 && !CS_STAT_ENABLE))) {
      emit_sync(&pulse0);
    }
  }
}

// ---- PTP: servo, and the PTP clock's seconds handed to the trigger grid ----------------------
//
// Every Sync from the master gives an offset; the servo steers the board's PTP clock with it. Every
// main loop iteration reads the PTP clock and TIM2 back to back (cs_xmap). When a PTP second has
// just begun and the servo is locked, its TIM2 tick goes to the trigger engine, which locks the
// grid to it as if it were a PPS edge (unless a real PPS is present).

#if CS_PTP_ENABLE
static cs_ptp_rx_t g_ptp;
static cs_servo_t g_servo;
static cs_xmap_t g_xmap;
static uint32_t g_ptp_steps;  // successful steps of the board's PTP clock
static bool g_have_master;  // the master being followed
static cs_ptp_port_id_t g_master;
static uint32_t g_master_ms;  // time of its last sample
static bool g_have_sample;  // its last sample
static cs_ptp_sample_t g_sample;
static bool g_edge_pending;  // a PTP second boundary waiting to be handed to the trigger engine
static uint32_t g_edge_tick;
static uint32_t g_edge_ms;

static bool same_master(const cs_ptp_port_id_t * a, const cs_ptp_port_id_t * b)
{
  return a->port == b->port && memcmp(a->clock, b->clock, sizeof(a->clock)) == 0;
}

static void apply_servo(const cs_servo_out_t * out)
{
  if (out->step) {
    if (cs_eth_ptp_step(out->step_ns)) {
      g_ptp_steps++;
    }
    cs_xmap_reset(&g_xmap);  // its pairs describe the clock before the step
    g_edge_pending = false;
  }
  if (out->set_freq) {
    cs_eth_ptp_set_freq(out->freq_ppb);
  }
}

static void ptp_init_state(void)
{
  cs_ptp_rx_init(&g_ptp, CS_PTP_DOMAIN);
  const cs_servo_cfg_t cfg = {
    .first_step_ns = CS_PTP_FIRST_STEP_NS,
    .step_ns = CS_PTP_STEP_NS,
    .lock_ns = CS_PTP_LOCK_NS,
    .unlock_ns = CS_PTP_UNLOCK_NS,
    .lock_count = CS_PTP_LOCK_COUNT,
    .max_ppb = CS_PTP_MAX_PPB,
    .holdover_ms = CS_PTP_HOLDOVER_MS,
    .kp = CS_PTP_KP,
    .ki = CS_PTP_KI};
  cs_servo_init(&g_servo, &cfg);
  cs_xmap_init(&g_xmap, board_tim2_clock_hz());
}

// Runs in the main loop (from cs_eth_poll_rx) for every PTP message received.
static void on_ptp_message(const uint8_t * msg, size_t len, bool ts_valid, int64_t ts_ns)
{
  cs_ptp_message_t m;
  cs_ptp_sample_t s;
  if (!cs_ptp_decode(msg, len, &m) || !cs_ptp_rx_handle(&g_ptp, &m, ts_valid, ts_ns, &s)) {
    return;
  }
  const uint32_t now_ms = HAL_GetTick();
  // Follow the first master heard; change only after it has been silent for a while.
  const bool current_gone = g_have_master && now_ms - g_master_ms > CS_PTP_MASTER_TIMEOUT_MS;
  if (!g_have_master || (current_gone && !same_master(&s.master, &g_master))) {
    if (g_have_master) {
      cs_servo_restart(&g_servo);  // a new master: re-acquire (step) onto it
    }
    g_have_master = true;
    g_master = s.master;
  }
  if (same_master(&s.master, &g_master)) {
    g_master_ms = now_ms;
    cs_servo_out_t out;
    cs_servo_sample(&g_servo, s.offset_ns - CS_PTP_PATH_DELAY_NS, s.t1_ns, now_ms, &out);
    apply_servo(&out);
    g_sample = s;
    g_have_sample = true;
    cs_trigger_set_ptp_traceable(s.announced && s.time_traceable);
  }
  if (CS_PTP_REPORT_ENABLE) {
    char line[CS_REPORT_MAX_LINE];
    const size_t n = cs_report_ptp(line, sizeof(line), &s, g_ptp_steps);
    if (n > 0u) {
      emit(line, n);
    }
  }
}

// Every main loop iteration.
static void ptp_loop(uint32_t now_ms)
{
  int64_t ptp_ns;
  uint32_t tick;
  uint32_t edge_tick;
  int64_t edge_sec;
  if (cs_eth_ptp_cross(&ptp_ns, &tick) && cs_xmap_add(&g_xmap, ptp_ns, tick, &edge_tick, &edge_sec)) {
    if (CS_PTP_TRIGGER_ENABLE && cs_servo_state(&g_servo) == CS_SERVO_LOCKED) {
      g_edge_pending = true;
      g_edge_tick = edge_tick;
      g_edge_ms = now_ms;
    }
  }
  if (g_edge_pending) {
    if (now_ms - g_edge_ms > 20u) {
      g_edge_pending = false;  // not handed over in time (never expected): skip this second
    } else if (cs_trigger_ptp_edge(g_edge_tick)) {
      g_edge_pending = false;
    }
  }
}

// Every 100 ms.
static void ptp_tick(uint32_t now_ms)
{
  cs_servo_out_t out;
  if (cs_servo_poll(&g_servo, now_ms, &out)) {
    apply_servo(&out);
  }
}
#endif

// ---- SYNC line: the time base of each grid second --------------------------------------------

static void emit_sync(const cs_pulse_t * pulse0)
{
  cs_sync_t y;
  memset(&y, 0, sizeof(y));
  y.pps_count = pulse0->pps_count;
  cs_trigger_status_t st;
  cs_trigger_status(&st);
  y.source = st.source;
#if CS_PTP_ENABLE
  y.ptp_on = g_eth_ok && cs_eth_ptp_ready();
  int64_t t;
  if (y.ptp_on && g_have_sample && cs_xmap_to_ptp(&g_xmap, pulse0->tick, &t) && t >= 0) {
    y.have_ptp_time = true;
    y.ptp_sec = (t + 500000000LL) / 1000000000LL;
    y.pulse_err_ns = (int32_t)(t - y.ptp_sec * 1000000000LL);
  }
  y.servo = cs_servo_state(&g_servo);
  y.have_offset = g_have_sample;
  y.offset_ns = g_servo.last_offset_ns;
  y.freq_ppb = cs_servo_freq_ppb(&g_servo);
  y.have_master = g_have_master;
  memcpy(y.master, g_master.clock, sizeof(y.master));
  if (g_have_sample && g_sample.announced) {
    y.announced = true;
    y.clock_class = g_sample.clock_class;
    y.time_traceable = g_sample.time_traceable;
    y.utc_offset_valid = g_sample.utc_offset_valid;
    y.utc_offset = g_sample.utc_offset;
  }
#endif
  char line[CS_REPORT_MAX_LINE];
  const size_t n = cs_report_sync(line, sizeof(line), &y);
  if (n > 0u) {
    emit(line, n);
  }
}

// ---- Network housekeeping (every 100 ms) ----------------------------------------------------

static void network_tick(uint32_t now_ms)
{
  static uint32_t last_arp_ms;
  static bool arp_once;
  if (!g_eth_ok) {
    return;
  }
  const bool link = cs_eth_poll_link();
  if (link != g_link) {
    g_link = link;
    cs_net_forget(&g_net);
    arp_once = false;
  }
  if (!g_link) {
    return;
  }
  const uint32_t period = cs_net_ready(&g_net) ? CS_NET_ARP_REFRESH_MS : CS_NET_ARP_RETRY_MS;
  if (!arp_once || now_ms - last_arp_ms >= period) {
    const size_t n = cs_net_build_arp_request(&g_net, g_frame, sizeof(g_frame));
    cs_eth_send(g_frame, n);
    last_arp_ms = now_ms;
    arp_once = true;
  }
  // The BOOT line goes out over UDP once, as soon as the computer can be reached.
  if (!g_boot_sent_udp && cs_net_ready(&g_net)) {
    send_udp(g_boot_line, g_boot_len);
    g_boot_sent_udp = true;
  }
}

// ---- LEDs (every 100 ms) --------------------------------------------------------------------

static void leds_tick(uint32_t now_ms)
{
  static uint32_t last_problems;
  static uint32_t fault_until_ms;
  cs_trigger_status_t st;
  cs_trigger_status(&st);

  // LOCK: on = locked to PPS, 1 Hz blink = holdover, short flash every 2 s = free-running.
  bool lock_on = false;
  switch (st.state) {
    case CS_SYNC_LOCKED:
      lock_on = true;
      break;
    case CS_SYNC_HOLDOVER:
      lock_on = (now_ms % 1000u) < 500u;
      break;
    default:
      lock_on = (now_ms % 2000u) < 100u;
      break;
  }
  cs_gpio_write(CS_LED_LOCK, lock_on);

  // LINK: on = computer reachable, 2 Hz blink = Ethernet link but no ARP reply yet.
  const bool ready = g_link && cs_net_ready(&g_net);
  cs_gpio_write(CS_LED_LINK, ready || (g_link && (now_ms % 500u) < 250u));

  // FAULT: on for 1 s after a dropped report line, a skipped pulse or a PPS glitch.
  if (st.problems != last_problems) {
    last_problems = st.problems;
    fault_until_ms = now_ms + 1000u;
  }
  cs_gpio_write(CS_LED_FAULT, (int32_t)(fault_until_ms - now_ms) > 0);
}

// ---- Main -----------------------------------------------------------------------------------

static void leds_init(void)
{
  cs_gpio_init(CS_LED_LOCK, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW, 0);
  cs_gpio_init(CS_LED_LINK, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW, 0);
  cs_gpio_init(CS_LED_FAULT, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW, 0);
}

static void read_uid(uint32_t uid[3])
{
  const volatile uint32_t * p = (const volatile uint32_t *)UID_BASE;
  uid[0] = p[0];
  uid[1] = p[1];
  uid[2] = p[2];
}

int main(void)
{
  mpu_config();
  SCB_EnableICache();  // the data cache stays off: Ethernet DMA buffers need no maintenance
  HAL_Init();
  board_early_init();
  const cs_clock_source_t clock = board_clock_init();
  leds_init();

  // BOOT,1,<version>+<board>.<clock>, e.g. "1.0.0+h753zi.hse"
  char version[48];
  strcpy(version, CS_FW_VERSION "+" CS_BOARD_NAME);
  strcat(version, clock == CS_CLOCK_HSE ? ".hse" : ".hsi");
  g_boot_len = cs_report_boot(g_boot_line, sizeof(g_boot_line), version);

  cs_ring_init(&g_ring);
  g_uart_ok = CS_UART_ENABLE && cs_uart_init();
  if (g_uart_ok) {
    cs_uart_write(g_boot_line, g_boot_len);
  }

  if (CS_NET_ENABLE) {
    uint32_t uid[3];
    read_uid(uid);
    cs_net_cfg_t cfg = {
      .mac = {0},
      .ip = CS_NET_IP,
      .dest_ip = CS_NET_DEST_IP,
      .dest_port = CS_NET_DEST_PORT,
      .src_port = CS_NET_SRC_PORT};
    cs_net_mac_from_uid(uid, cfg.mac);
    cs_net_init(&g_net, &cfg);
    g_eth_ok = cs_eth_init(cfg.mac);
#if CS_PTP_ENABLE
    ptp_init_state();
    cs_eth_set_ptp_rx(on_ptp_message);
#endif
  }

  cs_trigger_start(&g_ring, board_tim2_clock_hz());

  uint32_t last_tick_ms = HAL_GetTick();
  for (;;) {
    drain_records();
    if (g_uart_ok) {
      cs_uart_pump();
    }
    if (g_eth_ok) {
      cs_eth_poll_rx(&g_net);
    }
    const uint32_t now_ms = HAL_GetTick();
#if CS_PTP_ENABLE
    if (g_eth_ok) {
      ptp_loop(now_ms);
    }
#endif
    if (now_ms - last_tick_ms >= 100u) {
      last_tick_ms = now_ms;
      network_tick(now_ms);
      leds_tick(now_ms);
#if CS_PTP_ENABLE
      ptp_tick(now_ms);
#endif
    }
  }
}
