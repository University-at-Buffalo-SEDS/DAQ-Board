#include "daq_bench_link.h"

#ifdef DAQ_BENCH_LINK

#include "daq_acq_health.h"
#include "board_cpu_load.h"
#include "daq_calibration.h"
#include "mcp3564r.h"
#include "daq_adc1.h"
#include "daq_bench_proto.h"
#include "daq_dac.h"
#include "daq_dac_control.h"
#include "daq_rates.h"
#include "flight_state_cache.h"
#include "main.h"

#include <math.h>
#include <string.h>

/* USART1 (PA9 TX, PA10 RX) reaches the STLINK-V3 virtual COM port through
 * J4 (STDC14) pins 13/14, and the ribbon J1 pins 5/7. CubeMX configures it
 * at 115200 8N1; nothing else uses it unless the board-link UART telemetry
 * transport is built, and then this file is not. Interrupt-driven at NVIC
 * priority 6: the priority-0 acquisition interrupts never wait for it. */
extern UART_HandleTypeDef huart1;
extern volatile uint32_t g_daq_cycle_elapsed_ticks, g_daq_cycle_max_ticks, g_daq_sample_overrun_count;

#define BENCH_RX_CHUNK 32U
#define BENCH_RING 512U
#define BENCH_POLL_MS 2U
#define BENCH_IDLE_POLL_MS 20U
/* More receive errors than this in one second (a floating or noisy line)
 * pauses reception for a second, so noise cannot load the CPU. */
#define BENCH_ERROR_BUDGET 200U

static TX_THREAD g_bench_thread;
static ULONG g_bench_stack[3072U / sizeof(ULONG)];
static daq_bench_server_t g_server;
static uint8_t g_rx_chunk[BENCH_RX_CHUNK];
static uint8_t g_ring[BENCH_RING];
static volatile uint16_t g_ring_head; /* ISR writes. */
static volatile uint16_t g_ring_tail; /* Thread reads. */
static uint8_t g_tx[DAQ_BENCH_FRAME_MAX];

volatile uint8_t g_daq_bench_capture;
volatile uint32_t g_daq_bench_rx_bytes __attribute__((used));
volatile uint32_t g_daq_bench_rx_overflow __attribute__((used));
volatile uint32_t g_daq_bench_rx_errors __attribute__((used));
volatile uint32_t g_daq_bench_tx_frames __attribute__((used));
volatile uint32_t g_daq_bench_tx_failures __attribute__((used));

/* Latest value of every channel, written only by the acquisition thread and
 * read by the bench thread: a sequence lock, so neither ever blocks. */
typedef struct {
  daq_bench_mcp_t mcp[DAQ_BENCH_MCP_CHANNELS];
  uint32_t mcp_ms[DAQ_BENCH_MCP_CHANNELS];
  float mcp_temp_c;
  float analog[DAQ_BENCH_ANALOG_VALUES];
} bench_data_t;
static bench_data_t g_data;
static volatile uint32_t g_data_seq;

static unsigned mcp_slot(uint8_t channel)
{
  return channel < 8U ? channel : channel == 9U ? 8U : DAQ_BENCH_MCP_CHANNELS;
}

void daq_bench_note_mcp(uint8_t channel, uint8_t flags, uint8_t unit, int32_t code, float pin_v,
                        float value, float calibrated, float temperature_c, uint32_t monotonic_ms)
{
  const unsigned slot = mcp_slot(channel);
  if (slot >= DAQ_BENCH_MCP_CHANNELS) return;
  ++g_data_seq;
  __DMB();
  g_data.mcp[slot] = (daq_bench_mcp_t){.channel = channel, .flags = flags, .unit = unit, .code = code,
                                       .pin_v = pin_v, .value = value, .calibrated = calibrated};
  g_data.mcp_ms[slot] = monotonic_ms;
  g_data.mcp_temp_c = temperature_c;
  __DMB();
  ++g_data_seq;
}

void daq_bench_note_analog(const float analog[DAQ_BENCH_ANALOG_VALUES])
{
  ++g_data_seq;
  __DMB();
  memcpy(g_data.analog, analog, sizeof(g_data.analog));
  __DMB();
  ++g_data_seq;
}

static void read_data(bench_data_t *out)
{
  for (unsigned tries = 0U; tries < 8U; ++tries) {
    const uint32_t before = g_data_seq;
    __DMB();
    if (before & 1U) { tx_thread_relinquish(); continue; }
    memcpy(out, &g_data, sizeof(*out));
    __DMB();
    if (g_data_seq == before) return;
  }
  /* Writer kept running: a slightly torn sample is better than none. */
  memcpy(out, &g_data, sizeof(*out));
}

/* ---- Server callbacks ---------------------------------------------------- */

static bool dac_control_built(void)
{
  /* daq_dac_service runs on the live network thread, which exists only with
   * telemetry; the network-up detection needs the CAN transport. */
#if defined(TELEMETRY_ENABLED) && defined(TELEMETRY_CAN_BUS)
  return true;
#else
  return false;
#endif
}

static void op_limits(void *user, daq_bench_limits_t *out)
{
  (void)user;
  *out = (daq_bench_limits_t){
      .dac_connector_min_v = (float)DAQ_DAC_CONNECTOR_MIN_V,
      .dac_connector_max_v = (float)DAQ_DAC_CONNECTOR_MAX_V,
      .dac_vref_nominal_v = (float)DAQ_DAC_VREF_V, .dac_gain = (float)DAQ_DAC_OUTPUT_GAIN,
      .dac_pin_min_v = (float)DAQ_DAC_MIN_V, .dac_pin_max_v = (float)DAQ_DAC_MAX_V,
      .dac_code_lo = DAQ_DAC_CODE_LO, .dac_code_hi = DAQ_DAC_CODE_HI,
      .lease_min_ms = DAQ_DAC_LEASE_MIN_MS, .lease_max_ms = DAQ_DAC_LEASE_MAX_MS,
      .lease_default_ms = DAQ_DAC_LEASE_DEFAULT_MS, .dac_control = dac_control_built() ? 1U : 0U};
}

static void op_status(void *user, daq_bench_status_t *out)
{
  (void)user;
  daq_dac_bench_info_t info;
  daq_dac_bench_info(&info);
  const bool has_state = flight_state_cache_has_value();
  const uint8_t state = has_state ? flight_state_cache_value() : DAQ_DAC_STATE_UNKNOWN;
  memset(out, 0, sizeof(*out));
  out->uptime_ms = HAL_GetTick();
  out->network_up = info.network_up;
  out->has_flight_state = has_state ? 1U : 0U;
  out->flight_state = state;
  out->bench_gate = dac_control_built()
      ? (uint8_t)daq_dac_bench_gate(info.network_up != 0U, has_state, state) : DAQ_BENCH_DAC_UNAVAILABLE;
  out->vdda_v = daq_adc1_vref_v();
  (void)daq_dac_guard_window(out->vdda_v, &out->guard_lo, &out->guard_hi);
  out->guard_clamps = info.guard_clamps;
  for (unsigned c = 0U; c < 2U; ++c) {
    out->dac[c].active = info.ch[c].active;
    out->dac[c].owner = info.ch[c].owner;
    out->dac[c].off_reason = info.ch[c].off_reason;
    out->dac[c].bench_result = info.ch[c].bench_result;
    out->dac[c].bench_sequence = info.ch[c].bench_sequence;
    out->dac[c].setpoint_v = daq_dac_pin_to_connector(info.ch[c].setpoint_v);
    out->dac[c].output_v = info.ch[c].output_v;
    out->dac[c].readback_v = info.ch[c].readback_v;
    out->dac[c].code = info.ch[c].code;
    if (info.ch[c].active) {
      const daq_dac_config_t *k = &info.ch[c].config;
      out->wave[c] = (daq_bench_wave_t){
          .waveform = k->waveform, .flags = k->flags, .clamp_flags = k->clamp_flags, .steps = k->steps,
          .phase_q16 = k->phase_q16, .duty_q16 = k->duty_q16, .lease_ms = k->lease_ms,
          .amplitude_v = daq_dac_pin_to_connector(k->amplitude_v), .offset_v = daq_dac_pin_to_connector(k->offset_v),
          .frequency_hz = k->frequency_hz, .frequency_stop_hz = k->frequency_stop_hz,
          .actual_frequency_hz = info.ch[c].actual_frequency_hz, .dwell_ms = k->dwell_ms, .sweep_ms = k->sweep_ms};
    }
  }
  daq_acq_health_t h;
  daq_acq_health(&h);
  out->acq = (daq_bench_acq_t){
      .ready = h.ready, .tried = h.tried, .mcp_state = h.mcp_state, .mcp_dma_busy = h.mcp_dma_busy,
      .mcp_recovery_needed = h.mcp_recovery_needed, .board_init_status = h.board_init_status,
      .mcp_init_status = h.mcp_init_status, .en12v_readback = h.en12v_readback,
      .mcp_last_status = h.mcp_last_status, .sample_status = h.sample_status,
      .init_attempts = h.init_attempts, .init_failures = h.init_failures, .sample_ok = h.sample_ok,
      .sample_fail = h.sample_fail, .retry_in_ms = h.retry_in_ms, .mcp_sample_age_ms = h.mcp_sample_age_ms,
      .analog_sample_age_ms = h.analog_sample_age_ms, .mcp_frames = h.mcp_frames,
      .mcp_scans_timed_out = h.mcp_scans_timed_out, .mcp_status_faults = h.mcp_status_faults,
      .mcp_recoveries = h.mcp_recoveries, .mcp_recovery_failures = h.mcp_recovery_failures,
      .mcp_dma_timeouts = h.mcp_dma_timeouts};
  out->kg50_input = mcp3564r_kg50_input();
#ifdef TELEMETRY_ENABLED
  out->kg50_source = daq_calibration_kg50_source();
#endif
  board_cpu_load_t cpu;
  board_cpu_load(1000U, &cpu);
  out->cpu_load_permille = cpu.load_permille;
  out->cpu_window_ms = cpu.window_ms;
  out->acq_cycle_ms = (uint16_t)(g_daq_cycle_elapsed_ticks > 0xFFFFU ? 0xFFFFU : g_daq_cycle_elapsed_ticks);
  out->acq_cycle_max_ms = (uint16_t)(g_daq_cycle_max_ticks > 0xFFFFU ? 0xFFFFU : g_daq_cycle_max_ticks);
  out->acq_overruns = g_daq_sample_overrun_count;
}

static void op_sample(void *user, daq_bench_sample_t *out)
{
  (void)user;
  static bench_data_t data;
  read_data(&data);
  daq_dac_bench_info_t info;
  daq_dac_bench_info(&info);
  daq_acq_health_t h;
  daq_acq_health(&h);
  const uint32_t now = HAL_GetTick();
  out->uptime_ms = now;
  out->mcp_temp_c = (h.ready & DAQ_BENCH_PART_MCP) ? data.mcp_temp_c : NAN;
  out->vdda_v = daq_adc1_vref_v();
  out->acq_ready = h.ready;
  out->kg50_input = mcp3564r_kg50_input();
  for (unsigned i = 0U; i < DAQ_BENCH_MCP_CHANNELS; ++i) {
    out->mcp[i] = data.mcp[i];
    out->mcp[i].channel = i < 8U ? (uint8_t)i : 9U;
    const uint32_t age = now - data.mcp_ms[i];
    out->mcp[i].age_ms = (data.mcp[i].flags & DAQ_BENCH_MCP_VALID) && age < 65535U ? (uint16_t)age : 65535U;
    out->mcp[i].reason = daq_bench_mcp_reason(out->mcp[i].channel, out->kg50_input, h.ready, h.tried,
                                              h.mcp_recovery_needed, out->mcp[i].flags, out->mcp[i].age_ms);
  }
  memcpy(out->analog, data.analog, sizeof(out->analog));
  for (unsigned c = 0U; c < 2U; ++c) {
    out->dac_output_v[c] = info.ch[c].output_v;
    out->dac_readback_v[c] = info.ch[c].readback_v;
    out->dac_setpoint_v[c] = info.ch[c].active ? daq_dac_pin_to_connector(info.ch[c].setpoint_v) : NAN;
    if (info.ch[c].active) out->dac_active |= (uint8_t)(1U << c);
  }
}

static void op_set_dac(void *user, const daq_bench_set_dac_t *r)
{
  (void)user;
  daq_dac_submit_bench(r->channel, r->enable, r->volts, r->lease_ms, r->request_id);
}

static void op_set_wave(void *user, const daq_bench_set_wave_t *w)
{
  (void)user;
  daq_dac_command_t command;
  daq_bench_wave_command(w, &command);
  daq_dac_submit_bench_command(&command);
}

/* KG50 input from the bench: the DAC's bench gate (network down, and a
 * cached flight state, if any, Startup or Idle), then the station's own
 * selection path, persisted alike. */
static uint8_t op_set_kg50(void *user, uint8_t input, uint8_t *durable)
{
  (void)user;
  daq_dac_bench_info_t info;
  daq_dac_bench_info(&info);
  const bool has_state = flight_state_cache_has_value();
  const uint8_t state = has_state ? flight_state_cache_value() : DAQ_DAC_STATE_UNKNOWN;
  const daq_dac_result_t gate = daq_dac_bench_gate(info.network_up != 0U, has_state, state);
  if (gate != DAQ_DAC_RESULT_OK) return (uint8_t)gate;
#ifdef TELEMETRY_ENABLED
  return daq_calibration_select_kg50_input_bench(input, durable) ? DAQ_DAC_RESULT_OK : DAQ_DAC_RESULT_BAD_REQUEST;
#else
  mcp3564r_request_kg50_input(input);
  *durable = 0U;
  return DAQ_DAC_RESULT_OK;
#endif
}

static bool op_dac_done(void *user, uint8_t channel, uint32_t request_id, uint8_t *result,
                        float *applied_v, uint16_t *code)
{
  (void)user;
  daq_dac_bench_info_t info;
  daq_dac_bench_info(&info);
  if (channel >= 2U || info.ch[channel].bench_sequence != request_id) return false;
  *result = info.ch[channel].bench_result;
  const bool mine = info.ch[channel].active && info.ch[channel].owner == DAQ_DAC_OWNER_BENCH;
  *applied_v = mine ? daq_dac_pin_to_connector(daq_dac_code_to_volts(info.ch[channel].code)) : NAN;
  *code = mine ? info.ch[channel].code : 0U;
  return true;
}

static void op_session_end(void *user)
{
  (void)user;
  static uint32_t sequence = 0x80000000U; /* Never a host request id. */
  for (uint8_t c = 0U; c < 2U; ++c) daq_dac_submit_bench(c, 0U, 0.0f, 0U, ++sequence);
}

/* ---- UART ---------------------------------------------------------------- */

static void start_rx(void)
{
  if (huart1.RxState == HAL_UART_STATE_READY)
    (void)HAL_UARTEx_ReceiveToIdle_IT(&huart1, g_rx_chunk, sizeof(g_rx_chunk));
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
  if (huart != &huart1) return;
  for (uint16_t i = 0U; i < size && i < sizeof(g_rx_chunk); ++i) {
    const uint16_t next = (uint16_t)((g_ring_head + 1U) % BENCH_RING);
    if (next == g_ring_tail) { ++g_daq_bench_rx_overflow; break; }
    g_ring[g_ring_head] = g_rx_chunk[i];
    g_ring_head = next;
  }
  g_daq_bench_rx_bytes += size;
  start_rx();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  /* Noise, framing or overrun (a floating line, the ribbon): the thread
   * re-arms reception; the decoder drops whatever was corrupted. */
  if (huart == &huart1) ++g_daq_bench_rx_errors;
}

static void bench_thread_entry(ULONG argument)
{
  (void)argument;
  static const daq_bench_ops_t ops = {op_limits, op_status, op_sample, op_set_dac, op_dac_done,
                                      op_session_end, NULL, op_set_wave, op_set_kg50};
  daq_bench_server_init(&g_server, &ops);
  uint32_t window_ms = HAL_GetTick(), window_errors = g_daq_bench_rx_errors, paused_until = 0U;
  uint8_t paused = 0U;
  for (;;) {
    const uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - window_ms) >= 1000U) {
      const uint32_t errors = g_daq_bench_rx_errors - window_errors;
      window_ms = now;
      window_errors = g_daq_bench_rx_errors;
      if (errors > BENCH_ERROR_BUDGET && !paused) {
        (void)HAL_UART_AbortReceive_IT(&huart1);
        paused = 1U;
        paused_until = now + 1000U;
      }
    }
    if (paused && (int32_t)(now - paused_until) >= 0) paused = 0U;
    if (!paused) start_rx();
    uint8_t chunk[64];
    for (;;) {
      uint16_t n = 0U;
      while (n < sizeof(chunk) && g_ring_tail != g_ring_head) {
        chunk[n++] = g_ring[g_ring_tail];
        g_ring_tail = (uint16_t)((g_ring_tail + 1U) % BENCH_RING);
      }
      if (n == 0U) break;
      daq_bench_server_rx(&g_server, chunk, n, HAL_GetTick());
    }
    if (huart1.gState == HAL_UART_STATE_READY) {
      const size_t len = daq_bench_server_poll(&g_server, HAL_GetTick(), g_tx, sizeof(g_tx));
      if (len != 0U) {
        if (HAL_UART_Transmit_IT(&huart1, g_tx, (uint16_t)len) == HAL_OK) ++g_daq_bench_tx_frames;
        else ++g_daq_bench_tx_failures;
      }
    }
    const uint8_t active = daq_bench_server_active(&g_server) ? 1U : 0U;
    g_daq_bench_capture = active;
    tx_thread_sleep((TX_TIMER_TICKS_PER_SECOND * (active ? BENCH_POLL_MS : BENCH_IDLE_POLL_MS) + 999U) / 1000U);
  }
}

UINT daq_bench_link_create(void)
{
  if (huart1.Instance != USART1) return TX_SUCCESS; /* Not configured: stay off. */
  /* No STM32 reading yet: NaN, not a plausible 0 V. */
  for (unsigned i = 0U; i < DAQ_BENCH_ANALOG_VALUES; ++i) g_data.analog[i] = NAN;
  g_data.mcp_temp_c = NAN;
  /* CubeMX leaves PA10 floating. Pull it up (the UART idle level) so an
   * unplugged ST-Link and ribbon read as a quiet line, not noise. */
  GPIO_InitTypeDef rx = {.Pin = GPIO_PIN_10, .Mode = GPIO_MODE_AF_PP, .Pull = GPIO_PULLUP,
                         .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF7_USART1};
  HAL_GPIO_Init(GPIOA, &rx);
  return tx_thread_create(&g_bench_thread, "ST-Link bench link", bench_thread_entry, 0U, g_bench_stack,
                          sizeof(g_bench_stack), DAQ_IO_THREAD_PRIORITY, DAQ_IO_THREAD_PRIORITY,
                          (TX_TIMER_TICKS_PER_SECOND * DAQ_IO_THREAD_SLICE_MS + 999U) / 1000U, TX_AUTO_START);
}

#endif /* DAQ_BENCH_LINK */
