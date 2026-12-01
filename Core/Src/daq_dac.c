#include "daq_dac.h"

#include "daq_adc1.h"
#include "daq_adc4.h"
#include "daq_dac_control.h"
#include "daq_dac_map.h"
#include "daq_log_time.h"
#include "flight_state_cache.h"
#include "main.h"
#include "sedsnet_config.h"
#if (DISABLE_SD_CARD == 0U)
#include "sd_card.h"
#endif
#ifdef TELEMETRY_ENABLED
#include "telemetry.h"
#endif

#include <math.h>
#include <string.h>

extern DAC_HandleTypeDef hdac1;

/* Index c everywhere in this file (and on every interface) is the BOARD
 * output, OUTc+1. The tables below are indexed by the MCU channel instead,
 * m = mcu(c) = daq_dac_mcu_channel(c) - 1 (daq_dac_map.h, the only place the
 * board-to-MCU mapping lives; OUT1 = PA5 = DAC1 OUT2, OUT2 = PA4 = DAC1 OUT1).
 * Each MCU channel has a dedicated trigger timer (TIM7 for DAC1 OUT1/PA4,
 * TIM15 for DAC1 OUT2/PA5) and a GPDMA channel left free by CubeMX (channels
 * 0..3 belong to SPI2/ADC). The DMA re-reads its own self-linked list item, so
 * the table repeats without interrupts. Tables hold 16-bit codes; the GPDMA
 * zero-pads each to the 32-bit DHR12Rx write (SDW half-word, DDW word, PAM
 * right-aligned), halving table RAM. */
static DMA_Channel_TypeDef *const k_dma[DAQ_DAC_CHANNELS] = {GPDMA1_Channel10, GPDMA1_Channel11};
static TIM_TypeDef *const k_tim[DAQ_DAC_CHANNELS] = {TIM7, TIM15};
static const uint32_t k_trigger[DAQ_DAC_CHANNELS] = {DAC_TRIGGER_T7_TRGO, DAC_TRIGGER_T15_TRGO};
static const uint32_t k_hal_channel[DAQ_DAC_CHANNELS] = {DAC_CHANNEL_1, DAC_CHANNEL_2};
static const uint32_t k_request[DAQ_DAC_CHANNELS] = {GPDMA1_REQUEST_DAC1_CH1, GPDMA1_REQUEST_DAC1_CH2};
static const uint32_t k_adc_channel[DAQ_DAC_CHANNELS] = {ADC_CHANNEL_DAC1CH1_ADC4, ADC_CHANNEL_DAC1CH2_ADC4};

/* MCU table index (0 = DAC1 OUT1/PA4, 1 = DAC1 OUT2/PA5) of board output c. */
static inline unsigned mcu(unsigned c) { return daq_dac_mcu_channel(c) - 1U; }

#define DAQ_DAC_SERVICE_PERIOD_MS 50U
#define DAQ_DAC_STATUS_IDLE_MS 1000U
#define DAQ_DAC_STATUS_ACTIVE_MS 200U
#define DAQ_DAC_SD_ROW_MS 100U
#define DAQ_DAC_DMA_FLAGS 0x7F00U /* CFCR: every channel event flag. */
/* The network counts as up while CAN frames arrived within this window. */
#define DAQ_DAC_NETWORK_HOLD_MS 3000U

/* Internal SRAM is not behind DCACHE1, so plain .bss is DMA-coherent.
 * Play tables: 2 x 512 x 2 B (built-in waves use up to 256). Uploaded
 * normalized shape: 512 x 2 B, shared; each channel scales it into its own
 * play table, so amplitude/offset/phase changes need no new upload. */
static uint16_t g_table[DAQ_DAC_CHANNELS][DAQ_DAC_ARB_LEN_MAX] __attribute__((aligned(4)));
static int16_t g_shape[DAQ_DAC_ARB_LEN_MAX] __attribute__((aligned(4)));
static daq_dac_table_t g_tab;
static uint32_t g_chirp_start_ms[DAQ_DAC_CHANNELS];
/* One pending BEGIN/COMMIT/CLEAR for the service; DATA is stored directly. */
static daq_dac_table_msg_t g_table_op;
static volatile uint8_t g_table_op_pending;
/* Linked-list item, in update order: CBR1, CSAR, CLLR. */
static uint32_t g_lli[DAQ_DAC_CHANNELS][3] __attribute__((aligned(4)));
static daq_dac_ctrl_t g_ctrl;
static daq_dac_command_t g_pending[DAQ_DAC_CHANNELS];
static volatile uint8_t g_pending_mask;
static volatile uint8_t g_pending_all_off;
static uint32_t g_pending_all_sequence;
static volatile uint8_t g_kill_reason;
static volatile uint8_t g_hw_active;
static volatile uint8_t g_hw_ready;
static volatile uint8_t g_readback_ok;
static volatile float g_output_v[DAQ_DAC_CHANNELS] = {NAN, NAN};
static volatile float g_readback_v[DAQ_DAC_CHANNELS] = {NAN, NAN};
/* Write-level guard window of each running output, and its table length. */
static uint16_t g_guard_lo[DAQ_DAC_CHANNELS], g_guard_hi[DAQ_DAC_CHANNELS];
static uint16_t g_play_len[DAQ_DAC_CHANNELS];
/* One pending ST-Link bench request per channel, and the last outcome. */
static daq_dac_command_t g_bench_pending[DAQ_DAC_CHANNELS];
static volatile uint8_t g_bench_mask;
static volatile uint32_t g_bench_done_sequence[DAQ_DAC_CHANNELS];
static volatile uint8_t g_bench_done_result[DAQ_DAC_CHANNELS];
static volatile uint8_t g_network_up = 1U; /* Until the service has looked. */
static volatile uint32_t g_network_seen_ms;
static volatile uint8_t g_network_seen;

volatile uint32_t g_daq_dac_active_mask __attribute__((used));
volatile uint32_t g_daq_dac_commands __attribute__((used));
volatile uint32_t g_daq_dac_malformed __attribute__((used));
volatile uint32_t g_daq_dac_refusals __attribute__((used));
volatile uint32_t g_daq_dac_starts __attribute__((used));
volatile uint32_t g_daq_dac_stops __attribute__((used));
volatile uint32_t g_daq_dac_emergency_offs __attribute__((used));
volatile uint32_t g_daq_dac_status_sent __attribute__((used));
volatile uint32_t g_daq_dac_status_failed __attribute__((used));
volatile uint32_t g_daq_dac_table_chunks __attribute__((used));
volatile uint32_t g_daq_dac_table_rejected __attribute__((used));
/* Codes the write-level guard had to pull back inside the limit (it should
 * stay 0: every request is range-checked first). */
volatile uint32_t g_daq_dac_guard_clamps __attribute__((used));
volatile uint32_t g_daq_dac_bench_commands __attribute__((used));

/* DAC state is shared only between threads (service, router, acquisition),
 * never with an interrupt handler. Masking NVIC priorities 1 and below
 * (BASEPRI) excludes every context switch while the priority-0 acquisition
 * interrupts (TIM2 frame engine, SPI2 and its GPDMA channels 0-3) keep their
 * latency: no DAC critical section can delay a 1 ms frame. */
static inline uint32_t dac_lock(void)
{
  const uint32_t previous = __get_BASEPRI();
  __set_BASEPRI_MAX(1U << (8U - __NVIC_PRIO_BITS));
  __DSB();
  __ISB();
  return previous;
}

static inline void dac_unlock(uint32_t previous) { __set_BASEPRI(previous); }

/* Kernel clock of MCU channel m's timer: TIM7 on APB1, TIM15 on APB2. */
static uint32_t timer_clock_hz(unsigned m)
{
  const uint32_t pclk = m == 0U ? HAL_RCC_GetPCLK1Freq() : HAL_RCC_GetPCLK2Freq();
  const uint32_t pre = m == 0U ? ((RCC->CFGR2 & RCC_CFGR2_PPRE1) >> RCC_CFGR2_PPRE1_Pos)
                               : ((RCC->CFGR2 & RCC_CFGR2_PPRE2) >> RCC_CFGR2_PPRE2_Pos);
  /* APB prescaler 1 clocks the timers at PCLK, otherwise at twice PCLK. */
  return pre < 4U ? pclk : 2U * pclk;
}

/* Idempotent and short: safe from any thread. Disabling the channel puts the
 * pin in high impedance; the board's 1 M pulldown takes the buffer input to 0 V. */
static void hw_stop(unsigned c)
{
  const unsigned m = mcu(c);
  const uint32_t shift = m == 0U ? 0U : 16U;
  const uint32_t mask = dac_lock();
  if (g_hw_active & (1U << c)) k_tim[m]->CR1 &= ~TIM_CR1_CEN;
  DAC1->CR &= ~((DAC_CR_EN1 | DAC_CR_DMAEN1 | DAC_CR_TEN1 | DAC_CR_TSEL1) << shift);
  DMA_Channel_TypeDef *dma = k_dma[m];
  if (dma->CCR & DMA_CCR_EN) {
    dma->CCR |= DMA_CCR_SUSP;
    /* Timer and DMAEN are already off, so no request is in flight and the
     * suspend acknowledges at once; the bound only guards a faulted channel. */
    for (unsigned i = 0U; i < 64U && (dma->CSR & DMA_CSR_SUSPF) == 0U; ++i) {}
  }
  dma->CCR = DMA_CCR_RESET;
  dma->CFCR = DAQ_DAC_DMA_FLAGS;
  g_hw_active &= (uint8_t)~(1U << c);
  g_play_len[c] = 0U;
  g_output_v[c] = NAN;
  g_readback_v[c] = NAN;
  dac_unlock(mask);
  ++g_daq_dac_stops;
}

/* Last-resort limit: every code the DAC can be given passes through here
 * (hw_start below is the only writer of the data register and the DMA's
 * table). The window uses the measured VDDA, so a lifted +3V3A cannot push a
 * code past DAQ_DAC_MAX_V at the pin. */
static int guard_table(unsigned c, uint16_t *codes, uint16_t n)
{
  uint16_t lo, hi;
  if (daq_dac_guard_window(daq_adc1_vref_v(), &lo, &hi) != 0) return -1;
  const uint32_t clamped = daq_dac_guard_codes(codes, n, lo, hi);
  g_daq_dac_guard_clamps += clamped;
  g_guard_lo[c] = lo;
  g_guard_hi[c] = hi;
  return clamped != 0U ? 1 : 0;
}

static bool hw_start(unsigned c, daq_dac_plan_t *plan, uint16_t *src)
{
  const unsigned m = mcu(c);
  hw_stop(c);
  if (!g_hw_ready || plan->samples == 0U || plan->samples > DAQ_DAC_ARB_LEN_MAX) return false;
  const int guarded = guard_table(c, src, plan->samples);
  if (guarded < 0) return false;
  /* Status reports the CRC of what actually plays. */
  if (guarded > 0) plan->table_crc = daq_dac_wave_crc32(src, plan->samples);
  DAC_ChannelConfTypeDef config = {0};
  config.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  config.DAC_DMADoubleDataMode = DISABLE;
  config.DAC_SignedFormat = DISABLE;
  config.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  config.DAC_Trigger = plan->samples > 1U ? k_trigger[m] : DAC_TRIGGER_NONE;
  config.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  config.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_BOTH; /* Pin and ADC4 readback. */
  config.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  config.DAC_AutonomousMode = DAC_AUTONOMOUS_MODE_DISABLE;
  if (HAL_DAC_ConfigChannel(&hdac1, &config, k_hal_channel[m]) != HAL_OK) return false;
  if (HAL_DAC_SetValue(&hdac1, k_hal_channel[m], DAC_ALIGN_12B_R, src[0]) != HAL_OK) return false;

  if (plan->samples > 1U) {
    TIM_TypeDef *tim = k_tim[m];
    if (m == 0U) __HAL_RCC_TIM7_CLK_ENABLE(); else __HAL_RCC_TIM15_CLK_ENABLE();
    tim->CR1 = TIM_CR1_ARPE; /* A chirp retune lands on an update event. */
    tim->PSC = plan->psc;
    tim->ARR = plan->arr;
    tim->CR2 = (tim->CR2 & ~TIM_CR2_MMS) | TIM_CR2_MMS_1; /* Update event -> TRGO. */
    tim->EGR = TIM_EGR_UG;
    tim->SR = 0U;

    DMA_Channel_TypeDef *dma = k_dma[m];
    const uint32_t bytes = (uint32_t)plan->samples * sizeof(uint16_t);
    const uint32_t node = (uint32_t)(uintptr_t)g_lli[c];
    g_lli[c][0] = bytes;
    g_lli[c][1] = (uint32_t)(uintptr_t)src;
    g_lli[c][2] = DMA_CLLR_UB1 | DMA_CLLR_USA | DMA_CLLR_ULL | (node & DMA_CLLR_LA);
    dma->CCR = DMA_CCR_RESET;
    dma->CFCR = DAQ_DAC_DMA_FLAGS;
    dma->CLBAR = node & 0xFFFF0000U;
    dma->CTR1 = DMA_CTR1_SINC | (1U << DMA_CTR1_SDW_LOG2_Pos) | (2U << DMA_CTR1_DDW_LOG2_Pos);
    dma->CTR2 = (k_request[m] << DMA_CTR2_REQSEL_Pos) | DMA_CTR2_DREQ;
    dma->CBR1 = bytes;
    dma->CSAR = (uint32_t)(uintptr_t)src;
    dma->CDAR = (uint32_t)(uintptr_t)(m == 0U ? &DAC1->DHR12R1 : &DAC1->DHR12R2);
    dma->CLLR = g_lli[c][2];
    dma->CCR = DMA_CCR_EN;
    DAC1->CR |= DAC_CR_DMAEN1 << (m == 0U ? 0U : 16U);
  }
  if (HAL_DAC_Start(&hdac1, k_hal_channel[m]) != HAL_OK) { hw_stop(c); return false; }

  /* An abort or flight-state change that raced this start wins: it already
   * stopped the hardware, or it stops it before the timer runs. */
  const uint32_t mask = dac_lock();
  const bool killed = g_kill_reason != 0U;
  if (!killed) {
    g_hw_active |= (uint8_t)(1U << c);
    g_play_len[c] = plan->samples;
    if (plan->samples > 1U) k_tim[m]->CR1 |= TIM_CR1_CEN;
  }
  dac_unlock(mask);
  if (killed) hw_stop(c);
  else ++g_daq_dac_starts;
  return true;
}

UINT daq_dac_init(void)
{
  /* Never resume an output across a reset: stop both, whatever CubeMX left. */
  g_hw_ready = hdac1.Instance == DAC1 && hdac1.State == HAL_DAC_STATE_READY;
  for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c) hw_stop(c);
  daq_dac_ctrl_init(&g_ctrl);
  daq_dac_table_init(&g_tab, g_shape);
  g_table_op_pending = 0U;
  g_daq_dac_active_mask = 0U;
  return TX_SUCCESS;
}

UINT daq_dac_sample(daq_dac_sample_t *sample, uint8_t read_back)
{
  if (sample == NULL) return TX_PTR_ERROR;
  for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c) {
    if ((g_hw_active & (1U << c)) == 0U) { sample->analog_outputs_v[c] = NAN; continue; }
    const float output = daq_dac_code_to_volts(HAL_DAC_GetValue(&hdac1, k_hal_channel[mcu(c)]));
    sample->analog_outputs_v[c] = output;
    if (!read_back) continue;
    float readback = NAN;
    const bool ok = daq_adc4_read_internal(k_adc_channel[mcu(c)], &readback) == TX_SUCCESS;
    g_readback_ok = ok ? 1U : 0U;
    /* Store only while still active, so a concurrent stop leaves NaN. */
    const uint32_t mask = dac_lock();
    if (g_hw_active & (1U << c)) { g_output_v[c] = output; g_readback_v[c] = ok ? readback : NAN; }
    dac_unlock(mask);
  }
  return TX_SUCCESS;
}

void daq_dac_submit_command(const uint8_t *payload, size_t len)
{
  daq_dac_command_t command;
  if (daq_dac_command_decode(payload, len, &command) != 0) { ++g_daq_dac_malformed; return; }
  ++g_daq_dac_commands;
  const uint32_t mask = dac_lock();
  if (command.channel == DAQ_DAC_CHANNEL_ALL) {
    g_pending_mask = 0U; /* Older per-channel requests are superseded. */
    g_pending_all_off = 1U;
    g_pending_all_sequence = command.sequence;
  } else {
    g_pending[command.channel] = command;
    g_pending_mask |= (uint8_t)(1U << command.channel);
  }
  dac_unlock(mask);
}

void daq_dac_submit_table(const uint8_t *payload, size_t len)
{
  daq_dac_table_msg_t msg;
  if (daq_dac_table_decode(payload, len, &msg) != 0) { ++g_daq_dac_table_rejected; return; }
  const uint32_t mask = dac_lock();
  if (msg.op == DAQ_DAC_TABLE_OP_DATA) {
    /* Only a LOADING shape accepts chunks; the DMA reads the channels' own
     * play tables, never the shape. */
    if (daq_dac_table_data(&g_tab, &msg) == 0) ++g_daq_dac_table_chunks;
    else ++g_daq_dac_table_rejected;
  } else {
    g_table_op = msg; /* Latest control op wins; the station repeats it. */
    g_table_op_pending = 1U;
  }
  dac_unlock(mask);
}

void daq_dac_emergency_off(uint8_t reason)
{
  const uint32_t mask = dac_lock();
  if (g_kill_reason == 0U) g_kill_reason = reason;
  g_pending_mask = 0U; /* Requests from before the abort never start later. */
  g_pending_all_off = 0U;
  g_bench_mask = 0U;
  dac_unlock(mask);
  for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c) hw_stop(c);
  ++g_daq_dac_emergency_offs;
}

void daq_dac_submit_bench_command(const daq_dac_command_t *command)
{
  if (command == NULL || command->channel >= DAQ_DAC_CHANNELS) return;
  ++g_daq_dac_bench_commands;
  const uint32_t mask = dac_lock();
  g_bench_pending[command->channel] = *command; /* Latest request per channel wins. */
  g_bench_mask |= (uint8_t)(1U << command->channel);
  dac_unlock(mask);
}

void daq_dac_submit_bench(uint8_t channel, uint8_t enable, float connector_v, uint16_t lease_ms,
                          uint32_t sequence)
{
  const daq_dac_command_t command = {.channel = channel, .enable = enable ? 1U : 0U,
      .waveform = DAQ_DAC_WAVE_DC, .offset_v = daq_dac_connector_to_pin(connector_v), .lease_ms = lease_ms, .sequence = sequence};
  daq_dac_submit_bench_command(&command);
}

void daq_dac_bench_info(daq_dac_bench_info_t *info)
{
  if (info == NULL) return;
  memset(info, 0, sizeof(*info));
  const uint32_t mask = dac_lock();
  info->network_up = g_network_up;
  info->hw_ready = g_hw_ready;
  info->guard_clamps = g_daq_dac_guard_clamps;
  for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c) {
    const daq_dac_channel_state_t *ch = &g_ctrl.ch[c];
    info->ch[c].active = ch->active;
    info->ch[c].owner = ch->owner;
    info->ch[c].off_reason = ch->off_reason;
    info->ch[c].waveform = ch->config.waveform;
    info->ch[c].setpoint_v = ch->active ? ch->config.offset_v : NAN;
    info->ch[c].output_v = g_output_v[c];
    info->ch[c].readback_v = g_readback_v[c];
    info->ch[c].bench_sequence = g_bench_done_sequence[c];
    info->ch[c].bench_result = g_bench_done_result[c];
    info->ch[c].actual_frequency_hz = ch->actual_frequency_hz;
    info->ch[c].config = ch->config;
    info->ch[c].code = (g_hw_active & (1U << c)) && g_play_len[c] == 1U ? g_table[c][0] : 0U;
  }
  dac_unlock(mask);
}

#ifdef TELEMETRY_ENABLED
/* flight_state_cache.c calls this before applying any received FLIGHT_STATE.
 * Leaving Startup/Idle stops the outputs before the new state is visible. */
SedsResult flight_state_cache_apply_network_update(const SedsPacketView *packet)
{
  if (packet != NULL && packet->payload != NULL && packet->payload_len == 1U) {
    const uint8_t state = flight_state_from_wire(packet->payload[0], NULL);
    if (daq_dac_state_gate(true, state) != DAQ_DAC_RESULT_OK)
      daq_dac_emergency_off(DAQ_DAC_OFF_FLIGHT_STATE);
  }
  return SEDS_OK;
}
#endif

static void apply_actions(const uint8_t actions[DAQ_DAC_CHANNELS], uint32_t now_ms)
{
  for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c) {
    if (actions[c] == DAQ_DAC_ACTION_STOP) hw_stop(c);
    else if (actions[c] == DAQ_DAC_ACTION_START) {
      daq_dac_plan_t plan;
      const daq_dac_config_t *cfg = &g_ctrl.ch[c].config;
      const bool planned = daq_dac_plan(cfg, timer_clock_hz(mcu(c)), &plan, g_table[c], &g_tab) == 0;
      uint16_t *src = g_table[c];
      g_chirp_start_ms[c] = now_ms;
      const bool ok = planned && hw_start(c, &plan, src);
      if (!ok) hw_stop(c);
      daq_dac_ctrl_started(&g_ctrl, c, &plan, ok);
    }
  }
}

#if (DISABLE_SD_CARD == 0U)
enum { SD_ACTIVE, SD_WAVEFORM, SD_AMPLITUDE, SD_OFFSET, SD_FREQUENCY, SD_STEPS, SD_DWELL,
       SD_SEQUENCE, SD_RESULT, SD_REASON, SD_UPDATE, SD_SAMPLES, SD_DUTY, SD_OUTPUT, SD_READBACK,
       SD_NAMES };
static const char *const k_sd_names[DAQ_DAC_CHANNELS][SD_NAMES] = {
  {"dac_ch1_active", "dac_ch1_waveform", "dac_ch1_amplitude_v", "dac_ch1_offset_v",
   "dac_ch1_frequency_hz", "dac_ch1_steps", "dac_ch1_dwell_ms", "dac_ch1_sequence",
   "dac_ch1_result", "dac_ch1_off_reason", "dac_ch1_update_hz", "dac_ch1_samples",
   "dac_ch1_duty", "dac_ch1_output_v", "dac_ch1_readback_v"},
  {"dac_ch2_active", "dac_ch2_waveform", "dac_ch2_amplitude_v", "dac_ch2_offset_v",
   "dac_ch2_frequency_hz", "dac_ch2_steps", "dac_ch2_dwell_ms", "dac_ch2_sequence",
   "dac_ch2_result", "dac_ch2_off_reason", "dac_ch2_update_hz", "dac_ch2_samples",
   "dac_ch2_duty", "dac_ch2_output_v", "dac_ch2_readback_v"},
};

/* One row per field at each change: with the timer-quantised frequency or
 * dwell, these rows reconstruct the generated reference offline. Sequence
 * rows are exact below 2^24. */
static void log_event(unsigned c, uint64_t timestamp_ms)
{
  const daq_dac_channel_state_t *ch = &g_ctrl.ch[c];
  const float values[SD_OUTPUT] = {
    (float)ch->active, (float)ch->config.waveform, ch->config.amplitude_v, ch->config.offset_v,
    ch->actual_frequency_hz, (float)ch->config.steps, (float)ch->actual_dwell_ms,
    (float)(ch->sequence & 0xFFFFFFU), (float)ch->last_result, (float)ch->off_reason,
    ch->update_hz, (float)ch->samples, (float)ch->config.duty_q16 / 65536.0f};
  for (unsigned i = 0U; i < SD_OUTPUT; ++i)
    (void)sd_card_enqueue_csv_row(k_sd_names[c][i], timestamp_ms, values[i], NULL);
}
#endif

/* Applies a pending BEGIN/COMMIT/CLEAR. Returns true if the table changed. */
static bool service_table(void)
{
  static uint8_t last_state;
  static uint64_t last_chunks;
  daq_dac_table_msg_t op;
  uint32_t mask = dac_lock();
  const uint8_t pending = g_table_op_pending;
  op = g_table_op;
  g_table_op_pending = 0U;
  dac_unlock(mask);
  if (pending && (op.op == DAQ_DAC_TABLE_OP_BEGIN || op.op == DAQ_DAC_TABLE_OP_CLEAR)) {
    /* A repeated BEGIN for the upload in progress changes nothing. */
    const bool repeat = op.op == DAQ_DAC_TABLE_OP_BEGIN && g_tab.state == DAQ_DAC_TABLE_LOADING &&
                        g_tab.upload_id == op.upload_id && g_tab.len == op.index &&
                        g_tab.expected_crc == op.value;
    if (!repeat) {
      /* Running arbitrary outputs keep playing their own scaled copies. */
      mask = dac_lock();
      if (op.op == DAQ_DAC_TABLE_OP_BEGIN) daq_dac_table_begin(&g_tab, op.upload_id, op.index, op.value);
      else daq_dac_table_clear(&g_tab);
      dac_unlock(mask);
    }
  } else if (pending && op.op == DAQ_DAC_TABLE_OP_COMMIT) {
    mask = dac_lock();
    const int verify = daq_dac_table_commit_begin(&g_tab, op.upload_id, op.index, op.value);
    dac_unlock(mask);
    if (verify) daq_dac_table_commit_finish(&g_tab); /* Chunk writes now refused. */
  }
  mask = dac_lock();
  const uint8_t state_now = g_tab.state;
  const uint64_t chunks_now = g_tab.chunks;
  dac_unlock(mask);
  const bool changed = pending || state_now != last_state || chunks_now != last_chunks;
  last_state = state_now;
  last_chunks = chunks_now;
  return changed;
}

/* The measured VDDA moves (a lifted +3V3A, for example): re-apply the guard
 * to running outputs whenever their window changes. 16-bit stores are
 * atomic for the DMA reading the table. */
static void reguard_outputs(void)
{
  uint16_t lo, hi;
  const bool ok = daq_dac_guard_window(daq_adc1_vref_v(), &lo, &hi) == 0;
  for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c) {
    const uint16_t n = g_play_len[c];
    if ((g_hw_active & (1U << c)) == 0U || n == 0U) continue;
    if (!ok) { hw_stop(c); continue; }
    if (lo == g_guard_lo[c] && hi == g_guard_hi[c]) continue;
    g_guard_lo[c] = lo;
    g_guard_hi[c] = hi;
    const uint32_t clamped = daq_dac_guard_codes(g_table[c], n, lo, hi);
    g_daq_dac_guard_clamps += clamped;
    if (clamped != 0U && n == 1U) (void)HAL_DAC_SetValue(&hdac1, k_hal_channel[mcu(c)], DAC_ALIGN_12B_R, g_table[c][0]);
  }
}

/* Any CAN frame within DAQ_DAC_NETWORK_HOLD_MS (or a station DAC command)
 * means the network is up. Builds without the CAN transport never hand the
 * DAC to the bench link. */
static bool network_up(uint32_t now_ms)
{
#ifdef TELEMETRY_CAN_BUS
  extern volatile uint32_t g_fdcan_rx_count;
  static uint32_t last_rx_count;
  static uint8_t primed;
  const uint32_t rx = g_fdcan_rx_count;
  if (!primed || rx != last_rx_count) {
    if (primed) { g_network_seen_ms = now_ms; g_network_seen = 1U; }
    last_rx_count = rx;
    primed = 1U;
  }
  return g_network_seen && (uint32_t)(now_ms - g_network_seen_ms) < DAQ_DAC_NETWORK_HOLD_MS;
#else
  (void)now_ms;
  return true;
#endif
}

/* Steps each running chirp to its frequency now; the ARR/PSC preload lands
 * on the next update event, so the sine stays phase-continuous. */
static void retune_chirps(uint32_t now_ms)
{
  for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c) {
    daq_dac_channel_state_t *ch = &g_ctrl.ch[c];
    if (!ch->active || ch->config.waveform != DAQ_DAC_WAVE_CHIRP || (g_hw_active & (1U << c)) == 0U) continue;
    uint16_t psc, arr;
    float actual;
    if (daq_dac_chirp_retune(&ch->config, ch->samples, timer_clock_hz(mcu(c)),
                             now_ms - g_chirp_start_ms[c], &psc, &arr, &actual) != 0)
      continue;
    k_tim[mcu(c)]->PSC = psc;
    k_tim[mcu(c)]->ARR = arr;
    ch->actual_frequency_hz = actual;
    ch->update_hz = actual * (float)ch->samples;
  }
}

void daq_dac_service(uint32_t now_ms)
{
  static uint32_t last_service_ms, last_status_ms, last_sd_ms;
  static uint8_t started;
  if (started && (uint32_t)(now_ms - last_service_ms) < DAQ_DAC_SERVICE_PERIOD_MS) return;
  started = 1U;
  last_service_ms = now_ms;

  daq_dac_command_t pending[DAQ_DAC_CHANNELS], bench[DAQ_DAC_CHANNELS];
  uint32_t mask = dac_lock();
  const uint8_t bench_mask = g_bench_mask;
  memcpy(bench, g_bench_pending, sizeof(bench));
  g_bench_mask = 0U;
  const uint8_t kill = g_kill_reason;
  const uint8_t pending_mask = g_pending_mask;
  const uint8_t all_off = g_pending_all_off;
  const uint32_t all_sequence = g_pending_all_sequence;
  memcpy(pending, g_pending, sizeof(pending));
  g_kill_reason = 0U; g_pending_mask = 0U; g_pending_all_off = 0U;
  dac_unlock(mask);

  uint8_t actions[DAQ_DAC_CHANNELS];
  if (kill) {
    daq_dac_ctrl_force_off(&g_ctrl, kill, actions);
    for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c) hw_stop(c);
  }
  const bool has_state = flight_state_cache_has_value();
  const uint8_t state = has_state ? flight_state_cache_value() : DAQ_DAC_STATE_UNKNOWN;
  if (pending_mask || all_off) { g_network_seen_ms = now_ms; g_network_seen = 1U; }
  g_ctrl.network_up = network_up(now_ms) ? 1U : 0U;
  g_network_up = g_ctrl.network_up;
  if (all_off) {
    const daq_dac_command_t off = {.channel = DAQ_DAC_CHANNEL_ALL, .sequence = all_sequence};
    (void)daq_dac_ctrl_command(&g_ctrl, &off, &g_tab, has_state, state, now_ms, actions);
    apply_actions(actions, now_ms);
  }
  for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c) {
    if ((pending_mask & (1U << c)) == 0U) continue;
    const daq_dac_result_t result =
        daq_dac_ctrl_command(&g_ctrl, &pending[c], &g_tab, has_state, state, now_ms, actions);
    if (result != DAQ_DAC_RESULT_OK) ++g_daq_dac_refusals;
    apply_actions(actions, now_ms);
  }
  /* Bench requests after the station's: the network has priority. */
  for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c) {
    if ((bench_mask & (1U << c)) == 0U) continue;
    const daq_dac_result_t result = daq_dac_ctrl_bench(&g_ctrl, &bench[c], has_state, state, now_ms, actions);
    apply_actions(actions, now_ms);
    /* A start that failed in hardware reports its own result. */
    const uint8_t final = result == DAQ_DAC_RESULT_OK ? g_ctrl.ch[c].last_result : (uint8_t)result;
    mask = dac_lock();
    g_bench_done_result[c] = final;
    g_bench_done_sequence[c] = bench[c].sequence;
    dac_unlock(mask);
  }
  daq_dac_ctrl_tick(&g_ctrl, has_state, state, now_ms, actions);
  apply_actions(actions, now_ms);
  reguard_outputs();
  const bool table_changed = service_table();
  retune_chirps(now_ms);

  const uint8_t active = daq_dac_ctrl_active_mask(&g_ctrl);
  g_daq_dac_active_mask = active;
  const uint8_t changed = daq_dac_take_changes(&g_ctrl);

#if (DISABLE_SD_CARD == 0U)
  const uint64_t timestamp = daq_log_monotonic_ms();
  for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c)
    if (changed & (1U << c)) log_event(c, timestamp);
  if (active && (uint32_t)(now_ms - last_sd_ms) >= DAQ_DAC_SD_ROW_MS) {
    last_sd_ms = now_ms;
    for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c) {
      if ((active & (1U << c)) == 0U) continue;
      (void)sd_card_enqueue_csv_row(k_sd_names[c][SD_OUTPUT], timestamp, g_output_v[c], NULL);
      (void)sd_card_enqueue_csv_row(k_sd_names[c][SD_READBACK], timestamp, g_readback_v[c], NULL);
    }
  }
#endif

  const uint32_t period = active ? DAQ_DAC_STATUS_ACTIVE_MS : DAQ_DAC_STATUS_IDLE_MS;
  if (!changed && !table_changed && (uint32_t)(now_ms - last_status_ms) < period) return;
  last_status_ms = now_ms;
  float output[DAQ_DAC_CHANNELS], readback[DAQ_DAC_CHANNELS];
  for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c) { output[c] = g_output_v[c]; readback[c] = g_readback_v[c]; }
  const daq_dac_result_t gate = daq_dac_state_gate(has_state, state);
  /* Bit 2: an ST-Link bench output is running. Bit 3: the write-level guard
   * has had to clamp a code since boot (should never happen). */
  uint8_t bench_active = 0U;
  for (unsigned c = 0U; c < DAQ_DAC_CHANNELS; ++c)
    if (g_ctrl.ch[c].active && g_ctrl.ch[c].owner == DAQ_DAC_OWNER_BENCH) bench_active = 1U;
  const uint8_t flags = (g_hw_ready ? 1U : 0U) | (g_readback_ok ? 2U : 0U) | (bench_active ? 4U : 0U) |
                        (g_daq_dac_guard_clamps != 0U ? 8U : 0U);
  uint8_t status[DAQ_DAC_STATUS_BYTES];
  daq_dac_status_encode(&g_ctrl, &g_tab, state,
      gate == DAQ_DAC_RESULT_OK ? 0U : gate == DAQ_DAC_RESULT_REFUSED_STATE ? 1U : 2U,
      flags, now_ms, output, readback, status);
#ifdef TELEMETRY_ENABLED
  if (log_telemetry_asynchronous(SEDS_DT_DAQ_DAC_STATUS, status, sizeof(status), 1U) == SEDS_OK)
    ++g_daq_dac_status_sent;
  else ++g_daq_dac_status_failed;
#endif
}
