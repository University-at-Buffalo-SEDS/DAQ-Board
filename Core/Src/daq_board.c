#include "daq_board.h"

#include "daq_adc1.h"
#include "daq_adc4.h"
#include "daq_dac.h"
#include "main.h"
#include "mcp3564r.h"
#include "daq_log_time.h"
#include "daq_rates.h"
#include "daq_acq_init.h"
#include <math.h>

#include <string.h>

extern SPI_HandleTypeDef hspi2;

/* Zero means every part is up. Non-zero values identify the stage that
 * failed in the latest attempt (1 ADC1, 2 ADC4, 3 DAC, 4 MCP3564R; an
 * analog-path failure is reported before an MCP3564R one), readable by the
 * firmware simulator, a debugger and the bench STATUS. UINT32_MAX: no
 * attempt yet. */
volatile uint32_t g_daq_board_init_status = UINT32_MAX;
volatile uint32_t g_daq_board_sample_status = UINT32_MAX;

static uint8_t daq_board_init_adc(uint32_t *stage)
{
  if (daq_adc1_init() != TX_SUCCESS) { *stage = 1U; return 0U; }
  if (daq_adc4_init() != TX_SUCCESS) { *stage = 2U; return 0U; }
  /* The DAC never runs before the analog path is up (its readback is
   * ADC4); initialised once, it is not re-initialised by later retries. */
  static uint8_t dac_ready;
  if (!dac_ready)
  {
    if (daq_dac_init() != TX_SUCCESS) { *stage = 3U; return 0U; }
    dac_ready = 1U;
  }
  return DAQ_ACQ_PART_ADC;
}

uint8_t daq_board_init_parts(uint8_t parts)
{
  uint8_t ok = 0U;
  uint32_t adc_stage = 0U;
  uint32_t mcp_stage = 0U;
  if ((parts & DAQ_ACQ_PART_ADC) != 0U) ok |= daq_board_init_adc(&adc_stage);
  if ((parts & DAQ_ACQ_PART_MCP) != 0U)
  {
    if (mcp3564r_init(&hspi2) == TX_SUCCESS) ok |= DAQ_ACQ_PART_MCP;
    else mcp_stage = 4U;
  }
  /* Parts attempted earlier and still up keep their zero. */
  g_daq_board_init_status = adc_stage != 0U ? adc_stage : mcp_stage;
  return ok;
}

UINT daq_board_init(void)
{
  return daq_board_init_parts(DAQ_ACQ_PARTS) == DAQ_ACQ_PARTS ? TX_SUCCESS : TX_NOT_DONE;
}

static daq_adc1_sample_t adc1_sample;
static daq_supply_sample_t g_supply;
static uint8_t g_supply_fresh;

static void daq_board_note_supply(void)
{
  g_supply = (daq_supply_sample_t){
    .monotonic_ms = HAL_GetTick(),
    .input_voltage_v = adc1_sample.input_voltage_v,
    .input_current_a = adc1_sample.input_current_a,
    .pin_v = {adc1_sample.power_monitor_v[0], adc1_sample.power_monitor_v[1]},
    .code = {adc1_sample.power_monitor_code[0], adc1_sample.power_monitor_code[1]},
    .vdda_v = adc1_sample.vdda_v, .vrefint_code = adc1_sample.vrefint_code,
  };
  g_supply_fresh = 1U;
}

UINT daq_board_sample_supply(void)
{
  const UINT status = daq_adc1_sample_supply(&adc1_sample);
  daq_board_note_supply();
  return status;
}

uint8_t daq_board_take_supply(daq_supply_sample_t *supply)
{
  if (!g_supply_fresh || supply == NULL) return 0U;
  *supply = g_supply;
  g_supply_fresh = 0U;
  return 1U;
}

UINT daq_board_sample(daq_snapshot_t *snapshot, uint8_t parts)
{
  static daq_adc4_sample_t adc4_sample;
  static uint32_t last_analog_ms;
  static uint8_t analog_started;
  daq_dac_sample_t dac_sample;
  mcp3564r_sample_t ext_adc_sample;

  if (snapshot == NULL)
  {
    g_daq_board_sample_status = 5U;
    return TX_PTR_ERROR;
  }

  memset(snapshot, 0, sizeof(*snapshot));
  snapshot->monotonic_ms = daq_log_monotonic_ms();

  if ((parts & DAQ_ACQ_PART_ADC) == 0U)
  {
    /* Analog path down (MCP3564R only): no STM32 value is a reading. */
    snapshot->input_voltage_v = snapshot->input_current_a = snapshot->adc1_aux_v = NAN;
    for (unsigned i = 0U; i < 8U; ++i) snapshot->analog_inputs_v[i] = NAN;
    for (unsigned i = 0U; i < 2U; ++i)
    {
      snapshot->current_sense_v[i] = snapshot->current_sense_a[i] = NAN;
      snapshot->power_monitor_v[i] = snapshot->analog_outputs_v[i] = NAN;
    }
    g_daq_board_sample_status = 0U;
  }
  else
  {
    if (!analog_started || (uint32_t)(snapshot->monotonic_ms - last_analog_ms) >= DAQ_ANALOG_REPORT_PERIOD_MS)
    {
      /* Drivers mark individual failed inputs NaN. An unused/faulty input must
       * not stop the external ADC ring from being drained. */
      const UINT adc1_status = daq_adc1_sample(&adc1_sample);
      const UINT adc4_status = daq_adc4_sample(&adc4_sample);
      g_daq_board_sample_status = adc1_status != TX_SUCCESS ? 1U : adc4_status != TX_SUCCESS ? 2U : 0U;
      last_analog_ms = (uint32_t)snapshot->monotonic_ms;
      analog_started = 1U;
      daq_board_note_supply();
      snapshot->analog_sample_fresh = 1U;
    }

    /* DAC readback shares the 100 ms internal-ADC pass and only runs while a
     * channel is active, so the idle acquisition cycle is unchanged. */
    if (daq_dac_sample(&dac_sample, snapshot->analog_sample_fresh) != TX_SUCCESS)
    {
      g_daq_board_sample_status = 3U;
      return TX_NOT_DONE;
    }
    snapshot->input_voltage_v = adc1_sample.input_voltage_v;
    snapshot->input_current_a = adc1_sample.input_current_a;
    snapshot->adc1_aux_v = adc1_sample.aux_voltage_v;
    memcpy(snapshot->analog_inputs_v, adc4_sample.analog_inputs_v, sizeof(adc4_sample.analog_inputs_v));
    memcpy(&snapshot->analog_inputs_v[4], adc1_sample.sar_inputs_v, sizeof(adc1_sample.sar_inputs_v));
    memcpy(snapshot->current_sense_v, adc1_sample.current_sense_v, sizeof(snapshot->current_sense_v));
    memcpy(snapshot->current_sense_a, adc1_sample.current_sense_a, sizeof(snapshot->current_sense_a));
    memcpy(snapshot->power_monitor_v, adc1_sample.power_monitor_v, sizeof(snapshot->power_monitor_v));
    memcpy(snapshot->analog_outputs_v, dac_sample.analog_outputs_v, sizeof(snapshot->analog_outputs_v));
  }

  if ((parts & DAQ_ACQ_PART_MCP) == 0U)
  {
    /* MCP3564R down: no conversion and no die temperature (never a 0). */
    snapshot->ext_adc_voltage_v = snapshot->ext_adc_loadcell_kg1000 = NAN;
    snapshot->ext_adc_temp_c = NAN;
    return TX_SUCCESS;
  }

  if (mcp3564r_get_sample(&ext_adc_sample) != TX_SUCCESS)
  {
    g_daq_board_sample_status = 4U;
    return TX_NOT_DONE;
  }

  snapshot->ext_adc_channel = ext_adc_sample.channel;
  snapshot->ext_adc_sample_valid = ext_adc_sample.sample_valid;
  snapshot->ext_adc_dma_busy = ext_adc_sample.dma_busy;
  snapshot->ext_adc_sample_us = ext_adc_sample.sample_us;
  snapshot->ext_adc_code = ext_adc_sample.code;
  snapshot->ext_adc_voltage_v = ext_adc_sample.voltage_v;
  snapshot->ext_adc_loadcell_kg1000 = ext_adc_sample.raw_value;
  snapshot->ext_adc_temp_c = ext_adc_sample.temperature_c;
  snapshot->ext_adc_temp_code = ext_adc_sample.temperature_code;

  return TX_SUCCESS;
}

HAL_StatusTypeDef daq_board_ext_adc_start_dma(void)
{
  return mcp3564r_start_dma();
}
