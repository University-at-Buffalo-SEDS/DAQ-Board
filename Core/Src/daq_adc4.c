#include "daq_adc4.h"

#include "main.h"
#include "daq_adc1.h"
#include <math.h>

extern ADC_HandleTypeDef hadc4;

#define ADC4_FULL_SCALE_COUNTS 4095.0f

static const uint32_t g_adc4_channels[DAQ_ADC4_CHANNEL_COUNT] = {
    ADC_CHANNEL_1,
    ADC_CHANNEL_2,
    ADC_CHANNEL_3,
    ADC_CHANNEL_4,
};

static uint8_t g_adc4_calibrated = 0U;

/* Both DAC1 outputs share ADC4 channel 21 on STM32U575/585 silicon after
 * rev A; ADC4_OR bit 0 (ADC_OR_CHN0SEL, RM0456 ADC4_OR) selects DAC1 OUT2
 * when set and DAC1 OUT1 when clear. The vendored HAL_ADC_ConfigChannel only
 * ever SETS it (for DAC1CH2, only when HAL_GetREVID() == REV_ID_B and only
 * while the ADC4 VREFINT path is off) and never clears it, so after the first
 * OUT2 conversion every OUT1 readback converted OUT2 (or, on a revision the
 * HAL skips, both read OUT1). Select it explicitly before every conversion.
 * Rev A (REV_ID_A) is left alone, as in the HAL: there the outputs are on
 * separate channels 20/21 (HAL_ADC_ConfigChannel remaps them) and the same
 * bit selects VCORE instead. Writable with ADSTART = 0, as here: every
 * conversion is stopped before the next is configured. */
static void daq_adc4_select_dac_output(uint32_t channel)
{
  if (HAL_GetREVID() == REV_ID_A)
  {
    return;
  }
  if (channel == ADC_CHANNEL_DAC1CH2_ADC4)
  {
    SET_BIT(hadc4.Instance->OR, ADC_OR_CHN0SEL);
  }
  else if (channel == ADC_CHANNEL_DAC1CH1_ADC4)
  {
    CLEAR_BIT(hadc4.Instance->OR, ADC_OR_CHN0SEL);
  }
}

static HAL_StatusTypeDef daq_adc4_read_raw(uint32_t channel, uint32_t *raw)
{
  ADC_ChannelConfTypeDef cfg = {0};

  /* CubeMX selects four bits; selecting another channel does not remove them.
   * With single-conversion polling, explicitly select exactly one each time. */
  WRITE_REG(hadc4.Instance->CHSELR, 0U);
  cfg.Channel = channel;
  cfg.Rank = ADC4_RANK_CHANNEL_NUMBER;
  cfg.SamplingTime = ADC4_SAMPLINGTIME_COMMON_1;
  cfg.SingleDiff = ADC_SINGLE_ENDED;
  cfg.OffsetNumber = ADC_OFFSET_NONE;
  cfg.Offset = 0U;

  if (HAL_ADC_ConfigChannel(&hadc4, &cfg) != HAL_OK)
  {
    return HAL_ERROR;
  }
  daq_adc4_select_dac_output(channel);

  if (HAL_ADC_Start(&hadc4) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_ADC_PollForConversion(&hadc4, 10U) != HAL_OK)
  {
    (void)HAL_ADC_Stop(&hadc4);
    return HAL_TIMEOUT;
  }

  *raw = HAL_ADC_GetValue(&hadc4);
  (void)HAL_ADC_Stop(&hadc4);
  return HAL_OK;
}

static float daq_adc4_counts_to_voltage(uint32_t raw)
{
  /* ADC4 shares VREF+ (= VDDA, +3V3A) with ADC1, which measures it. */
  return ((float)raw / ADC4_FULL_SCALE_COUNTS) * daq_adc1_vref_v();
}

UINT daq_adc4_init(void)
{
  if (g_adc4_calibrated == 0U)
  {
    if (HAL_ADCEx_Calibration_Start(&hadc4, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK)
    {
      return TX_NOT_DONE;
    }
    g_adc4_calibrated = 1U;
  }

  return TX_SUCCESS;
}

UINT daq_adc4_read_internal(uint32_t channel, float *volts)
{
  uint32_t raw = 0U;
  if (volts == NULL) return TX_PTR_ERROR;
  if (daq_adc4_read_raw(channel, &raw) != HAL_OK) { *volts = NAN; return TX_NOT_DONE; }
  *volts = daq_adc4_counts_to_voltage(raw);
  return TX_SUCCESS;
}

UINT daq_adc4_sample(daq_adc4_sample_t *sample)
{
  uint32_t raw = 0U;

  if (sample == NULL)
  {
    return TX_PTR_ERROR;
  }

  UINT result = TX_SUCCESS;
  for (uint32_t i = 0; i < DAQ_ADC4_CHANNEL_COUNT; ++i)
  {
    if (daq_adc4_read_raw(g_adc4_channels[i], &raw) != HAL_OK)
    {
      sample->analog_inputs_v[i] = NAN;
      result = TX_NOT_DONE;
    }
    else sample->analog_inputs_v[i] = daq_adc4_counts_to_voltage(raw);
  }

  return result;
}
