#ifndef DAQ_DAC_MAP_H
#define DAQ_DAC_MAP_H

/* The ONE place that ties the board's DAC outputs to the MCU's DAC1 channels.
 *
 * Every external interface numbers the DAC by BOARD output: the SEDSnet
 * DAQ_DAC_COMMAND/STATUS channel index, the SD rows (dac_ch1_* = OUT1), the
 * ST-Link bench protocol (minor 3 and later) and every tool or UI label.
 * Index c (0-based) is board output OUTc+1. Only daq_dac.c translates c into
 * an MCU channel, through daq_dac_mcu_channel().
 *
 * Schematic rev A crosses the P10 nets relative to the MCU (sheets 3 and 6):
 *
 *   board output | P10 pin | P10 net  | buffer | MCU pin | MCU channel
 *   OUT1 (c = 0) | 5       | DAC1_OUT | U19B   | PA5     | DAC1 OUT2
 *   OUT2 (c = 1) | 2       | DAC2_OUT | U19C   | PA4     | DAC1 OUT1
 *
 * Commanding OUT1 therefore moves P10 pin 5. HAL-free: host tests and the
 * bench tool's contract test read this table. */

#include <stdint.h>

#include "daq_dac_control.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  uint8_t mcu_channel; /* 1 = DAC1 OUT1 (PA4), 2 = DAC1 OUT2 (PA5). */
  uint8_t mcu_pin;     /* GPIOA pin number. */
  uint8_t p10_pin;     /* JST-SH P10 pin carrying this output. */
} daq_dac_output_map_t;

static const daq_dac_output_map_t k_daq_dac_output_map[DAQ_DAC_CHANNELS] = {
  {.mcu_channel = 2U, .mcu_pin = 5U, .p10_pin = 5U}, /* OUT1: PA5, P10 pin 5, net DAC1_OUT. */
  {.mcu_channel = 1U, .mcu_pin = 4U, .p10_pin = 2U}, /* OUT2: PA4, P10 pin 2, net DAC2_OUT. */
};

/* DAC1 channel (1 or 2) behind board output index c (0-based). */
static inline uint8_t daq_dac_mcu_channel(unsigned c)
{
  return k_daq_dac_output_map[c < DAQ_DAC_CHANNELS ? c : 0U].mcu_channel;
}

#ifdef __cplusplus
}
#endif

#endif /* DAQ_DAC_MAP_H */
