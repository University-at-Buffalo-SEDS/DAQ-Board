#ifndef BOARD_TEMPERATURE_MATH_H
#define BOARD_TEMPERATURE_MATH_H
/* Die temperature conversion and packing. The code is CoreLib HEALTH
 * (seds/core/health.h, docs/corelib.md); these are this board's names.
 * Convert: ratio compensation works at either ADC resolution (the factory
 * VREF code converts the measured temperature code to the factory
 * calibration scale). Pack: bits 0..7 retain existing diagnostics, bit 8
 * means valid, bits 9..15 carry age in 100 ms units, bits 16..31 signed
 * centidegrees C; report size/schema/version are unchanged. */
#include "seds/core/health.h"
#define board_temperature_convert seds_core_temperature_convert
#define board_temperature_pack seds_core_temperature_pack
#endif
