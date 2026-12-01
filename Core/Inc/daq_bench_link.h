#ifndef DAQ_BENCH_LINK_H
#define DAQ_BENCH_LINK_H

/* ST-Link bench link: the DAQ's USART1 (PA9/PA10) is wired to the STDC14
 * debug connector J4 pins 13/14, the STLINK-V3 virtual COM port. A host
 * tool (tools/daq_bench) reads every channel and sets the DAC through it
 * when the board is off the network. See docs/stlink-bench.md.
 *
 * Compiled in when DAQ_BENCH_LINK is defined (CMake ENABLE_DAQ_BENCH_LINK,
 * default ON; never with the board-link UART telemetry transport, which
 * owns USART1). The link is silent until a host sends a valid frame. */

#include <stdint.h>

#include "tx_api.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifdef DAQ_BENCH_LINK
UINT daq_bench_link_create(void);

/* Acquisition thread hooks; cheap no-ops unless a host session is open. */
extern volatile uint8_t g_daq_bench_capture;
void daq_bench_note_mcp(uint8_t channel, uint8_t flags, uint8_t unit, int32_t code, float pin_v,
                        float value, float calibrated, float temperature_c, uint32_t monotonic_ms);
void daq_bench_note_analog(const float analog[17]);
#define DAQ_BENCH_CAPTURING() (g_daq_bench_capture != 0U)
#else
#define DAQ_BENCH_CAPTURING() 0
#endif

#ifdef __cplusplus
}
#endif

#endif /* DAQ_BENCH_LINK_H */
