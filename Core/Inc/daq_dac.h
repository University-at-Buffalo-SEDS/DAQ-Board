#ifndef DAQ_DAC_H
#define DAQ_DAC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "tx_api.h"
#include "daq_dac_control.h"
#include <stddef.h>
#include <stdint.h>

/* DAC1 signal generator for ADC loopback validation (see docs/dac-validation.md).
 * Channel c is BOARD output OUTc+1: OUT1 = P10 pin 5 (PA5, DAC1 OUT2, U19B),
 * OUT2 = P10 pin 2 (PA4, DAC1 OUT1, U19C); daq_dac_map.h. Off at boot; only
 * GroundStation commands drive it, only in Startup/Idle, and only while the
 * station keeps its lease alive. */

typedef struct
{
  float analog_outputs_v[2]; /* DAC data output register, pin volts; NaN when off. */
} daq_dac_sample_t;

/* Puts both channels in the safe off state (output disabled, no trigger/DMA). */
UINT daq_dac_init(void);
/* Acquisition thread. With read_back, also converts each active channel on
 * the ADC4 internal DAC channel (at most two conversions, 100 ms cadence). */
UINT daq_dac_sample(daq_dac_sample_t *sample, uint8_t read_back);

/* Router thread: copies one DAQ_DAC_COMMAND payload for the service. */
void daq_dac_submit_command(const uint8_t *payload, size_t len);
/* Router thread: one DAQ_DAC_TABLE chunk-upload payload. */
void daq_dac_submit_table(const uint8_t *payload, size_t len);
/* Any thread: immediately stops both outputs (abort, flight-state change). */
void daq_dac_emergency_off(uint8_t reason);
/* Periodic owner (live network thread): applies commands, enforces the state
 * gate and lease, publishes DAQ_DAC_STATUS and logs SD rows. Rate-limited. */
void daq_dac_service(uint32_t now_ms);

/* ST-Link bench link (any thread): queues a DC level in P10 CONNECTOR volts
 * (converted to pin volts with DAQ_DAC_OUTPUT_GAIN), or off, for the
 * service. The service applies it only while the network is down, after
 * the station's requests; the outcome appears in daq_dac_bench_info(). */
void daq_dac_submit_bench(uint8_t channel, uint8_t enable, float connector_v, uint16_t lease_ms,
                          uint32_t sequence);
/* The same for any built-in waveform: `command` in DAC-pin volts, as the
 * station's, with the bench request id as its sequence. */
void daq_dac_submit_bench_command(const daq_dac_command_t *command);

typedef struct
{
  uint8_t network_up; /* Bench outputs stop and bench requests are refused. */
  uint8_t hw_ready;
  uint32_t guard_clamps;
  struct {
    uint8_t active;
    uint8_t owner;      /* daq_dac_owner_t */
    uint8_t off_reason;
    uint8_t waveform;
    uint8_t bench_result;     /* daq_dac_result_t of the last bench request */
    uint16_t code;            /* DC data register code; 0 when off or periodic */
    uint32_t bench_sequence;  /* its sequence */
    float setpoint_v;         /* applied DC/offset, pin volts; NaN when off */
    float output_v;           /* data register, pin volts (NaN when off) */
    float readback_v;         /* ADC4 conversion of the output (NaN when off) */
    float actual_frequency_hz; /* After timer quantisation (periodic/chirp/noise) */
    daq_dac_config_t config;  /* Applied (clamped) configuration, pin volts */
  } ch[2];
} daq_dac_bench_info_t;
void daq_dac_bench_info(daq_dac_bench_info_t *info);

extern volatile uint32_t g_daq_dac_active_mask;

#ifdef __cplusplus
}
#endif

#endif /* DAQ_DAC_H */
