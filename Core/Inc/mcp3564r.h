#ifndef MCP3564R_H
#define MCP3564R_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32u5xx_hal.h"
#include "tx_api.h"
#include "mcp3564r_board_config.h"
#include "daq_acq_schedule.h"

typedef struct
{
  uint8_t channel; /* 0: KG1000 AMP1, 1: KG50 AMP2, 2..7: auxiliary; 9: P6 differential at x16;
                    * 10: KG1000 P5 differential CH4-CH5 at x4. */
  uint8_t sample_valid;
  uint8_t dma_busy;
  uint8_t queued_samples;
  uint8_t profile;  /* DAQ_ACQ_PROFILE_* of the frame that took it */
  uint8_t slot;     /* 0: fast scan A, 1: slot scan B */
  uint64_t monotonic_ms;  /* HAL millisecond base: sample_us / 1000 */
  uint64_t sample_us;     /* conversion midpoint, HAL microsecond base */
  uint32_t frame;         /* frame counter: gaps show skipped frames */
  int32_t code;
  float voltage_v; /* ADC-pin voltage, using the nominal internal reference. */
  float raw_value; /* Calibration input: ADC-pin volts on every channel (CH9 divided by PGA gain). */
  float temperature_c;
  int32_t temperature_code; /* Uncorrected TEMP conversion, valid when temperature_c is finite. */
  uint32_t overrun_count;
} mcp3564r_sample_t;

/* Frame engine diagnostics (published in DAQ_INPUT_HEALTH v2 and readable by
 * a debugger). Counters only ever increase. */
typedef struct
{
  volatile uint32_t frames;          /* frame ticks */
  volatile uint32_t frames_skipped;  /* tick found the previous frame still busy */
  volatile uint32_t slots_skipped;   /* slot item would not have ended in time */
  volatile uint32_t scans_timed_out; /* a scan's DRDY never arrived; restarted */
  volatile uint32_t status_faults;   /* invalid STATUS byte: device recovery */
  volatile uint32_t unexpected;      /* result for a channel not in the scan */
  volatile uint32_t recoveries;      /* thread-level device re-initialisations */
  volatile uint32_t fast_done_max_us; /* latest scan A end seen, from the frame start */
  volatile uint32_t slot_done_max_us; /* latest slot end seen, from the frame start */
  volatile uint32_t start_late_max_us; /* worst START latency after its compare */
  volatile uint32_t temperature_over_range; /* TEMP conversions over range (daq_over_range.h) */
  volatile int8_t temperature_over_range_last; /* latest TEMP conversion: -1/0/+1 */
} mcp3564r_diag_t;

extern mcp3564r_diag_t g_mcp3564r_diag;
/* g_mcp3564r_init_status: UINT32_MAX before the first attempt, then the
 * latest attempt's outcome (docs/stlink-bench.md, troubleshooting). */
#define MCP3564R_INIT_OK 0U
#define MCP3564R_INIT_SPI 2U        /* a setup SPI transfer failed in HAL (error/timeout) */
#define MCP3564R_INIT_NO_DEVICE 3U  /* transfers done, but no valid STATUS byte: device absent/unpowered */
#define MCP3564R_INIT_ENABLE_LOW 4U /* +12VA_EN (PC4) read back low after driving it high */
extern volatile uint32_t g_mcp3564r_init_status;
/* GPIO enable-level readback only, NOT a measurement of the +12VA rail.
 * UINT32_MAX before initialization, then0/1. Init status4 means stuck low. */
extern volatile uint32_t g_mcp3564r_12v_enable_readback;
/* STATUS byte of the latest device setup's ADCDATA read (UINT32_MAX: none
 * yet). 0x13/0x17 healthy (0x12/0x16 just after RESET); 0x00/0xFF is a
 * floating or stuck MISO: no device answering. */
extern volatile uint32_t g_mcp3564r_last_status;
/* Device re-initialisations (after a STATUS/DMA fault) that failed. */
extern volatile uint32_t g_mcp3564r_recovery_failures;

#define MCP3564R_SETUP_OK 0
#define MCP3564R_SETUP_SPI 1
#define MCP3564R_SETUP_NO_DEVICE 2
/* The STATUS byte carries the device address (01): bits 7:6 clear and
 * STAT[5:3] = 010. Pure, for host tests. */
static inline int mcp3564r_status_answers(uint8_t status) { return (status & 0xF8U) == 0x10U; }

/* Frame engine state for diagnostics (thread context). */
typedef struct
{
  uint8_t state;           /* engine state; 0 = stopped */
  uint8_t dma_busy;
  uint8_t recovery_needed; /* a fault is waiting for device re-initialisation */
  uint8_t sample_seen;     /* any conversion drained since init */
  uint32_t last_sample_ms; /* HAL tick of the latest drained conversion */
} mcp3564r_health_t;
void mcp3564r_health(mcp3564r_health_t *health);
/* Explicit stalled-DMA recoveries; never a synthetic conversion/sample. */
extern volatile uint32_t g_mcp3564r_dma_timeout_count;

/* 0: AMP2/CH1; 1: P6 differential CH2-CH3 (scan channel 9). Applied at the
 * next frame. */
void mcp3564r_request_kg50_input(uint8_t input);
uint8_t mcp3564r_kg50_input(void);
/* KG1000 input, DAQ_ACQ_KG1000_AMP1 (CH0) or DAQ_ACQ_KG1000_P5 (P5 pins 3/4,
 * differential channel CH4-CH5, x4). Loaded with the next scan A
 * configuration, so it applies from a frame boundary. */
void mcp3564r_request_kg1000_input(uint8_t input);
uint8_t mcp3564r_kg1000_input(void);
/* DAQ_ACQ_PROFILE_FILL or DAQ_ACQ_PROFILE_LAUNCH, applied at the next frame. */
void mcp3564r_request_profile(uint8_t profile);
uint8_t mcp3564r_profile(void);

UINT mcp3564r_init(SPI_HandleTypeDef *spi);
/* Acquisition-thread service, once per cycle: DMA-stall detection, device
 * recovery and a missed-DRDY read. Never blocks on a running frame. */
HAL_StatusTypeDef mcp3564r_start_dma(void);
void mcp3564r_dma_complete(void);
void mcp3564r_dma_error(void);
void mcp3564r_data_ready_callback(uint16_t pin);
/* TIM2 interrupt: frame tick (CC1) and slot start (CC2). */
void mcp3564r_timer_irq(void);
UINT mcp3564r_get_sample(mcp3564r_sample_t *sample);
uint8_t mcp3564r_pending_samples(void);
/* HAL-base microseconds now (thread context). */
uint64_t mcp3564r_now_us(void);

#ifdef __cplusplus
}
#endif

#endif /* MCP3564R_H */
