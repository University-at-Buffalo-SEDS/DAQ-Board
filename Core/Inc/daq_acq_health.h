#ifndef DAQ_ACQ_HEALTH_H
#define DAQ_ACQ_HEALTH_H

/* Acquisition health for diagnostics (bench STATUS, docs/stlink-bench.md):
 * which parts run, why the others do not, and how fresh the data is. */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint8_t ready;               /* DAQ_ACQ_PART_* running */
  uint8_t tried;               /* DAQ_ACQ_PART_* attempted at least once */
  uint8_t mcp_state;           /* MCP3564R frame engine state, 0 = stopped */
  uint8_t mcp_dma_busy;
  uint8_t mcp_recovery_needed;
  uint32_t board_init_status;  /* g_daq_board_init_status */
  uint32_t mcp_init_status;    /* g_mcp3564r_init_status (MCP3564R_INIT_*) */
  uint32_t en12v_readback;     /* g_mcp3564r_12v_enable_readback */
  uint32_t mcp_last_status;    /* g_mcp3564r_last_status */
  uint32_t sample_status;      /* g_daq_board_sample_status */
  uint32_t init_attempts, init_failures;
  uint32_t sample_ok, sample_fail;
  uint32_t retry_in_ms;        /* until the next bring-up retry; 0 none */
  uint32_t mcp_sample_age_ms;  /* UINT32_MAX: never */
  uint32_t analog_sample_age_ms;
  uint32_t mcp_frames, mcp_scans_timed_out, mcp_status_faults, mcp_recoveries;
  uint32_t mcp_recovery_failures, mcp_dma_timeouts;
} daq_acq_health_t;

void daq_acq_health(daq_acq_health_t *out);

#ifdef __cplusplus
}
#endif

#endif /* DAQ_ACQ_HEALTH_H */
