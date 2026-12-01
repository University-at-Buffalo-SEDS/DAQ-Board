#ifndef DAQ_ACQ_INIT_H
#define DAQ_ACQ_INIT_H

/* Acquisition bring-up: which parts run, and when to retry the others.
 *
 * Two independent parts: the STM32 analog path (ADC1, ADC4 and the DAC
 * readback) and the MCP3564R frame engine. Acquisition runs as soon as
 * either one is up; a part that failed is retried with exponential backoff
 * (DAQ_ACQ_RETRY_MIN_MS doubling to DAQ_ACQ_RETRY_MAX_MS), so a board whose
 * analog rail comes up late, or an MCP3564R that answers later, joins
 * without a reset. Pure: no HAL or RTOS, so host tests compile it. */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DAQ_ACQ_PART_ADC 0x01U /* ADC1 + ADC4 (+ DAC readback) */
#define DAQ_ACQ_PART_MCP 0x02U /* MCP3564R */
#define DAQ_ACQ_PARTS (DAQ_ACQ_PART_ADC | DAQ_ACQ_PART_MCP)
#define DAQ_ACQ_RETRY_MIN_MS 100U
#define DAQ_ACQ_RETRY_MAX_MS 5000U

typedef struct {
  uint8_t ready;       /* DAQ_ACQ_PART_* bits that run */
  uint8_t tried;       /* parts attempted at least once */
  uint32_t attempts;   /* init attempts (each tries every part not ready) */
  uint32_t failures;   /* attempts that left a part down */
  uint32_t backoff_ms; /* wait after the next failure */
  uint32_t next_ms;    /* due time of the next retry */
} daq_acq_init_t;

static inline void daq_acq_init_reset(daq_acq_init_t *s)
{
  *s = (daq_acq_init_t){0};
  s->backoff_ms = DAQ_ACQ_RETRY_MIN_MS;
}

/* Parts still to bring up (0 when everything runs). */
static inline uint8_t daq_acq_init_missing(const daq_acq_init_t *s)
{
  return (uint8_t)(DAQ_ACQ_PARTS & ~s->ready);
}

/* True when an attempt is due now: something is missing and either nothing
 * was tried yet or the backoff has passed. */
static inline bool daq_acq_init_due(const daq_acq_init_t *s, uint32_t now_ms)
{
  if (daq_acq_init_missing(s) == 0U) return false;
  return s->attempts == 0U || (int32_t)(now_ms - s->next_ms) >= 0;
}

/* Records an attempt at `parts` of which `ok` came up. */
static inline void daq_acq_init_result(daq_acq_init_t *s, uint8_t parts, uint8_t ok, uint32_t now_ms)
{
  ++s->attempts;
  s->tried |= parts;
  s->ready |= (uint8_t)(ok & parts);
  if (daq_acq_init_missing(s) == 0U) {
    s->backoff_ms = DAQ_ACQ_RETRY_MIN_MS;
    return;
  }
  ++s->failures;
  s->next_ms = now_ms + s->backoff_ms;
  s->backoff_ms = s->backoff_ms >= DAQ_ACQ_RETRY_MAX_MS / 2U ? DAQ_ACQ_RETRY_MAX_MS : s->backoff_ms * 2U;
}

/* Milliseconds until the next retry; 0 when none is pending or it is due. */
static inline uint32_t daq_acq_init_retry_in(const daq_acq_init_t *s, uint32_t now_ms)
{
  if (daq_acq_init_missing(s) == 0U || s->attempts == 0U) return 0U;
  const int32_t left = (int32_t)(s->next_ms - now_ms);
  return left > 0 ? (uint32_t)left : 0U;
}

#ifdef __cplusplus
}
#endif

#endif /* DAQ_ACQ_INIT_H */
