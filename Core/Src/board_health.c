#include "board_health.h"
#include "board_temperature.h"
#include "board_uptime.h"
#include "board_watchdog.h"
#include "daq_calibration.h"
#include "telemetry.h"
#include "main.h"
#include "seds/core/health.h"
#include "sd_card.h"
#include "sd_write_stats.h"
#include "daq_input_faults.h"
#include <stdint.h>
#include <stdbool.h>
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "Board diagnostic words require little-endian encoding"
#endif
#ifdef TELEMETRY_USE_TLSF
extern volatile uint32_t g_telemetry_tlsf_live_bytes, g_telemetry_tlsf_peak_bytes, g_telemetry_tlsf_region_bytes, g_telemetry_tlsf_failures;
#endif
extern uint32_t board_health_can_rx_drops(void);
extern int telemetry_router_enter(void);
extern int telemetry_router_leave(void);
#if !defined(DISABLE_SD_CARD) || DISABLE_SD_CARD == 0
extern volatile uint32_t g_sd_raw_records_enqueued_count, g_sd_raw_records_written_count, g_sd_raw_records_dropped_count, g_sd_raw_records_flushed_count, g_sd_raw_records_io_lost_count, g_sd_write_error_count, g_sd_max_write_ms;
#endif
extern uint32_t board_health_adc_overruns(void);
/* telemetry.c: optional services that failed (0x10 safety types). */
extern volatile uint32_t g_telemetry_service_faults;

void board_health_poll(SedsRouter *router)
{
#ifdef TELEMETRY_ENABLED
  static uint32_t last_report_ms;
  static uint32_t failures;
  if (!router) return;
  const uint64_t uptime = board_uptime_ticks();
  const uint32_t now = (uint32_t)uptime;
  /* Live input faults: 1 Hz, early on a new episode; never retried. */
  uint32_t input_words[DAQ_INPUT_HEALTH_WORDS];
  if (daq_input_health_take(now, input_words)) {
    if (!telemetry_router_enter()) ++failures;
    else {
      (void)seds_router_log_bytes_ex(router, SEDS_DT_DAQ_INPUT_HEALTH,
          (const uint8_t *)input_words, sizeof(input_words), NULL, true);
      if (!telemetry_router_leave()) ++failures;
    }
  }
  if ((uint32_t)(now - last_report_ms) < 5000U) return;
  last_report_ms = now;

  /* Words 0..4 and the TLSF words are the layout every board shares
   * (CoreLib HEALTH); word 6 and words 11..23 are this board's. */
  uint32_t words[SEDS_CORE_HEALTH_WORDS];
  seds_core_health_begin(words, uptime, BOARD_UPTIME_FREQUENCY_HZ);
  const uint32_t saved = __get_PRIMASK(); __disable_irq();
  /* Word 6: watchdog missing mask in bits 0..15, failed optional services in
   * bits 16..23 (0x10 << 16: safety types not declared), as PowerBoard26. */
  words[5] = g_watchdog_reset_flags;
  words[6] = (g_watchdog_missing_mask & 0xFFFFU) | ((g_telemetry_service_faults & 0xFFU) << 16U);
#ifdef TELEMETRY_USE_TLSF
  /* Exact existing occupied-byte counters. Avoid interrupt-disabled heap
   * walks, and do not mislabel occupied headroom as contiguous free space. */
  seds_core_health_put_tlsf(words, g_telemetry_tlsf_live_bytes, g_telemetry_tlsf_peak_bytes,
                            g_telemetry_tlsf_region_bytes, g_telemetry_tlsf_failures);
#endif
  words[12] = board_health_can_rx_drops();
#if !defined(DISABLE_SD_CARD) || DISABLE_SD_CARD == 0
  words[1] |= 16U | 128U;
  words[16] = g_sd_raw_records_enqueued_count; words[17] = g_sd_raw_records_written_count;
  words[18] = g_sd_raw_records_dropped_count + g_sd_raw_records_io_lost_count; words[19] = g_sd_raw_records_flushed_count;
  words[20] = g_sd_write_error_count; words[21] = g_sd_max_write_ms;
#endif
  words[1] |= 32U; words[22] = board_health_adc_overruns();
  __set_PRIMASK(saved);
  words[11] = (uint32_t)seds_memory_admission_rejected();
  /* Config identity (flags 4/8/64 stay clear: these are not the generic
   * CAN TX / UART / queue words). */
  words[13] = DAQ_CONFIG_TAG; words[14] = daq_calibration_identity(&words[15]);
  words[23] = failures;
  words[1] |= board_temperature_health_flags();
  if (!telemetry_router_enter()) { ++failures; return; }
  /* Static UInt32 schema + exact little-endian bytes: use the existing
   * bounded byte path without pulling every generic numeric converter in. */
  const SedsResult result = seds_router_log_bytes_ex(router, SEDS_DT_BOARD_HEALTH,
      (const uint8_t *)words, sizeof(words), NULL, true);
  const int released = telemetry_router_leave();
  if (result != SEDS_OK || !released) ++failures;
#if !defined(DISABLE_SD_CARD) || DISABLE_SD_CARD == 0
  uint32_t sd_words[8]; sd_card_health_snapshot(sd_words);
  if (!telemetry_router_enter()) { ++failures; return; }
  (void)seds_router_log_bytes_ex(router, SEDS_DT_DAQ_SD_HEALTH,
      (const uint8_t *)sd_words, sizeof(sd_words), NULL, true);
  if (!telemetry_router_leave()) ++failures;
  uint32_t stats_words[SD_WRITE_STATS_WORDS]; sd_card_write_stats_snapshot(stats_words);
  if (!telemetry_router_enter()) { ++failures; return; }
  (void)seds_router_log_bytes_ex(router, SEDS_DT_DAQ_SD_WRITE_STATS,
      (const uint8_t *)stats_words, sizeof(stats_words), NULL, true);
  if (!telemetry_router_leave()) ++failures;
  uint32_t launch_words[7]; sd_card_launch_log_snapshot(launch_words);
  if (!telemetry_router_enter()) { ++failures; return; }
  (void)seds_router_log_bytes_ex(router, SEDS_DT_DAQ_LAUNCH_LOG_STATUS,
      (const uint8_t *)launch_words, sizeof(launch_words), NULL, true);
  if (!telemetry_router_leave()) ++failures;
#endif
#else
  (void)router;
#endif
}
