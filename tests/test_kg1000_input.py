"""Selectable 1000 kg input: AMP1 (CH0) or P5 pins 3/4 (CH4-CH5) read as the
MCP3564R's own differential scan channel (SCAN bit 10, DIFF C) at PGA x4.

Covers the pure schedule tables, the production frame engine on the modelled
ADC, the production channel drain, calibration/persistence, SD metadata, the
live report and the SEDSnet schema."""
import collections
import json
import pathlib
import re
import subprocess
import tempfile
import unittest

import acq_sim_support as sim

ROOT = pathlib.Path(__file__).resolve().parents[1]


def compile_and_run(test, source, extra=()):
    with tempfile.TemporaryDirectory() as tmp:
        binary = pathlib.Path(tmp) / 't'
        result = subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', *extra, '-I', str(ROOT / 'Core/Inc'),
                                 '-x', 'c', '-', '-o', str(binary), '-lm'], input=source, text=True, capture_output=True)
        test.assertEqual(result.returncode, 0, result.stderr)
        return subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout


SCHEDULE = r'''
#include <assert.h>
#include <stdio.h>
#include "daq_acq_schedule.h"
int main(void) {
  /* The P5 pair is one table entry: MCP3564R DIFF C = CH4-CH5 = SCAN bit 10. */
  assert(DAQ_ACQ_ITEM_P5 == 10U && DAQ_ACQ_P5_SCAN == (1UL << 10));
  assert(((DAQ_ACQ_CONFIG2_GAIN4 >> 3) & 7) == 3 && (DAQ_ACQ_CONFIG2_GAIN4 & 4U) && DAQ_ACQ_P5_GAIN == 4.0f);
  for (unsigned profile = 0; profile < 2; ++profile) {
    const daq_acq_scan_t amp1 = daq_acq_fast_scan(profile, DAQ_ACQ_KG1000_AMP1);
    const daq_acq_scan_t p5 = daq_acq_fast_scan(profile, DAQ_ACQ_KG1000_P5);
    assert(amp1.scan == (1U | DAQ_CHAMBER_SCAN_MASK) && amp1.config2 == DAQ_ACQ_CONFIG2_GAIN1);
    /* P5 replaces CH0 in scan A: AMP1 is not converted; the chamber stays. */
    assert(p5.scan == (DAQ_ACQ_P5_SCAN | DAQ_CHAMBER_SCAN_MASK) && p5.config2 == DAQ_ACQ_CONFIG2_GAIN4);
    /* Same OSR, channel count and duration: KG1000 timing is unchanged. */
    assert(p5.config1 == amp1.config1 && p5.channels == amp1.channels && p5.conv_us == amp1.conv_us);
    assert(p5.offset_us == 0 && p5.item == DAQ_ACQ_ITEM_NONE);
    for (unsigned kg50 = 0; kg50 < 2; ++kg50) {
      unsigned counts[16] = {0};
      for (uint32_t frame = 0; frame < 100000; ++frame) {
        const uint8_t item = daq_acq_slot_item(profile, kg50, frame);
        const daq_acq_scan_t b = daq_acq_slot_scan(profile, item);
        assert(daq_acq_slot_fits(&b, b.offset_us));
        ++counts[item];
      }
      /* Only the used channels: no spare CH4/CH5/CH7, no unselected KG50. */
      assert(counts[4] == 0 && counts[5] == 0 && counts[7] == 0 && counts[0] == 0 && counts[6] == 0);
      assert(counts[kg50 ? 1 : DAQ_ACQ_ITEM_P6] == 0);
      /* P6's own legs (its leg-balance check) only while P6 is the input. */
      assert(counts[2] == (kg50 ? 2000U : 0U) && counts[3] == (kg50 ? 2000U : 0U));
      const unsigned kg50_count = counts[kg50 ? DAQ_ACQ_ITEM_P6 : 1];
      printf("kg50 %u %u %u\n", profile, kg50, kg50_count);
      assert(kg50_count == (profile ? (kg50 ? 96000U : 100000U) : (kg50 ? 86000U : 90000U)));
      assert(counts[DAQ_ACQ_ITEM_TEMPERATURE] == (profile ? 0 : 10000));
    }
  }
  uint8_t burst[DAQ_ACQ_CONFIG_BURST_BYTES];
  const daq_acq_scan_t p5 = daq_acq_fast_scan(DAQ_ACQ_PROFILE_LAUNCH, DAQ_ACQ_KG1000_P5);
  daq_acq_config_burst(&p5, burst);
  const uint8_t expected[] = {0x46, 0x82, 0x0c, 0xdf, 0xb0, 0x06, 0x08, 0x00, 0x04, 0x40};
  for (unsigned i = 0; i < sizeof expected; ++i) assert(burst[i] == expected[i]);
  return 0;
}
'''


class Kg1000ScheduleTests(unittest.TestCase):
    def test_p5_takes_kg1000_place_in_scan_a_and_only_used_channels_are_scanned(self):
        compile_and_run(self, SCHEDULE)


class Kg1000FrameEngineTests(unittest.TestCase):
    def test_a_blank_board_reads_p5_until_told_otherwise(self):
        # AMP1 is defective on this board: with nothing stored and nothing
        # from the station, the 1000 kg cell is read on P5.
        compile_and_run(self, '#include <assert.h>\n#include "daq_acq_schedule.h"\n'
                        'int main(void) { assert(DAQ_KG1000_INPUT_DEFAULT == DAQ_ACQ_KG1000_P5); return 0; }\n')
        samples, diag = sim.run(seconds=0.5, kg50=1, waveform='kg1000=default')
        channels = collections.Counter(s[0] for s in samples)
        self.assertEqual(channels[0], 0)
        self.assertGreaterEqual(channels[10], 495)
        self.assertGreaterEqual(channels[6], 495)
        calibration = (ROOT / 'Core/Src/daq_calibration.c').read_text()
        self.assertIn('static uint8_t g_kg1000_input_stored = DAQ_KG1000_INPUT_DEFAULT;', calibration)
        self.assertIn('#define DAQ_KG1000_INPUT_DEFAULT 1U', calibration)

    def test_p5_is_converted_every_frame_at_gain_4_with_the_chamber(self):
        samples, diag = sim.run(seconds=2.0, launch=(1005, 1605), kg50=1, waveform='kg1000=1,trace')
        channels = collections.Counter(s[0] for s in samples)
        self.assertEqual(channels[0], 0)        # AMP1 never converted
        self.assertGreaterEqual(channels[10], 1995)
        self.assertGreaterEqual(channels[6], 1995)
        for key in ('frames_skipped', 'slots_skipped', 'scans_timed_out', 'unexpected', 'overruns'):
            self.assertEqual(diag[key], 0, key)
        fast = [c for c in diag['configs'] if c[0] & (1 << 6)]
        self.assertTrue(fast and all(c[0] == (1 << 10) | (1 << 6) and c[2] == 0xDF for c in fast), fast[:3])
        # Strict 1 kHz frame spacing per profile, as CH0 has today.
        times = [(s[1], s[3]) for s in samples if s[0] == 10]
        for (a, pa), (b, pb) in zip(times, times[1:]):
            if pa == pb:
                self.assertEqual(b - a, 1000)
        no_spares = {c for c in channels if c in (1, 4, 5, 7)}
        self.assertEqual(no_spares, set())

    def test_driver_divides_p5_and_its_scan_partner_by_the_pga_gain(self):
        samples, diag = sim.run(seconds=0.05, kg50=0, waveform='kg1000=1,volts')
        volts = {}
        for channel, code, nanovolts in diag['volts']:
            volts.setdefault(channel, (code, nanovolts))
        for channel in (10, 6):
            code, nanovolts = volts[channel]
            self.assertAlmostEqual(nanovolts / (code * 2.4e9 / 8388608 / 4), 1.0, places=6)
        code, nanovolts = volts[1]  # the slot scan stays at unity gain
        self.assertAlmostEqual(nanovolts / (code * 2.4e9 / 8388608), 1.0, places=6)

    def test_switching_inputs_applies_at_a_frame_and_never_skips_one(self):
        samples, diag = sim.run(seconds=1.0, kg50=1, waveform='kg1000_at=500')
        fast_samples = sorted((s[1], s[0]) for s in samples if s[0] in (0, 10))
        labels = [c for _, c in fast_samples]
        switch = labels.index(10)
        # One clean change: AMP1 frames, then P5 frames, never mixed.
        self.assertEqual(set(labels[:switch]), {0})
        self.assertEqual(set(labels[switch:]), {10})
        self.assertAlmostEqual(fast_samples[switch][0] - fast_samples[0][0], 500_000, delta=15_000)
        fast = [t for t, _ in fast_samples]
        steps = collections.Counter(b - a for a, b in zip(fast, fast[1:]))
        # Every frame keeps its KG1000 conversion. P5 (scan ID 10) converts
        # before the chamber, AMP1 (CH0) after it: the midpoint moves once,
        # from 288 to 96 us after the frame tick (FILL), like a profile switch.
        self.assertEqual(steps[1000 - (288 - 96)], 1)
        self.assertEqual(set(steps) - {1000, 1000 - (288 - 96)}, set())
        self.assertEqual(diag['frames_skipped'], 0)


DRAIN_HEADER = r'''
#include <assert.h>
#include <math.h>
#include <string.h>
#include <stdint.h>
#include <stddef.h>
#include "daq_timestamp.h"
#include "board_uptime.h"
#include "daq_filter.h"
#include "mcp3564r_board_config.h"
#include "daq_rates.h"
#include "daq_median.h"
#include "daq_channel_stats.h"
#include "daq_over_range.h"
static uint32_t primask;
static uint32_t __get_PRIMASK(void) { return primask; }
static void __disable_irq(void) { primask = 1U; }
static void __set_PRIMASK(uint32_t v) { primask = v; }
#define TX_SUCCESS 0
#define SD_RAW_CHANNEL_INPUT_VOLTAGE 10U
#define SD_RAW_CHANNEL_INPUT_CURRENT 11U
#define SD_RAW_CHANNEL_VDDA 12U
#define SD_RAW_CHANNEL_KG1000_P5 13U
typedef struct { uint32_t monotonic_ms; float input_voltage_v, input_current_a, pin_v[2]; int32_t code[2];
                 float vdda_v; int32_t vrefint_code; } daq_supply_sample_t;
static unsigned g_daq_nonzero_raw_sample_count, g_daq_raw_samples_drained_count;
typedef struct { float kg1000_slope, kg1000_intercept, iadc_slope, iadc_intercept, kg50[7], thermal[4], filter_tau_ms[2]; } daq_calibration_t;
typedef struct {
  uint8_t ext_adc_sample_valid, ext_adc_channel;
  uint64_t ext_adc_sample_us;
  int32_t ext_adc_code;
  float ext_adc_voltage_v, ext_adc_loadcell_kg1000, ext_adc_temp_c;
  int32_t ext_adc_temp_code;
} daq_snapshot_t;
typedef struct {
  uint8_t sample_valid, channel;
  uint64_t monotonic_ms;
  int32_t code;
  float voltage_v, raw_value, temperature_c;
  int32_t temperature_code;
  uint64_t sample_us;
} mcp3564r_sample_t;
typedef struct {
  uint8_t channel;
  uint32_t monotonic_ms, record_sequence;
  uint64_t network_unix_ms;
  int32_t raw_adc_code;
  float raw_value, calibrated_value, adc_temperature_c;
  int32_t adc_temperature_code;
  int8_t over_range;
  uint16_t sample_us;
} sd_raw_adc_record_t;
static mcp3564r_sample_t queued[64];
static unsigned next, queued_count;
static unsigned mcp3564r_pending_samples(void) { return queued_count - next; }
static unsigned mcp3564r_get_sample(mcp3564r_sample_t *out) { *out = queued[next++]; return 0; }
static uint64_t daq_log_unix_ms_cached(void) { return 10000; }
uint64_t board_uptime_ticks(void) { return 100; }
'''


class Kg1000DrainTests(unittest.TestCase):
    def test_p5_samples_feed_kg1000_and_never_take_the_amp1_calibration(self):
        source = (ROOT / 'Core/Src/daq_thread.c').read_text()
        drain = source[source.index('typedef struct\n'):source.index('static void daq_store_snapshot_csv')]
        calibration = (ROOT / 'Core/Src/daq_calibration.c').read_text().split('float daq_calibration_apply_kg50', 1)[1]
        harness = DRAIN_HEADER + 'float daq_calibration_apply_kg50' + calibration + drain + r'''
int main(void) {
  daq_calibration_t cal = { .kg1000_slope=2, .kg1000_intercept=1, .kg50={0,1} };
  daq_snapshot_t snapshot = {0};
  /* 25 P5 conversions, 1 ms apart: input volts (already divided by x4). */
  for (unsigned i = 0; i < 25; ++i)
    queued[i] = (mcp3564r_sample_t){1, 10, 90 + i, 1000, 0.001f, 0.001f, 25, 305656, 90000 + i * 1000ULL};
  queued_count = 25;
  snapshot = (daq_snapshot_t){ .ext_adc_sample_valid=1, .ext_adc_channel=10, .ext_adc_sample_us=89000,
      .ext_adc_code=1000, .ext_adc_voltage_v=0.001f, .ext_adc_loadcell_kg1000=0.001f };
  sd_raw_adc_record_t records[32];
  daq_loadcell_window_t window;
  daq_ovr_window_t ovr;
  daq_loadcell_bins_t bins;
  const uint16_t n = daq_drain_ext_adc(&snapshot, records, 32, &cal, &window, 1, &bins, NULL, &ovr);
  assert(n == 26);
  /* SD: their own channel, signed code, input volts; calibrated = volts. */
  assert(records[0].channel == SD_RAW_CHANNEL_KG1000_P5 && records[0].raw_adc_code == 1000);
  assert(records[0].raw_value == 0.001f && records[0].calibrated_value == 0.001f);
  /* Window index 0 is the KG1000 input, whichever it is. */
  assert(window.count[0] == 26 && window.sum[0] > 0.0259f && window.sum[0] < 0.0261f);
  /* The P5 conversions make the KG1000 report bins (20 ms). */
  assert(bins.kg1000.ready && fabsf(bins.kg1000.value - 0.001f) < 1e-9f);
  /* Over range on P5 lands on the KG1000 over-range bit. */
  assert(daq_ovr_bit(10) == 0);
  next = queued_count = 0;
  snapshot = (daq_snapshot_t){ .ext_adc_sample_valid=1, .ext_adc_channel=10, .ext_adc_code=8388609,
      .ext_adc_voltage_v=0.6f, .ext_adc_loadcell_kg1000=0.6f };
  assert(daq_drain_ext_adc(&snapshot, records, 32, &cal, &window, 1, NULL, NULL, &ovr) == 1);
  assert(records[0].over_range == 1 && isinf(records[0].calibrated_value) && ovr.count[0] == 1);
  assert(isinf(daq_window_value(&window, &ovr, 0, 0)));
  /* AMP1 keeps its calibration exactly as before. */
  snapshot = (daq_snapshot_t){ .ext_adc_sample_valid=1, .ext_adc_channel=0, .ext_adc_code=10,
      .ext_adc_voltage_v=1, .ext_adc_loadcell_kg1000=1 };
  next = queued_count = 0;
  assert(daq_drain_ext_adc(&snapshot, records, 32, &cal, &window, 1, NULL, NULL, &ovr) == 1);
  assert(records[0].channel == 0 && records[0].calibrated_value == 3);
  return 0;
}
'''
        compile_and_run(self, harness)


CALIBRATION_STUBS = r'''
#include <assert.h>
#include <math.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
typedef unsigned SedsResult;
typedef unsigned SedsRouter;
typedef unsigned launchcore_persist_status_t;
typedef struct { unsigned ty; const void *payload; size_t payload_len; } SedsPacketView;
typedef struct { float kg1000_slope, kg1000_intercept, iadc_slope, iadc_intercept, kg50[7], thermal[4], filter_tau_ms[2]; } daq_calibration_t;
#define MCP3564R_LEGACY_RAW_TO_VOLTS (16000.0 / 921.0)
#define SEDS_DT_DAQ_LOADCELL_CALIBRATION 137
#define SEDS_DT_DAQ_KG50_CALIBRATION 138
#define SEDS_DT_DAQ_THERMAL_CALIBRATION 141
#define SEDS_DT_DAQ_FILTER_CALIBRATION 142
#define SEDS_DT_DAQ_KG50_INPUT 147
#define SEDS_DT_DAQ_MCP_REFERENCE 148
#define SEDS_DT_DAQ_KG1000_INPUT 149
#define MCP3564R_NOMINAL_VREF_V 2.4f
#define MCP3564R_VREF_MIN_V 1.9f
#define MCP3564R_VREF_MAX_V 2.6f
#define DAQ_MCP_VREF_FROM_STATION 0x1U
#define DAQ_MCP_VREF_RESTORED 0x2U
static volatile float g_mcp3564r_vref_v = 2.4f;
static float mcp3564r_vref_v(void) { return g_mcp3564r_vref_v; }
static unsigned requested_kg50 = 99, requested_kg1000 = 99;
static void mcp3564r_request_kg50_input(uint8_t input) { requested_kg50 = input; }
static void mcp3564r_request_kg1000_input(uint8_t input) { requested_kg1000 = input; }
#define SEDS_OK 0
#define SEDS_BAD_ARG 1
#define LAUNCHCORE_PERSIST_OK 0
#define LAUNCHCORE_PERSIST_NOT_FOUND 1
volatile uint32_t g_telemetry_discovery_seen = 1, g_reliable_refusal_count;
static unsigned ticks, fail_persist, requests[16], invalidations, sd_updates;
static int seds_router_invalidate_network_variable_cache(SedsRouter *r, unsigned ty, bool *out) { (void)r; (void)ty; (void)out; ++invalidations; return 0; }
static unsigned char stored_kg1000; static size_t stored_kg1000_len; static unsigned kg1000_writes;
static uint32_t __get_PRIMASK(void) { return 0; }
static void __disable_irq(void) {}
static void __enable_irq(void) {}
static uint32_t HAL_GetTick(void) { return ticks; }
static unsigned persistent_store_init(void) { return 0; }
static unsigned persistent_store_get(unsigned key, void *value, size_t *size) {
  if (key == 0x4441494Bu && stored_kg1000_len) { memcpy(value, &stored_kg1000, 1); *size = stored_kg1000_len; return 0; }
  return LAUNCHCORE_PERSIST_NOT_FOUND;
}
static unsigned persistent_store_set(unsigned key, const void *value, size_t size) {
  if (fail_persist) return 2;
  if (key == 0x4441494Bu) { assert(size == 1); memcpy(&stored_kg1000, value, 1); stored_kg1000_len = 1; ++kg1000_writes; }
  return 0;
}
static void sd_card_set_calibration(const daq_calibration_t *c) { (void)c; ++sd_updates; }
static unsigned seds_router_enable_network_variable(SedsRouter *r, unsigned ty, bool read, bool write) {
  assert(r && ty >= 137 && ty <= 149 && read && !write); return 0;
}
static unsigned seds_router_on_network_variable_update(SedsRouter *r, unsigned ty,
    SedsResult (*cb)(const SedsPacketView *, void *), void *user) {
  assert(r && user == r && ty >= 137 && ty <= 149 && cb); return 0;
}
static unsigned seds_router_request_managed_variable(SedsRouter *r, unsigned ty) {
  assert(r && ty >= 137 && ty <= 149); requests[ty - 137]++; return 0;
}
static daq_calibration_t daq_calibration_current(void);
void daq_calibration_scale_input(daq_calibration_t *calibration, double k);
float daq_calibration_mcp_vref(uint32_t *source);
'''


class Kg1000CalibrationTests(unittest.TestCase):
    def test_selection_is_managed_persisted_restored_and_stamped(self):
        source = (ROOT / 'Core/Src/daq_calibration.c').read_text()
        source = '\n'.join(line for line in source.splitlines() if not line.startswith('#include "'))
        source = source.replace('__attribute__((used, externally_visible))', '')
        harness = CALIBRATION_STUBS + source + r'''
int main(void) {
  SedsRouter router = 0;
  assert(daq_calibration_init(&router) == SEDS_OK);
  assert(requested_kg1000 == 99); /* blank board: nothing requested, the built-in P5 default stays */
  uint32_t flags = 0; (void)daq_calibration_identity(&flags);
  assert(((flags >> 11) & 1U) == 1 && !(flags & 0x1000U) && !(flags & 0x2000U));
  ticks = 500; assert(daq_calibration_poll(&router) == SEDS_OK);
  assert(requests[149 - 137] == 1); /* asked of the station like the KG50 input */
  /* The station selects AMP1: applied, persisted, flagged. */
  uint8_t input = 0;
  SedsPacketView packet = {149, &input, 1};
  assert(apply_kg1000_input(&packet, &router) == SEDS_OK && requested_kg1000 == 0);
  assert(stored_kg1000 == 0 && kg1000_writes == 1 && invalidations == 1);
  (void)daq_calibration_identity(&flags);
  assert(((flags >> 11) & 1U) == 0 && (flags & 0x1000U));
  assert(apply_kg1000_input(&packet, &router) == SEDS_OK && kg1000_writes == 1);
  /* Then P5. */
  input = 1;
  assert(apply_kg1000_input(&packet, &router) == SEDS_OK && requested_kg1000 == 1);
  assert(stored_kg1000 == 1 && kg1000_writes == 2);
  (void)daq_calibration_identity(&flags);
  assert(((flags >> 11) & 1U) == 1);
  /* Reboot without the station: P5 comes back from flash. */
  requested_kg1000 = 99; g_kg1000_input_stored = 0; g_kg1000_input_applied = 0; g_restore_attempted = false;
  daq_calibration_restore();
  assert(requested_kg1000 == 1 && g_kg1000_input_restored);
  (void)daq_calibration_identity(&flags);
  assert(flags & 0x2000U);
  /* Refused: out of range or wrong length; never applied. */
  const unsigned refused = g_reliable_refusal_count;
  input = 2; assert(apply_kg1000_input(&packet, &router) == SEDS_OK && requested_kg1000 == 1);
  packet.payload_len = 2; input = 0; assert(apply_kg1000_input(&packet, &router) == SEDS_OK && requested_kg1000 == 1);
  assert(g_reliable_refusal_count == refused + 2);
  /* A corrupt flash value is ignored, not guessed. */
  stored_kg1000 = 7; requested_kg1000 = 99; g_restore_attempted = false;
  daq_calibration_restore();
  assert(requested_kg1000 == 99);
  /* The KG50 input is independent. */
  assert(requested_kg50 == 99);
  return 0;
}
'''
        compile_and_run(self, harness, extra=('-DTELEMETRY_ENABLED=1',))


class Kg1000SdMetadataTests(unittest.TestCase):
    def test_sd_names_the_selected_input_and_the_p5_records(self):
        from test_sd_raw_queue import function
        source = (ROOT / 'Core/Src/sd_card.c').read_text()
        formatter = function(source, 'sd_format_calibration_line')
        harness = r'''
#include <stdio.h>
#include <string.h>
#include "daq_calibration.h"
#include "sd_float_format.h"
#define DAQ_FAST_MEDIAN 3U
#define DAQ_FAST_REPORT_US 20000U
#define DAQ_KG50_MEDIAN 5U
#define DAQ_KG50_REPORT_US 50000U
static float mcp3564r_vref_v(void) { return 2.4f; }
static unsigned selected = 1;
static unsigned mcp3564r_kg1000_input_active(void) { return selected; }
''' + formatter + r'''
int main(void) {
  const daq_calibration_t calibration = {.kg1000_slope = 2.0f};
  char line[768];
  if (sd_format_calibration_line(line, sizeof line, &calibration) < 0) return 1;
  fputs(line, stdout);
  selected = 0;
  if (sd_format_calibration_line(line, sizeof line, &calibration) < 0) return 1;
  fputs(line, stdout);
  return 0;
}
'''
        out = compile_and_run(self, harness)
        p5, amp1 = out.splitlines()
        self.assertIn(',kg1000_input=p5_differential,', p5 + ',')
        self.assertIn(',kg1000_input=amp1,', amp1 + ',')
        # The on-board coefficients stay AMP1's whatever the selection.
        self.assertIn('kg1000_calibration_source=amp1', p5)
        self.assertIn('kg1000_p5_gain=4', p5)
        header = (ROOT / 'Core/Inc/sd_card.h').read_text()
        self.assertRegex(header, r'#define SD_RAW_CHANNEL_KG1000_P5 13U')
        self.assertRegex(header, r'sd_raw_channel_has_us\(uint8_t channel\) \{ return channel < 8U \|\| channel == 9U \|\| '
                                 r'channel == SD_RAW_CHANNEL_KG1000_P5; \}')
        self.assertIn('"kg1000_p5_v"', source)
        essential = function(source, 'sd_raw_is_essential')
        self.assertIn('SD_RAW_CHANNEL_KG1000_P5', essential)
        note = function(source, 'sd_log_note_calibration')
        self.assertIn('kg1000_input', note)


class Kg1000LiveReportTests(unittest.TestCase):
    def test_p5_bins_travel_tagged_with_the_chamber(self):
        source = (ROOT / 'Core/Src/daq_thread.c').read_text()
        start = source.index('#define DAQ_REPORT_KG1000 1U')
        end = source.index('#if (DAQ_ENABLE_DUMMY_CAN_TELEMETRY != 0U)', start)
        harness = r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#define TELEMETRY_ENABLED 1
enum { SEDS_DT_KG1000 = 1, SEDS_DT_DAQ_LOADCELL_CHAMBER, SEDS_DT_KG50, SEDS_DT_DAQ_KG50_SELECTED,
       SEDS_DT_DAQ_ADC_TEMPERATURE, SEDS_DT_DAQ_KG1000_SELECTED };
enum { DAQ_NETWORK_KG50, DAQ_NETWORK_KG1000, DAQ_NETWORK_TEMPERATURE };
static uint32_t sent_type; static float sent[8]; static size_t sent_count;
static void daq_network_offer(unsigned stream, uint32_t type, const float *values, size_t count, uint64_t ms) {
  (void)ms; if (stream != DAQ_NETWORK_KG1000) return;
  sent_type = type; sent_count = count; memcpy(sent, values, count * sizeof(float));
}
''' + source[start:end] + r'''
int main(void) {
  daq_report_t r = {.kg1000 = 0.002f, .chamber = {100.0f, 0.5f}, .chamber_valid = 1,
                    .flags = DAQ_REPORT_KG1000, .kg1000_input = 1};
  daq_offer_live_report(&r);
  assert(sent_type == SEDS_DT_DAQ_KG1000_SELECTED && sent_count == 4);
  assert(sent[0] == 1.0f && sent[1] == 0.002f && sent[2] == 100.0f && sent[3] == 0.5f);
  r.chamber_valid = 0;
  daq_offer_live_report(&r);
  assert(sent_type == SEDS_DT_DAQ_KG1000_SELECTED && sent_count == 4 && isnan(sent[2]) && isnan(sent[3]));
  r.kg1000_input = 0; r.chamber_valid = 1;
  daq_offer_live_report(&r);
  assert(sent_type == SEDS_DT_DAQ_LOADCELL_CHAMBER && sent_count == 3 && sent[0] == 0.002f);
  return 0;
}
'''
        compile_and_run(self, harness)


class Kg1000FaultTests(unittest.TestCase):
    def test_p5_rails_use_its_differential_full_scale(self):
        harness = r'''
#include <assert.h>
#include "daq_input_faults.h"
int main(void) {
  daq_input_faults_t s; daq_input_faults_reset(&s);
  daq_input_faults_kg1000_input(&s, 1U);
  /* 0.05 V differential is a healthy P5 reading (AMP1 would call it the low rail). */
  for (uint32_t t = 0; t < 10000; t += 10) daq_input_faults_kg1000(&s, 0.05f, t);
  assert(!s.fault[DAQ_FAULT_KG1000_LOW_RAIL].active && !s.fault[DAQ_FAULT_KG1000_HIGH_RAIL].active);
  for (uint32_t t = 10000; t < 20000; t += 10) daq_input_faults_kg1000(&s, -0.6f, t);
  assert(s.fault[DAQ_FAULT_KG1000_LOW_RAIL].active);
  /* Switching back ends that input's faults. */
  daq_input_faults_kg1000_input(&s, 0U);
  assert(!s.fault[DAQ_FAULT_KG1000_LOW_RAIL].active);
  uint32_t words[DAQ_INPUT_HEALTH_WORDS];
  daq_input_faults_kg1000_input(&s, 1U);
  daq_input_faults_report(&s, words);
  assert(words[0] & (1U << 10));
  return 0;
}
'''
        compile_and_run(self, harness)


def type_id(name):
    hashed = 0x811c9dc5 ^ 0x5459
    for byte in name.encode():
        hashed = ((hashed ^ byte) * 0x01000193) & 0xffffffff
    return 0x10000 | (hashed & 0x0fffffff)


class Kg1000SchemaTests(unittest.TestCase):
    def test_schema_and_header_define_the_input_and_the_tagged_report(self):
        types = {t['name']: t for t in json.loads((ROOT / 'config/sedsnet.json').read_text())['types']}
        header = (ROOT / 'Core/Inc/sedsnet_config.h').read_text()
        kg50 = types['DAQ_KG50_INPUT']
        selected = types['DAQ_KG1000_INPUT']
        self.assertEqual(selected['element'], dict(kind='Static', data_type='UInt8', count=1))
        for key in ('reliable', 'priority', 'class', 'endpoints'):
            self.assertEqual(selected[key], kg50[key], key)
        report = types['DAQ_KG1000_SELECTED']
        self.assertEqual(report['element'], dict(kind='Static', data_type='Float32', count=4))
        self.assertEqual((report['reliable'], report['priority']), ('Off', types['DAQ_LOADCELL_CHAMBER']['priority']))
        for name in ('DAQ_KG1000_INPUT', 'DAQ_KG1000_SELECTED'):
            found = re.search(r'#define SEDS_DT_%s \(\(uint32_t\)(\d+)U\)' % name, header)
            self.assertIsNotNone(found, name)
            self.assertEqual(int(found[1]), type_id(name), name)
        telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
        self.assertIn('(uint32_t)SEDS_DT_DAQ_KG1000_SELECTED,', telemetry)


if __name__ == '__main__':
    unittest.main()
