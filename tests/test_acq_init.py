"""Acquisition bring-up (Core/Inc/daq_acq_init.h): partial readiness, retry
with backoff, and the thread/board wiring that uses it."""
import re
import unittest

from test_dac_validation import ROOT, run_c

STATE = r'''
#include <assert.h>
#include <stdio.h>
#include "daq_acq_init.h"
int main(void){
  daq_acq_init_t s; daq_acq_init_reset(&s);
  /* Nothing tried: due at once, whatever the clock. */
  assert(daq_acq_init_due(&s,0)&&daq_acq_init_due(&s,0x80000000u)&&daq_acq_init_missing(&s)==DAQ_ACQ_PARTS);
  assert(daq_acq_init_retry_in(&s,0)==0);
  /* Analog path up, MCP3564R down: partially ready, MCP retried with backoff. */
  daq_acq_init_result(&s,DAQ_ACQ_PARTS,DAQ_ACQ_PART_ADC,1000);
  assert(s.ready==DAQ_ACQ_PART_ADC&&s.tried==DAQ_ACQ_PARTS&&s.attempts==1&&s.failures==1);
  assert(daq_acq_init_missing(&s)==DAQ_ACQ_PART_MCP);
  assert(!daq_acq_init_due(&s,1099)&&daq_acq_init_due(&s,1100)&&daq_acq_init_retry_in(&s,1040)==60);
  uint32_t now=1100, expect[]={200,400,800,1600,3200,5000,5000,5000};
  for(unsigned i=0;i<sizeof expect/sizeof expect[0];i++){
    /* A retry only names the missing part: a running part is never re-initialised. */
    assert(daq_acq_init_missing(&s)==DAQ_ACQ_PART_MCP);
    daq_acq_init_result(&s,DAQ_ACQ_PART_MCP,0,now);
    assert(s.ready==DAQ_ACQ_PART_ADC&&!daq_acq_init_due(&s,now+expect[i]-1)&&daq_acq_init_due(&s,now+expect[i]));
    now+=expect[i];
  }
  /* The part comes up: everything runs, no retry is ever due again. */
  daq_acq_init_result(&s,DAQ_ACQ_PART_MCP,DAQ_ACQ_PART_MCP,now);
  assert(s.ready==DAQ_ACQ_PARTS&&!daq_acq_init_due(&s,now+100000)&&daq_acq_init_retry_in(&s,now)==0);
  assert(s.attempts==10&&s.failures==9&&s.backoff_ms==DAQ_ACQ_RETRY_MIN_MS);
  /* MCP3564R up, analog path down (and the reverse order of failure). */
  daq_acq_init_reset(&s);
  daq_acq_init_result(&s,DAQ_ACQ_PARTS,DAQ_ACQ_PART_MCP,0);
  assert(s.ready==DAQ_ACQ_PART_MCP&&daq_acq_init_missing(&s)==DAQ_ACQ_PART_ADC);
  /* Clock wrap: due times compare modulo 2^32. */
  daq_acq_init_reset(&s);
  daq_acq_init_result(&s,DAQ_ACQ_PARTS,0,0xFFFFFFC0u);
  assert(!daq_acq_init_due(&s,0xFFFFFFFFu)&&daq_acq_init_due(&s,0x24u)&&daq_acq_init_retry_in(&s,0xFFFFFFFFu)==0x25u);
  /* Healthy boot: one attempt, nothing missing, nothing due. */
  daq_acq_init_reset(&s);
  daq_acq_init_result(&s,DAQ_ACQ_PARTS,DAQ_ACQ_PARTS,5);
  assert(s.attempts==1&&s.failures==0&&!daq_acq_init_due(&s,5)&&daq_acq_init_missing(&s)==0);
  puts("ok"); return 0;}
'''


class AcquisitionInitTests(unittest.TestCase):
    def test_state_machine(self):
        self.assertEqual(run_c(self, STATE, [ROOT / 'Core/Inc']).strip(), 'ok')

    def test_thread_retries_and_runs_partially(self):
        thread = (ROOT / 'Core/Src/daq_thread.c').read_text()
        entry = thread[thread.index('void daq_thread_entry'):thread.index('/* Bound slow telemetry work')]
        # Never a one-shot init that parks the thread forever.
        self.assertNotIn('daq_board_init()', entry)
        self.assertNotIn('daq_ready', entry)
        self.assertIn('daq_acq_init_due(&g_daq_acq_init, HAL_GetTick())', entry)
        self.assertIn('daq_board_init_parts(parts)', entry)
        self.assertIn('daq_board_sample(&snapshot, parts)', entry)
        # The healthy path pays one compare: the clock is read only when a part is missing.
        self.assertIn('daq_acq_init_missing(&g_daq_acq_init) != 0U && daq_acq_init_due', entry)
        # A (blocking) bring-up attempt ends its loop pass: the next pass feeds
        # the watchdog and times a fresh cycle (no overrun at boot or on a
        # retry). MCP DMA service runs only while the MCP3564R part runs.
        attempt = entry[entry.index('daq_board_init_parts(parts)'):entry.index('const uint8_t parts = g_daq_acq_init.ready;')]
        self.assertIn('continue;', attempt)
        self.assertEqual(entry.count('board_watchdog_progress(BOARD_WATCHDOG_ACQUISITION)'), 1)
        self.assertIn('if ((parts & DAQ_ACQ_PART_MCP) != 0U) (void)daq_board_ext_adc_start_dma();', entry)
        board = (ROOT / 'Core/Src/daq_board.c').read_text()
        sample = board[board.index('UINT daq_board_sample'):]
        # A part that is down reads NaN, never a plausible zero (MCP temperature too).
        self.assertIn('snapshot->ext_adc_temp_c = NAN;', sample)
        self.assertIn('snapshot->input_voltage_v = snapshot->input_current_a = snapshot->adc1_aux_v = NAN;', sample)

    def test_mcp_setup_requires_a_device_answer(self):
        src = (ROOT / 'Core/Src/mcp3564r.c').read_text()
        header = (ROOT / 'Core/Inc/mcp3564r.h').read_text()
        self.assertIn('static inline int mcp3564r_status_answers(uint8_t status) { return (status & 0xF8U) == 0x10U; }',
                      header)
        for status in (0x13, 0x17, 0x12, 0x16, 0x10):
            self.assertEqual(status & 0xF8, 0x10)
        for status in (0x00, 0xFF, 0x1B, 0x53):
            self.assertNotEqual(status & 0xF8, 0x10)
        self.assertIn('MCP3564R_INIT_NO_DEVICE', src)
        # Bounded blocking transfers and a spaced retry of a failing recovery.
        self.assertRegex(src, r'#define MCP3564R_BLOCKING_TIMEOUT_MS \(50U\)')
        self.assertIn('MCP3564R_RECOVERY_RETRY_MS', src)
        self.assertIsNone(re.search(r'HAL_SPI_TransmitReceive\([^;]*1000U', src))


class McpAbsentStageTests(unittest.TestCase):
    def test_stage_models_an_absent_device_and_bounds_the_report(self):
        import json
        from sim import run_full
        layout = json.loads((ROOT / 'sim/board.json').read_text())
        probes = {p['name']: p for p in layout['execution']['memory_probes']}
        # Healthy runs: both parts up after exactly one bring-up attempt.
        self.assertEqual((probes['daq_acq_ready_mask']['minimum'], probes['daq_acq_ready_mask']['maximum']), (3, 3))
        self.assertEqual(probes['daq_init_attempts']['maximum'], 1)
        absent = run_full.configure_mcp_absent(layout)
        adc = [p for p in absent['peripherals'] if p.get('model') == 'mcp3564r']
        self.assertEqual(adc[0]['disconnect_after'], 0)
        probes = {p['name']: p for p in absent['execution']['memory_probes']}
        self.assertEqual((probes['daq_acq_ready_mask']['minimum'], probes['daq_acq_ready_mask']['maximum']), (1, 1))
        self.assertEqual((probes['mcp3564r_init_status']['minimum'], probes['mcp3564r_init_status']['maximum']), (3, 3))
        self.assertEqual(probes['mcp3564r_last_status']['minimum'], 0xFF)
        self.assertEqual(probes['daq_init_attempts']['minimum'], 3)
        self.assertEqual(probes['daq_samples']['minimum_interval_gain'], 1)
        # Retries are outside acquisition cycles: still no overrun.
        self.assertEqual(probes['daq_sample_overruns']['maximum'], 0)
        for name in ('loadcell_raw_samples', 'loadcell_network_rows'):
            self.assertFalse({'minimum', 'maximum', 'minimum_interval_gain'} & set(probes[name]), name)
        # Fatal-fault bounds stay.
        self.assertEqual(probes['allocation_failures']['maximum'], 0)
        self.assertGreater(absent['execution']['sample_count'], absent['execution']['memory_probe_warmup_samples'] + 1)
        build = (ROOT / 'build.py').read_text()
        self.assertIn('"MCP3564R absent: acquisition retry and report"', build)


if __name__ == '__main__':
    unittest.main()
