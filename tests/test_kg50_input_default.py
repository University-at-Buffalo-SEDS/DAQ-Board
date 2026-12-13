"""The 50 kg input a DAQ uses before anything selects one: P6 differential.

A board with no stored KG50 input and nothing from GroundStation reads P6
(DAQ_KG50_INPUT_DEFAULT); a stored or station selection still wins, and the
on-board AMP2 coefficients never apply to P6."""
import collections
import pathlib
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


class Kg50DefaultInputTests(unittest.TestCase):
    def test_the_default_is_p6(self):
        compile_and_run(self, '#include <assert.h>\n#include "daq_acq_schedule.h"\n'
                        'int main(void) { assert(DAQ_ACQ_KG50_AMP2 == 0U && DAQ_ACQ_KG50_P6 == 1U);\n'
                        '  assert(DAQ_KG50_INPUT_DEFAULT == DAQ_ACQ_KG50_P6); return 0; }\n')
        calibration = (ROOT / 'Core/Src/daq_calibration.c').read_text()
        self.assertIn('static uint8_t g_kg50_input_stored = DAQ_KG50_INPUT_DEFAULT;', calibration)
        self.assertIn('static uint8_t g_kg50_input_applied = DAQ_KG50_INPUT_DEFAULT;', calibration)
        self.assertIn('#define DAQ_KG50_INPUT_DEFAULT 1U', calibration)
        engine = (ROOT / 'Core/Src/mcp3564r.c').read_text()
        self.assertIn('static volatile uint8_t g_kg50_input_requested = DAQ_KG50_INPUT_DEFAULT;', engine)
        self.assertIn('static volatile uint8_t g_kg50_input_active = DAQ_KG50_INPUT_DEFAULT;', engine)

    def test_a_blank_board_converts_p6_and_never_amp2(self):
        # Nothing requested: the frame engine's own default decides.
        samples, diag = sim.run(seconds=0.5, kg50='default')
        channels = collections.Counter(s[0] for s in samples)
        self.assertEqual(channels[1], 0, 'AMP2/CH1 converted on a blank board')
        self.assertGreaterEqual(channels[9], 400)
        # P6's own legs (its leg-balance check) run only while P6 is the input.
        self.assertGreater(channels[2], 0)
        self.assertGreater(channels[3], 0)

    def test_a_station_selection_of_amp2_still_wins(self):
        samples, diag = sim.run(seconds=0.5, kg50=0)
        channels = collections.Counter(s[0] for s in samples)
        self.assertEqual(channels[9], 0)
        self.assertGreaterEqual(channels[1], 400)

    def test_amp2_coefficients_never_apply_to_p6(self):
        # The SD record's calibrated value: only CH1 (AMP2) takes the KG50
        # polynomial; P6 (channel 9) keeps its input volts.
        thread = (ROOT / 'Core/Src/daq_thread.c').read_text()
        self.assertIn('channel > 1U ? corrected : channel == 1U\n          ? daq_calibration_apply_kg50(calibration, corrected)',
                      thread)


if __name__ == '__main__':
    unittest.main()
