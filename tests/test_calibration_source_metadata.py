"""The ordinary SD calibration header identifies which input owns its coefficients."""
import csv
from pathlib import Path
import subprocess
import tempfile
import unittest

from test_sd_raw_queue import function

ROOT = Path(__file__).resolve().parents[1]


class CalibrationSourceMetadataTests(unittest.TestCase):
    def test_sd_calibration_header_names_the_coefficient_source(self):
        formatter = function((ROOT / 'Core/Src/sd_card.c').read_text(), 'sd_format_calibration_line')
        harness = '''
#include <stdio.h>
#include <string.h>
#include "daq_calibration.h"
#include "sd_float_format.h"
#define DAQ_FAST_MEDIAN UINT32_MAX
#define DAQ_FAST_REPORT_US UINT32_MAX
#define DAQ_KG50_MEDIAN UINT32_MAX
#define DAQ_KG50_REPORT_US UINT32_MAX
static float mcp3564r_vref_v(void) { return 1.0f; }
static unsigned mcp3564r_kg1000_input_active(void) { return 0U; }
'''
        main = '''
int main(void) {
    const daq_calibration_t calibration = {.kg1000_slope=2.0f, .kg1000_intercept=-3.0f};
    char line[768];
    if (sd_format_calibration_line(line, sizeof(line), &calibration) < 0) return 1;
    fputs(line, stdout);
    /* Worst-width signed float strings and unsigned fields still fit the
       normal firmware's existing SD calibration-header buffer. */
    daq_calibration_t wide;
    float values[17];
    _Static_assert(sizeof(values) == sizeof(wide), "calibration record layout");
    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i) values[i] = -1.0f;
    memcpy(&wide, values, sizeof(wide));
    if (sd_format_calibration_line(line, sizeof(line), &wide) < 0) return 2;
    fputs(line, stdout);
    return 0;
}
'''
        with tempfile.TemporaryDirectory() as folder:
            binary = Path(folder) / 'sd-calibration-metadata'
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-I', str(ROOT / 'Core/Inc'),
                            '-x', 'c', '-', '-o', str(binary)], input=harness+formatter+main, text=True, check=True)
            line = subprocess.check_output([binary], text=True)
        record, wide = csv.reader(line.splitlines())
        self.assertTrue(all(len(row) < 768 for row in line.splitlines(keepends=True)))
        self.assertEqual(record[0], '# calibration')
        fields = dict(entry.split('=', 1) for entry in record[1:])
        self.assertEqual(fields.get('kg1000_calibration_source'), 'amp1')
        self.assertIn('kg1000_calibration_source=amp1', wide)
        self.assertEqual((float(fields['kg1000_slope']), float(fields['kg1000_intercept'])), (2.0, -3.0))
