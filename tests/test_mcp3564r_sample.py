"""Read synthetic, already-completed conversions through the production queue."""
import sys
import pathlib
import subprocess
import tempfile
import unittest

from acq_sim_support import HAL, MAIN, ROOT, TX


class SampleReaderTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        folder = pathlib.Path(cls.enterClassContext(tempfile.TemporaryDirectory()))
        for name, text in [('stm32u5xx_hal.h', HAL), ('main.h', MAIN), ('tx_api.h', TX)]:
            (folder / name).write_text(text)
        cls.binary = folder / 'sample-reader'
        # Drop all uncalled hardware routines; the fixture owns only the CPU's
        # interrupt mask and the timer counter used when reading a sample.
        subprocess.run([
            'cc', '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
            '-fsanitize=undefined', '-ffunction-sections', '-fdata-sections',
            '-I', str(folder), '-I', str(ROOT / 'Core/Inc'), '-I', str(ROOT / 'Core/Src'),
            str(ROOT / 'tests/native/mcp3564r_sample_reader.in.c'), '-Wl,-dead_strip' if sys.platform == 'darwin' else '-Wl,--gc-sections',
            '-lm', '-o', str(cls.binary),
        ], check=True)

    def test_reports_each_channel_and_signed_boundary(self):
        subprocess.run([self.binary, 'channel-and-sign'], check=True)

    def test_single_ended_legs_never_manufacture_a_differential_result(self):
        subprocess.run([self.binary, 'independent-words'], check=True)

    def test_temperature_only_is_not_an_external_sample(self):
        subprocess.run([self.binary, 'temperature-only'], check=True)
