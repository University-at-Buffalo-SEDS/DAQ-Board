"""Transmit never attempts zstd payload compression on the DAQ Board.

SEDSnet is built with its `compression` feature, so every payload of at least
PAYLOAD_COMPRESS_THRESHOLD (30 B here) went through ZSTD_compress. That puts a
3.8 KiB context on the calling thread's stack and then mallocs its workspace
(at least 18.9 KiB on a 32-bit target) from the newlib heap, which on this
board has 1,864 B free at link time. The allocation always failed, the payload
went out uncompressed anyway, and each attempt cost about 4.5 KiB of stack on
the router's side-TX path.
"""
from pathlib import Path
import re
import unittest
from corelib_src import corelib_src

ROOT = Path(__file__).resolve().parents[1]


def _init_function(source: str) -> str:
    match = re.search(r'static SedsResult init_telemetry_router_locked\(void\)\s*\{', source)
    assert match, 'init_telemetry_router_locked not found'
    return source[match.start():source.index('\n}\n', match.start()) + 3]


def _corelib_tuning(field: str, value: str):
    """CoreLib's seds_core_tuning_no_batch(): get, set the field, set."""
    source = corelib_src('safety.c').read_text()
    match = re.search(r'seds_core_status_t seds_core_tuning_no_batch\(bool also_no_compress\)\s*\{', source)
    assert match, 'seds_core_tuning_no_batch not found in CoreLib'
    body = source[match.start():source.index('\n}\n', match.start()) + 3]
    get = body.find('seds_get_runtime_tuning_config(&tuning)')
    assign = re.search(r'tuning\.' + field + r'\s*=\s*' + value + r'\s*;', body)
    set_ = body.find('seds_set_runtime_tuning_config(&tuning)')
    return get, assign, set_, body


class PayloadCompressionDisabledTests(unittest.TestCase):
    def test_router_tuning_disables_transmit_compression_before_router_creation(self):
        init = _init_function((ROOT / 'Core/Src/telemetry.c').read_text())
        # CoreLib SAFETY's no-batch tuning, with compression off too, runs
        # before the router exists and its result is checked.
        call = init.find('seds_core_tuning_no_batch(true)')
        create = init.find('seds_router_new')
        self.assertGreaterEqual(call, 0, 'transmit-side payload compression must be disabled')
        self.assertTrue(call < create, 'disable compression in the runtime tuning before the router exists')
        self.assertRegex(init[call - 4:create], r'if \(seds_core_tuning_no_batch\(true\) != SEDS_CORE_OK\)')
        get, threshold, set_, body = _corelib_tuning('payload_compress_threshold', 'SIZE_MAX')
        self.assertIsNotNone(threshold, 'CoreLib must set payload_compress_threshold = SIZE_MAX')
        self.assertGreaterEqual(get, 0, 'tuning must start from the SDK defaults')
        self.assertTrue(get < threshold.start() < set_)
        self.assertIn('if (also_no_compress)', body[get:threshold.start()])

    def test_stdint_provides_size_max(self):
        source = (ROOT / 'Core/Src/telemetry.c').read_text()
        self.assertIn('#include <stdint.h>', source)


if __name__ == '__main__':
    unittest.main()
