"""SEDSnet 11.0.0: delta batching stays off on this board.

SEDSnet 11 added router-owned delta batching (feature `batch-delta`, runtime
`batch_max_delay_ms`). This board neither builds it nor enables it at run
time, so data frames leave at once, as with SEDSnet 10.0.x, and the link
capability bits are unchanged (no `honest-codec-caps`).
"""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


def _init_function(source: str) -> str:
    match = re.search(r'static SedsResult init_telemetry_router_locked\(void\)\s*\{', source)
    assert match, 'init_telemetry_router_locked not found'
    return source[match.start():source.index('\n}\n', match.start()) + 3]


class SedsnetBatchingOffTests(unittest.TestCase):
    def test_runtime_tuning_turns_batching_off_before_router_creation(self):
        init = _init_function((ROOT / 'Core/Src/telemetry.c').read_text())
        get = init.find('seds_get_runtime_tuning_config(&tuning)')
        off = re.search(r'tuning\.batch_max_delay_ms\s*=\s*0U?\s*;', init)
        set_ = init.find('seds_set_runtime_tuning_config(&tuning)')
        create = init.find('seds_router_new')
        self.assertIsNotNone(off, 'batch_max_delay_ms must be set to 0 (off) explicitly')
        self.assertGreaterEqual(get, 0, 'tuning must start from the SDK defaults (the struct grew in 11.0.0)')
        self.assertTrue(get < off.start() < set_ < create)

    def test_tuning_struct_is_never_initialised_positionally(self):
        source = (ROOT / 'Core/Src/telemetry.c').read_text()
        self.assertNotRegex(source, r'SedsRuntimeTuningConfig\s+\w+\s*=\s*\{')
        self.assertNotIn('sizeof(SedsRuntimeTuningConfig)', source)

    def test_batching_features_are_not_built(self):
        fetch = (ROOT / 'cmake/sedsnet_fetch.cmake').read_text()
        for option in ('SEDSNET_BATCH_DELTA', 'SEDSNET_BATCH_ZSTD', 'SEDSNET_ZSTD_WORKSPACE'):
            self.assertIn(f'set({option} OFF CACHE BOOL "" FORCE)', fetch)
        # The options are set before the SDK is selected and added.
        self.assertLess(fetch.index('SEDSNET_BATCH_DELTA OFF'),
                        fetch.index('include("${CMAKE_SOURCE_DIR}/cmake/sedsnet_source.cmake")'))

    def test_boards_build_sedsnet_main(self):
        self.assertIn('set(SEDSNET_GIT_REF "main" CACHE STRING',
                      (ROOT / 'cmake/sedsnet_source.cmake').read_text())


if __name__ == '__main__':
    unittest.main()
