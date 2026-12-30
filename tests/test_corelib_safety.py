"""The safety types are declared urgent through CoreLib SAFETY, and a refusal
keeps the board running (PowerBoard26's policy).

The actual telemetry_declare_safety_locked / telemetry_retry_safety_locked
from Core/Src/telemetry.c and CoreLib's safety.c run against the real host
SDK and the board's schema. SEDSnet's urgent-table call is passed through a
recorder that can refuse: a refusal sets fault bit 0x10 (BOARD_HEALTH word 6
bit 20), prints the failed service, is not retried before 5 s and clears the
bit when a retry succeeds. Only ABORT and FLIGHT_COMMAND are declared, ABORT
first, as the two seds_dtype_set_scheduling_class() lines did.
"""
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest
from corelib_src import corelib_include, corelib_src
from native_sdk import prepare_native_sdk
from router_lifecycle_fixture import function

ROOT = Path(__file__).resolve().parents[1]

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "sedsnet_config.h"
#include "seds/corelib.h"
#undef seds_dtype_set_scheduling_class
bool seds_dtype_set_scheduling_class(uint32_t ty, int8_t scheduling_class);
static uint64_t now_ms;
static uint64_t tx_raw_now_ms_locked(void) { return now_ms; }
static unsigned refuse, calls;
static uint32_t declared[8];
bool recorded_set_class(uint32_t ty, int8_t cls) {
  assert(cls == -1);
  if (refuse) return false;
  declared[calls++ % 8U] = ty;
  return seds_dtype_set_scheduling_class(ty, cls);
}
@@BLOCK@@
int main(int argc, char **argv) {
  assert(argc == 2);
  assert(seds_schema_register_json_file(argv[1], strlen(argv[1])) == SEDS_OK);
  /* Refused: the board keeps going, fault bit set, retry not before 5 s. */
  now_ms = 1000U; refuse = 1;
  telemetry_declare_safety_locked();
  assert(g_telemetry_service_faults == TELEMETRY_SERVICE_SAFETY && g_telemetry_service_faults == 0x10U);
  assert(g_telemetry_service_last_error == (int32_t)SEDS_CORE_ERR_URGENT_FULL);
  assert(seds_core_safety_failed_type() == (uint32_t)SEDS_DT_ABORT && !seds_core_safety_declared());
  now_ms = 5999U; refuse = 0;
  telemetry_retry_safety_locked();
  assert(calls == 0 && g_telemetry_service_faults == 0x10U);
  /* Retried at 5 s: declared, bit cleared, exactly ABORT then FLIGHT_COMMAND. */
  now_ms = 6000U;
  telemetry_retry_safety_locked();
  assert(g_telemetry_service_faults == 0U && seds_core_safety_declared());
  assert(calls == 2 && declared[0] == (uint32_t)SEDS_DT_ABORT && declared[1] == (uint32_t)SEDS_DT_FLIGHT_COMMAND);
  /* No retry once declared. */
  now_ms = 20000U; telemetry_retry_safety_locked(); assert(calls == 2);
  /* The 32-bit retry deadline survives the millisecond wrap. */
  now_ms = UINT32_MAX - 1000U; refuse = 1; telemetry_declare_safety_locked();
  assert(g_telemetry_service_faults == 0x10U);
  refuse = 0; now_ms += 4999U; telemetry_retry_safety_locked(); assert(calls == 2);
  now_ms += 1U; telemetry_retry_safety_locked(); assert(calls == 4 && g_telemetry_service_faults == 0U);
  printf("PASS safety declared=%u refusal kept running\n", calls);
  return 0;
}
'''


class CorelibSafetyTests(unittest.TestCase):
    def test_refusal_keeps_running_sets_fault_bit_and_retries(self):
        sdk = prepare_native_sdk(ROOT)
        telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
        start = telemetry.index('SEDS_CORE_SAFETY_TABLE(k_telemetry_safety')
        end = telemetry.index('#endif', start)
        block = telemetry[start:end]
        with tempfile.TemporaryDirectory(prefix='corelib-safety-') as tmp:
            path = Path(tmp)
            (path / 'harness.c').write_text(HARNESS.replace('@@BLOCK@@', block))
            exe = path / 'safety'
            command = ['cc', '-std=c11', '-D_XOPEN_SOURCE=700', '-DTELEMETRY_ENABLED=1', '-Wall', '-Wextra',
                       '-Werror', '-g', '-fsanitize=address,undefined', '-DSEDS_CORE_FAIL_REPORT=0',
                       '-Dseds_dtype_set_scheduling_class=recorded_set_class',
                       '-I' + str(ROOT / 'Core/Inc'), '-I' + str(corelib_include()),
                       '-I' + str(Path(sdk['header']).parent),
                       str(path / 'harness.c'), str(corelib_src('safety.c')), str(corelib_src('report.c')),
                       sdk['archive'], '-lpthread', '-lm']
            if sys.platform.startswith('linux'):
                command.append('-ldl')
            subprocess.run(command + ['-o', str(exe)], check=True)
            result = subprocess.run([str(exe), str(ROOT / 'config/sedsnet.json')], capture_output=True, timeout=60)
        out = result.stdout.decode(errors='replace')
        self.assertEqual(result.returncode, 0, out + result.stderr.decode(errors='replace'))
        self.assertEqual(out.count('Error: failed services 0x10 ('), 2, out)
        self.assertIn('PASS safety declared=4', out)

    def test_declaration_runs_before_time_sync_and_does_not_fail_the_router(self):
        telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
        configure = function(telemetry, 'telemetry_configure_timesync_locked')
        declare = configure.index('telemetry_declare_safety_locked();')
        self.assertLess(declare, configure.index('seds_router_configure_timesync('))
        self.assertNotIn('seds_dtype_set_scheduling_class', telemetry)
        self.assertEqual(re.findall(r'SEDS_CORE_SAFETY_TABLE\(k_telemetry_safety, ([^)]*)\)', telemetry),
                         ['SEDS_DT_ABORT, SEDS_DT_FLIGHT_COMMAND'])
        poll = function(telemetry, 'telemetry_poll_timesync_locked')
        self.assertLess(poll.index('init_telemetry_router()'), poll.index('telemetry_retry_safety_locked();'))

    def test_board_health_reports_the_fault_in_word_6_bits_16_to_23(self):
        health = (ROOT / 'Core/Src/board_health.c').read_text()
        self.assertIn('words[6] = (g_watchdog_missing_mask & 0xFFFFU) | ((g_telemetry_service_faults & 0xFFU) << 16U);',
                      health)


if __name__ == '__main__':
    unittest.main()
