"""The board's error log (CoreLib LOG, seds_core_log_error_locked_v, built with
this board's port header Core/Inc/board_corelib_port.h) never publishes more
bytes than its 513-byte buffer holds: vsnprintf returns the untruncated
length, so a message over 512 characters must be sent clamped to 512 (an
over-read of the stack buffer otherwise; ASan reports it). It is sent as
SEDS_DT_TELEMETRY_ERROR, SEDSnet's built-in type 0."""
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from corelib_src import corelib_include, corelib_src
from native_sdk import prepare_native_sdk

ROOT = Path(__file__).resolve().parents[1]


HARNESS = r'''
#include <assert.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "telemetry.h"
RouterState g_router;
static unsigned calls, fail_init, fail_format, depth;
static size_t length;
static int queued;
static char received[4096];
int telemetry_router_enter(void) { depth++; return 1; }
int telemetry_router_leave(void) { assert(depth); depth--; return 1; }
SedsResult init_telemetry_router(void) {
  if (fail_init) return SEDS_ERR;
  g_router.r = (SedsRouter *)&calls;
  return SEDS_OK;
}
SedsResult seds_router_log_string_ex(SedsRouter *r, SedsDataType type, const char *data, size_t n,
                                     const uint64_t *ts, int queue) {
  assert(r == g_router.r && r && ts == NULL && data);
  assert(type == SEDS_DT_TELEMETRY_ERROR && type == 0U);  /* SEDSnet's built-in type 0 */
  assert(n <= sizeof(received));
  memcpy(received, data, n);           /* reads every byte claimed: ASan sees an over-read */
  length = n;
  queued = queue;
  calls++;
  return SEDS_OK;
}
int32_t seds_error_to_string_len(const int32_t code) { (void)code; return 1; }
SedsResult seds_error_to_string(int32_t code, char *buf, size_t n) { (void)code; assert(n); buf[0] = 0; return SEDS_OK; }
static int format(char *b, size_t n, const char *f, va_list a) {
  if (fail_format) return -1;
  return vsnprintf(b, n, f, a);
}
#define vsnprintf format
#include "log.c"
'''

MAIN = r'''
static int report(unsigned queue, const char *f, ...) {
  va_list a;
  va_start(a, f);
  int result = seds_core_log_error_locked_v(queue != 0U, f, a);
  va_end(a);
  return result;
}
int main(void) {
  char large[601];
  memset(large, 'X', 600);
  large[600] = 0;
  assert(report(1, "%s", large) == SEDS_OK);
  assert(length <= 512);
  assert(length == 512 && queued == 1);
  for (unsigned i = 0; i < 512; i++) assert(received[i] == 'X');
  large[512] = 0;
  assert(report(0, "%s", large) == SEDS_OK && length == 512 && queued == 0);
  large[511] = 0;
  assert(report(0, "%s", large) == SEDS_OK && length == 511);
  assert(report(1, "value %d", 42) == SEDS_OK && length == 8 && !memcmp(received, "value 42", 8));
  unsigned before = calls;
  assert(report(0, NULL) == SEDS_BAD_ARG && calls == before);
  g_router.r = NULL;
  fail_init = 1;
  assert(report(1, "x") == SEDS_ERR && calls == before);
  fail_init = 0;
  fail_format = 1;
  assert(report(1, "x") == SEDS_OK && length == 0 && calls == before + 1);
  assert(depth == 0);
  return 0;
}
'''


class ErrorFormatBoundsTests(unittest.TestCase):
    def test_long_message_is_clamped_to_buffer(self):
        if shutil.which('cc') is None:
            self.skipTest('no host C compiler')
        sdk = prepare_native_sdk(ROOT)
        code = HARNESS + MAIN
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            (path / 'test.c').write_text(code)
            port = ROOT / 'Core/Inc/board_corelib_port.h'
            subprocess.run(['cc', '-std=c11', '-g', '-Wall', '-Wextra', '-Werror', '-Wno-vla',
                            '-fno-omit-frame-pointer', '-fsanitize=address,undefined',
                            '-fno-sanitize-recover=all', '-DTELEMETRY_ENABLED=1',
                            '-DSEDS_CORE_WITH_LOG=1', '-DSEDS_CORE_FAIL_REPORT=0',
                            '-DSEDS_CORE_PORT_HEADER="' + str(port) + '"',
                            '-I' + str(ROOT / 'Core/Inc'), '-I' + str(corelib_include()),
                            '-I' + str(corelib_src('log.c').parent),
                            '-I' + str(Path(sdk['header']).parent), str(path / 'test.c'),
                            '-o', str(path / 'test')], check=True)
            subprocess.run([str(path / 'test')], check=True)


if __name__ == '__main__':
    unittest.main()
