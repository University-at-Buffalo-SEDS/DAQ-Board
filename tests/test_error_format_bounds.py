"""log_error_impl_locked never publishes more bytes than its 513-byte buffer
holds: vsnprintf returns the untruncated length, so a message over 512
characters must be sent clamped to 512 (an over-read of the stack buffer
otherwise; ASan reports it)."""
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def extract(source, name):
    start = source.index('SedsResult ' + name + '(')
    line = source.rfind('\n', 0, start) + 1
    brace = source.index('{', start)
    depth = 0
    for i in range(brace, len(source)):
        if source[i] == '{':
            depth += 1
        elif source[i] == '}':
            depth -= 1
            if depth == 0:
                return source[line:i + 1]
    raise AssertionError(name + ' not closed')


HARNESS = r'''
#include <assert.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef int SedsResult;
#define UNUSED_FUNCTION __attribute__((unused))
#define SEDS_OK 0
#define SEDS_ERR 1
#define SEDS_BAD_ARG 2
#define SEDS_DT_TELEMETRY_ERROR 3
static struct { void *r; } g_router;
static unsigned calls, fail_init, fail_format;
static size_t length;
static unsigned queued;
static char received[4096];
static int init_telemetry_router(void) {
  if (fail_init) return SEDS_ERR;
  g_router.r = &calls;
  return SEDS_OK;
}
static int seds_router_log_string_ex(void *r, int type, const char *data, size_t n, void *ts,
                                     uint8_t queue) {
  assert(r && type == SEDS_DT_TELEMETRY_ERROR && ts == NULL && data);
  assert(n <= sizeof(received));
  memcpy(received, data, n);           /* reads every byte claimed: ASan sees an over-read */
  length = n;
  queued = queue;
  calls++;
  return SEDS_OK;
}
static int format(char *b, size_t n, const char *f, va_list a) {
  if (fail_format) return -1;
  return vsnprintf(b, n, f, a);
}
#define vsnprintf format
'''

MAIN = r'''
static int report(unsigned queue, const char *f, ...) {
  va_list a;
  va_start(a, f);
  int result = log_error_impl_locked((uint8_t)queue, f, a);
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
  return 0;
}
'''


class ErrorFormatBoundsTests(unittest.TestCase):
    def test_long_message_is_clamped_to_buffer(self):
        if shutil.which('cc') is None:
            self.skipTest('no host C compiler')
        source = (ROOT / 'Core/Src/telemetry.c').read_text()
        code = HARNESS + extract(source, 'log_error_impl_locked') + MAIN
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            (path / 'test.c').write_text(code)
            subprocess.run(['cc', '-std=c11', '-g', '-Wall', '-Wextra', '-Werror', '-Wno-vla',
                            '-fno-omit-frame-pointer', '-fsanitize=address,undefined',
                            '-fno-sanitize-recover=all', str(path / 'test.c'),
                            '-o', str(path / 'test')], check=True)
            subprocess.run([str(path / 'test')], check=True)


if __name__ == '__main__':
    unittest.main()
