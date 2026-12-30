"""The board's error log reaches a real SEDSnet router as SEDS_DT_TELEMETRY_ERROR
(SEDSnet's built-in type 0) through CoreLib LOG.

The actual log_error_synchronous / log_error_asynchronous /
print_telemetry_error from Core/Src/telemetry.c call CoreLib's log.c, built
with this board's port header (Core/Inc/board_corelib_port.h), against the
real host SDK. The router is made lazily by init_telemetry_router() on the
first log, as on the board, and the frame its CAN side sends carries type 0
and the formatted text. CoreLib 0.1.0 refused type 0 and dropped every error
string; this is the board-side proof that 0.1.1 sends it.
"""
from pathlib import Path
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
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "telemetry.h"
#include "seds/corelib.h"
RouterState g_router;
static unsigned depth, inits, sent;
static uint32_t last_type;
static char last_text[600];
static size_t last_len;
int telemetry_router_enter(void) { depth++; return 1; }
int telemetry_router_leave(void) { assert(depth); depth--; return 1; }
static uint64_t now_cb(void *u) { (void)u; static uint64_t t; return t += 10U; }
static SedsResult ok_handler(const SedsPacketView *p, void *u) { (void)p; (void)u; return SEDS_OK; }
static SedsResult can_tx(const SedsPacketView *p, void *u) {
  (void)u;
  if (p->ty != SEDS_DT_TELEMETRY_ERROR) return SEDS_OK;
  assert(p->payload_len < sizeof last_text);
  last_type = p->ty; last_len = p->payload_len;
  memcpy(last_text, p->payload, p->payload_len); last_text[p->payload_len] = 0;
  sent++;
  return SEDS_OK;
}
SedsResult init_telemetry_router(void) {
  assert(depth);  /* called with the router lock held, as on the board */
  inits++;
  const SedsLocalEndpointDesc local = {.endpoint = SEDS_EP_BOARD_RECOVERY, .packet_handler = ok_handler};
  SedsRouter *r = seds_router_new(now_cb, NULL, &local, 1U);
  assert(r);
  assert(seds_router_add_side_packet(r, "can", 3U, can_tx, NULL, false) >= 0);
  g_router.r = r; g_router.created = 1U;
  return SEDS_OK;
}
@@WRAPPERS@@
int main(int argc, char **argv) {
  assert(argc == 2);
  assert(seds_schema_register_json_file(argv[1], strlen(argv[1])) == SEDS_OK);
  assert(SEDS_DT_TELEMETRY_ERROR == 0);
  assert(g_router.r == NULL);
  assert(log_error_synchronous("value %d", 42) == SEDS_OK);
  assert(inits == 1 && g_router.r && depth == 0);
  (void)seds_router_process_all_queues(g_router.r);
  assert(sent == 1 && last_type == 0U && last_len == 8U && !strcmp(last_text, "value 42"));
  assert(log_error_asynchronous("queued %s", "x") == SEDS_OK && inits == 1 && depth == 0);
  (void)seds_router_process_all_queues(g_router.r);
  assert(sent == 2 && last_type == 0U && !strcmp(last_text, "queued x"));
  assert(print_telemetry_error(SEDS_ERR) == SEDS_OK && sent == 2 && depth == 0);
  printf("\nPASS error log type=%u text=\"%s\" sent=%u\n", (unsigned)last_type, last_text, sent);
  seds_router_free(g_router.r);
  return 0;
}
'''


class CorelibLogRouterTests(unittest.TestCase):
    def test_error_log_reaches_the_router_as_type_0(self):
        sdk = prepare_native_sdk(ROOT)
        telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
        wrappers = '\n'.join(function(telemetry, name) for name in
                             ('log_error_synchronous', 'log_error_asynchronous', 'print_telemetry_error'))
        with tempfile.TemporaryDirectory(prefix='corelib-log-') as tmp:
            path = Path(tmp)
            (path / 'harness.c').write_text(HARNESS.replace('@@WRAPPERS@@', wrappers))
            exe = path / 'log'
            port = ROOT / 'Core/Inc/board_corelib_port.h'
            command = ['cc', '-std=c11', '-D_XOPEN_SOURCE=700', '-DTELEMETRY_ENABLED=1', '-Wall', '-Wextra',
                       '-Werror', '-g', '-fsanitize=address,undefined',
                       '-DSEDS_CORE_WITH_LOG=1', '-DSEDS_CORE_FAIL_REPORT=0',
                       '-DSEDS_CORE_PORT_HEADER="' + str(port) + '"',
                       '-I' + str(ROOT / 'Core/Inc'), '-I' + str(corelib_include()),
                       '-I' + str(Path(sdk['header']).parent),
                       str(path / 'harness.c'), str(corelib_src('log.c')), sdk['archive'],
                       '-lpthread', '-lm']
            if sys.platform.startswith('linux'):
                command.append('-ldl')
            subprocess.run(command + ['-o', str(exe)], check=True)
            result = subprocess.run([str(exe), str(ROOT / 'config/sedsnet.json')],
                                    capture_output=True, timeout=60)
        out = result.stdout.decode(errors='replace')
        self.assertEqual(result.returncode, 0, out + result.stderr.decode(errors='replace'))
        # print_telemetry_error writes "Error: <SEDSnet's text>\r\n" through the
        # board's stdout sink and sends no frame.
        self.assertRegex(out, r'^Error: [^\r\n]+\r\n')
        self.assertIn('PASS error log type=0 text="queued x" sent=2', out)
        print(out.strip().splitlines()[-1], flush=True)


if __name__ == '__main__':
    unittest.main()
