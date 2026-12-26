"""A power loss during a write to the persistent store leaves the board usable.

The production persistent_store.c runs its exclusive boot over the actual
LaunchCore journal on a model of the DAQ-Board store (STM32U585: 16 KiB at
0x081FC000, two 8 KiB banks, 16-byte program units that can only
clear bits, as Bootloader/storage_internal_flash.c programs them).

- The three states a power loss inside a LaunchCore write leaves (interrupted
  provisioning, interrupted compaction, torn append; the same bytes as the
  FirmwareSimulator FC scenario scripts/test-fc-store-boot.py, at this board's
  program unit) boot with the store ready and every committed value kept.
- Power is cut at every program unit and sector erase of a run of boots and
  writes, with the unit or sector in progress left half done (a page erase
  leaves its first or its last half erased), and again at every program unit
  and erase of the repair at the next start. The boot after that is always
  ready and keeps the last committed values. Programming a unit that is not
  erased fails (all zeros excepted), as on the flash.
- A store damaged in a way no interrupted write leaves is still refused at boot,
  left unchanged, and the reason (LaunchCore health) is kept for diagnostics.

The real flash ECC behaviour of a half-programmed word is not modelled: on
this MCU such a word raises an NMI, which this board does not handle yet.
"""
import os
import struct
import subprocess
import tempfile
import unittest
import zlib
from pathlib import Path

from native_sdk import configured_dependency_source

ROOT = Path(__file__).resolve().parents[1]
BANK, WIDTH, BASE = 0x2000, 16, 0x081FC000
BANK_MAGIC, RECORD_MAGIC, COMMITTED = 0x4C435042, 0x4C435052, 0x434F4D4D
BRGE, UGLW, BUZZ = 0x42524745, 0x55474C57, 0x42555A5A


def crc(data):
    return zlib.crc32(data) & 0xFFFFFFFF


def align(n):
    return (n + WIDTH - 1) // WIDTH * WIDTH


def bank_header(generation, committed, damaged=False):
    head = struct.pack('<IHHI', BANK_MAGIC, 1, 20, generation)
    check = crc(head) ^ (1 if damaged else 0)
    return head + struct.pack('<I', check) + struct.pack('<I', COMMITTED if committed else 0xFFFFFFFF)


def record(key, sequence, value, bad_value=False):
    head = struct.pack('<IIIHHI', RECORD_MAGIC, key, sequence, len(value), 0, crc(value) ^ (1 if bad_value else 0))
    body = head + struct.pack('<I', crc(head)) + value
    return body + b'\xff' * (align(len(body)) - len(body))


def store_image(mode):
    """Both banks for one state; the first four as in the simulator scenario."""
    banks = [bytearray(b'\xff' * BANK), bytearray(b'\xff' * BANK)]

    def put(index, offset, data):
        banks[index][offset:offset + len(data)] = data
    first = align(20)
    if mode == 'interrupted_provisioning':
        put(0, 0, bank_header(1, False)[:16])
    elif mode == 'damaged_header':
        put(0, 0, bank_header(1, True, damaged=True))
        put(0, first, record(BRGE, 1, struct.pack('<Q', 5)))
    elif mode != 'virgin':
        put(0, 0, bank_header(1, True))
        offset = first
        values = [(BRGE, struct.pack('<Q', 5)), (UGLW, b'\x01')]
        if mode == 'corrupt_record':
            values.append((BUZZ, b'\x01'))
        for sequence, (key, value) in enumerate(values, 1):
            data = record(key, sequence, value, bad_value=mode == 'corrupt_record' and key == UGLW)
            put(0, offset, data)
            offset += len(data)
        if mode == 'interrupted_compaction':
            put(1, 0, bank_header(2, False)[:16])
        elif mode == 'torn_append':  # power lost after the first unit of the next record
            put(0, offset, record(BUZZ, 3, b'\x01')[:WIDTH])
    return bytes(banks[0] + banks[1])


STUB_MAIN = r'''
#pragma once
#include <stdint.h>
#define __get_IPSR() 0U
'''
STUB_TX = r'''
#pragma once
#include <stdint.h>
typedef unsigned UINT; typedef unsigned long ULONG; typedef void VOID;
typedef struct { UINT locked; } TX_MUTEX;
#define TX_NULL ((void *)0)
#define TX_SUCCESS 0U
#define TX_NO_WAIT 0U
#define TX_WAIT_FOREVER 0xffffffffUL
#define TX_INHERIT 1U
#define TX_CALLER_ERROR 17U
#define TX_NOT_AVAILABLE ((UINT)0x1d)
#define TX_WAIT_ABORTED ((UINT)0x1a)
UINT tx_mutex_create(TX_MUTEX *, const char *, UINT); UINT tx_mutex_get(TX_MUTEX *, ULONG); UINT tx_mutex_put(TX_MUTEX *);
void *tx_thread_identify(void);
'''

HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "persistent_store.c"
#include "launchcore/storage.h"
#if STORE_DIAG
#define BOOT_HEALTH ((unsigned)g_persistent_store_boot_health)
#define REPAIRS ((unsigned)g_persistent_store_repairs)
#define CLEAR_DIAG() (g_persistent_store_boot_health = 0, g_persistent_store_repairs = 0)
#else /* a store without the boot diagnostics (the fail-first run) */
#define BOOT_HEALTH 0u
#define REPAIRS 0u
#define CLEAR_DIAG() ((void)0)
#endif
enum { STORE = 2 * BANK_SIZE, UNIT = UNIT_SIZE, BASE = STORE_BASE };
static uint8_t disk[STORE];
static long cut_at = -1, events, erases, read_bytes; static int dead;
void *tx_thread_identify(void) { return TX_NULL; }
UINT tx_mutex_create(TX_MUTEX *m, const char *n, UINT i) { (void)m; (void)n; (void)i; return TX_SUCCESS; }
UINT tx_mutex_get(TX_MUTEX *m, ULONG w) { (void)m; (void)w; return TX_SUCCESS; }
UINT tx_mutex_put(TX_MUTEX *m) { (void)m; return TX_SUCCESS; }
/* One power cut: the event in progress is half done, nothing after it happens. */
static int cut(void) { if (dead) return 1; if (events++ == cut_at) { dead = 1; return 2; } return 0; }
static const launchcore_storage_layout_t layout = {.persistent_data_base = BASE, .persistent_data_size = STORE,
    .persistent_data_erase_size = BANK_SIZE, .persistent_data_write_size = UNIT};
static launchcore_storage_status_t media_init(void) { return LAUNCHCORE_STORAGE_OK; }
static const launchcore_storage_layout_t *media_layout(void) { return &layout; }
static int inside(uint32_t a, uint32_t n) { return a >= BASE && n <= STORE && a - BASE <= STORE - n; }
static launchcore_storage_status_t media_read(uint32_t a, void *p, uint32_t n)
{ if (!p || !inside(a, n)) return LAUNCHCORE_STORAGE_ERR_RANGE; read_bytes += n; memcpy(p, disk + (a - BASE), n); return LAUNCHCORE_STORAGE_OK; }
static launchcore_storage_status_t media_erase(uint32_t a, uint32_t n)
{
    if (!n || (a - BASE) % BANK_SIZE || n % BANK_SIZE || !inside(a, n)) return LAUNCHCORE_STORAGE_ERR_RANGE;
    for (uint32_t s = 0; s < n; s += BANK_SIZE) {
        const int c = cut();
        if (c == 1) return LAUNCHCORE_STORAGE_ERR_ERASE;
        ++erases; /* a cut erase leaves its first or its last half erased */
        memset(disk + (a - BASE) + s + (c == 2 && (cut_at & 1) ? BANK_SIZE / 2 : 0), 0xFF, c == 2 ? BANK_SIZE / 2 : BANK_SIZE);
        if (c) return LAUNCHCORE_STORAGE_ERR_ERASE;
    }
    return LAUNCHCORE_STORAGE_OK;
}
/* Programming in units as in Bootloader/storage_internal_flash.c, bits only clear. */
static launchcore_storage_status_t media_write(uint32_t a, const void *p, uint32_t n)
{
    if (!p || !n || ((a - BASE) & (UNIT - 1u)) || !inside(a, n)) return LAUNCHCORE_STORAGE_ERR_RANGE;
    const uint8_t *src = p; uint8_t *dst = disk + (a - BASE);
    for (uint32_t o = 0; o < n; o += UNIT) {
        uint8_t unit[UNIT]; memset(unit, 0xFF, UNIT); memcpy(unit, src + o, n - o > UNIT ? UNIT : n - o);
        static const uint8_t erased[UNIT] = {[0 ... UNIT - 1] = 0xFF}, zero[UNIT];
        if (memcmp(dst + o, erased, UNIT) && memcmp(unit, zero, UNIT)) return LAUNCHCORE_STORAGE_ERR_WRITE; /* not erased */
        const int c = cut();
        if (c == 1) return LAUNCHCORE_STORAGE_ERR_WRITE;
        for (unsigned i = 0; i < (c == 2 ? UNIT / 2u : UNIT); ++i) dst[o + i] &= unit[i];
        if (c) return LAUNCHCORE_STORAGE_ERR_WRITE;
    }
    return memcmp(dst, src, n) ? LAUNCHCORE_STORAGE_ERR_VERIFY : LAUNCHCORE_STORAGE_OK;
}
const launchcore_storage_driver_t launchcore_board_storage_driver = {.init = media_init, .erase = media_erase,
    .write = media_write, .read = media_read, .layout = media_layout};

/* A restart: every RAM state of the store owner starts again. */
static launchcore_persist_status_t boot(void)
{
    phase = 0; controls_ready = false; commissioning_hold = false; ownership_faulted = false;
    commissioning_complete = 0; g_persistent_store_errors = 0; CLEAR_DIAG();
    return persistent_store_boot_begin();
}
static uint64_t get64(uint32_t key)
{
    uint8_t v[8]; size_t n = sizeof v;
    if (persistent_store_get(key, v, &n) != LAUNCHCORE_PERSIST_OK || n != 8) return 0;
    return decode(v);
}
static int get8(uint32_t key)
{
    uint8_t v[1]; size_t n = sizeof v;
    return persistent_store_get(key, v, &n) == LAUNCHCORE_PERSIST_OK && n == 1 ? v[0] : -1;
}
static void load(const char *path)
{
    FILE *f = fopen(path, "rb"); assert(f && fread(disk, 1, STORE, f) == STORE); fclose(f);
}

/* One state on disk at boot: ready, values kept, a new write works. */
static int state(const char *mode, const char *path)
{
    load(path);
    events = erases = read_bytes = 0;
    const launchcore_persist_status_t status = boot();
    const int ready = persistent_store_controls_ready();
    printf("%s: boot %d ready %d errors %u health %u repairs %u; boot cost %ld bytes read, %ld units programmed, %ld erases\n",
        mode, (int)status, ready, (unsigned)g_persistent_store_errors, BOOT_HEALTH, REPAIRS,
        read_bytes, events - erases, erases);
    if (status != LAUNCHCORE_PERSIST_OK || !ready || g_persistent_store_errors) return 1;
    const uint64_t identity = get64(UINT32_C(0x42524745));
    if (!strcmp(mode, "virgin") || !strcmp(mode, "interrupted_provisioning")) assert(identity == 1);
    else { assert(identity == 5); assert(get8(UINT32_C(0x55474C57)) == 1); }
    assert(get8(UINT32_C(0x42555A5A)) == -1); /* the torn value never appears */
    const uint8_t on = 1; assert(persistent_store_set(UINT32_C(0x42555A5A), &on, 1) == LAUNCHCORE_PERSIST_OK);
    assert(get8(UINT32_C(0x42555A5A)) == 1 && persistent_store_controls_ready());
    printf("%s: ready, committed values kept, writable PASS\n", mode);
    return 0;
}

/* Damage no interrupted write leaves: refused, unchanged, reason kept. */
static int refused(const char *mode, const char *path)
{
    load(path);
    static uint8_t before[STORE]; memcpy(before, disk, STORE);
    const launchcore_persist_status_t status = boot();
    printf("%s: boot %d ready %d errors %u health %u repairs %u\n", mode, (int)status, persistent_store_controls_ready(),
        (unsigned)g_persistent_store_errors, BOOT_HEALTH, REPAIRS);
    assert(status == LAUNCHCORE_PERSIST_CORRUPT && !persistent_store_controls_ready() && !persistent_store_recovery_ready());
    assert(g_persistent_store_errors > 0 && (!STORE_DIAG || BOOT_HEALTH == LAUNCHCORE_PERSIST_HEALTH_CORRUPT));
    assert(REPAIRS == 0 && !memcmp(before, disk, STORE));
    const uint8_t on = 1; assert(persistent_store_set(UINT32_C(0x42555A5A), &on, 1) != LAUNCHCORE_PERSIST_OK);
    assert(!memcmp(before, disk, STORE));
    printf("%s: refused, unchanged, reason kept PASS\n", mode);
    return 0;
}

/* A run of two lives: boot, count the boot like board_recovery_boot.c, then
 * writes of one ordinary key (UGLW, a one-byte setting). Tracks the last value each write reported stored. */
static uint8_t snapshot[STORE]; static int snap_glow = -1; static uint64_t snap_identity;

static void life(int writes, uint64_t *identity, int *glow)
{
    if (boot() != LAUNCHCORE_PERSIST_OK || !persistent_store_controls_ready()) return;
    *identity = get64(UINT32_C(0x42524745)); uint8_t v[8]; commission_write64(v, *identity + 1U);
    if (persistent_store_set(UINT32_C(0x42524745), v, 8) == LAUNCHCORE_PERSIST_OK) ++*identity;
    for (int i = 0; i < writes && !dead; ++i) {
        const uint8_t g = (uint8_t)(*glow + 1);
        if (persistent_store_set(UINT32_C(0x55474C57), &g, 1) == LAUNCHCORE_PERSIST_OK) *glow = g;
    }
}
static void start(int used, uint64_t *identity, int *glow)
{
    if (used) { memcpy(disk, snapshot, STORE); *glow = snap_glow; *identity = snap_identity; }
    else { memset(disk, 0xFF, STORE); *glow = -1; *identity = 0; }
}
/* The boot after a cut: ready, the last committed values (or the one being
 * written), a new write works. */
static int checked_boot(uint64_t identity, int glow)
{
    const launchcore_persist_status_t status = boot();
    if (status != LAUNCHCORE_PERSIST_OK || !persistent_store_controls_ready()) return 0;
    const uint64_t now = get64(UINT32_C(0x42524745)); const int g = get8(UINT32_C(0x55474C57));
    assert(now != 0 && now >= identity && now <= identity + 1U);
    assert(glow < 0 ? g == -1 || g == 0 : g == glow || g == (uint8_t)(glow + 1));
    const uint8_t on = 1; assert(persistent_store_set(UINT32_C(0x42555A5A), &on, 1) == LAUNCHCORE_PERSIST_OK);
    return 1;
}
/* Power cut at each program unit and erase in turn, then at each one of the
 * repair at the next start; the boot after must be ready, keep the last
 * committed values and accept a new write. */
static uint8_t cut_disk[STORE];
static unsigned sweep(const char *name, int used, int writes)
{
    uint64_t identity; int glow; unsigned failed = 0, repaired = 0; long nested = 0;
    start(used, &identity, &glow); events = 0; erases = 0; dead = 0; cut_at = -1;
    life(writes, &identity, &glow); life(writes, &identity, &glow);
    const long total = events;
    assert(!used || erases > 0); /* the run compacts the journal */
    for (long p = 0; p < total; ++p) {
        start(used, &identity, &glow); events = 0; dead = 0; cut_at = p;
        life(writes, &identity, &glow); if (!dead) life(writes, &identity, &glow);
        assert(dead); dead = 0; cut_at = -1;
        memcpy(cut_disk, disk, STORE);
        events = 0; (void)boot(); /* count the repair's own program units and erases */
        const long repair_events = events;
        for (long q = 0; q < repair_events; ++q, ++nested) {
            memcpy(disk, cut_disk, STORE); events = 0; dead = 0; cut_at = q;
            (void)boot(); /* power cut again, during the repair */
            dead = 0; cut_at = -1;
            if (!checked_boot(identity, glow)) ++failed;
        }
        memcpy(disk, cut_disk, STORE); events = 0; dead = 0; cut_at = -1;
        const int ready = checked_boot(identity, glow);
        if (REPAIRS) ++repaired;
        if (!ready) ++failed;
    }
    printf("%s: power cut at each of %ld program units and erases and at each of %ld during the repair after: "
        "%u boots refused, %u repaired\n", name, total, nested, failed, repaired);
    return failed;
}
static int cuts(void)
{
    memset(disk, 0xFF, STORE); dead = 0; cut_at = -1; snap_glow = -1;
    assert(boot() == LAUNCHCORE_PERSIST_OK);
    for (int i = 0; i < 240; ++i) { const uint8_t g = (uint8_t)(snap_glow + 1);
        assert(persistent_store_set(UINT32_C(0x55474C57), &g, 1) == LAUNCHCORE_PERSIST_OK); snap_glow = g; }
    snap_identity = get64(UINT32_C(0x42524745)); memcpy(snapshot, disk, STORE);
    const unsigned failed = sweep("first boots of a new part", 0, 8) + sweep("full journal, compaction", 1, 20);
    if (failed) return 1;
    puts("power cut at every write: next boot ready, last committed values kept PASS");
    return 0;
}

int main(int argc, char **argv)
{
    if (!strcmp(argv[1], "cuts")) return cuts();
    assert(argc == 4);
    return !strcmp(argv[1], "refuse") ? refused(argv[2], argv[3]) : state(argv[2], argv[3]);
}
'''


class StorePowerLossTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        lc = configured_dependency_source(ROOT, 'sedslaunchcore', 'SDK_FREE_LAUNCHCORE_SOURCE')
        cls.tmp = tempfile.TemporaryDirectory()
        d = Path(cls.tmp.name)
        (d / 'harness.c').write_text(HARNESS)
        (d / 'stubs').mkdir()
        (d / 'stubs/main.h').write_text(STUB_MAIN)
        (d / 'stubs/tx_api.h').write_text(STUB_TX)
        diag = int('g_persistent_store_repairs' in (ROOT / 'Core/Src/persistent_store.c').read_text())
        cls.exe = d / 'harness'
        subprocess.run(['cc', '-std=c17', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-unused-function',
                        '-fsanitize=address,undefined', '-fno-sanitize-recover=all', f'-DBANK_SIZE={BANK}',
                        f'-DUNIT_SIZE={WIDTH}', f'-DSTORE_BASE={BASE}u', f'-DSTORE_DIAG={diag}',
                        '-I' + str(d / 'stubs'), '-I' + str(ROOT / 'Core/Inc'),
                        '-I' + str(ROOT / 'Core/Src'), '-I' + str(lc / 'bootloader/include'),
                        str(d / 'harness.c'), str(lc / 'bootloader/src/storage.c'),
                        str(lc / 'bootloader/src/persist.c'), str(lc / 'bootloader/src/crc32.c'),
                        '-o', str(cls.exe)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_mode(self, verb, mode):
        image = Path(self.tmp.name) / (mode + '.bin')
        image.write_bytes(store_image(mode))
        return subprocess.run([str(self.exe), verb, mode, str(image)], capture_output=True, text=True)

    def test_power_loss_states_boot_ready(self):
        for mode in ('virgin', 'interrupted_provisioning', 'interrupted_compaction', 'torn_append'):
            with self.subTest(mode=mode):
                result = self.run_mode('accept', mode)
                print(result.stdout, end='')
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_damage_not_from_a_write_is_refused(self):
        for mode in ('corrupt_record', 'damaged_header'):
            with self.subTest(mode=mode):
                result = self.run_mode('refuse', mode)
                print(result.stdout, end='')
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_power_cut_at_every_write(self):
        result = subprocess.run([str(self.exe), 'cuts'], capture_output=True, text=True)
        print(result.stdout, end='')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_boot_repairs_before_the_strict_checks(self):
        source = (ROOT / 'Core/Src/persistent_store.c').read_text()
        inspect = source[source.index('static launchcore_persist_status_t inspect(void)'):]
        inspect = inspect[:inspect.index('\n}\n')]
        self.assertIn('launchcore_persist_repair_interrupted_strict(&info', inspect)
        self.assertIn('phase == 1U', inspect)  # exclusive boot only, never at runtime
        boot = source[source.index('launchcore_persist_status_t persistent_store_boot_begin(void)'):]
        self.assertLess(boot.index('persistent_store_init()'), boot.index('validate_controls()'))


if __name__ == '__main__':
    unittest.main()
