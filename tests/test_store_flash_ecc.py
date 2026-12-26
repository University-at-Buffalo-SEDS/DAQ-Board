"""A store quadword that fails the flash ECC check is damage, never a hang.

A power loss while the STM32U585 programs a 16-byte flash word can leave one
whose ECC no longer matches. Reading it sets FLASH_ECCR.ECCD and raises NMI;
before this was handled the NMI handler looped forever, and the store is read
before the watchdog starts, so nothing ended that. This test compiles the
production Bootloader/storage_internal_flash.c (application build, with
BOARD_STORE_ECC_READS) and the production NMI_Handler (Core/Src/stm32u5xx_it.c)
over a model of the flash ECC:

- flags that record a new error only while both are clear, write 1 to clear,
  and the failing quadword as BK_ECC plus its byte offset in the bank;
- a read buffer of one quadword (a quadword still in it is not checked again);
- an NMI taken at the load, at the next barrier, a few accesses later, only
  after the read ended, or never;
- an interrupt after each read whose code fetch the ECC corrected (ECCC).

The production persistent_store.c then boots over the LaunchCore journal on
that flash: the three states a power loss inside a write leaves, each with an
ECC double error in the quadword the power loss cut off, boot ready with every
committed value kept; an erased quadword with one programmed bit (corrected) is
removed by the repair; a double error inside committed data is refused, the
store unchanged, without a hang; a double error reported at an address in
another format is still damage, and counted. NMIs that are not store faults
reset the board unless the IWDG runs (start command given, also when its setup
timed out, or started by the option bytes) and the board started less than
30 s ago.

It does not prove the real U5 timing, the ADDR_ECC format or that the ICACHE
skips the non-cacheable store; the bench checks in README.md do.
"""
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

from native_sdk import configured_dependency_source
from test_store_power_loss import BANK, BASE, BUZZ, HARNESS, STUB_MAIN, STUB_TX, WIDTH, record, store_image

ROOT = Path(__file__).resolve().parents[1]
DOUBLE, CORRECTED = 1, 2

HAL = r'''
#pragma once
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef struct { uint32_t TypeErase, Banks, Page, NbPages; } FLASH_EraseInitTypeDef;
typedef struct { uint32_t ECCR, OPTR; } FLASH_TypeDef;
extern FLASH_TypeDef model_flash;
#define FLASH (&model_flash)
#define FLASH_BASE 0x08000000UL
#define FLASH_BANK_SIZE 0x00100000UL
#define FLASH_PAGE_SIZE 0x2000U
#define FLASH_BANK_1 1U
#define FLASH_BANK_2 2U
#define FLASH_TYPEERASE_PAGES 2U
#define FLASH_TYPEPROGRAM_QUADWORD 1U
#define FLASH_ECCR_ADDR_ECC 0x000FFFFFUL
#define FLASH_ECCR_BK_ECC (1UL << 21)
#define FLASH_ECCR_SYSF_ECC (1UL << 22)
#define FLASH_ECCR_ECCIE (1UL << 24)
#define FLASH_ECCR_ECCC (1UL << 30)
#define FLASH_ECCR_ECCD (1UL << 31)
#define FLASH_OPTR_IWDG_SW (1UL << 16)
#define __NOP() ((void)0)
static inline HAL_StatusTypeDef HAL_FLASH_Unlock(void) { return HAL_OK; }
static inline HAL_StatusTypeDef HAL_FLASH_Lock(void) { return HAL_OK; }
static inline HAL_StatusTypeDef HAL_ICACHE_Invalidate(void) { return HAL_OK; }
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *bad);
uint32_t __get_PRIMASK(void); void __disable_irq(void); void __set_PRIMASK(uint32_t m);
void __DSB(void); void __ISB(void);
uint32_t HAL_GetTick(void); void NVIC_SystemReset(void);
uint32_t model_load32(uint32_t a); void model_copy(void *d, uint32_t a, uint32_t n);
int model_cmp(uint32_t a, const void *d, uint32_t n); int model_program(uint32_t a, const uint32_t words[4]);
uint32_t model_read_ECCR(void); void model_write_ECCR(uint32_t v);
void model_blink(void);
'''

# The store: one kind per 16-byte quadword (1 fails the check, 2 is corrected).
MODEL = r'''
#include <setjmp.h>
#include <stdio.h>
#include "stm32u5xx_hal.h"
#include "board_config.h"
FLASH_TypeDef model_flash;
volatile uint32_t g_watchdog_running;
jmp_buf model_end; unsigned model_nmis, model_irq_runs;
uint8_t model_cells[BOARD_PERSIST_SIZE], model_kind[BOARD_PERSIST_SIZE / 16u];
int model_nmi_mode; /* 0 at the load, 1 next barrier, 2 three accesses later, 3 never, 4 after the read */
int model_foreign;  /* 1: system flash fails during a store read; 3: ADDR_ECC as a quadword index, not a byte offset */
uint32_t model_tick;
static uint32_t buffered = UINT32_MAX, irq_off, loads; static int pending, delay;
void NMI_Handler(void);
void model_blink(void) { longjmp(model_end, 3); }
void NVIC_SystemReset(void) { longjmp(model_end, 4); }
uint32_t HAL_GetTick(void) { return model_tick; }
static void take_nmi(void) { pending = 0; ++model_nmis; NMI_Handler(); }
static void tick(void) { if (pending && model_nmi_mode == 2 && --delay == 0) take_nmi(); }
static void raise_nmi(void)
{
    if (model_nmi_mode == 0) take_nmi(); else if (model_nmi_mode != 3) { pending = 1; delay = 3; }
}
/* RM0456 FLASH_ECCR: BK_ECC for bank 2, ADDR_ECC the byte offset in the bank. */
static uint32_t ecc_where(uint32_t a)
{
    const uint32_t offset = a - FLASH_BASE;
    return (offset >= FLASH_BANK_SIZE ? FLASH_ECCR_BK_ECC : 0u) | (offset % FLASH_BANK_SIZE);
}
#define CODE_WORD 0x08010000u /* a program quadword in bank 1 */
void model_reset(int mode) { model_flash.ECCR = 0; model_flash.OPTR = FLASH_OPTR_IWDG_SW; /* software IWDG */ buffered = UINT32_MAX; pending = 0; model_nmi_mode = mode; model_nmis = 0; loads = 0; }
void __DSB(void) { if (pending && model_nmi_mode == 1) take_nmi(); tick(); }
void __ISB(void) { __DSB(); }
uint32_t __get_PRIMASK(void) { return irq_off; }
void __disable_irq(void) { irq_off = 1; }
static int flags_clear(void) { return !(model_flash.ECCR & (FLASH_ECCR_ECCC | FLASH_ECCR_ECCD)); }
void __set_PRIMASK(uint32_t m)
{
    if (pending) take_nmi(); /* any NMI of the read is taken before the reader goes on */
    irq_off = m;
    if (!m) { /* an interrupt runs; the ECC corrected one of its code fetches */
        if (flags_clear()) model_flash.ECCR |= FLASH_ECCR_ECCC | ecc_where(CODE_WORD);
        ++model_irq_runs;
    }
}
uint32_t model_read_ECCR(void) { tick(); return model_flash.ECCR; }
void model_write_ECCR(uint32_t v)
{
    tick();
    model_flash.ECCR = (model_flash.ECCR & ~(v & (FLASH_ECCR_ECCC | FLASH_ECCR_ECCD)) & ~FLASH_ECCR_ECCIE) | (v & FLASH_ECCR_ECCIE);
    if (flags_clear()) model_flash.ECCR &= FLASH_ECCR_ECCIE; /* the address only with a flag */
}
static int in_store(uint32_t a) { return a >= BOARD_PERSIST_BASE && a - BOARD_PERSIST_BASE < BOARD_PERSIST_SIZE; }
uint32_t model_load32(uint32_t a)
{
    assert((a & 3u) == 0u && in_store(a));
    if (pending) { if (model_nmi_mode == 1) take_nmi(); else tick(); }
    ++loads;
    if (model_foreign == 1 && loads == 10 && flags_clear()) {
        model_flash.ECCR |= FLASH_ECCR_ECCD | FLASH_ECCR_SYSF_ECC | 0x10u; raise_nmi();
    }
    const uint32_t q = (a - BOARD_PERSIST_BASE) / 16u;
    if (q != buffered) {
        buffered = q;
        const uint8_t k = model_kind[q];
        const uint32_t at = BOARD_PERSIST_BASE + q * 16u;
        if (k && flags_clear()) {
            const uint32_t where = model_foreign == 3 && k == 1 ? FLASH_ECCR_BK_ECC | ((at - FLASH_BASE - FLASH_BANK_SIZE) >> 4) : ecc_where(at);
            model_flash.ECCR |= (k == 1 ? FLASH_ECCR_ECCD : FLASH_ECCR_ECCC) | where;
            if (k == 1) raise_nmi();
        }
    }
    uint32_t v; memcpy(&v, model_cells + (a - BOARD_PERSIST_BASE), 4); return v;
}
void model_copy(void *d, uint32_t a, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i) { const uint32_t w = model_load32((a + i) & ~3u); ((uint8_t *)d)[i] = (uint8_t)(w >> (8u * ((a + i) & 3u))); }
}
int model_cmp(uint32_t a, const void *d, uint32_t n)
{
    static uint8_t back[BOARD_PERSIST_SIZE]; assert(n <= sizeof back); model_copy(back, a, n); return memcmp(back, d, n);
}
/* A quadword that is not erased (also one that only reads erased) cannot be programmed. */
int model_program(uint32_t a, const uint32_t words[4])
{
    if (!in_store(a) || (a & 15u)) return HAL_ERROR;
    const uint32_t q = (a - BOARD_PERSIST_BASE) / 16u;
    for (unsigned i = 0; i < 16u; ++i) if (model_cells[q * 16u + i] != 0xFF) return HAL_ERROR;
    if (model_kind[q]) return HAL_ERROR;
    memcpy(model_cells + q * 16u, words, 16); if (buffered == q) buffered = UINT32_MAX; return HAL_OK;
}
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *bad)
{
    *bad = 0xFFFFFFFFu;
    const uint32_t a = FLASH_BASE + (e->Banks == FLASH_BANK_2 ? FLASH_BANK_SIZE : 0u) + e->Page * FLASH_PAGE_SIZE;
    if (e->NbPages != 1u || !in_store(a)) return HAL_ERROR;
    memset(model_cells + (a - BOARD_PERSIST_BASE), 0xFF, FLASH_PAGE_SIZE);
    memset(model_kind + (a - BOARD_PERSIST_BASE) / 16u, 0, FLASH_PAGE_SIZE / 16u);
    buffered = UINT32_MAX; return HAL_OK;
}
'''

HANDLER_TESTS = r'''
int handler_tests(void);
int handler_tests(void)
{
    int r;
    model_reset(0);
    /* Not a store fault, IWDG off (cold start, before board_watchdog_start, --no-watchdog): reset. */
    g_watchdog_running = 0; model_flash.OPTR = FLASH_OPTR_IWDG_SW; model_tick = 0;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 10; }
    if (r != 4) { puts("NMI before the watchdog does not reset (dead until power cycle)"); return 11; }
    /* The IWDG setup timed out (g_watchdog_started stays 0) but the start command was given:
     * the IWDG runs, so soon after the start wait for it. */
    g_watchdog_running = 1; model_tick = 29999;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 12; }
    if (r != 3) { puts("NMI right after the start with the IWDG running resets at once (fast loop)"); return 13; }
    /* Later: reset at once. */
    model_tick = 30000;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 14; }
    if (r != 4) return 15;
    /* Option bytes start the IWDG in hardware (IWDG_SW clear): it runs from reset. */
    g_watchdog_running = 0; model_flash.OPTR = 0; model_tick = 0;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 16; }
    if (r != 3) { puts("hardware watchdog running, NMI reset at once"); return 17; }
    model_flash.OPTR = FLASH_OPTR_IWDG_SW;
    puts("NMI that is not a store fault: reset while the IWDG is off or after 30 s, else IWDG PASS");
#if HAVE_ECC
    /* During a store read a user-flash double error is store damage, whatever address it
     * reports; the mismatch is counted. */
    model_tick = 0;
    store_read = 1U; store_addr = BOARD_PERSIST_BASE + 0x100u;
    model_flash.ECCR = FLASH_ECCR_ECCD | ecc_where(CODE_WORD);
    const uint32_t mismatches = g_store_ecc_addr_mismatch;
    if ((r = setjmp(model_end)) == 0) {
        NMI_Handler();
        if (model_flash.ECCR & FLASH_ECCR_ECCD) return 18;
        if (g_store_ecc_detection != (FLASH_ECCR_ECCD | ecc_where(CODE_WORD))) return 19;
        if (g_store_ecc_addr_mismatch != mismatches + 1u) return 20;
    } else { puts("store double error at another address reset the board"); return 21; }
    model_flash.ECCR = FLASH_ECCR_ECCD | ecc_where(BOARD_PERSIST_BASE + 0x100u);
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); if (g_store_ecc_addr_mismatch != mismatches + 1u) return 22; } else return 23;
    /* System flash during a store read: foreign. */
    model_flash.ECCR = FLASH_ECCR_ECCD | FLASH_ECCR_SYSF_ECC | 0x10u;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 24; }
    if (r != 4) { puts("system-flash double error taken as store damage"); return 25; }
    store_read = 0U; store_ecc = false; model_flash.ECCR = 0;
    /* The late NMI of a fault the reader already counted: recognised once. */
    store_late = 1U;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); if (store_late) return 26; } else return 27;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 28; }
    if (r != 4) return 29;
    /* A store read whose NMI never comes leaves no late flag behind. */
    {
        uint32_t w[4];
        model_reset(3); model_kind[4] = 1;
        store_quad(BOARD_PERSIST_BASE + 64u, w);
        model_kind[4] = 0;
        if (w[0] | w[1] | w[2] | w[3]) return 30;
        if ((r = setjmp(model_end)) == 0) { NMI_Handler(); puts("foreign NMI after a store read swallowed"); return 31; }
        if (r != 4) return 32;
    }
    puts("store read: user-flash double errors are damage, a late NMI is recognised once, never later PASS");
#endif
    return 0;
}
'''

STORE_MAIN = r'''
int handler_tests(void);
extern jmp_buf model_end; extern unsigned model_nmis, model_irq_runs;
extern uint8_t model_cells[], model_kind[]; extern int model_foreign;
void model_reset(int mode);
__attribute__((weak)) volatile uint32_t g_store_ecc_faults;
__attribute__((weak)) volatile uint32_t g_store_ecc_addr_mismatch;
static int run(const char *expect, const char *image, const char *kinds, int mode)
{
    FILE *f = fopen(image, "rb"); assert(f && fread(model_cells, 1, STORE, f) == STORE); fclose(f);
    f = fopen(kinds, "rb"); assert(f && fread(model_kind, 1, STORE / UNIT, f) == STORE / UNIT); fclose(f);
    model_reset(mode);
    static uint8_t before[STORE]; memcpy(before, model_cells, STORE);
    switch (setjmp(model_end)) {
    case 0: break;
    case 3: printf("NMI handler loops (board dead until the IWDG, if running), %u NMIs\n", model_nmis); return 3;
    default: printf("NMI handler reset the board, %u NMIs\n", model_nmis); return 4;
    }
    const launchcore_persist_status_t status = boot();
    const int ready = persistent_store_controls_ready();
    printf("boot %d ready %d health %u repairs %u ecc_faults %u addr_mismatch %u nmis %u irq runs %u: ", (int)status, ready,
        BOOT_HEALTH, REPAIRS, (unsigned)g_store_ecc_faults, (unsigned)g_store_ecc_addr_mismatch, model_nmis, model_irq_runs);
    if (!strcmp(expect, "refuse")) {
        assert(status == LAUNCHCORE_PERSIST_CORRUPT && !ready && !memcmp(before, model_cells, STORE));
        puts("refused, unchanged, no hang PASS"); return 0;
    }
    if (status != LAUNCHCORE_PERSIST_OK || !ready) { puts("store refused"); return 1; }
    const uint64_t identity = get64(UINT32_C(0x42524745));
    if (!strcmp(expect, "virgin")) assert(identity == 1);
    else { assert(identity == 5); assert(get8(UINT32_C(0x55474C57)) == 1); }
    assert(get8(UINT32_C(0x42555A5A)) == -1);
    const uint8_t on = 1;
    if (persistent_store_set(UINT32_C(0x42555A5A), &on, 1) != LAUNCHCORE_PERSIST_OK) { puts("next write failed"); return 1; }
    assert(get8(UINT32_C(0x42555A5A)) == 1 && persistent_store_controls_ready());
    puts("boot continued, committed values kept, writable PASS");
    return 0;
}
int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "handler")) return handler_tests();
    assert(argc == 5 || argc == 6);
    model_foreign = argc == 6 ? atoi(argv[5]) : 0;
    return run(argv[1], argv[2], argv[3], atoi(argv[4]));
}
'''


def function(text, name):
    """The full definition of `name` in a C source."""
    start = re.search(r'^[^\n;{}]*\b' + re.escape(name) + r'\s*\([^;{]*\)\s*\{', text, re.M).start()
    depth, i = 0, text.index('{', start)
    while True:
        depth += {'{': 1, '}': -1}.get(text[i], 0)
        i += 1
        if depth == 0:
            return text[start:i]


def driver_source():
    text = (ROOT / 'Bootloader/storage_internal_flash.c').read_text()
    text = text.replace('return *(const volatile uint32_t *)(uintptr_t)a;', 'return model_load32(a);')
    text = text.replace('memcpy(data,(const void *)(uintptr_t)a,n)', 'model_copy(data,a,n)')
    text = text.replace('memcmp((const void *)(uintptr_t)a, data, n)', 'model_cmp(a, data, n)')
    text = text.replace('memcmp((const void *)(uintptr_t)a,data,n)', 'model_cmp(a,data,n)')
    text = text.replace('HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD,a+o,(uint32_t)(uintptr_t)words)', 'model_program(a+o,words)')
    text = re.sub(r'FLASH->ECCR = ([^;]*);', r'model_write_ECCR(\1);', text)
    return text.replace('FLASH->ECCR', 'model_read_ECCR()')


def handler_source():
    text = (ROOT / 'Core/Src/stm32u5xx_it.c').read_text().replace('\r\n', '\n')
    handler = function(text, 'void NMI_Handler')
    return re.sub(r'while\s*\(1\)\s*\{\s*\}', 'model_blink();', handler)


class StoreFlashEccTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        lc = configured_dependency_source(ROOT, 'sedslaunchcore', 'SDK_FREE_LAUNCHCORE_SOURCE')
        cls.tmp = tempfile.TemporaryDirectory()
        d = Path(cls.tmp.name)
        (d / 'stubs').mkdir()
        (d / 'stubs/stm32u5xx_hal.h').write_text(HAL)
        (d / 'stubs/main.h').write_text(STUB_MAIN)
        (d / 'stubs/tx_api.h').write_text(STUB_TX)
        driver = driver_source()
        ecc = int('bool storage_ecc_fault(void)' in driver)
        (d / 'flash.c').write_text(MODEL + driver + '\nbool storage_ecc_fault(void);\n'
                                   + handler_source() + f'\n#define HAVE_ECC {ecc}\n' + HANDLER_TESTS)
        store = HARNESS[:HARNESS.index('int main(int argc')]
        # The store harness keeps its media driver; the production flash driver replaces it here.
        store = store.replace('const launchcore_storage_driver_t launchcore_board_storage_driver =',
                              'static const launchcore_storage_driver_t unused_media_driver =')
        (d / 'store.c').write_text('#include <setjmp.h>\n' + store + STORE_MAIN)
        diag = int('g_persistent_store_repairs' in (ROOT / 'Core/Src/persistent_store.c').read_text())
        flags = ['-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-unused-function',
                 '-Wno-unused-const-variable', '-fsanitize=address,undefined', '-fno-sanitize-recover=all']
        cls.exe = d / 'ecc'
        subprocess.run(['cc', *flags, '-DBOARD_STORE_ECC_READS=1', '-I' + str(d / 'stubs'), '-I' + str(ROOT / 'Bootloader'),
                        '-I' + str(lc / 'bootloader/include'), '-c', str(d / 'flash.c'), '-o', str(d / 'flash.o')],
                       check=True)
        subprocess.run(['cc', *flags, f'-DBANK_SIZE={BANK}', f'-DUNIT_SIZE={WIDTH}', f'-DSTORE_BASE={BASE}u',
                        f'-DSTORE_DIAG={diag}', '-I' + str(d / 'stubs'), '-I' + str(ROOT / 'Core/Inc'),
                        '-I' + str(ROOT / 'Core/Src'), '-I' + str(lc / 'bootloader/include'),
                        str(d / 'store.c'), str(d / 'flash.o'), str(lc / 'bootloader/src/storage.c'),
                        str(lc / 'bootloader/src/persist.c'), str(lc / 'bootloader/src/crc32.c'),
                        '-o', str(cls.exe)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_case(self, name, mode, damage, expect, foreign=0):
        if mode == 'healthy':  # BRGE=5 and UGLW=1, nothing torn
            image = bytearray(store_image('torn_append'))
            image[self.torn():self.torn() + WIDTH] = b'\xff' * WIDTH
        else:
            image = bytearray(store_image(mode))
        kinds = bytearray(len(image) // WIDTH)
        for offset, kind in damage:
            kinds[offset // WIDTH] = kind
            if kind == CORRECTED:
                image[offset:offset + WIDTH] = b'\xff' * WIDTH
            elif image[offset:offset + WIDTH] == b'\xff' * WIDTH:
                image[offset:offset + WIDTH] = bytes(range(WIDTH))  # half-programmed junk
        d = Path(self.tmp.name)
        (d / 'image.bin').write_bytes(image)
        (d / 'kinds.bin').write_bytes(kinds)
        out = {}
        for nmi in (0, 1, 2, 3, 4):
            with self.subTest(case=name, nmi_timing=nmi):
                result = subprocess.run([str(self.exe), expect, str(d / 'image.bin'), str(d / 'kinds.bin'), str(nmi),
                                         str(foreign)], capture_output=True, text=True, timeout=120)
                print(f'{name} (NMI timing {nmi}): {result.stdout.strip()}')
                out[nmi] = result
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return out

    @staticmethod
    def torn():
        """Offset of the quadword a power loss cut off in the torn_append image."""
        return store_image('torn_append').index(record(BUZZ, 3, b'\x01')[:WIDTH])

    def test_torn_record_with_ecc_double_error(self):
        self.run_case('torn append, ECC double error', 'torn_append', [(self.torn(), DOUBLE)], 'keep')

    def test_interrupted_provisioning_header_ecc_double_error(self):
        self.run_case('interrupted provisioning, ECC double error', 'interrupted_provisioning', [(0, DOUBLE)], 'virgin')

    def test_interrupted_compaction_header_ecc_double_error(self):
        self.run_case('interrupted compaction, ECC double error', 'interrupted_compaction', [(BANK, DOUBLE)], 'keep')

    def test_corrected_erased_word_is_damage(self):
        self.run_case('ECC-corrected erased quadword after the last record', 'healthy', [(self.torn(), CORRECTED)], 'keep')

    def test_committed_record_ecc_double_error_is_refused_without_hang(self):
        self.run_case('ECC double error in committed data', 'healthy', [(32, DOUBLE)], 'refuse')

    def test_store_double_error_reported_at_another_address(self):
        # If the silicon reports ADDR_ECC in another format, a store double error still
        # reads as damage (no reset loop), and the mismatch is counted.
        out = self.run_case('torn append, ECC double error at an unexpected ADDR_ECC', 'torn_append',
                            [(self.torn(), DOUBLE)], 'keep', foreign=3)
        for timing, result in out.items():
            self.assertNotIn('addr_mismatch 0 ', result.stdout, timing)

    def test_foreign_ecc_during_a_store_read(self):
        image = bytearray(store_image('torn_append'))
        image[self.torn():self.torn() + WIDTH] = b'\xff' * WIDTH
        d = Path(self.tmp.name)
        (d / 'healthy.bin').write_bytes(image)
        (d / 'clean.bin').write_bytes(bytes(len(image) // WIDTH))
        # System flash fails during a store read: the foreign NMI path (reset, IWDG off), never store damage.
        result = subprocess.run([str(self.exe), 'keep', str(d / 'healthy.bin'), str(d / 'clean.bin'), '0', '1'],
                                capture_output=True, text=True, timeout=120)
        print('foreign double error during a store read:', result.stdout.strip())
        self.assertEqual(result.returncode, 4, result.stdout + result.stderr)
        # Interrupts whose code fetches the ECC corrects run after every store read: no store damage.
        result = subprocess.run([str(self.exe), 'keep', str(d / 'healthy.bin'), str(d / 'clean.bin'), '0'],
                                capture_output=True, text=True, timeout=120)
        print('foreign corrections between store reads:', result.stdout.strip())
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('ecc_faults 0 ', result.stdout)

    def test_nmi_handler(self):
        result = subprocess.run([str(self.exe), 'handler'], capture_output=True, text=True, timeout=60)
        print(result.stdout.strip())
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_watchdog_running_flag_is_set_before_the_start_command(self):
        source = (ROOT / 'Core/Src/board_watchdog.c').read_text()
        start = function(source, 'void board_watchdog_start')
        self.assertLess(start.index('g_watchdog_running = 1U;'), start.index('IWDG->KR = 0xCCCCU;'))
        # No other start command: the flag is the only software record of a running IWDG.
        for path in [*ROOT.glob('Core/Src/*.c'), *ROOT.glob('Bootloader/*.c')]:
            if path.name != 'board_watchdog.c':
                self.assertNotIn('0xCCCC', path.read_text(errors='replace'), path)

    def test_store_is_non_cacheable_before_it_is_read(self):
        main = (ROOT / 'Core/Src/main.c').read_text()
        mpu = function(main, 'static void store_mpu_config')
        self.assertIn('region.BaseAddress = BOARD_PERSIST_BASE;', mpu)
        self.assertIn('region.LimitAddress = BOARD_PERSIST_BASE + BOARD_PERSIST_SIZE - 1U;', mpu)
        self.assertIn('INNER_OUTER(MPU_NOT_CACHEABLE)', mpu)
        self.assertIn('HAL_MPU_Enable(', mpu)
        body = function(main, 'int main')
        self.assertLess(body.index('store_mpu_config();'), body.index('MX_ICACHE_Init();'))
        self.assertLess(body.index('store_mpu_config();'), body.index('persistent_store_boot_begin();'))

    def test_ecc_reads_are_application_only(self):
        cmake = (ROOT / 'cmake/launchcore_stm32.cmake').read_text()
        app = cmake[cmake.index('if(DEFINED LAUNCHCORE_DELTA_SIZE)'):]
        app = app[:app.index('\nendif()')]
        self.assertIn('BOARD_STORE_ECC_READS=1', app)
        boot = cmake[cmake.index('target_compile_definitions(${LAUNCHCORE_BOOTLOADER_TARGET} PRIVATE'):]
        self.assertNotIn('BOARD_STORE_ECC_READS', boot[:boot.index('\n)')])
        self.assertEqual(cmake.count('BOARD_STORE_ECC_READS'), 1)


if __name__ == '__main__':
    unittest.main()
