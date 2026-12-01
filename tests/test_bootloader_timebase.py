"""Bootloader HAL time base and the blank metadata0 page (DAQ, 2026-11-30).

After a factory flash over an older metadata record, the DAQ's metadata0 page
read back blank: the bootloader's commit had erased it and never written the
record. The bootloader's HAL_GetTick() advanced one tick per call, and the
ICACHE invalidation that Bootloader/storage_internal_flash.c runs after every
erase waits through the HAL with a 1 ms timeout
(HAL_ICACHE_WaitForInvalidateComplete, ICACHE_INVALIDATE_TIMEOUT_VALUE). With
a per-call tick that "1 ms" is two polls, far shorter than the invalidation
(which walks the cache), so the HAL returned HAL_TIMEOUT, erase() reported
LAUNCHCORE_STORAGE_ERR_ERASE for a page it had erased, and
launchcore_metadata_commit() returned before writing. The firmware simulator
cannot show it: its ICACHE model completes invalidation synchronously and its
flash operations take no time.

This test compiles the board's erase() and flash_sync_reads() with ST's
HAL_ICACHE_Invalidate()/HAL_ICACHE_WaitForInvalidateComplete() against an
ICACHE model whose invalidation takes a number of CPU cycles, once with the
old per-call tick and once with the DWT millisecond clock the bootloader uses
now (LaunchCore drivers/cortex_m/dwt_tick.c at the U585's 4 MHz reset clock).
"""
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HAL_ICACHE = ROOT / "Drivers/STM32U5xx_HAL_Driver/Src/stm32u5xx_hal_icache.c"


def function(source: str, signature: str) -> str:
    start = source.index(signature)
    depth = 0
    for index in range(source.index("{", start), len(source)):
        depth += {"{": 1, "}": -1}.get(source[index], 0)
        if depth == 0:
            return source[start:index + 1]
    raise ValueError(signature)


def harness(tick: str) -> str:
    storage = (ROOT / "Bootloader/storage_internal_flash.c").read_text()
    board = storage[storage.index("static bool flash_sync_reads("):
                    storage.index("static launchcore_storage_status_t write_data(")]
    hal = HAL_ICACHE.read_text()
    timeout = re.search(r"#define ICACHE_INVALIDATE_TIMEOUT_VALUE\s+(\d+)U", hal).group(1)
    icache = "\n".join(function(hal, sig) for sig in (
        "HAL_StatusTypeDef HAL_ICACHE_WaitForInvalidateComplete(void)",
        "HAL_StatusTypeDef HAL_ICACHE_Invalidate(void)"))
    return r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef int launchcore_storage_status_t;
enum { LAUNCHCORE_STORAGE_OK, LAUNCHCORE_STORAGE_ERR_RANGE, LAUNCHCORE_STORAGE_ERR_ERASE };
#define FLASH_PAGE_SIZE 8192U
#define FLASH_TYPEERASE_PAGES 0
typedef struct { unsigned TypeErase, NbPages, Banks, Page; } FLASH_EraseInitTypeDef;
#define ICACHE_INVALIDATE_TIMEOUT_VALUE ''' + timeout + r'''U
#define ICACHE_SR_BUSYF (1u << 0)
#define ICACHE_SR_BSYENDF (1u << 1)
#define ICACHE_CR_CACHEINV (1u << 1)
#define ICACHE_FCR_CBSYENDF (1u << 1)
#define READ_BIT(reg, bit) ((reg) & (bit))
#define SET_BIT(reg, bit) ((reg) |= (bit))
#define WRITE_REG(reg, value) ((reg) = (value))
static void __DSB(void) {}
static void __ISB(void) {}

/* CPU cycles at the U585's 4 MHz reset clock (the bootloader keeps it). */
static uint32_t cycles;
static uint32_t invalidate_cycles = 256u; /* one cycle per cache set */
static uint32_t invalidate_done;
/* ICACHE status: BUSYF for invalidate_cycles after CACHEINV, then BSYENDF.
 * Every status read is one poll of the HAL's wait loop. */
static uint32_t sr_read(void)
{
    cycles += 12u;
    if (invalidate_done && (int32_t)(cycles - invalidate_done) >= 0) return ICACHE_SR_BSYENDF;
    return invalidate_done ? ICACHE_SR_BUSYF : 0u;
}
static struct { uint32_t CR; uint32_t FCR; } icache_view;

''' + tick + r'''

static bool page_erased;
static bool writable(uint32_t a, uint32_t n) { (void)a; (void)n; return true; }
static void page(uint32_t a, uint32_t *b, uint32_t *p) { *b = 2; *p = (a - 0x08100000u) / 8192u; }
static int HAL_FLASH_Unlock(void) { return HAL_OK; }
static int HAL_FLASH_Lock(void) { return HAL_OK; }
static int HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *error)
{
    (void)e; (void)error; cycles += 6000u; page_erased = true; return HAL_OK; /* 1.5 ms */
}
''' + icache.replace("ICACHE->SR", "ICACHE_SR_POLL").replace("ICACHE->CR", "icache_view.CR") \
             .replace("ICACHE->FCR", "icache_view.FCR") + r'''
''' + board + r'''
int main(void)
{
    assert(erase(0x081f8000u, 8192u) == EXPECTED);
    assert(page_erased); /* the page is erased either way */
    return 0;
}
'''


OLD_TICK = r'''
/* The bootloader's HAL_GetTick() before 2026-12-01: one tick per call. */
uint32_t HAL_GetTick(void) { static uint32_t tick; return tick++; }
'''
NEW_TICK = r'''
/* LaunchCore dwt_tick.c arithmetic over the cycle counter at 4 MHz. */
uint32_t HAL_GetTick(void)
{
    static uint32_t last, ms, rest;
    const uint32_t per_ms = 4000000u / 1000u, delta = cycles - last;
    last = cycles;
    ms += delta / per_ms;
    rest += delta % per_ms;
    while (rest >= per_ms) { rest -= per_ms; ++ms; }
    return ms;
}
'''
# ICACHE_SR reads go through the model; CACHEINV starts the invalidation.
PRELUDE = r'''
#define ICACHE_SR_POLL (sr_read())
#undef SET_BIT
#define SET_BIT(reg, bit) (((void)(reg)), invalidate_done = cycles + invalidate_cycles)
'''


class BootloaderTimebaseTests(unittest.TestCase):
    def run_case(self, tick: str, expected: str) -> None:
        code = harness(PRELUDE + tick).replace("EXPECTED", expected)
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "timebase"
            result = subprocess.run(["cc", "-std=c11", "-w", "-x", "c", "-", "-o", str(exe)],
                                    input=code, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            subprocess.run([str(exe)], check=True)

    def test_per_call_tick_fails_an_erase_that_happened(self):
        """The DAQ failure: page erased, erase() reports failure, so the
        metadata commit stops before writing the record."""
        self.run_case(OLD_TICK, "LAUNCHCORE_STORAGE_ERR_ERASE")

    def test_millisecond_tick_completes_the_erase(self):
        self.run_case(NEW_TICK, "LAUNCHCORE_STORAGE_OK")

    def test_bootloader_uses_the_millisecond_tick(self):
        platform = (ROOT / "Bootloader/platform.c").read_text()
        self.assertNotIn("tick++", platform)
        self.assertIn("launchcore_dwt_millis(SystemCoreClock)", platform)
        self.assertIn("launchcore_dwt_init();", platform)


if __name__ == "__main__":
    unittest.main()
