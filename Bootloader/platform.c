#include "board_config.h"
#include "launchcore/drivers/cortex_m_dwt.h"
#include "launchcore/platform.h"
#include "launchcore/storage.h"
#include "stm32u5xx.h"
extern const launchcore_storage_driver_t launchcore_board_storage_driver;
void platform_early_init(void) { platform_feed_watchdog(); launchcore_dwt_init(); launchcore_storage_set_driver(&launchcore_board_storage_driver); }
void platform_clock_init(void) {}
void platform_external_ram_init(void) {}
void platform_external_flash_init(void) {}
void platform_deinit_before_jump(void) { platform_feed_watchdog(); }
bool platform_recovery_requested(void) { return false; }
void platform_system_reset(void) { NVIC_SystemReset(); for (;;) {} }
uint32_t platform_get_reset_reason(void) { return RCC->CSR; }
void platform_feed_watchdog(void) { IWDG->KR = 0xAAAAU; }
bool platform_validate_app_vector(uint32_t vector, uint32_t sp, uint32_t reset) { return vector == BOARD_VECTOR_TABLE && sp >= LAUNCHCORE_INTERNAL_SRAM_BASE && sp <= LAUNCHCORE_INTERNAL_SRAM_BASE + LAUNCHCORE_INTERNAL_SRAM_SIZE && reset >= BOARD_VECTOR_TABLE && reset < BOARD_SLOT_A_BASE + BOARD_SLOT_A_SIZE && (reset & 1u); }
/* HAL flash/ICACHE/HASH timeouts are milliseconds, so HAL_GetTick() is a
 * real clock (DWT cycle counter at SystemCoreClock, the reset clock here).
 * A counter that advanced once per call expired the HAL's 1 ms ICACHE
 * invalidation wait after two polls and its 1 s flash wait after about a
 * thousand: a metadata commit then reported an erase failure after erasing
 * the page (DAQ, 2026-11-30). Feeding the watchdog here keeps long flash
 * waits safe. */
uint32_t HAL_GetTick(void)
{
    platform_feed_watchdog();
    return launchcore_dwt_millis(SystemCoreClock);
}
