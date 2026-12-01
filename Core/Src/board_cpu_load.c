#include "board_cpu_load.h"

#include "main.h"
#include "tx_api.h"

extern volatile ULONG _tx_timer_system_clock;

volatile uint32_t g_cpu_busy_cycles __attribute__((used));
volatile uint32_t g_cpu_load_permille __attribute__((used)) = 0xFFFFU;
static uint32_t g_enter_cycles;
static uint8_t g_running;

/* SysTick cycles since boot, modulo 2^32. Interrupts are masked by the
 * caller (scheduler hooks) or here. */
static uint32_t cpu_cycles(void)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint32_t ticks = (uint32_t)_tx_timer_system_clock;
  uint32_t val = SysTick->VAL;
  /* Reloaded, but the tick interrupt has not run yet. */
  if ((SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0U) {
    val = SysTick->VAL;
    ++ticks;
  }
  __set_PRIMASK(primask);
  const uint32_t load = SysTick->LOAD + 1U;
  return ticks * load + (load - 1U - val);
}

/* ThreadX scheduler hooks (tx_thread_schedule.S), interrupts masked or in
 * PendSV. Nothing else: no kernel calls. */
void _tx_execution_initialize(void) { g_running = 0U; }

void _tx_execution_thread_enter(void)
{
  g_enter_cycles = cpu_cycles();
  g_running = 1U;
}

void _tx_execution_thread_exit(void)
{
  if (!g_running) return;
  g_running = 0U;
  g_cpu_busy_cycles += cpu_cycles() - g_enter_cycles;
}

/* Referenced by the port's ISR wrappers when they are linked; unused here. */
void _tx_execution_isr_enter(void) {}
void _tx_execution_isr_exit(void) {}

void board_cpu_load(uint32_t min_window_ms, board_cpu_load_t *out)
{
  static uint32_t last_ms, last_cycles, last_busy;
  static uint8_t started;
  static board_cpu_load_t result = {0xFFFFU, 0U};
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint32_t now_ms = (uint32_t)_tx_timer_system_clock;
  const uint32_t cycles = cpu_cycles();
  /* The caller's own run so far counts as busy. */
  const uint32_t busy = g_cpu_busy_cycles + (g_running ? cycles - g_enter_cycles : 0U);
  __set_PRIMASK(primask);
  if (!started) {
    started = 1U;
  } else if ((uint32_t)(now_ms - last_ms) >= min_window_ms) {
    const uint32_t total = cycles - last_cycles;
    const uint32_t used = busy - last_busy;
    const uint32_t permille = total ? (uint32_t)(((uint64_t)used * 1000U + total / 2U) / total) : 0U;
    result.load_permille = (uint16_t)(permille > 1000U ? 1000U : permille);
    result.window_ms = (uint16_t)((now_ms - last_ms) > 0xFFFFU ? 0xFFFFU : now_ms - last_ms);
    g_cpu_load_permille = result.load_permille;
  } else {
    if (out) *out = result;
    return;
  }
  last_ms = now_ms;
  last_cycles = cycles;
  last_busy = busy;
  if (out) *out = result;
}
