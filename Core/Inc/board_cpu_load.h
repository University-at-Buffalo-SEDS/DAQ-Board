#ifndef BOARD_CPU_LOAD_H
#define BOARD_CPU_LOAD_H
/* Thread CPU load from ThreadX's context-switch hooks
 * (TX_ENABLE_EXECUTION_CHANGE_NOTIFY on the ThreadX target): the scheduler
 * calls _tx_execution_thread_enter/exit around every thread's run, and the
 * hooks add the SysTick cycles a thread ran (about 20 instructions per
 * switch; SysTick keeps counting during the WFI idle wait, unlike DWT
 * CYCCNT). Busy = some thread was running, including the interrupts that
 * preempted it; interrupts taken while idle count as idle. */
#include <stdint.h>

/* SysTick cycles any thread has run, modulo 2^32 (wraps every 26.8 s at
 * 160 MHz; readers take differences): readable over SWD. */
extern volatile uint32_t g_cpu_busy_cycles;
/* Latest load, per mille (0xFFFF before the first window), and its window. */
extern volatile uint32_t g_cpu_load_permille;

typedef struct {
  uint16_t load_permille; /* 0xFFFF: no completed window yet */
  uint16_t window_ms;     /* length of the window it covers */
} board_cpu_load_t;

/* Load over the window ending now once at least `min_window_ms` have passed
 * since the previous window (else the previous result). One caller. */
void board_cpu_load(uint32_t min_window_ms, board_cpu_load_t *out);

#endif
