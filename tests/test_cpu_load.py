"""DAQ thread CPU load (Core/Src/board_cpu_load.c): ThreadX context-switch
hooks add the SysTick cycles a thread ran; the bench STATUS reports the load
over the last second. The hooks run against a stub SysTick here."""
import subprocess
import unittest

from test_dac_validation import ROOT, run_c

STUB_MAIN = r'''
#pragma once
#include <stdint.h>
typedef struct { volatile uint32_t LOAD, VAL; } SysTick_Type;
typedef struct { volatile uint32_t ICSR; } SCB_Type;
extern SysTick_Type g_systick; extern SCB_Type g_scb;
#define SysTick (&g_systick)
#define SCB (&g_scb)
#define SCB_ICSR_PENDSTSET_Msk (1UL << 26)
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t v) { (void)v; }
'''
STUB_TX = r'''
#pragma once
#include <stdint.h>
typedef unsigned long ULONG;
typedef struct TX_THREAD_STRUCT { int unused; } TX_THREAD;
'''

MAIN = r'''
#include <assert.h>
#include <stdio.h>
#include "board_cpu_load.h"
#include "main.h"
#include "tx_api.h"
SysTick_Type g_systick = {160000U - 1U, 0}; SCB_Type g_scb;
volatile ULONG _tx_timer_system_clock;
void _tx_execution_initialize(void); void _tx_execution_thread_enter(void); void _tx_execution_thread_exit(void);
/* Advance the clock to `ms` + `frac` of a tick (SysTick counts down). */
static void at(uint32_t ms, uint32_t frac){ _tx_timer_system_clock = ms; g_systick.VAL = 160000U - 1U - frac; }
int main(void){
  board_cpu_load_t r;
  _tx_execution_initialize();
  at(0,0); board_cpu_load(1000U,&r); assert(r.load_permille==0xFFFFU&&g_cpu_load_permille==0xFFFFU);
  /* A thread runs 250 ms of every second; an exit without an enter (idle) adds nothing. */
  for(uint32_t s=0;s<2;s++){ at(s*1000U+100U,0); _tx_execution_thread_exit();
    at(s*1000U+100U,0); _tx_execution_thread_enter(); at(s*1000U+350U,0); _tx_execution_thread_exit(); }
  at(1500U,0); board_cpu_load(1000U,&r); assert(r.load_permille==333U&&r.window_ms==1500U); /* 500/1500 */
  at(1700U,0); board_cpu_load(1000U,&r); assert(r.load_permille==333U); /* window not complete: previous */
  /* The caller's own run counts: busy from 2600 ms through the query. */
  at(2600U,80000U); _tx_execution_thread_enter(); at(3000U,0); board_cpu_load(1000U,&r);
  assert(r.window_ms==1500U&&r.load_permille==266U&&g_cpu_load_permille==266U); /* 399.5/1500 ms */
  _tx_execution_thread_exit();
  /* 2^32 SysTick cycles wrap (26.8 s at 160 MHz): differences stay right. */
  at(26800U,0); board_cpu_load(1000U,&r); at(26900U,0); _tx_execution_thread_enter(); at(27700U,0);
  _tx_execution_thread_exit(); at(27800U,0); board_cpu_load(1000U,&r); assert(r.load_permille==800U);
  puts("ok"); return 0;}
'''


class CpuLoadTests(unittest.TestCase):
    def test_hooks_and_window(self):
        import tempfile, pathlib
        with tempfile.TemporaryDirectory() as d:
            (pathlib.Path(d) / 'main.h').write_text(STUB_MAIN)
            (pathlib.Path(d) / 'tx_api.h').write_text(STUB_TX)
            out = run_c(self, MAIN, [d, ROOT / 'Core/Inc'], [ROOT / 'Core/Src/board_cpu_load.c'])
        self.assertEqual(out.strip(), 'ok')

    def test_scheduler_calls_the_hooks_without_growing_tx_thread(self):
        cmake = (ROOT / 'CMakeLists.txt').read_text()
        self.assertIn('target_compile_definitions(ThreadX PRIVATE TX_ENABLE_EXECUTION_CHANGE_NOTIFY)', cmake)
        self.assertIn('Core/Src/board_cpu_load.c', cmake)
        self.assertNotIn('TX_EXECUTION_PROFILE_ENABLE', cmake)  # would add fields to TX_THREAD
        schedule = next((ROOT / 'Middlewares/ST/threadx/ports').glob('*/gnu/src/tx_thread_schedule.S'))
        out = subprocess.check_output(['cc', '-E', '-P', '-x', 'assembler-with-cpp', '-DTX_INCLUDE_USER_DEFINE_FILE',
                                       '-DTX_ENABLE_WFI', '-DTX_ENABLE_EXECUTION_CHANGE_NOTIFY',
                                       '-I', str(ROOT / 'Core/Inc'), str(schedule)], text=True)
        self.assertIn('BL _tx_execution_thread_exit', ' '.join(out.split()))
        self.assertIn('BL _tx_execution_thread_enter', ' '.join(out.split()))
        # The idle wait is untouched (test_threadx_idle covers WFI itself).
        idle = out.split('__tx_ts_wait:', 1)[1].split('__tx_ts_ready:', 1)[0]
        self.assertNotIn('_tx_execution', idle)


if __name__ == '__main__':
    unittest.main()
