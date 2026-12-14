#ifndef APP_FAULT_H
#define APP_FAULT_H

#include <stdint.h>

/* Last-resort fault handling.
 *
 * A fatal fault (FreeRTOS assert, malloc failure, stack overflow, task
 * creation failure) is latched in .noinit, reported on the debug UART and
 * followed by a watchdog reset instead of a silent infinite loop.  The latch
 * survives the reset so the next boot can print what happened.
 *
 * These functions are safe to call from task and interrupt context: they
 * never block on FreeRTOS and they arm the watchdog *before* printing, so a
 * wedged UART still ends in a reset.
 */

#define MB_FAULT_ASSERT        1u
#define MB_FAULT_MALLOC        2u
#define MB_FAULT_STACK         3u
#define MB_FAULT_TASK_CREATE   4u
#define MB_FAULT_SCHED_RET     5u
#define MB_FAULT_TEST          99u

/* Latch the fault, print it and reset through the watchdog.  Never returns. */
void mb_fault_halt(uint32_t code, const char *where) __attribute__((noreturn));

/* Disable a watchdog left enabled by a previous watchdog reset.  Call first
 * thing in main(), before clock/PLL setup. */
void mb_wdt_disable(void);

/* configASSERT() target. */
void mb_fault_assert(const char *file, int line) __attribute__((noreturn));

/* Call once after the debug UART is initialised. */
void mb_fault_report_boot(void);

#endif /* APP_FAULT_H */
