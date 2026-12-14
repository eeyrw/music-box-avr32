#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* FreeRTOS configuration for AT32UC3B0512 @ 51.2 MHz (AVR32 UC3B, 19.2 MHz
 * crystal: PLL0 = 19.2 * 8 / 3 = 51.2 MHz).  This value MUST match the real
 * CPU clock: the COUNT/COMPARE tick period is configCPU_CLOCK_HZ/1000 cycles.
 * Tick source: core COUNT/COMPARE (configTICK_USE_TC == 0); the port registers
 * vTick on AVR32_CORE_COMPARE_IRQ via ASF INTC. */

#define configUSE_PREEMPTION                     1
#define configUSE_TIME_SLICING                   1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION  0
#define configUSE_TICKLESS_IDLE                  0

#define configCPU_CLOCK_HZ                       (51200000UL)
#define configPBA_CLOCK_HZ                       (51200000UL)
#define configTICK_RATE_HZ                       (1000)

#define configTICK_USE_TC                        0
#define configTICK_TC_CHANNEL                    0

#define configMAX_PRIORITIES                     (6)
#define configMINIMAL_STACK_SIZE                 (1024)
#define configMAX_TASK_NAME_LEN                  (12)
#define configTICK_TYPE_WIDTH_IN_BITS            TICK_TYPE_WIDTH_32_BITS
#define configIDLE_SHOULD_YIELD                  1

#define configUSE_TASK_NOTIFICATIONS             1
#define configUSE_MUTEXES                        1
#define configUSE_RECURSIVE_MUTEXES              1
#define configUSE_COUNTING_SEMAPHORES            1
#define configUSE_QUEUE_SETS                     0
#define configUSE_TRACE_FACILITY                 0
#define configUSE_STATS_FORMATTING_FUNCTIONS     0
#define configQUEUE_REGISTRY_SIZE                0

#define configUSE_TIMERS                         0
#define configUSE_EVENT_GROUPS                   0
#define configUSE_STREAM_BUFFERS                 0

#define configSUPPORT_STATIC_ALLOCATION          0
#define configSUPPORT_DYNAMIC_ALLOCATION         1
#define configTOTAL_HEAP_SIZE                    ( ( size_t ) ( 24 * 1024 ) )

#define configUSE_NEWLIB_REENTRANT               0
#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0
#define configCHECK_FOR_STACK_OVERFLOW           2
#define configUSE_MALLOC_FAILED_HOOK             1
#define configUSE_APPLICATION_TASK_TAG           0
#define configUSE_CO_ROUTINES                    0
#define configMAX_CO_ROUTINE_PRIORITIES          1
#define configGENERATE_RUN_TIME_STATS            0
#define configENABLE_BACKWARD_COMPATIBILITY      0

/* No ASF debug trace from the port; ASF owns the USART. */
#define configDBG                                0
#define configHEAP_INIT                          0

/* API inclusions */
#define INCLUDE_vTaskDelete                      0
#define INCLUDE_vTaskDelay                       1
#define INCLUDE_xTaskDelayUntil                  1
#define INCLUDE_vTaskSuspend                     1
#define INCLUDE_xTaskGetSchedulerState           1
#define INCLUDE_xTaskGetCurrentTaskHandle        1
#define INCLUDE_uxTaskGetStackHighWaterMark      1

/* AVR32 ISRs run on the current task's stack; keep a margin so a transient ISR
 * frame dipping below the task allocation is reported before the TCB/context
 * is actually corrupted. */
#define portSTACK_LIMIT_PADDING                  32

#ifndef __ASSEMBLER__
#include "app_fault.h"
/* Fatal assertion: latch, report on the debug UART and reset via WDT. */
#define configASSERT( x ) do { if( ( x ) == 0 ) { mb_fault_assert( __FILE__, __LINE__ ); } } while( 0 )
#endif

#endif /* FREERTOS_CONFIG_H */
