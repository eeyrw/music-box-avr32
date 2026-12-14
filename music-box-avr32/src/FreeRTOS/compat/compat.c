#include "sys/cpu.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_fault.h"

/* ASF owns the system clock; this Newlib-facing hook is a no-op here. */
void set_cpu_hz( unsigned long hz )
{
    ( void ) hz;
}

/* FreeRTOS hooks required by configCHECK_FOR_STACK_OVERFLOW=2 and
 * configUSE_MALLOC_FAILED_HOOK=1.  Latch the reason and reset instead of
 * hanging silently. */
void vApplicationMallocFailedHook( void )
{
    mb_fault_halt( MB_FAULT_MALLOC, "malloc" );
}

void vApplicationStackOverflowHook( TaskHandle_t xTask, char * pcTaskName )
{
    ( void ) xTask;
    mb_fault_halt( MB_FAULT_STACK, pcTaskName ? pcTaskName : "?" );
}
