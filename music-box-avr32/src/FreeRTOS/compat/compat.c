#include "sys/cpu.h"
#include "FreeRTOS.h"
#include "task.h"
#include "print_funcs.h"

/* ASF owns the system clock; this Newlib-facing hook is a no-op here. */
void set_cpu_hz( unsigned long hz )
{
    ( void ) hz;
}

/* FreeRTOS hooks required by configCHECK_FOR_STACK_OVERFLOW=2 and
 * configUSE_MALLOC_FAILED_HOOK=1. Trap instead of corrupting memory. */
void vApplicationMallocFailedHook( void )
{
    print_dbg( "MALLOC FAILED\r\n" );
    for( ;; ) { }
}

void vApplicationStackOverflowHook( TaskHandle_t xTask, char * pcTaskName )
{
    ( void ) xTask;
    print_dbg("STACK OVERFLOW: ");
    print_dbg(pcTaskName ? pcTaskName : "?");
    print_dbg("\r\n");
    for( ;; ) { }
}
