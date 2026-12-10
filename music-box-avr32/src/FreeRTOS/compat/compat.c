#include "sys/cpu.h"

/* ASF owns the system clock; this Newlib-facing hook is a no-op here. */
void set_cpu_hz( unsigned long hz )
{
    ( void ) hz;
}
