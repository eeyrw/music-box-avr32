#ifndef FREERTOS_COMPAT_SYS_CPU_H
#define FREERTOS_COMPAT_SYS_CPU_H
/* Minimal shim: the AVR32 FreeRTOS port references set_cpu_hz() (a Newlib/ASF
 * helper from the official demo that this project does not vendor). ASF already
 * manages the clock, so it is a no-op. */
void set_cpu_hz( unsigned long hz );
#endif
