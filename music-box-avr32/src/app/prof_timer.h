#ifndef PROF_TIMER_H
#define PROF_TIMER_H

#include <stdint.h>
#include <avr32/io.h>

/* Free-running profiling timebase: TC channel 2 clocked at MCK/8 (6.4 MHz at
 * 51.2 MHz), completely independent of the FreeRTOS tick (COUNT/COMPARE).
 * Resolution is 8 CPU cycles per count; the 16-bit counter wraps every
 * 10.24 ms, which still covers one full 8 ms audio half-block. */
#define PROF_TC_CH    2u
#define PROF_TC_SCALE 8u

void prof_timer_init(void);

static inline unsigned long prof_ticks(void)
{
	return AVR32_TC.channel[PROF_TC_CH].cv;
}

/* 16-bit modular difference: valid while the span is < 65536 counts. */
static inline uint32_t prof_delta(unsigned long t0, unsigned long t1)
{
	return (uint16_t)(t1 - t0);
}

#endif /* PROF_TIMER_H */
