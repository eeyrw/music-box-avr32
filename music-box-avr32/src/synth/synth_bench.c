/* Fixed-workload DSP benchmark, ported from the PIC32 synth_bench.c.
 *
 * POLY_NUM voices are armed directly with a small synthetic PCM loop stored in
 * flash (const), matching the real bank (flash wait states included).  A short
 * untimed pass drives one-shot voices; the timed pass runs looping voices and
 * reports cycles per output sample for one SynthAsm call (render only).
 *
 * The free-running counter is the AVR32 PCCNT (sysreg 75), NOT COUNT: the core
 * COUNT is cleared on every tick COMPARE match.  Enable PCCR.CEN before use.
 */
#include <stdint.h>
#include <avr32/io.h>
#include "compiler.h"
#include "asf.h"
#include "SynthCore.h"
#include "SynthConfig.h"
#include "SynthTables.h"
#include "print_funcs.h"
#include "synth_bench.h"
#include "prof_timer.h"

#if SYNTH_BENCH

#define BENCH_ITERS 8u

#define BENCH_PCM_LEN 64
/* Triangle in flash (const -> program memory), guard halfword replicated so
 * index 63 reads [64] == [0]. */
static const int16_t s_bench_pcm[BENCH_PCM_LEN + 2] = {
	   0,   500,  1000,  1500,  2000,  2500,  3000,  3500,
	4000,  4500,  5000,  5500,  6000,  6500,  7000,  7500,
	8000,  8500,  9000,  9500, 10000, 10500, 11000, 11500,
   12000, 12500, 13000, 13500, 14000, 14500, 15000, 15500,
   16000, 15500, 15000, 14500, 14000, 13500, 13000, 12500,
   12000, 11500, 11000, 10500, 10000,  9500,  9000,  8500,
	8000,  7500,  7000,  6500,  6000,  5500,  5000,  4500,
	4000,  3500,  3000,  2500,  2000,  1500,  1000,   500,
	   0,     0
};

static Synthesizer s_bench_synth;

static void bench_arm(Synthesizer *synth, uint32_t loop_q16, uint32_t pos)
{
	int i;

	for (i = 0; i < POLY_NUM; i++) {
		SoundUnit *u = &synth->SoundUnitList[i];
		u->wavetablePos     = pos;
		u->waveTableAddress = (uint32_t)(uintptr_t)&s_bench_pcm[0];
		u->waveTableLen     = (uint32_t)BENCH_PCM_LEN << 16;
		u->waveTableLoopLen = loop_q16;
		u->increment        = (uint32_t)(1200u + 40u * (uint32_t)i);
		u->envelopeLevel    = 30000u;
		u->filter_b0        = 8000;   /* one-pole coeff: exercises the filter */
		u->filter_a1        = 0;
		u->filter_a2        = 0;
		u->lpfz1            = 0;
		u->lpfz2            = 0;
	}
}

void synth_bench_run(void)
{
	Synthesizer *synth = &s_bench_synth;
	unsigned long t0, t1;
	uint32_t cps, pct, hz = (uint32_t)sysclk_get_cpu_hz();
	Bool irq = Is_global_interrupt_enabled();
	int i;

	SynthInit(synth);

	/* Untimed correctness pass: one-shot voices (loopLen=0, pos at the end). */
	bench_arm(synth, 0u, (uint32_t)(BENCH_PCM_LEN - 1) << 16);
	synth->activeCount = POLY_NUM;
	for (i = 0; i < POLY_NUM; i++)
		synth->activeIndex[i] = (uint8_t)i;
	for (i = 0; i < 16; i++)
		SynthAsm(synth);

	/* Looping voices for the timed render. */
	bench_arm(synth, (uint32_t)BENCH_PCM_LEN << 16, 0u);
	synth->activeCount = POLY_NUM;
	for (i = 0; i < POLY_NUM; i++)
		synth->activeIndex[i] = (uint8_t)i;

	for (i = 0; i < 64; i++)          /* warm up */
		SynthAsm(synth);

	/* TC channel 2 (MCK/32) free-runs independently of the FreeRTOS tick.
	 * Timed pass uses SynthStep (asm + envelope), i.e. the same work the audio
	 * task does per 64-sample group, so pct is the real render CPU load. */
	Disable_global_interrupt();
	t0 = prof_ticks();
	for (i = 0; i < BENCH_ITERS; i++)
		SynthStep(synth);
	t1 = prof_ticks();
	if (irq)
		Enable_global_interrupt();

	cps = (prof_delta(t0, t1) * PROF_TC_SCALE) /
	      (BENCH_ITERS * SYNTH_BLOCK_SAMPLES);
	pct = (cps * 100u) / (hz / SYNTH_SAMPLE_RATE_HZ);

	print_dbg("BENCH v=");  print_dbg_ulong(POLY_NUM);
	print_dbg(" cpS=");     print_dbg_ulong(cps);
	print_dbg(" us=");      print_dbg_ulong(cps / (hz / 1000000u));
	print_dbg(" pct=");     print_dbg_ulong(pct);
	print_dbg("\r\n");
}
#endif
