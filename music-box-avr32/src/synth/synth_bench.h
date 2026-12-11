#ifndef SYNTH_BENCH_H
#define SYNTH_BENCH_H

#if SYNTH_BENCH
/* Fixed-workload DSP benchmark: POLY_NUM active voices with a synthetic PCM
 * loop in flash, independent of the uploaded bank.  Reports cycles per output
 * sample for one SynthAsm call (render only). */
void synth_bench_run(void);
#endif

#endif /* SYNTH_BENCH_H */
