#ifndef SYNTH_CONFIG_H
#define SYNTH_CONFIG_H

/* Low-pass filter mode (kept in Synth_mips.S; switch this macro only):
 *   0 = NONE  : no per-voice filter, cheapest hot path -> highest polyphony.
 *   1 = one-pole : z += ((x-z)*coeff)>>15, coeff from filter_fc_cents
 *                  (onepole_coef() in SynthCore.c).
 *   2 = RBJ biquad : second-order, most expensive.
 * Choose 0 to maximise voices (the filter was the dominant per-voice cost and
 * the cause of DMA-underrun "毛刺" above ~20 voices); 1 for cutoff tracking. */
#ifndef SYNTH_FILTER_ORDER
#define SYNTH_FILTER_ORDER 1
#endif

/* Envelope update decimation, in output samples at 32 kHz.
 * 8 -> 4 kHz tick (each tick is one hard step on envelopeLevel).
 * 4 -> 8 kHz tick (halves the step size, doubles tick CPU).
 * Smaller step = less 4 kHz staircase modulation. */
#ifndef ENV_TICK_SAMPLES
#define ENV_TICK_SAMPLES 8
#endif

/* Output samples rendered per SynthAsm call (block renderer). Must equal
 * ENV_TICK_SAMPLES so exactly one envelope tick happens per block. Each block
 * loads a voice's constants and envelope level once and reuses them for all
 * samples, instead of reloading them every sample like the old per-sample
 * loop. */
#ifndef SYNTH_BLOCK_SAMPLES
#define SYNTH_BLOCK_SAMPLES ENV_TICK_SAMPLES
#endif

/* Max simultaneous voices. SINGLE SOURCE OF TRUTH: SynthCore.h and
 * Synth_mips.S both get this from here (the .S is cpp-preprocessed). Must be a
 * multiple of 4: the layout guard requires Synthesizer.outBuf[] to be 4-byte
 * aligned, which holds when activeIndex[POLY_NUM] starts 4-aligned.
 * Shipping = one-pole LPF ON (SYNTH_FILTER_ORDER 1). Measured on hardware
 * (CP0 per-buffer render load over the 2 ms window): 24 voices 64-67%,
 * 28 voices 71-75%, 32 voices 79-81%, all with 0 new DMA underruns over
 * 30 s. Shipping 28 voices for ~25% headroom; 32 works but leaves <20%
 * for the rest of the system. With the filter OFF (order 0) the block
 * renderer sustains somewhat more.
 * See docs/WAVETABLE_BANK_V6_AUDIT.md. */
#ifndef POLY_NUM
#define POLY_NUM 16
#endif

#endif
