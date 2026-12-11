#ifndef __SYNTH_TABLES_H__
#define __SYNTH_TABLES_H__

#include <stdint.h>
#include "SynthConfig.h"

/* Lookup tables + tuning constants for SynthCore.c. Every table is a closed-form
 * expression evaluated offline (no libm on the MCU at run time). They are
 * generated and verified by tools/gen_synth_tables.py — run
 *     python tools/gen_synth_tables.py
 * to check the C below against the formulas, or `--emit` to print them.
 *
 *   k_env_exp2_neg_q16[k] = round(65536 * 2^(-k/32)),       k = 0..32
 *   k_env_log2_frac[k]    = round(65536 * log2(1 + k/32)),  k = 0..31
 *   k_exp2_frac_q16[k]    = round(65536 * 2^(k/64)),        k = 0..64
 *   k_sin_q15[k]          = round(32767 * sin(k*pi/256)),   k = 0..128, then [128] duplicated
 *   k_velocity_q15[v]     = round(32768 * (v/127)^2),       v = 0..127
 */

/* Envelope gain comes from a 33-word 2^-x table instead of a 1441-word linear
 * table: same accuracy (about 0.005 dB), 2.7 KB less flash, and the log domain
 * keeps uniform relative resolution instead of collapsing at low level. */
/* Q16 values, first entry is 65536 (unity) so this must be 32-bit. */
static const uint32_t k_env_exp2_neg_q16[33] = {
     65536,  64132,  62757,  61413,  60097,  58809,  57549,  56316,
     55109,  53928,  52773,  51642,  50535,  49452,  48393,  47356,
     46341,  45348,  44376,  43425,  42495,  41584,  40693,  39821,
     38968,  38133,  37316,  36516,  35734,  34968,  34219,  33486,
     32768,
};

/* log2(1 + k/32) in Q16, k = 0..31, for the inverse (level -> centibels). */
static const uint16_t k_env_log2_frac[32] = {
        0,  2909,  5732,  8473, 11136, 13727, 16248, 18704,
    21098, 23433, 25711, 27936, 30109, 32234, 34312, 36346,
    38336, 40286, 42196, 44068, 45904, 47705, 49472, 51207,
    52911, 54584, 56229, 57845, 59434, 60997, 62534, 64047,
};

/* 2^x fractional part, Q16, sampled every 1/64 octave (for pow2_q16()). */
static const uint32_t k_exp2_frac_q16[65] = {
65536, 66250, 66971, 67700, 68438, 69183, 69936, 70698, 71468, 72246, 73032, 73828, 74632, 75444, 76266, 77096, 77936, 78785, 79642, 80510, 81386, 82273, 83169, 84074, 84990, 85915, 86851, 87796, 88752, 89719, 90696, 91684, 92682, 93691, 94711, 95743, 96785, 97839, 98905, 99982, 101070, 102171, 103283, 104408, 105545, 106694, 107856, 109031, 110218, 111418, 112631, 113858, 115098, 116351, 117618, 118899, 120194, 121502, 122825, 124163, 125515, 126882, 128263, 129660, 131072
};

#if SYNTH_FILTER_ORDER == 2
/* Quarter-wave sine table, Q15: sin(k*pi/256)*32767, k = 0..128. The last two
 * entries are used by the linear interpolator, so 128 is duplicated.
 * Only needed by the RBJ biquad path (SYNTH_FILTER_ORDER 2). */
static const int16_t k_sin_q15[130] = {
    0, 402, 804, 1206, 1608, 2009, 2410, 2811, 3212, 3612, 4011, 4410,
    4808, 5205, 5602, 5998, 6393, 6786, 7179, 7571, 7962, 8351, 8739, 9126,
    9512, 9896, 10278, 10659, 11039, 11417, 11793, 12167, 12539, 12910, 13279, 13645,
    14010, 14372, 14732, 15090, 15446, 15800, 16151, 16499, 16846, 17189, 17530, 17869,
    18204, 18537, 18868, 19195, 19519, 19841, 20159, 20475, 20787, 21096, 21403, 21705,
    22005, 22301, 22594, 22884, 23170, 23452, 23731, 24007, 24279, 24547, 24811, 25072,
    25329, 25582, 25832, 26077, 26319, 26556, 26790, 27019, 27245, 27466, 27683, 27896,
    28105, 28310, 28510, 28706, 28898, 29085, 29268, 29447, 29621, 29791, 29956, 30117,
    30273, 30424, 30571, 30714, 30852, 30985, 31113, 31237, 31356, 31470, 31580, 31685,
    31785, 31880, 31971, 32057, 32137, 32213, 32285, 32351, 32412, 32469, 32521, 32567,
    32609, 32646, 32678, 32705, 32728, 32745, 32757, 32765, 32767, 32767,
};
#endif /* SYNTH_FILTER_ORDER == 2 */

/* Velocity -> gain curve, Q15: (v/127)^2 * 32768 (quadratic). */
static const uint16_t k_velocity_q15[128] = {
0, 2, 8, 18, 33, 51, 73, 100, 130, 165, 203, 246, 293, 343, 398, 457, 520, 587, 658, 733, 813, 896, 983, 1075, 1170, 1270, 1373, 1481, 1593, 1709, 1828, 1952, 2080, 2212, 2349, 2489, 2633, 2781, 2934, 3090, 3251, 3415, 3584, 3756, 3933, 4114, 4299, 4488, 4681, 4878, 5079, 5284, 5494, 5707, 5924, 6146, 6371, 6601, 6834, 7072, 7314, 7560, 7810, 8064, 8322, 8584, 8850, 9120, 9394, 9673, 9955, 10241, 10532, 10827, 11125, 11428, 11735, 12045, 12360, 12679, 13002, 13329, 13661, 13996, 14335, 14678, 15026, 15377, 15733, 16092, 16456, 16824, 17196, 17571, 17951, 18335, 18723, 19116, 19512, 19912, 20316, 20725, 21137, 21553, 21974, 22399, 22827, 23260, 23697, 24138, 24583, 25032, 25485, 25942, 26403, 26868, 27337, 27811, 28288, 28770, 29255, 29745, 30239, 30736, 31238, 31744, 32254, 32768
};

/* Envelope stage ids. */
#define ENV_IDLE     0
#define ENV_DELAY    1
#define ENV_HOLD     2
#define ENV_ATTACK   3
#define ENV_DECAY    4
#define ENV_SUSTAIN  5
#define ENV_RELEASE  6

/* Soft ceiling on simultaneously-rendered voices (<= POLY_NUM). Also bounds the
 * per-sample hot-loop work; keep <= POLY_NUM. */
#define MAX_ACTIVE_VOICES POLY_NUM
#define ENABLE_STEAL_SOFT 1u

#define ENV_MAX_Q15  32768u
#define ENV_Q_SHIFT  20
#define ENV_ONE_Q    (1u << ENV_Q_SHIFT)
#define ENV_FULL_CB_Q (1000u << ENV_Q_SHIFT)

#define SYNTH_SAMPLE_RATE_HZ 32000u
#define ENV_TICKS_PER_MS (SYNTH_SAMPLE_RATE_HZ / 1000u / ENV_TICK_SAMPLES)

#endif /* __SYNTH_TABLES_H__ */
