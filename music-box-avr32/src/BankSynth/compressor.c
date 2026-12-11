/* Small fixed-point compressor/limiter for the synth output.
 *
 * Level is measured with CLZ + a 32-entry log2 fractional LUT, converted to
 * dBFS relative to 32768, and the gain reduction is converted back with the
 * shared 1 dB Q15 table in audio_gain.c (linear interpolation). Only one log
 * conversion and one table lookup run per 2 ms block; the per-sample work is
 * one multiply. */
#include "compressor.h"
#include "audio_gain.h"

#define COMP_LOG2_FULL_Q16      (15u << 16)  /* 32768 = 0 dBFS */

/* log2(1 + k/32) in Q16, k = 0..31. The upper guard is 65536 (log2(2)). */
static const uint16_t s_log2_frac[32] = {
    0, 2909, 5732, 8473, 11136, 13727, 16248, 18704,
    21098, 23433, 25711, 27936, 30109, 32234, 34312, 36346,
    38336, 40286, 42196, 44068, 45904, 47705, 49472, 51207,
    52911, 54584, 56229, 57845, 59434, 60997, 62534, 64047
};

void compressor_init(compressor_t *c)
{
    c->gain_q15 = 32768;
    c->peak_hold = 0;
}

uint16_t compressor_block(compressor_t *c, const int32_t *samples, int n)
{
    uint32_t peak = 0;
    uint32_t target = 32768;
    int i;

    for (i = 0; i < n; i++)
    {
        int32_t v = samples[i];
        uint32_t mag = (v < 0) ? ((uint32_t)(-(v + 1)) + 1u) : (uint32_t)v;
        if (mag > peak)
            peak = mag;
    }

    /* Peak hold: a single extremum controls several blocks, removing the
     * low-frequency block-rate gain ripple. ~100 ms decay at 2 ms/block. */
    if (peak > c->peak_hold)
        c->peak_hold = peak;
    else if (c->peak_hold != 0)
    {
        uint32_t dec = (c->peak_hold + ((1u << COMP_PEAK_HOLD_SHIFT) - 1u))
                       >> COMP_PEAK_HOLD_SHIFT;
        c->peak_hold = (dec < c->peak_hold) ? (c->peak_hold - dec) : 0;
    }

    if (c->peak_hold != 0)
    {
        uint32_t held = c->peak_hold;
        uint32_t clz = (uint32_t)__builtin_clz(held);
        uint32_t e = 31u - clz;
        uint32_t norm = held << (31u - e);
        uint32_t idx = (norm >> 26) & 0x1Fu;
        uint32_t frac = (norm >> 10) & 0xFFFFu;
        int32_t l0 = (int32_t)s_log2_frac[idx];
        int32_t l1 = (idx == 31) ? 65536 : (int32_t)s_log2_frac[idx + 1];
        int32_t log2_frac = l0 + (int32_t)(((int32_t)(l1 - l0) * (int32_t)frac) >> 16);
        int32_t log2_q16 = (int32_t)(e << 16) + log2_frac;
        int32_t rel = log2_q16 - (int32_t)COMP_LOG2_FULL_Q16;
        int32_t db_q8 = (rel * 1541) >> 16;      /* 20*log10(2)*256 = 1541 */
        int32_t over = db_q8 - COMP_THRESHOLD_DB_Q8;

        if (over > 0)
        {
            int32_t att_q8 = (over * (int32_t)COMP_RATIO_Q8) >> 8;
            target = audio_gain_from_atten_q8((uint32_t)att_q8);
        }
    }

    /* Return the target; app_audio.c slews the gain per sample so there is no
     * 2 ms block-rate step at note onsets. */
    return (uint16_t)target;
}
