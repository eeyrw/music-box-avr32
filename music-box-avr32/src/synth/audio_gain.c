#include "audio_gain.h"

#define GAIN_MAX_ATTEN_Q8 (60u * 256u)

/* Q15 linear gain for 0..-60 dB in 1 dB steps. Shared by compressor and
 * USB speaker volume so there is only one table in flash. */
static const uint16_t s_gain_db[61] = {
    32768, 29205, 26029, 23198, 20675, 18427, 16423, 14637, 13045, 11627,
    10362,  9235,  8231,  7336,  6538,  5827,  5193,  4629,  4125,  3677,
     3277,  2920,  2603,  2320,  2068,  1843,  1642,  1464,  1305,  1163,
     1036,   924,   823,   734,   654,   583,   519,   463,   413,   368,
      328,   292,   260,   232,   207,   184,   164,   146,   130,   116,
      104,    92,    82,    73,    65,    58,    52,    46,    41,    37,
       33
};

uint16_t audio_gain_from_atten_q8(uint32_t att_q8)
{
    uint32_t gi, gf;

    if (att_q8 > GAIN_MAX_ATTEN_Q8)
        att_q8 = GAIN_MAX_ATTEN_Q8;
    gi = att_q8 >> 8;
    gf = att_q8 & 0xFFu;
    if (gi >= 60)
        return s_gain_db[60];
    return (uint16_t)(((uint32_t)s_gain_db[gi] * (256u - gf) +
                       (uint32_t)s_gain_db[gi + 1] * gf) >> 8);
}

/* log2(1 + i/32) in Q16, i = 0..31.  Together with clz for the integer part
 * this converts a linear level to dB to <=0.14 dB with one 64-byte table. */
static const uint16_t s_log2_frac_q16[32] = {
        0,  2909,  5732,  8473, 11136, 13727, 16248, 18704,
    21098, 23433, 25711, 27936, 30109, 32234, 34312, 36346,
    38336, 40286, 42196, 44068, 45904, 47705, 49472, 51207,
    52911, 54584, 56229, 57845, 59434, 60997, 62534, 64047,
};

uint32_t audio_atten_q8_from_linear(uint32_t x)
{
    int n, idx;
    int32_t a;

    if (x <= 1u)
        return 60u * 256u;

    n = 31 - __builtin_clz(x);                  /* floor(log2(x)) */
    idx = (int)((x << (31 - n)) >> 26) & 31;    /* top 5 fractional bits */

    /* dBFS = 20*log10(2) * (log2(x) - 15); 1541 = 20log10(2) * 256. */
    a = (int32_t)(((int64_t)((15u << 16) - (((uint32_t)n << 16) + s_log2_frac_q16[idx])) * 1541) >> 16);
    if (a <= 0)
        return 0u;
    return (a >= 60 * 256) ? (60u * 256u) : (uint32_t)a;
}
