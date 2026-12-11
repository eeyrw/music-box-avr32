#ifndef COMPRESSOR_H
#define COMPRESSOR_H

#include <stdint.h>

/* ---- compressor parameters --------------------------------------------
 * All times use the 32 kHz audio rate. Shifts are the fixed-point one-pole
 * coefficients: 1 sample -> 31.25 us, 256 -> 8 ms, 512 -> 16 ms, etc.
 */
#define COMP_SAMPLE_RATE_HZ     32000
#define COMP_BLOCK_SAMPLES      64
#define COMP_LOOKAHEAD_BLOCKS   1
#define COMP_ATTACK_MS          16
#define COMP_RELEASE_MS         128
#define COMP_ATTACK_SHIFT       9       /* ~16 ms */
#define COMP_RELEASE_SHIFT      12      /* ~128 ms */
#define COMP_THRESHOLD_DBFS     (-12)
#define COMP_THRESHOLD_DB_Q8    (COMP_THRESHOLD_DBFS * 256)
#define COMP_RATIO              3
#define COMP_RATIO_Q8           ((256u * (COMP_RATIO - 1u)) / COMP_RATIO)
#define COMP_MAX_ATTEN_DB       60
#define COMP_PEAK_HOLD_MS       128
#define COMP_PEAK_HOLD_SHIFT    6
#define COMP_MAKEUP_DB          2
#define COMP_MAKEUP_NUM         161     /* 10^(2/20) * 128 */
#define COMP_MAKEUP_SHIFT       7
#define COMP_LOG2_TABLE_BITS    5
#define COMP_BYPASS             0       /* 1 = temporary listening bypass */

typedef struct
{
    uint16_t gain_q15;      /* 32768 = 0 dB */
    uint32_t peak_hold;     /* held block peak, ~100 ms decay */
} compressor_t;

void compressor_init(compressor_t *c);

/* Peak over the block and return the target Q15 gain. The caller applies the
 * gain per sample (fast attack / slow release) so there is no block-rate step.
 * The block is rendered before this is called, so its peak is included. */
uint16_t compressor_block(compressor_t *c, const int32_t *samples, int n);

#endif
