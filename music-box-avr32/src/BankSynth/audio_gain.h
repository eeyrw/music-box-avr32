#ifndef AUDIO_GAIN_H
#define AUDIO_GAIN_H

#include <stdint.h>

/* att_q8 is positive attenuation in 1/256 dB (0 = 0 dB, 15360 = -60 dB).
 * Returns linear Q15 gain (32768 = 0 dB). */
uint16_t audio_gain_from_atten_q8(uint32_t att_q8);

/* Inverse: linear Q15 level (32768 = 0 dBFS) -> attenuation in 1/256 dB,
 * clamped to 0..-60 dB.  Uses clz + a 32-entry log2 table (<=0.14 dB error). */
uint32_t audio_atten_q8_from_linear(uint32_t lin_q15);

#endif
