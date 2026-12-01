/**
 * \file app_audio.h
 * \brief Audio engine: I2S/SSC output via PDCA, synth fill, USB mic feed.
 */
#ifndef APP_AUDIO_H
#define APP_AUDIO_H

#include <stdint.h>
#include "Player.h"

/* Half block size in 16-bit halfwords (= 256 stereo frames). */
#define AUDIO_BLOCK_HW 512

/* Raw (pre-volume) mix written by Synth_avr32.S (symbol RawOutBuffer),
 * stereo-interleaved L=R. Consumed for the USB mic feed. */
extern int16_t RawOutBuffer[AUDIO_BLOCK_HW];

/* Snapshot of the audio-engine audit counters (taken with a reset). */
typedef struct {
	uint32_t cpu_hz;
	uint32_t fill_avg;      /* average cycles to produce one half block */
	uint32_t fill_max;      /* worst-case cycles */
	uint32_t int_avg;       /* average cycles between fills (play period) */
	uint32_t int_max;
	uint32_t underruns;
	uint32_t fill_count;
	uint32_t dac_max_abs;   /* max |sample| sent to the DAC */
	uint32_t dac_clips;     /* samples at/near full scale */
	uint32_t max_voices;    /* max simultaneous active voices */
	uint8_t  muted;
} audio_stats_t;

void    audio_init(void);              /* configure SSC + PDCA (does not start TX) */
void    audio_register_interrupts(void);/* register the PDCA ISR (after INTC_init) */
void    audio_start(void);             /* frame-aligned start of PDCA TX */
void    audio_recover_if_stalled(void);/* re-arm after an underrun */
uint8_t audio_fill_pending(void);      /* true when the free half needs refilling */
void    audio_fill_block(Player *p);   /* synth one half block + housekeeping */
void    audio_toggle_mute(void);
void    audio_stats_take(audio_stats_t *out);

#endif /* APP_AUDIO_H */
