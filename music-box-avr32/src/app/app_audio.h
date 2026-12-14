/**
 * \file app_audio.h
 * \brief Audio engine under FreeRTOS: PDCA/I2S output, bank-synth fill, USB feed.
 */
#ifndef APP_AUDIO_H
#define APP_AUDIO_H

#include <stdint.h>

/* Half block size in 16-bit halfwords (= 256 stereo frames). */
#define AUDIO_BLOCK_HW 512

/* Raw (pre-volume) mix written by the audio task, stereo-interleaved L=R. */
/* Post-compressor, pre-volume stereo capture buffer (L=R). */
extern int16_t MicCaptureBuffer[AUDIO_BLOCK_HW];

/* Volume knob 0..1023, updated by the control task from the pot. */
extern volatile uint32_t g_volume;

/* Set while a flash upload is in progress (always 0 on the internal-flash build). */
extern volatile int g_flash_busy;

typedef struct {
	uint32_t cpu_hz;
	uint32_t fill_avg;
	uint32_t fill_max;
	uint32_t int_avg;
	uint32_t int_max;
	uint32_t underruns;
	uint32_t fill_count;
	uint32_t dac_max_abs;
	uint32_t dac_clips;
	uint32_t max_voices;
	uint32_t synth_avg;      /* cycles per 64-sample render group (8 SynthStep) */
	uint32_t synth_max;
	uint8_t  muted;
} audio_stats_t;

void    audio_init(void);
void    audio_register_interrupts(void);
void    audio_start(void);
void    audio_recover_if_stalled(void);
void    audio_task(void *pv);
void    audio_toggle_mute(void);
void    audio_stats_take(audio_stats_t *out);

/* Pre-compressor synth peak (max abs of the last rendered block) for the VU LED. */
uint32_t app_audio_synth_peak(void);

#endif /* APP_AUDIO_H */
