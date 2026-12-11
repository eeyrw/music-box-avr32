/**
 * \file app_audio.c
 * \brief Audio engine under FreeRTOS: PDCA/I2S output, bank-synth fill, USB feed.
 *
 * The PDCA interrupts every half block (512 halfwords = 256 stereo frames =
 * 8 ms at 32 kHz).  The ISR reloads the other half and notifies the audio
 * task, which renders exactly one half block into the half that is *not*
 * being played.  Earlier the task ran every 1 ms and wrote the playing half,
 * producing 8x the required sample rate and overwriting the DMA buffer
 * (audible as noise).
 */
#include <avr32/io.h>
#include <asf.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "Player.h"
#include "SynthCore.h"
#include "app_audio.h"
#include "app_led.h"
#include "compressor.h"
#include "print_funcs.h"

extern Synthesizer g_synth;

/* Compressor: 64-sample (2 ms) analysis blocks with one block of look-ahead,
 * matching the PIC32 reference. */
static compressor_t s_compressor;
static int32_t s_synth[COMP_BLOCK_SAMPLES];
static int32_t s_synth_prev[COMP_BLOCK_SAMPLES];
static uint8_t s_prev_valid;
typedef char comp_block_check_t[(COMP_BLOCK_SAMPLES == 64) ? 1 : -1];

/* DAC output: two interleaved-stereo half blocks the PDCA alternates between. */
static int16_t g_dac_buffer[AUDIO_BLOCK_HW * 2];

/* Raw (pre-volume) mix for the USB mic. */
int16_t RawOutBuffer[AUDIO_BLOCK_HW];

volatile uint32_t g_volume = 512;        /* 0..1023, from the pot (control task) */

static volatile uint8_t g_active_half;   /* half currently being played by PDCA */
static volatile uint8_t g_dac_mute;
static volatile TaskHandle_t g_audio_task;

/* Audit counters. */
static volatile uint32_t g_underruns;
static volatile uint32_t g_work_sum, g_work_max, g_fill_count;
static volatile uint32_t g_int_sum,  g_int_max,  g_int_count;
static uint32_t          g_prev_fill;
static uint32_t          g_max_voices;
static uint32_t          g_dac_clips;
static uint32_t          g_dac_max_abs;

static const pdca_channel_options_t PDCA_OPTIONS = {
	.pid           = AVR32_PDCA_PID_SSC_TX,
	.transfer_size = PDCA_TRANSFER_SIZE_HALF_WORD,
	.addr          = (void *)g_dac_buffer,
	.size          = AUDIO_BLOCK_HW,
	/* Prime the reload registers with the other half: the PDCA reloads only
	 * when TCR reaches zero while TCRR is non-zero. */
	.r_addr        = (void *)(g_dac_buffer + AUDIO_BLOCK_HW),
	.r_size        = AUDIO_BLOCK_HW,
};

/* The half the PDCA is not playing: the one the task may render into. */
static int16_t *fill_half(void)
{
	return g_active_half ? g_dac_buffer : &g_dac_buffer[AUDIO_BLOCK_HW];
}

void audio_init(void)
{
	static const gpio_map_t SSC_GPIO_MAP = {
		{AVR32_SSC_TX_CLOCK_0_0_PIN,      AVR32_SSC_TX_CLOCK_0_0_FUNCTION     },
		{AVR32_SSC_TX_DATA_0_0_PIN,       AVR32_SSC_TX_DATA_0_0_FUNCTION      },
		{AVR32_SSC_TX_FRAME_SYNC_0_0_PIN, AVR32_SSC_TX_FRAME_SYNC_0_0_FUNCTION}
	};
	gpio_enable_module(SSC_GPIO_MAP, sizeof(SSC_GPIO_MAP) / sizeof(SSC_GPIO_MAP[0]));

	ssc_i2s_init(&AVR32_SSC, 32000, 16, 16, SSC_I2S_MODE_STEREO_OUT,
	             sysclk_get_pba_hz());

	g_active_half = 0;
	pdca_init_channel(0, &PDCA_OPTIONS);
	compressor_init(&s_compressor);
	s_prev_valid = 0;
}

void audio_start(void)
{
	Bool irq_was_enabled = Is_global_interrupt_enabled();
	uint32_t guard;
	Disable_global_interrupt();
	pdca_disable(0);
	memset(g_dac_buffer, 0, sizeof(g_dac_buffer));
	g_active_half = 0;              /* half 0 is about to play */
	/* Bounded frame-sync alignment: never spin forever with IRQs disabled. */
	for (guard = 2000u; guard && gpio_get_pin_value(AVR32_SSC_TX_FRAME_SYNC_0_0_PIN); guard--) { }
	for (guard = 2000u; guard && !gpio_get_pin_value(AVR32_SSC_TX_FRAME_SYNC_0_0_PIN); guard--) { }
	pdca_enable(0);
	pdca_enable_interrupt_reload_counter_zero(0);   /* RCZ: ISR reloads the finished half */
	if (irq_was_enabled)
		Enable_global_interrupt();
}

void audio_recover_if_stalled(void)
{
	if (!(pdca_get_transfer_status(0) & (PDCA_TRANSFER_COMPLETE | PDCA_TRANSFER_ERROR)))
		return;

	pdca_disable(0);
	/* Errata PDCA #2: a transfer error stalls the peripheral handshake, so
	 * re-initialise the SSC as well before restarting the channel. */
	ssc_i2s_init(&AVR32_SSC, 32000, 16, 16, SSC_I2S_MODE_STEREO_OUT, sysclk_get_pba_hz());
	pdca_init_channel(0, &PDCA_OPTIONS);
	g_active_half = 0;
	audio_start();
	g_underruns++;
}

void audio_toggle_mute(void)
{
	g_dac_mute = !g_dac_mute;
}

#if (UC3C || UC3L)
ISR(pdca_int_handler, AVR32_PDCA_IRQ_GROUP0, 0)
#else
ISR(pdca_int_handler, AVR32_PDCA_IRQ_GROUP, 0)
#endif
{
	BaseType_t woken = pdFALSE;

	if (g_active_half) {
		pdca_reload_channel(0, (void *)g_dac_buffer, AUDIO_BLOCK_HW);
		g_active_half = 0;
	} else {
		pdca_reload_channel(0, (void *)(g_dac_buffer + AUDIO_BLOCK_HW), AUDIO_BLOCK_HW);
		g_active_half = 1;
	}
	if (g_audio_task)
		vTaskNotifyGiveFromISR(g_audio_task, &woken);
	(void)woken;   /* the task is scheduled at the next tick (1 ms) */
}

void audio_register_interrupts(void)
{
	INTC_register_interrupt(&pdca_int_handler, AVR32_PDCA_IRQ_0, AVR32_INTC_INT0);
}

/* Drain note events into the synthesizer, then render one half block. */
void audio_task(void *pv)
{
	QueueHandle_t q = PlayerNoteQueue();
	(void)pv;

	g_audio_task = xTaskGetCurrentTaskHandle();

	for (;;) {
		/* Fill on the PDCA half-block interrupt; if that IRQ does not arrive
		 * (e.g. the SSC/PDCA is not clocked), fall back to an 8 ms timeout so
		 * the USB stream still gets exactly one half block per period. */
		if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(16)) == 0)
			audio_recover_if_stalled();

		uint32_t t0 = Get_system_register(AVR32_COUNT);
		int16_t *half = fill_half();
		uint32_t vol = g_volume;

		if (q) {
			synth_evt_t e;
			while (xQueueReceive(q, &e, 0) == pdPASS) {
				switch (e.type) {
				case SYNTH_EVT_NOTE_ON:  BankNoteOn(&g_synth, e.note, e.velocity); break;
				case SYNTH_EVT_NOTE_OFF: BankNoteOff(&g_synth, e.note); break;
				case SYNTH_EVT_ALL_OFF:
					BankSilenceVoices(&g_synth);
					compressor_init(&s_compressor);
					s_prev_valid = 0;
					break;
				case SYNTH_EVT_FLUSH:
					compressor_init(&s_compressor);
					s_prev_valid = 0;
					break;
				default: break;
				}
			}
		}

		/* Render the half in 64-sample groups so the compressor keeps its 2 ms
		 * dynamics.  The look-ahead outputs the previous group, so a group's
		 * gain is applied one block later (first group after reset is silent). */
		for (int g = 0; g < (AUDIO_BLOCK_HW / 2) / 64; g++) {
			int32_t target, gain;

			for (int s = 0; s < 8; s++) {
				SynthStep(&g_synth);
				for (int k = 0; k < 8; k++)
					s_synth[s * 8 + k] = g_synth.outBuf[k];
			}

			target = compressor_block(&s_compressor, s_synth, 64);
			gain = s_compressor.gain_q15;

			if (s_prev_valid) {
				for (int j = 0; j < 64; j++) {
					int32_t comp, ov;
					int idx = (g * 64 + j) * 2;

					if (gain > target)
						gain -= (gain - target) >> COMP_ATTACK_SHIFT;
					else {
						int32_t diff = target - gain;
						gain += (diff < 128) ? diff : (diff >> COMP_RELEASE_SHIFT);
					}
					comp = (s_synth_prev[j] * gain) >> 15;
					comp = (comp * COMP_MAKEUP_NUM) >> COMP_MAKEUP_SHIFT;
					if (comp > 32767) comp = 32767;
					else if (comp < -32768) comp = -32768;
					ov = (comp * (int32_t)vol) >> 10;
					if (ov > 32767) ov = 32767;
					else if (ov < -32768) ov = -32768;
					RawOutBuffer[idx] = (int16_t)comp;
					RawOutBuffer[idx + 1] = (int16_t)comp;
					half[idx] = (int16_t)ov;
					half[idx + 1] = (int16_t)ov;
				}
			} else {
				s_prev_valid = 1;
			}
			s_compressor.gain_q15 = (uint16_t)gain;
			memcpy(s_synth_prev, s_synth, sizeof(s_synth));
		}

		/* USB mic feed: raw mix (volume independent). */
		udi_audio_capture_write(RawOutBuffer, AUDIO_BLOCK_HW / 2);

		/* Audit: clip scan + active voices + cycle counters. */
		{
			int16_t *h = half;
			int maxabs = 0;
			uint32_t clips = 0;
			if (g_dac_mute) {
				for (int i = 0; i < AUDIO_BLOCK_HW; i++)
					h[i] = 0;
			} else {
				for (int i = 0; i < AUDIO_BLOCK_HW; i++) {
					int v = h[i], aa = v < 0 ? -v : v;
					if (aa > maxabs) maxabs = aa;
					if (v >= 32760 || v <= -32760) clips++;
				}
			}
			if ((uint32_t)maxabs > g_dac_max_abs) g_dac_max_abs = (uint32_t)maxabs;
			g_dac_clips += clips;
		}
		if (g_synth.activeCount > g_max_voices)
			g_max_voices = g_synth.activeCount;

		{
			uint32_t t1 = Get_system_register(AVR32_COUNT);
			uint32_t work = t1 - t0;
			if (work > g_work_max) g_work_max = work;
			g_work_sum += work; g_fill_count++;
			if (g_prev_fill) {
				uint32_t interval = t0 - g_prev_fill;
				g_int_sum += interval; g_int_count++;
				if (interval > g_int_max) g_int_max = interval;
			}
			g_prev_fill = t0;
		}
	}
}

void audio_stats_take(audio_stats_t *out)
{
	out->cpu_hz     = sysclk_get_cpu_hz();
	out->fill_avg   = g_fill_count ? g_work_sum / g_fill_count : 0;
	out->fill_max   = g_work_max;
	out->int_avg    = g_int_count ? g_int_sum / g_int_count : 0;
	out->int_max    = g_int_max;
	out->underruns  = g_underruns;
	out->fill_count = g_fill_count;
	out->dac_max_abs = g_dac_max_abs;
	out->dac_clips  = g_dac_clips;
	out->max_voices = g_max_voices;
	out->muted      = g_dac_mute;

	g_work_sum = g_work_max = g_fill_count = 0;
	g_int_sum  = g_int_max  = g_int_count  = 0;
	g_underruns = 0;
	g_dac_max_abs = 0; g_dac_clips = 0; g_max_voices = 0;
}
