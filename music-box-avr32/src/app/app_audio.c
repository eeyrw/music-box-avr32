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
#include "prof_timer.h"
#include "app_led.h"
#include "compressor.h"
#include "audio_gain.h"
#include "print_funcs.h"

extern Synthesizer g_synth;

/* Compressor: 64-sample (2 ms) analysis blocks with one block of look-ahead,
 * matching the PIC32 reference. */
static compressor_t s_compressor;
static int32_t s_synth[AUDIO_BLOCK_HW / 2];
static int32_t s_synth_prev[AUDIO_BLOCK_HW / 2];
static uint8_t s_prev_valid;
typedef char comp_block_check_t[(COMP_BLOCK_SAMPLES == 64) ? 1 : -1];

/* Quadratic dB volume taper (0..1023 -> Q15 gain), copied from the PIC32
 * reference; applied to the compressed mix per sample. */
#define POT_ADC_MAX       1023u
#define POT_DB_MIN        (-60)
#define POT_DB_MAX        0
#define POT_DB_RANGE_DB   (POT_DB_MAX - POT_DB_MIN)

static uint16_t volume_gain_q15(uint16_t adc)
{
	uint32_t pos, norm, norm2, att_q8;

	if (adc > POT_ADC_MAX)
		adc = POT_ADC_MAX;
	pos  = (uint32_t)(POT_ADC_MAX - adc);
	norm = (pos * 65535u) / POT_ADC_MAX;
	norm2 = (norm * norm) >> 16;
	att_q8 = (norm2 * (uint32_t)(POT_DB_RANGE_DB * 256)) >> 16;
	return audio_gain_from_atten_q8(att_q8);
}

/* DAC output: two interleaved-stereo half blocks the PDCA alternates between. */
static int16_t g_dac_buffer[AUDIO_BLOCK_HW * 2];

/* Stereo-interleaved capture buffer for the USB mic.  It carries the
 * compressor output (post-compressor, pre-volume, L=R); the USB capture
 * writer down-mixes it to mono. */
int16_t MicCaptureBuffer[AUDIO_BLOCK_HW];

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
static volatile uint32_t g_synth_sum, g_synth_max, g_synth_count;
static volatile uint32_t g_synth_peak;   /* pre-compressor peak, for the VU LED */

uint32_t app_audio_synth_peak(void)
{
	return g_synth_peak;
}

static const pdca_channel_options_t PDCA_OPTIONS = {
	.pid           = AVR32_PDCA_PID_SSC_TX,
	.transfer_size = PDCA_TRANSFER_SIZE_HALF_WORD,
	.addr          = (void *)g_dac_buffer,
	.size          = AUDIO_BLOCK_HW,
	.r_addr        = NULL,
	.r_size        = 0,
};

/* The half the PDCA is not playing: the one the task may render into. */
static int16_t *fill_half(void)
{
	return g_active_half ? &g_dac_buffer[AUDIO_BLOCK_HW] : g_dac_buffer;
}

/* Temporary DAC-path isolation: constant DC, bypasses synth + compressor.
 * 1 = output a fixed 800 (-32 dBFS) so the speaker must be silent if the
 * DAC/PDCA/amp path is healthy; any crackle then points at that hardware. */
#define DAC_TEST_DC 0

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

		unsigned long t0 = prof_ticks();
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
				case SYNTH_EVT_BANK_RELOAD:
					/* Runs in the audio task, the only context that walks
					 * s_bank/s_pcm_base, so the new bank is picked up at the
					 * next block without racing a render. */
					SynthBankReload();
					break;
				default: break;
				}
			}
		}

		/* Mirrors the PIC32 render_buffer(): pass 1 renders the whole half
		 * (256 mono samples) pre-volume, so the compressor sees a pot-independent
		 * signal; pass 2 outputs the previous block with the gain derived from
		 * this block (one block of look-ahead). */
		uint32_t volume_q15 = volume_gain_q15((uint16_t)vol);
		for (int j = 0; j < AUDIO_BLOCK_HW / 2; j += SYNTH_BLOCK_SAMPLES) {
			unsigned long rs0 = prof_ticks();
			SynthStep(&g_synth);
			memcpy(&s_synth[j], g_synth.outBuf,
			       SYNTH_BLOCK_SAMPLES * sizeof(int32_t));
			{
				unsigned long rs1 = prof_ticks();
				uint32_t d = prof_delta(rs0, rs1) * PROF_TC_SCALE;
				g_synth_sum += d;
				if (d > g_synth_max) g_synth_max = d;
				g_synth_count++;
			}
		}

		int32_t target, gain;
		#if COMP_BYPASS
		target = 32768;                 /* compressor off */
		#else
		target = compressor_block(&s_compressor, s_synth, AUDIO_BLOCK_HW / 2);
		#endif
		/* First block after reset: use the current block directly (PIC32). */
		if (!s_prev_valid) {
			memcpy(s_synth_prev, s_synth, sizeof(s_synth));
			s_prev_valid = 1;
		}
		#if COMP_BYPASS
		gain = 32768;
		#else
		gain = s_compressor.gain_q15;
		#endif

		int32_t pk = 0;
		for (int j = 0; j < AUDIO_BLOCK_HW / 2; j++) {
			int32_t comp, ov;
			int16_t rec;
			int idx = j * 2;

			{
				int32_t sv = s_synth_prev[j];
				if (sv < 0) sv = -sv;
				if (sv > pk) pk = sv;
			}

			#if !COMP_BYPASS
			if (gain > target)
				gain -= (gain - target) >> COMP_ATTACK_SHIFT;
			else if (gain < target) {
				int32_t diff = target - gain;
				gain += (diff < 128) ? diff : (diff >> COMP_RELEASE_SHIFT);
			}
			/* int64: the multi-voice sum can exceed 65535, so the gain
			 * multiply must not be done in 32 bits (it overflows). */
			comp = (int32_t)(((int64_t)s_synth_prev[j] * gain) >> 15);
			comp = (comp * COMP_MAKEUP_NUM) >> COMP_MAKEUP_SHIFT;
			#else
			comp = s_synth_prev[j] >> 1; /* bypass, fixed -6 dB headroom */
			#endif
			ov = (int32_t)(((int64_t)comp * volume_q15) >> 15);
			{
				/* AVR32UC max/min: clamp each value in two instructions. */
				int32_t t;
				__asm__("max %0, %1, %2" : "=r"(t) : "r"(ov), "r"(-32768));
				__asm__("min %0, %1, %2" : "=r"(ov) : "r"(t), "r"(32767));
				__asm__("max %0, %1, %2" : "=r"(t) : "r"(comp), "r"(-32768));
				__asm__("min %0, %1, %2" : "=r"(t) : "r"(t), "r"(32767));
				rec = (int16_t)t;
			}
			MicCaptureBuffer[idx] = rec;
			MicCaptureBuffer[idx + 1] = rec;
			half[idx] = (int16_t)ov;
			half[idx + 1] = (int16_t)ov;
		}
		g_synth_peak = (uint32_t)pk;
		#if !COMP_BYPASS
		s_compressor.gain_q15 = (uint16_t)gain;
		#endif
		memcpy(s_synth_prev, s_synth, sizeof(s_synth));

		/* USB mic feed: post-compressor, pre-volume (volume independent). */
		udi_audio_capture_write(MicCaptureBuffer, AUDIO_BLOCK_HW / 2);

#if DAC_TEST_DC
		/* Isolation: constant DC on both the DAC half and the USB feed. */
		{
			int16_t *h = half;
			for (int i = 0; i < AUDIO_BLOCK_HW; i++) {
				h[i] = 800;
				MicCaptureBuffer[i] = 800;
			}
		}
#endif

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
			unsigned long t1 = prof_ticks();
			uint32_t work = prof_delta(t0, t1) * PROF_TC_SCALE;
			if (work > g_work_max) g_work_max = work;
			g_work_sum += work; g_fill_count++;
			if (g_prev_fill) {
				uint32_t interval = prof_delta(g_prev_fill, t0) * PROF_TC_SCALE;
				g_int_sum += interval; g_int_count++;
				if (interval > g_int_max) g_int_max = interval;
			}
			g_prev_fill = t0;
		}
	}
}

void audio_stats_take(audio_stats_t *out)
{
	portENTER_CRITICAL();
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
	out->synth_avg  = g_synth_count ? g_synth_sum / g_synth_count : 0;
	out->synth_max  = g_synth_max;
	out->muted      = g_dac_mute;

	/* Reset the averaging/window counters, but KEEP the peak counters
	 * (g_work_max / g_int_max / g_synth_max / g_max_voices / g_dac_max_abs /
	 * g_dac_clips) as all-time maxima so a debugger can read the worst case
	 * after a load test. */
	g_work_sum = g_fill_count = 0;
	g_int_sum  = g_int_count  = 0;
	g_synth_sum = g_synth_count = 0;
	g_underruns = 0;                 /* per-window underrun count */
	portEXIT_CRITICAL();
}
