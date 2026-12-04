/**
 * \file app_audio.c
 * \brief Audio engine: I2S/SSC output via PDCA double buffering, synth fill,
 *        USB mic feed, and DAC-stream auditing.
 */
#include <avr32/io.h>
#include <asf.h>
#include "Player.h"
#include "app_audio.h"
#include "app_led.h"

/* Synth_avr32.S SynthAsmFrame accumulates into a fixed int32 frame buffer of
 * 256 entries; keep the half-block frame count within that. */
#if (AUDIO_BLOCK_HW / 2) > 256
#error "AUDIO_BLOCK_HW/2 exceeds SynthAccum capacity in Synth_avr32.S"
#endif

/* DAC output: two interleaved-stereo half blocks the PDCA alternates between. */
static int16_t g_dac_buffer[AUDIO_BLOCK_HW * 2];

/* Written by Synth_avr32.S (symbol RawOutBuffer). */
int16_t RawOutBuffer[AUDIO_BLOCK_HW];

static volatile uint8_t g_active_half;   /* 0 = first half, 1 = second */
static volatile uint8_t g_fill_request;  /* set by ISR: free half needs refilling */
static volatile uint8_t g_dac_mute;      /* feed zeros to the DAC (isolation test) */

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
	.r_addr        = NULL,
	.r_size        = 0,
};

static int16_t *active_half(void)
{
	return g_active_half ? &g_dac_buffer[AUDIO_BLOCK_HW] : g_dac_buffer;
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
	g_fill_request = 0;

	/* Do NOT start TX here: RCZ would fire before the INTC vector is
	 * registered. audio_start() enables it after INTC setup. */
	pdca_init_channel(0, &PDCA_OPTIONS);
}

void audio_start(void)
{
	/* Align PDCA start to the SSC frame boundary to avoid random L/R inversion
	 * (see AVR32788 4.4.1). Also used to resume after an underrun. */
	Bool irq_was_enabled = Is_global_interrupt_enabled();
	Disable_global_interrupt();
	pdca_disable(0);
	while (gpio_get_pin_value(AVR32_SSC_TX_FRAME_SYNC_0_0_PIN));
	while (!gpio_get_pin_value(AVR32_SSC_TX_FRAME_SYNC_0_0_PIN));
	pdca_enable(0);
	pdca_enable_interrupt_reload_counter_zero(0);
	if (irq_was_enabled)
		Enable_global_interrupt();
}

void audio_recover_if_stalled(void)
{
	if (!pdca_get_channel_status(0)) {
		pdca_init_channel(0, &PDCA_OPTIONS);
		g_active_half = 0;
		g_fill_request = 1;
		audio_start();
		g_underruns++;
	}
}

uint8_t audio_fill_pending(void)
{
	return g_fill_request;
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
	if (g_active_half) {
		pdca_reload_channel(0, (void *)g_dac_buffer, AUDIO_BLOCK_HW);
		g_active_half = 0;
	} else {
		pdca_reload_channel(0, (void *)(g_dac_buffer + AUDIO_BLOCK_HW), AUDIO_BLOCK_HW);
		g_active_half = 1;
	}
	g_fill_request = 1;
}

void audio_register_interrupts(void)
{
	INTC_register_interrupt(&pdca_int_handler, AVR32_PDCA_IRQ_0, AVR32_INTC_INT0);
}

void audio_fill_block(Player *p)
{
	int16_t *half = active_half();
	uint32_t t0 = Get_system_register(AVR32_COUNT);

	/* Synth writes volume-scaled I2S samples to 'half' and the raw mix to
	 * RawOutBuffer (both in Synth_avr32.S). */
	SynthAsmFrame(&p->mainSynthesizer, half, AUDIO_BLOCK_HW);

	/* Audit: active voices. */
	{
		uint32_t voices = 0;
		for (int i = 0; i < POLY_NUM; i++)
			if (p->mainSynthesizer.SoundUnitList[i].envelopeLevel)
				voices++;
		if (voices > g_max_voices)
			g_max_voices = voices;
	}

	/* USB mic feed: raw mix (volume independent). */
	udi_audio_capture_write(RawOutBuffer, AUDIO_BLOCK_HW / 2);

	/* LED VU peak over the raw mix. */
	{
		int peak = 0;
		for (int i = 0; i < AUDIO_BLOCK_HW; i++) {
			int v = RawOutBuffer[i];
			if (v < 0) v = -v;
			if (v > peak) peak = v;
		}
		led_update(peak);
	}

	/* DAC clip scan. */
	{
		int maxabs = 0;
		uint32_t clips = 0;
		for (int i = 0; i < AUDIO_BLOCK_HW; i++) {
			int v = half[i], a = (v < 0) ? -v : v;
			if (a > maxabs) maxabs = a;
			if (v >= 32760 || v <= -32760) clips++;
		}
		if ((uint32_t)maxabs > g_dac_max_abs) g_dac_max_abs = (uint32_t)maxabs;
		g_dac_clips += clips;
	}

	/* Isolation test: feed the DAC zeros while clocks keep running. */
	if (g_dac_mute)
		for (int i = 0; i < AUDIO_BLOCK_HW; i++)
			half[i] = 0;

	g_fill_request = 0;

	/* Advance the per-sample player state for one block. */
	for (int i = 0; i < AUDIO_BLOCK_HW; i += 2)
		Player32kProc(p);

	/* Audit: work time and inter-fill interval (CPU cycle counter). */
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
