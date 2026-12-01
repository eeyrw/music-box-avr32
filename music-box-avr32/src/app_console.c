/**
 * \file app_console.c
 * \brief CDC debug console: pot/volume streaming and audio-engine statistics.
 */
#include <stdio.h>
#include <asf.h>
#include "Player.h"
#include "app_console.h"
#include "app_audio.h"
#include "app_pot.h"

static uint8_t  g_stream_en;
static uint32_t g_stream_div;

static void report_stats(void)
{
	audio_stats_t st;
	char line[128];
	int n;

	audio_stats_take(&st);

	n = snprintf(line, sizeof(line),
		"CPU=%lu fillAvg=%lu fillMax=%lu intAvg=%lu intMax=%lu und=%lu n=%lu\n",
		(unsigned long)st.cpu_hz,
		(unsigned long)st.fill_avg, (unsigned long)st.fill_max,
		(unsigned long)st.int_avg,  (unsigned long)st.int_max,
		(unsigned long)st.underruns, (unsigned long)st.fill_count);
	if (n > 0 && udi_cdc_is_tx_ready())
		udi_cdc_write_buf(line, n);

	n = snprintf(line, sizeof(line),
		"I2S max=%lu clip=%lu mute=%d voices=%lu\n",
		(unsigned long)st.dac_max_abs, (unsigned long)st.dac_clips,
		(int)st.muted, (unsigned long)st.max_voices);
	if (n > 0 && udi_cdc_is_tx_ready())
		udi_cdc_write_buf(line, n);
}

void console_service(Player *p)
{
	(void)p;
	while (udi_cdc_is_rx_ready()) {
		int ch = udi_cdc_getc();
		switch (ch) {
		case 'S': g_stream_en = 1; break;
		case 'X': g_stream_en = 0; break;
		case 'M': audio_toggle_mute(); break;
		case 'C': report_stats(); break;
		default:
			if (udi_cdc_is_tx_ready())
				udi_cdc_putc((char)ch);
			break;
		}
	}
}

void console_adc_stream_service(Player *p)
{
	if (!g_stream_en) {
		g_stream_div = 0;
		return;
	}
	if (++g_stream_div >= 16) {
		char line[24];
		int n;
		g_stream_div = 0;
		n = snprintf(line, sizeof(line), "%d,%d\n",
		             (int)pot_last_raw(), (int)p->mainSynthesizer.volume);
		if (n > 0 && udi_cdc_is_tx_ready())
			udi_cdc_write_buf(line, n);
	}
}
