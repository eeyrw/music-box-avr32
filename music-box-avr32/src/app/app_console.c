/**
 * \file app_console.c
 * \brief CDC debug console: pot/volume streaming and audio-engine statistics.
 */
#include <stdio.h>
#include <asf.h>
#include "app_console.h"
#include "app_audio.h"
#include "app_pot.h"
#include "udi_audio.h"
#include "BankFlash.h"

static uint8_t  g_stream_en;
static uint32_t g_stream_div;
static audio_stats_t s_stats;
static char s_line[128];

static void report_stats(void)
{
	int n;

	audio_stats_take(&s_stats);

	n = snprintf(s_line, sizeof(s_line),
		"CPU=%lu fillAvg=%lu fillMax=%lu intAvg=%lu intMax=%lu und=%lu n=%lu\n",
		(unsigned long)s_stats.cpu_hz,
		(unsigned long)s_stats.fill_avg, (unsigned long)s_stats.fill_max,
		(unsigned long)s_stats.int_avg,  (unsigned long)s_stats.int_max,
		(unsigned long)s_stats.underruns, (unsigned long)s_stats.fill_count);
	if (n > 0 && udi_cdc_is_tx_ready())
		udi_cdc_write_buf(s_line, n);

	n = snprintf(s_line, sizeof(s_line),
		"I2S max=%lu clip=%lu mute=%d voices=%lu\n",
		(unsigned long)s_stats.dac_max_abs, (unsigned long)s_stats.dac_clips,
		(int)s_stats.muted, (unsigned long)s_stats.max_voices);
	if (n > 0 && udi_cdc_is_tx_ready())
		udi_cdc_write_buf(s_line, n);

	/* Asynchronous UAC1 capture state: dynamic 31/32/33-sample packets,
	 * ring margin and endpoint submit failures (see docs/UAC_Review.md §10). */
	{
		uint32_t ud, uu, up, ef, lv, en, p31, p32, p33;

		udi_audio_capture_stats(&ud, &uu, &up, &ef, &lv, &en);
		udi_audio_capture_pkt_stats(&p31, &p32, &p33);
		n = snprintf(s_line, sizeof(s_line),
			"UAC drop=%lu under=%lu pkt=%lu epfail=%lu lvl=%lu en=%lu "
			"p31=%lu p32=%lu p33=%lu\n",
			(unsigned long)ud, (unsigned long)uu, (unsigned long)up,
			(unsigned long)ef, (unsigned long)lv, (unsigned long)en,
			(unsigned long)p31, (unsigned long)p32, (unsigned long)p33);
		if (n > 0 && udi_cdc_is_tx_ready())
			udi_cdc_write_buf(s_line, n);
	}
}

void console_service(void)
{
	while (udi_cdc_is_rx_ready()) {
		int ch = udi_cdc_getc();
		switch (ch) {
		case 'S': g_stream_en = 1; break;
		case 'X': g_stream_en = 0; break;
		case 'M': audio_toggle_mute(); break;
		case 'C': report_stats(); break;
		case 'B': {
			uint32_t len = 0;
			bank_state_t st = bank_flash_state(&len);
			int n = snprintf(s_line, sizeof(s_line),
				"BANK state=%d len=%lu start=0x%08lX size=%lu\n",
				(int)st, (unsigned long)len,
				(unsigned long)BANK_FLASH_START,
				(unsigned long)BANK_FLASH_SIZE);
			if (n > 0 && udi_cdc_is_tx_ready())
				udi_cdc_write_buf(s_line, n);
			break;
		}
		case 'F': {
			uint32_t bad = 0;
			int rc = bank_flash_self_test(&bad);
			int n = snprintf(s_line, sizeof(s_line),
				"FLASH selftest rc=%d bad=%lu\n",
				rc, (unsigned long)bad);
			if (n > 0 && udi_cdc_is_tx_ready())
				udi_cdc_write_buf(s_line, n);
			break;
		}
		default:
			if (udi_cdc_is_tx_ready())
				udi_cdc_putc((char)ch);
			break;
		}
	}
}

void console_adc_stream_service(void)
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
		             (int)pot_last_raw(), (int)g_volume);
		if (n > 0 && udi_cdc_is_tx_ready())
			udi_cdc_write_buf(line, n);
	}
}
