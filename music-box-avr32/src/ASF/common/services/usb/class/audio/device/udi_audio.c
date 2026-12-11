/**
 * \file
 *
 * \brief USB Audio (UAC1 microphone capture) interface - MONO (1 channel).
 *
 * Adaptive isochronous IN stream, no feedback. The synth produces stereo;
 * this class down-mixes to mono and, each SOF, sends 32 or 33 mono samples
 * (fine-tuned to keep the ring balanced).
 */

#include "conf_usb.h"
#include "usb_protocol.h"
#include "udd.h"
#include "udc.h"
#include "udi_audio.h"
#include <string.h>

#define AUD_RING_SAMPLES   1024   /* mono int16 samples */
#define AUD_MAX_PKT_SAMP   33     /* max mono samples per 1ms frame */

COMPILER_WORD_ALIGNED static int16_t udi_audio_ring[AUD_RING_SAMPLES];
static volatile uint32_t udi_audio_head = 0;
static volatile uint32_t udi_audio_tail = 0;

COMPILER_WORD_ALIGNED static uint8_t udi_audio_pkt[AUD_MAX_PKT_SAMP * 2];
static volatile bool udi_audio_tx_busy = false;
static volatile uint8_t udi_audio_alt = 0;
static int16_t udi_audio_last = 0;   /* last sample, held on momentary underflow */

/* ---------------- AudioControl interface (no endpoints) ----------------- */
static bool udi_audio_ac_enable(void) { return true; }
static void udi_audio_ac_disable(void) { }
static bool udi_audio_ac_setup(void) { return false; }
static uint8_t udi_audio_ac_getsetting(void) { return 0; }

UDC_DESC_STORAGE udi_api_t udi_api_audio_ac = {
	.enable = udi_audio_ac_enable,
	.disable = udi_audio_ac_disable,
	.setup = udi_audio_ac_setup,
	.getsetting = udi_audio_ac_getsetting,
};

/* ---------------- Capture data path (stereo in -> mono out) ------------- */
static uint32_t udi_audio_level(void)
{
	return (udi_audio_head + AUD_RING_SAMPLES - udi_audio_tail) % AUD_RING_SAMPLES;
}

uint32_t udi_audio_capture_free(void)
{
	return AUD_RING_SAMPLES - 1 - udi_audio_level();
}

uint32_t udi_audio_capture_write(const int16_t *frames, uint32_t nb_frames)
{
	uint32_t n = 0;
	while (n < nb_frames) {
		uint32_t next = (udi_audio_head + 1) % AUD_RING_SAMPLES;
		if (next == udi_audio_tail)
			break; /* full */
		int32_t l = frames[n * 2 + 0];
		int32_t r = frames[n * 2 + 1];
		udi_audio_ring[udi_audio_head] = (int16_t)((l + r) / 2); /* down-mix */
		udi_audio_head = next;
		n++;
	}
	return n;
}

static void udi_audio_tx_done(udd_ep_status_t status, iram_size_t n, udd_ep_id_t ep)
{
	(void)status; (void)n; (void)ep;
	udi_audio_tx_busy = false;
}

/* Called at each SOF: send one mono packet (32 or 33 samples) per frame. */
static void udi_audio_as_sof(void)
{
	if (udi_audio_alt != 1 || udi_audio_tx_busy)
		return;

	uint32_t level = udi_audio_level();
	/* Keep the ring around 1/4 full. With 256-sample bursty writes this keeps
	 * the level far from both underflow and overflow, so the 32/33 pattern
	 * self-regulates to the true synth rate without ever running dry. */
	uint32_t n = (level >= (AUD_RING_SAMPLES / 4)) ? AUD_MAX_PKT_SAMP
	                                               : (AUD_MAX_PKT_SAMP - 1);

	/* Always emit a FULL 32/33-sample packet. A short packet would make the
	 * host's stream skip samples (audible "missing sample" click), so on a
	 * momentary underflow we hold the last sample instead of shortening it. */
	for (uint32_t i = 0; i < n; i++) {
		int16_t s = udi_audio_last;
		if (udi_audio_tail != udi_audio_head) {
			s = udi_audio_ring[udi_audio_tail];
			udi_audio_tail = (udi_audio_tail + 1) % AUD_RING_SAMPLES;
			udi_audio_last = s;
		}
		udi_audio_pkt[i * 2 + 0] = (uint8_t)(s);
		udi_audio_pkt[i * 2 + 1] = (uint8_t)(s >> 8);
	}
	udi_audio_tx_busy = udd_ep_run(UDI_AUDIO_EP_IN, false, udi_audio_pkt,
			n * 2, udi_audio_tx_done);
}

static bool udi_audio_as_enable(void)
{
	/* enable() is also called with alt 0 at SET_CONFIGURATION; report the
	 * setting the host actually selected instead of forcing alt 1. */
	udi_audio_alt = udc_get_interface_desc()->bAlternateSetting;
	udi_audio_tx_busy = false;
	return true;
}

static void udi_audio_as_disable(void)
{
	udd_ep_abort(UDI_AUDIO_EP_IN);
	udi_audio_tx_busy = false;
	udi_audio_alt = 0;
}

static bool udi_audio_as_setup(void) { return false; }
static uint8_t udi_audio_as_getsetting(void) { return udi_audio_alt; }

UDC_DESC_STORAGE udi_api_t udi_api_audio_as = {
	.enable = udi_audio_as_enable,
	.disable = udi_audio_as_disable,
	.setup = udi_audio_as_setup,
	.getsetting = udi_audio_as_getsetting,
	.sof_notify = udi_audio_as_sof,
};
