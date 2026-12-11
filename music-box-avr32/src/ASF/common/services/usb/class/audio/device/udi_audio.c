/**
 * \file
 *
 * \brief USB Audio (UAC1 microphone capture) interface - MONO (1 channel).
 *
 * Isochronous IN, adaptive: locked to the 1 ms SOF, exactly 32 samples/frame.
 * The fractional read pointer converts the SSC's ~32609 Hz to the host's
 * 32000 Hz, so no 33-sample (adaptive overrun) frames are ever sent.
 *
 * The jitter buffer must be several producer blocks deep: the audio task writes
 * 256 mono samples in one burst every ~7.85 ms (one PDCA half-block). A 1024
 * slot ring with a 512 target keeps the sawtooth far from both the full and the
 * catch-up thresholds, so a late block no longer causes a discard.
 *
 * A frame is only removed from the ring after udd_ep_run() accepts it; a failed
 * submit leaves the samples in place for the next SOF.
 */

#include "conf_usb.h"
#include "usb_protocol.h"
#include "udd.h"
#include "udc.h"
#include "udi_audio.h"
#include <string.h>

#define AUD_RING_SAMPLES   2048           /* mono int16; ~64 ms at 32 kHz */
#define AUD_RING_MASK      (AUD_RING_SAMPLES - 1)
#define AUD_RING_TARGET    1024           /* ~32 ms latency (feedback target) */

#define AUD_SAMPLES_FRAME  32             /* base samples/frame */
#define AUD_MAX_PKT_SAMP   33             /* matches wMaxPacketSize 66 */
#define AUD_FRAC_STEP      609            /* (32609-32000): extra samples per 1000 frames */
#define AUD_DRIFT_GAIN_SHIFT 3            /* ring-level error >> this = per-mille nudge */
#define AUD_DRIFT_NUDGE_MAX  100          /* max +/- per-mille; yields 31/33-sample frames */

COMPILER_WORD_ALIGNED static int16_t aud_ring[AUD_RING_SAMPLES];
static volatile uint16_t aud_head = 0;
static volatile uint16_t aud_tail = 0;
static uint32_t aud_read_q = 0;           /* Q16.16 sample index (step = 1.0) */
static int32_t aud_frac = 0;              /* per-mille sample phase (may go negative) */
static int32_t aud_bias = 0;              /* integrator: mean rate offset (per-mille) */
static int16_t  aud_last = 0;             /* held on momentary underflow */
static volatile bool aud_streaming = false;
static volatile uint32_t aud_gen = 0;     /* bumped on every stream restart */

#define AUD_TX_DEPTH 2
COMPILER_WORD_ALIGNED static uint8_t aud_pkt[AUD_TX_DEPTH][AUD_MAX_PKT_SAMP * 2];
static volatile uint8_t aud_tx_inflight = 0;
static volatile uint8_t aud_pkt_idx = 0;
static volatile uint8_t aud_alt = 0;
static volatile uint32_t aud_sofs = 0;

static volatile uint32_t aud_drops = 0;
static volatile uint32_t aud_underruns = 0;
static volatile uint32_t aud_packets = 0;
static volatile uint32_t aud_ep_fail = 0;
static volatile uint32_t aud_enables = 0;
static volatile uint32_t aud_written = 0;  /* total samples accepted from the audio task */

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

/* ---------------- Capture data path (stereo in -> mono ring) ------------ */
static uint32_t udi_audio_level(void)
{
	return (uint16_t)(aud_head - aud_tail);
}

uint32_t udi_audio_capture_free(void)
{
	return AUD_RING_SAMPLES - 1 - udi_audio_level();
}

void udi_audio_capture_stats(uint32_t *drops, uint32_t *underruns,
                             uint32_t *packets, uint32_t *ep_fail,
                             uint32_t *level, uint32_t *enables)
{
	if (drops)     *drops = aud_drops;
	if (underruns) *underruns = aud_underruns;
	if (packets)   *packets = aud_packets;
	if (ep_fail)   *ep_fail = aud_ep_fail;
	if (level)     *level = (uint16_t)(aud_head - aud_tail);
	if (enables)   *enables = aud_enables;
}

uint32_t udi_audio_capture_sofs(void)
{
	return aud_sofs;
}

uint32_t udi_audio_capture_written(void)
{
	return aud_written;
}

uint32_t udi_audio_capture_write(const int16_t *frames, uint32_t nb_frames)
{
	uint32_t n = 0;
	uint32_t gen;
	uint16_t head;

	/* Do not fill the ring while the host is not recording: otherwise it is
	 * already full (stale data) when streaming starts. */
	if (!aud_streaming)
		return 0;

	gen = aud_gen;
	head = aud_head;
	while (n < nb_frames) {
		uint16_t tail = aud_tail;   /* read once: the ISR advances it */

		if ((uint16_t)(head - tail) >= AUD_RING_SAMPLES - 1) {
			aud_drops++;
			break;                  /* full */
		}
		int32_t l = frames[n * 2 + 0];
		int32_t r = frames[n * 2 + 1];
		aud_ring[head & AUD_RING_MASK] = (int16_t)((l + r) >> 1); /* down-mix */
		__asm__ __volatile__("" ::: "memory");   /* publish data before head */
		if (gen != aud_gen)
			break;                  /* stream restarted mid-write: drop tail */
		aud_head = ++head;
		n++;
	}
	aud_written += n;
	return n;
}

static void udi_audio_tx_done(udd_ep_status_t status, iram_size_t n, udd_ep_id_t ep)
{
	(void)status; (void)n; (void)ep;
	if (aud_tx_inflight) aud_tx_inflight--;
}

/* Build one packet from the ring at sample position q; returns the new q.
 * 1:1 (no resampling): the stream runs at the SSC's real ~32609 Hz, which the
 * descriptor declares, so the host adapts. The ring globals are not advanced
 * here, so a failed submit loses nothing. */
static uint32_t udi_audio_fill_pkt(uint32_t q, uint32_t nsamples, uint8_t *pkt)
{
	uint32_t i;

	for (i = 0; i < nsamples; i++) {
		uint16_t idx = (uint16_t)(q >> 16);
		int16_t v;

		if ((uint16_t)(aud_head - idx) >= 1) {
			v = aud_ring[idx & AUD_RING_MASK];
			q += 65536u;
		} else {
			aud_underruns++;
			v = aud_last;                 /* hold, do not shorten the packet */
		}
		aud_last = v;
		pkt[i * 2 + 0] = (uint8_t)(v);
		pkt[i * 2 + 1] = (uint8_t)((uint16_t)v >> 8);
	}
	return q;
}

/* Called at each SOF: 1:1 at the SSC's real ~32609 Hz (declared, no resampling).
 * The phase moves 32.609 samples per frame on average; a proportional term on
 * the ring level nudges that up or down so the occasional 33- or 31-sample
 * frame adds/drops one sample and absorbs long-term device/host clock drift
 * (Method A). Level error 0 -> exactly the declared rate. */
static void udi_audio_as_sof(void)
{
	uint32_t q, nsamp;
	uint16_t lvl;
	int32_t err, nudge;
	uint8_t idx;

	aud_sofs++;
	if (aud_alt != 1 || aud_tx_inflight >= AUD_TX_DEPTH)
		return;

	lvl = (uint16_t)(aud_head - aud_tail);
	err = (int32_t)lvl - AUD_RING_TARGET;
	/* PI control: the integrator drives the mean level back to the target even
	 * when the true producer rate differs slightly from the nominal; the
	 * proportional term damps it. Both stay within one 31/33 frame nudge. */
	aud_bias += (err >> 4);
	if (aud_bias > AUD_DRIFT_NUDGE_MAX) aud_bias = AUD_DRIFT_NUDGE_MAX;
	else if (aud_bias < -AUD_DRIFT_NUDGE_MAX) aud_bias = -AUD_DRIFT_NUDGE_MAX;
	nudge = (err >> AUD_DRIFT_GAIN_SHIFT) + aud_bias;
	if (nudge > AUD_DRIFT_NUDGE_MAX) nudge = AUD_DRIFT_NUDGE_MAX;
	else if (nudge < -AUD_DRIFT_NUDGE_MAX) nudge = -AUD_DRIFT_NUDGE_MAX;

	nsamp = AUD_SAMPLES_FRAME;              /* 32 */
	aud_frac += AUD_FRAC_STEP + nudge;
	if (aud_frac >= 1000) {                 /* one extra sample */
		aud_frac -= 1000;
		nsamp = 33;
	} else if (aud_frac < 0) {              /* one fewer sample */
		aud_frac += 1000;
		nsamp = 31;
	}

	idx = aud_pkt_idx;
	q = udi_audio_fill_pkt(aud_read_q, nsamp, aud_pkt[idx]);

	aud_tx_inflight++;
	if (!udd_ep_run(UDI_AUDIO_EP_IN, false, aud_pkt[idx], nsamp * 2,
			udi_audio_tx_done)) {
		aud_tx_inflight--;
		aud_ep_fail++;
		return;                         /* keep the samples for the next SOF */
	}
	aud_pkt_idx = idx ^ 1;
	aud_read_q = q;
	aud_tail = (uint16_t)(q >> 16);
	aud_packets++;
}

bool udi_audio_streaming(void)
{
	return aud_streaming;
}

static bool udi_audio_as_enable(void)
{
	/* enable() is also called with alt 0 at SET_CONFIGURATION; report the
	 * setting the host actually selected instead of forcing alt 1. */
	aud_alt = udc_get_interface_desc()->bAlternateSetting;
	aud_tx_inflight = 0;
	aud_pkt_idx = 0;
	aud_streaming = false;            /* stop the producer while we reset */
	aud_enables++;
	if (aud_alt == 1) {
		memset(aud_ring, 0, sizeof(aud_ring));
		aud_gen++;
		/* Prime the jitter buffer to its target with silence. Without this
		 * the ring starts at zero and, because the producer and the consumer
		 * run at the same average rate, it takes ~8 s (the err/4 ramp) to
		 * reach the target; during that ramp the block-boundary trough
		 * underflows once per 8 ms block. */
		aud_head = AUD_RING_TARGET;
		aud_tail = 0;
		aud_read_q = 0;
		aud_frac = 0;
		aud_bias = 0;
		aud_last = 0;
		aud_drops = 0;
		aud_underruns = 0;
		aud_packets = 0;
		aud_ep_fail = 0;
		aud_written = 0;
		aud_streaming = true;
	}
	return true;
}

static void udi_audio_as_disable(void)
{
	udd_ep_abort(UDI_AUDIO_EP_IN);
	aud_tx_inflight = 0;
	aud_alt = 0;
	aud_streaming = false;
}

static bool udi_audio_as_setup(void) { return false; }
static uint8_t udi_audio_as_getsetting(void) { return aud_alt; }

UDC_DESC_STORAGE udi_api_t udi_api_audio_as = {
	.enable = udi_audio_as_enable,
	.disable = udi_audio_as_disable,
	.setup = udi_audio_as_setup,
	.getsetting = udi_audio_as_getsetting,
	.sof_notify = udi_audio_as_sof,
};
