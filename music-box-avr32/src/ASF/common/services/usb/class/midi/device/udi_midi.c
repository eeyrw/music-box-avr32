/**
 * \file
 *
 * \brief USB Device MIDI (MIDIStreaming) interface.
 *
 * Minimal class: the AudioControl interface carries no endpoints; the
 * MIDIStreaming interface carries one bulk OUT (host->device) and one bulk IN
 * (device->host) endpoint exchanging 4-byte USB-MIDI event packets.
 */

#include "conf_usb.h"
#include "usb_protocol.h"
#include "udd.h"
#include "udc.h"
#include "udi_midi.h"
#include <string.h>

#ifndef UDI_MIDI_EP_IN
# error "UDI_MIDI_EP_IN must be defined in conf_usb.h"
#endif
#ifndef UDI_MIDI_EP_OUT
# error "UDI_MIDI_EP_OUT must be defined in conf_usb.h"
#endif

#define UDI_MIDI_FS_SIZE   64

/* ---- AudioControl interface: no endpoints, no class requests needed ------ */
static bool udi_midi_ac_enable(void) { return true; }
static void udi_midi_ac_disable(void) { }
static bool udi_midi_ac_setup(void) { return false; }
static uint8_t udi_midi_getsetting(void) { return 0; }

UDC_DESC_STORAGE udi_api_t udi_api_midi_ac = {
	.enable = udi_midi_ac_enable,
	.disable = udi_midi_ac_disable,
	.setup = udi_midi_ac_setup,
	.getsetting = udi_midi_getsetting,
};

/* ---- MIDIStreaming interface ------------------------------------------- */
/* Single USB RX buffer, but a small ring so two packets arriving between
 * midi_service() polls cannot overwrite each other (a dropped NoteOff would
 * leave a note stuck). */
COMPILER_WORD_ALIGNED static uint8_t udi_midi_rx_buf[UDI_MIDI_FS_SIZE];
#define UDI_MIDI_RX_RING 512
static uint8_t udi_midi_rx_ring[UDI_MIDI_RX_RING];
static volatile uint16_t udi_midi_rx_head = 0;
static volatile uint16_t udi_midi_rx_tail = 0;
static volatile bool udi_midi_rx_ongoing = false;

COMPILER_WORD_ALIGNED static uint8_t udi_midi_tx_buf[UDI_MIDI_FS_SIZE];
static volatile bool udi_midi_tx_ongoing = false;

static void udi_midi_rx_done(udd_ep_status_t status, iram_size_t n, udd_ep_id_t ep)
{
	iram_size_t i;

	(void)ep;
	udi_midi_rx_ongoing = false;
	if (status == UDD_EP_TRANSFER_OK) {
		for (i = 0; i < n; i++) {
			uint16_t nh = (uint16_t)((udi_midi_rx_head + 1) & (UDI_MIDI_RX_RING - 1));
			if (nh == udi_midi_rx_tail)
				break;              /* ring full: drop the newest */
			udi_midi_rx_ring[udi_midi_rx_head] = udi_midi_rx_buf[i];
			udi_midi_rx_head = nh;
		}
	}
	/* re-arm reception */
	udi_midi_rx_ongoing = udd_ep_run(UDI_MIDI_EP_OUT, true, udi_midi_rx_buf,
			UDI_MIDI_FS_SIZE, udi_midi_rx_done);
}

static void udi_midi_tx_done(udd_ep_status_t status, iram_size_t n, udd_ep_id_t ep)
{
	(void)status; (void)n; (void)ep;
	udi_midi_tx_ongoing = false;
}

static bool udi_midi_ms_enable(void)
{
	udi_midi_rx_head = udi_midi_rx_tail = 0;
	if (!udi_midi_rx_ongoing) {
		udi_midi_rx_ongoing = udd_ep_run(UDI_MIDI_EP_OUT, true,
				udi_midi_rx_buf, UDI_MIDI_FS_SIZE, udi_midi_rx_done);
	}
	return true;
}

static void udi_midi_ms_disable(void)
{
	udd_ep_abort(UDI_MIDI_EP_IN);
	udd_ep_abort(UDI_MIDI_EP_OUT);
	udi_midi_rx_ongoing = false;
	udi_midi_tx_ongoing = false;
}

static bool udi_midi_ms_setup(void) { return false; }

UDC_DESC_STORAGE udi_api_t udi_api_midi_ms = {
	.enable = udi_midi_ms_enable,
	.disable = udi_midi_ms_disable,
	.setup = udi_midi_ms_setup,
	.getsetting = udi_midi_getsetting,
};

bool udi_midi_tx_ready(void)
{
	return !udi_midi_tx_ongoing;
}

bool udi_midi_write(const uint8_t pkt[4])
{
	if (udi_midi_tx_ongoing)
		return false;
	memcpy(udi_midi_tx_buf, pkt, 4);
	udi_midi_tx_ongoing = udd_ep_run(UDI_MIDI_EP_IN, true, udi_midi_tx_buf, 4,
			udi_midi_tx_done);
	return udi_midi_tx_ongoing;
}

iram_size_t udi_midi_read(void *buf, iram_size_t size)
{
	uint8_t *out = (uint8_t *)buf;
	iram_size_t nb = 0;
	iram_size_t i;
	irqflags_t flags = cpu_irq_save();

	for (i = 0; i < size && udi_midi_rx_tail != udi_midi_rx_head; i++) {
		out[nb++] = udi_midi_rx_ring[udi_midi_rx_tail];
		udi_midi_rx_tail = (uint16_t)((udi_midi_rx_tail + 1) & (UDI_MIDI_RX_RING - 1));
	}
	cpu_irq_restore(flags);
	return nb;
}
