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
COMPILER_WORD_ALIGNED static uint8_t udi_midi_rx_buf[UDI_MIDI_FS_SIZE];
static volatile iram_size_t udi_midi_rx_nb = 0;
static volatile bool udi_midi_rx_ongoing = false;

COMPILER_WORD_ALIGNED static uint8_t udi_midi_tx_buf[UDI_MIDI_FS_SIZE];
static volatile bool udi_midi_tx_ongoing = false;

static void udi_midi_rx_done(udd_ep_status_t status, iram_size_t n, udd_ep_id_t ep)
{
	(void)ep;
	udi_midi_rx_ongoing = false;
	if (status == UDD_EP_TRANSFER_OK)
		udi_midi_rx_nb = n;
	else
		udi_midi_rx_nb = 0;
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
	udi_midi_rx_nb = 0;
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
	iram_size_t nb;
	/* The RX ISR re-arms into the same buffer; mask interrupts while copying
	 * so a packet completing mid-memcpy cannot tear or be dropped. */
	irqflags_t flags = cpu_irq_save();

	nb = udi_midi_rx_nb;
	if (nb == 0) {
		cpu_irq_restore(flags);
		return 0;
	}
	if (nb > size)
		nb = size;
	memcpy(buf, udi_midi_rx_buf, nb);
	udi_midi_rx_nb = 0;
	cpu_irq_restore(flags);
	return nb;
}
