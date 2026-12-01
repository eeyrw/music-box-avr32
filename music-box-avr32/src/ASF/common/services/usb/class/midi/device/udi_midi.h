/**
 * \file
 *
 * \brief USB Device MIDI (MIDIStreaming) interface definitions.
 *
 * Minimal USB-MIDI class implemented on top of the ASF UDC (udd/udc).
 * Bulk OUT (host->device) and bulk IN (device->host) endpoints, 4-byte
 * USB-MIDI event packets.
 */

#ifndef _UDI_MIDI_H_
#define _UDI_MIDI_H_

#include "conf_usb.h"
#include "usb_protocol.h"
#include "udd.h"
#include "udc_desc.h"
#include "udi.h"

#ifdef __cplusplus
extern "C" {
#endif

//! UDI API entries for the AudioControl and MIDIStreaming interfaces.
extern UDC_DESC_STORAGE udi_api_t udi_api_midi_ac;
extern UDC_DESC_STORAGE udi_api_t udi_api_midi_ms;

/**
 * \brief Send one 4-byte USB-MIDI event packet (non-blocking).
 * \return true if the packet was queued.
 */
bool udi_midi_write(const uint8_t pkt[4]);

/**
 * \brief Read up to size bytes of received MIDI event packets.
 * \return number of bytes actually copied (multiple of 4 when possible).
 */
iram_size_t udi_midi_read(void *buf, iram_size_t size);

//! True when the TX side can accept a new packet.
bool udi_midi_tx_ready(void);

#ifdef __cplusplus
}
#endif

#endif // _UDI_MIDI_H_
