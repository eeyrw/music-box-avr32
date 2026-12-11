/**
 * \file
 *
 * \brief Composite USB descriptors: CDC (debug) + USB-MIDI + USB Audio (mic).
 *
 * bDeviceClass=0 (composite). Interfaces:
 *   0: CDC Communication (EP3 IN irq)   1: CDC Data (EP2 OUT, EP1 IN bulk)
 *   2: MIDI AudioControl                3: MIDI Streaming (EP5 OUT, EP4 IN bulk)
 *   4: AudioControl                     5: AudioStreaming (EP6 IN iso, adaptive, mono)
 *
 * CDC IF0+IF1 grouped by IAD. MIDI IF2+IF3 and Audio IF4+IF5 are each grouped
 * by their own IAD (Windows requires an IAD for any function spanning more than
 * one interface on a bDeviceClass=0 composite device; the AC-header
 * baInterfaceNr alone is not enough).
 * MIDI topology follows the canonical minimal: AC header only; all jacks in the
 * MIDIStreaming interface (2 embedded IN jacks + 1 embedded OUT jack); 9-byte
 * bulk endpoint descriptors; MS wTotalLength = 0x41.
 */

#include "conf_usb.h"
#include "usb_protocol.h"
#include "udd.h"
#include "udc_desc.h"
#include "udi_cdc.h"
#include "udi_midi.h"
#include "udi_audio.h"

//! USB Device Descriptor (composite; string index 1/2/3 = manuf/product/serial)
UDC_DESC_STORAGE usb_dev_desc_t udc_device_desc = {
	.bLength            = sizeof(usb_dev_desc_t),
	.bDescriptorType    = USB_DT_DEVICE,
	.bcdUSB             = LE16(0x0200),
	.bDeviceClass       = 0,
	.bDeviceSubClass    = 0,
	.bDeviceProtocol    = 0,
	.bMaxPacketSize0    = USB_DEVICE_EP_CTRL_SIZE,
	.idVendor           = LE16(USB_DEVICE_VENDOR_ID),
	.idProduct          = LE16(USB_DEVICE_PRODUCT_ID),
	.bcdDevice          = LE16((USB_DEVICE_MAJOR_VERSION << 8)
	                             | USB_DEVICE_MINOR_VERSION),
	.iManufacturer      = 1,
	.iProduct           = 2,
	.iSerialNumber      = 3,
	.bNumConfigurations = 1
};

//! Configuration descriptor + all interface/endpoint/class descriptors.
//! wTotalLength = 274 (0x0112), 6 interfaces, 3 IADs.
UDC_DESC_STORAGE uint8_t udc_desc_fs_bytes[] = {
	/* Configuration (9) */
	0x09, 0x02, 0x12, 0x01, 0x06, 0x01, 0x00, 0xC0, 0x32,
	/* IAD: group CDC function IF0 (Comm) + IF1 (Data) */
	0x08, 0x0B, 0x00, 0x02, 0x02, 0x02, 0x01, 0x00,
	/* ---- IF0: CDC Communication (35) ---- */
	0x09, 0x04, 0x00, 0x00, 0x01, 0x02, 0x02, 0x01, 0x00,
	0x05, 0x24, 0x00, 0x10, 0x01,
	0x05, 0x24, 0x01, 0x00, 0x01,
	0x04, 0x24, 0x02, 0x02,
	0x05, 0x24, 0x06, 0x00, 0x01,
	0x07, 0x05, 0x83, 0x03, 0x40, 0x00, 0x10,
	/* ---- IF1: CDC Data (23) ---- */
	0x09, 0x04, 0x01, 0x00, 0x02, 0x0A, 0x00, 0x00, 0x00,
	0x07, 0x05, 0x02, 0x02, 0x40, 0x00, 0x00,
	0x07, 0x05, 0x81, 0x02, 0x40, 0x00, 0x00,
	/* IAD: group MIDI function IF2 (AC) + IF3 (MS) */
	0x08, 0x0B, 0x02, 0x02, 0x01, 0x03, 0x00, 0x00,
	/* ---- IF2: MIDI AudioControl (18) ---- */
	0x09, 0x04, 0x02, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00, /* iface AC */
	0x09, 0x24, 0x01, 0x00, 0x01, 0x09, 0x00, 0x01, 0x03, /* AC header wTotalLen 9, MS iface 3 */
	/* ---- IF3: MIDI Streaming ---- */
	0x09, 0x04, 0x03, 0x00, 0x02, 0x01, 0x03, 0x00, 0x00, /* iface MS, 2 EP */
	0x07, 0x24, 0x01, 0x00, 0x01, 0x41, 0x00,             /* MS header wTotalLength 0x41 (=7+30+2*14) */
	0x06, 0x24, 0x02, 0x01, 0x01, 0x00,                   /* IN jack EMBEDDED id1 */
	0x06, 0x24, 0x02, 0x02, 0x02, 0x00,                   /* IN jack EXTERNAL id2 */
	0x09, 0x24, 0x03, 0x01, 0x03, 0x01, 0x02, 0x01, 0x00, /* OUT jack EMBEDDED id3 <- IN ext id2 */
	0x09, 0x24, 0x03, 0x02, 0x04, 0x01, 0x01, 0x01, 0x00, /* OUT jack EXTERNAL id4 <- IN emb id1 */
	0x09, 0x05, 0x05, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00, /* EP5 OUT bulk (9B) */
	0x05, 0x25, 0x01, 0x01, 0x01,                         /* CS EP: assoc IN emb id1 */
	0x09, 0x05, 0x84, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00, /* EP4 IN bulk (9B) */
	0x05, 0x25, 0x01, 0x01, 0x03,                         /* CS EP: assoc OUT emb id3 */
	/* IAD: group Audio function IF4 (AC) + IF5 (AS) */
	0x08, 0x0B, 0x04, 0x02, 0x01, 0x00, 0x00, 0x00,
	/* ---- IF4: AudioControl (39) ---- */
	0x09, 0x04, 0x04, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00,
	0x09, 0x24, 0x01, 0x00, 0x01, 0x1E, 0x00, 0x01, 0x05, /* AC header wTotalLen 30, AS iface 5 */
	0x0C, 0x24, 0x02, 0x01, 0x01, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, /* IN term mic id1, mono */
	0x09, 0x24, 0x03, 0x02, 0x01, 0x01, 0x00, 0x01, 0x00, /* OUT term USB streaming id2 <-1 */
	/* ---- IF5: AudioStreaming capture (52) ---- */
	0x09, 0x04, 0x05, 0x00, 0x00, 0x01, 0x02, 0x00, 0x00, /* alt0, 0 EP */
	0x09, 0x04, 0x05, 0x01, 0x01, 0x01, 0x02, 0x00, 0x00, /* alt1, 1 EP */
	0x07, 0x24, 0x01, 0x02, 0x10, 0x01, 0x00,             /* AS general: termLink 2, bDelay 16 frames, PCM */
	0x0B, 0x24, 0x02, 0x01, 0x01, 0x02, 0x10, 0x01, 0x61, 0x7F, 0x00, /* fmt: mono,16b,32609 Hz (SSC actual) */
	/* EP6 IN iso, bmAttributes 0x09 = isochronous + ADAPTIVE (locked to SOF),
	 * wMaxPacketSize 66 = up to 33 mono samples (32/33 per frame, 1:1). */
	0x09, 0x05, 0x86, 0x09, 0x42, 0x00, 0x01, 0x00, 0x00,
	0x07, 0x25, 0x01, 0x00, 0x00, 0x00, 0x00,             /* CS EP general */
};

/* Compile-time check: config wTotalLength must equal the real array size. */
typedef char udi_composite_len_check[(sizeof(udc_desc_fs_bytes) == 274) ? 1 : -1];

//! One UDI per interface (order must match interface numbers 0..5).
UDC_DESC_STORAGE udi_api_t *udi_apis[USB_DEVICE_NB_INTERFACE] = {
	&udi_api_cdc_comm,   /* IF0 */
	&udi_api_cdc_data,   /* IF1 */
	&udi_api_midi_ac,    /* IF2 */
	&udi_api_midi_ms,    /* IF3 */
	&udi_api_audio_ac,   /* IF4 */
	&udi_api_audio_as,   /* IF5 */
};

UDC_DESC_STORAGE udc_config_speed_t udc_config_fs[1] = { {
	.desc     = (usb_conf_desc_t UDC_DESC_STORAGE *) udc_desc_fs_bytes,
	.udi_apis = udi_apis,
} };

UDC_DESC_STORAGE udc_config_t udc_config = {
	.confdev_lsfs = &udc_device_desc,
	.conf_lsfs    = udc_config_fs,
	.conf_bos     = NULL,
};
