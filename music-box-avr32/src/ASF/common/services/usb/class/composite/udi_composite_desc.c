/**
 * \file
 *
 * \brief Composite USB descriptors: CDC (debug) + USB-MIDI + USB Audio (mic).
 *
 * Device class is EF/02/01 (Miscellaneous / Common Class / Interface
 * Association Descriptor), the standard way to tell Windows that this is an
 * IAD composite device.  Interfaces:
 *   0: CDC Communication (EP3 IN irq)   1: CDC Data (EP2 OUT, EP1 IN bulk)
 *   2: MIDI AudioControl                3: MIDI Streaming (EP5 OUT, EP4 IN bulk)
 *   4: AudioControl                     5: AudioStreaming (EP6 IN iso, async, mono)
 *
 * CDC IF0+IF1 grouped by IAD. MIDI IF2+IF3 and Audio IF4+IF5 are each grouped
 * by their own IAD (Windows requires an IAD for any function spanning more than
 * one interface on a composite device; the AC-header baInterfaceNr alone is not
 * enough).
 *
 * MIDI topology follows the canonical minimal: AC header only; all jacks in the
 * MIDIStreaming interface (2 embedded IN jacks + 1 embedded OUT jack); 9-byte
 * bulk endpoint descriptors.  The MIDIStreaming class-specific wTotalLength
 * counts only the CS interface descriptors (header + jack descriptors):
 * 7 (header) + 6 + 6 + 9 + 9 (jacks) = 37 = 0x0025.  It must NOT include the
 * standard endpoint descriptors or the CS endpoint descriptors.
 *
 * Audio EP6 is Isochronous IN, Asynchronous (bmAttributes 0x05): the SSC/I2S
 * sample clock is independent of the 1 ms USB SOF, so the device supplies
 * samples at its own rate and the host adapts.  wMaxPacketSize = 66 bytes =
 * 33 mono 16-bit samples, which is the real maximum per frame.  The packetizer
 * normally sends 32 samples (64 bytes) and uses 31/33-sample frames only to
 * absorb clock drift; every packet length is decided at run time, it is never
 * forced to 66.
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
	.bLength            = sizeof(usb_dev_desc_t), /* 18 */
	.bDescriptorType    = USB_DT_DEVICE,          /* 0x01 */
	.bcdUSB             = LE16(0x0200),           /* USB 2.0 */
	.bDeviceClass       = 0xEF,                   /* Miscellaneous */
	.bDeviceSubClass    = 0x02,                   /* Common Class */
	.bDeviceProtocol    = 0x01,                   /* Interface Association */
	.bMaxPacketSize0    = USB_DEVICE_EP_CTRL_SIZE,/* 64 */
	.idVendor           = LE16(USB_DEVICE_VENDOR_ID),
	.idProduct          = LE16(USB_DEVICE_PRODUCT_ID),
	.bcdDevice          = LE16((USB_DEVICE_MAJOR_VERSION << 8)
	                             | USB_DEVICE_MINOR_VERSION),
	.iManufacturer      = 1,                      /* "MusicBox" */
	.iProduct           = 2,                      /* "AVR32 WaveTable Synth" */
	.iSerialNumber      = 3,                      /* "MBX0001" */
	.bNumConfigurations = 1
};

//! Configuration descriptor + all interface/endpoint/class descriptors.
//! wTotalLength = 274 (0x0112), 6 interfaces, 3 IADs.
//!
//! Every byte below is commented with its USB field name so the descriptor can
//! be audited without decoding the raw array by hand.
UDC_DESC_STORAGE uint8_t udc_desc_fs_bytes[] = {
	/* ==================== Configuration Descriptor (9 bytes) =================
	 * 09  bLength                 = 9
	 * 02  bDescriptorType         = CONFIGURATION
	 * 12 01                       = wTotalLength = 0x0112 = 274
	 * 06  bNumInterfaces          = 6 (IF0..IF5)
	 * 01  bConfigurationValue    = 1
	 * 00  iConfiguration          = 0 (no string)
	 * C0  bmAttributes            = D7=1 mandatory, D6=1 self-powered,
	 *                               D5=0 no remote wakeup
	 * 32  bMaxPower               = 0x32 * 2 mA = 100 mA
	 */
	0x09, 0x02, 0x12, 0x01, 0x06, 0x01, 0x00, 0xC0, 0x32,

	/* ==================== IAD: CDC function (8 bytes) ======================
	 * 08  bLength                 = 8
	 * 0B  bDescriptorType         = INTERFACE_ASSOCIATION
	 * 00  bFirstInterface         = IF0 (CDC Communication)
	 * 02  bInterfaceCount         = IF0 + IF1
	 * 02  bFunctionClass          = Communications
	 * 02  bFunctionSubClass       = Abstract Control Model (ACM)
	 * 01  bFunctionProtocol       = AT commands (V.25ter)
	 * 00  iFunction               = 0 (no string)
	 */
	0x08, 0x0B, 0x00, 0x02, 0x02, 0x02, 0x01, 0x00,

	/* ==================== IF0: CDC Communication (35 bytes) ================
	 * --- Standard Interface Descriptor (9) ---
	 * 09  bLength                 = 9
	 * 04  bDescriptorType         = INTERFACE
	 * 00  bInterfaceNumber        = 0
	 * 00  bAlternateSetting       = 0
	 * 01  bNumEndpoints           = 1 (EP3 IN interrupt)
	 * 02  bInterfaceClass         = Communications
	 * 02  bInterfaceSubClass      = ACM
	 * 01  bInterfaceProtocol      = AT commands (V.25ter)
	 * 00  iInterface              = 0 (no string)
	 */
	0x09, 0x04, 0x00, 0x00, 0x01, 0x02, 0x02, 0x01, 0x00,

	/* --- CDC Header Functional Descriptor (5) ---
	 * 05  bLength                 = 5
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 00  bDescriptorSubtype      = HEADER
	 * 10 01                       = bcdCDC = 1.10
	 */
	0x05, 0x24, 0x00, 0x10, 0x01,

	/* --- CDC Call Management Functional Descriptor (5) ---
	 * 05  bLength                 = 5
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 01  bDescriptorSubtype      = CALL_MANAGEMENT
	 * 00  bmCapabilities          = no call management
	 * 01  bDataInterface          = IF1 (CDC Data)
	 */
	0x05, 0x24, 0x01, 0x00, 0x01,

	/* --- CDC ACM Functional Descriptor (4) ---
	 * 04  bLength                 = 4
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 02  bDescriptorSubtype      = ACM
	 * 02  bmCapabilities          = supports Set/Get_Line_Coding and
	 *                               Set_Control_Line_State
	 */
	0x04, 0x24, 0x02, 0x02,

	/* --- CDC Union Functional Descriptor (5) ---
	 * 05  bLength                 = 5
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 06  bDescriptorSubtype      = UNION
	 * 00  bMasterInterface        = IF0 (Communication)
	 * 01  bSlaveInterface0        = IF1 (Data)
	 */
	0x05, 0x24, 0x06, 0x00, 0x01,

	/* --- EP3 IN: Interrupt, CDC notification (7) ---
	 * 07  bLength                 = 7
	 * 05  bDescriptorType         = ENDPOINT
	 * 83  bEndpointAddress        = EP3 IN
	 * 03  bmAttributes            = Interrupt, no sync, data endpoint
	 * 40 00                       = wMaxPacketSize = 64
	 * 10  bInterval               = 16 ms
	 */
	0x07, 0x05, 0x83, 0x03, 0x40, 0x00, 0x10,

	/* ==================== IF1: CDC Data (23 bytes) =========================
	 * --- Standard Interface Descriptor (9) ---
	 * 09  bLength                 = 9
	 * 04  bDescriptorType         = INTERFACE
	 * 01  bInterfaceNumber        = 1
	 * 00  bAlternateSetting       = 0
	 * 02  bNumEndpoints           = 2 (EP2 OUT, EP1 IN)
	 * 0A  bInterfaceClass         = CDC Data
	 * 00  bInterfaceSubClass      = 0
	 * 00  bInterfaceProtocol      = 0
	 * 00  iInterface              = 0
	 */
	0x09, 0x04, 0x01, 0x00, 0x02, 0x0A, 0x00, 0x00, 0x00,

	/* --- EP2 OUT: Bulk, CDC data (7) ---
	 * 07  bLength                 = 7
	 * 05  bDescriptorType         = ENDPOINT
	 * 02  bEndpointAddress        = EP2 OUT
	 * 02  bmAttributes            = Bulk
	 * 40 00                       = wMaxPacketSize = 64
	 * 00  bInterval               = 0 (bulk)
	 */
	0x07, 0x05, 0x02, 0x02, 0x40, 0x00, 0x00,

	/* --- EP1 IN: Bulk, CDC data (7) ---
	 * 07  bLength                 = 7
	 * 05  bDescriptorType         = ENDPOINT
	 * 81  bEndpointAddress        = EP1 IN
	 * 02  bmAttributes            = Bulk
	 * 40 00                       = wMaxPacketSize = 64
	 * 00  bInterval               = 0 (bulk)
	 */
	0x07, 0x05, 0x81, 0x02, 0x40, 0x00, 0x00,

	/* ==================== IAD: MIDI function (8 bytes) =====================
	 * 08  bLength                 = 8
	 * 0B  bDescriptorType         = INTERFACE_ASSOCIATION
	 * 02  bFirstInterface         = IF2 (MIDI AudioControl)
	 * 02  bInterfaceCount         = IF2 + IF3
	 * 01  bFunctionClass          = Audio
	 * 03  bFunctionSubClass       = MIDI Streaming
	 * 00  bFunctionProtocol       = 0
	 * 00  iFunction               = 0
	 */
	0x08, 0x0B, 0x02, 0x02, 0x01, 0x03, 0x00, 0x00,

	/* ==================== IF2: MIDI AudioControl (18 bytes) ===============
	 * --- Standard Interface Descriptor (9) ---
	 * 09  bLength                 = 9
	 * 04  bDescriptorType         = INTERFACE
	 * 02  bInterfaceNumber        = 2
	 * 00  bAlternateSetting       = 0
	 * 00  bNumEndpoints           = 0
	 * 01  bInterfaceClass         = Audio
	 * 01  bInterfaceSubClass      = AudioControl
	 * 00  bInterfaceProtocol      = 0
	 * 00  iInterface              = 0
	 */
	0x09, 0x04, 0x02, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00,

	/* --- MIDI AudioControl Header (9) ---
	 * 09  bLength                 = 9
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 01  bDescriptorSubtype      = HEADER
	 * 00 01                       = bcdADC = 1.00
	 * 09 00                       = wTotalLength = 9 (this header only)
	 * 01  bInCollection           = 1 AudioStreaming interface
	 * 03  baInterfaceNr(0)        = IF3 (MIDI Streaming)
	 */
	0x09, 0x24, 0x01, 0x00, 0x01, 0x09, 0x00, 0x01, 0x03,

	/* ==================== IF3: MIDI Streaming (74 bytes) ===================
	 * --- Standard Interface Descriptor (9) ---
	 * 09  bLength                 = 9
	 * 04  bDescriptorType         = INTERFACE
	 * 03  bInterfaceNumber        = 3
	 * 00  bAlternateSetting       = 0
	 * 02  bNumEndpoints           = 2 (EP5 OUT, EP4 IN)
	 * 01  bInterfaceClass         = Audio
	 * 03  bInterfaceSubClass      = MIDI Streaming
	 * 00  bInterfaceProtocol      = 0
	 * 00  iInterface              = 0
	 */
	0x09, 0x04, 0x03, 0x00, 0x02, 0x01, 0x03, 0x00, 0x00,

	/* --- MIDIStreaming Header (7) ---
	 * 07  bLength                 = 7
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 01  bDescriptorSubtype      = MS_HEADER
	 * 00 01                       = bcdADC = 1.00
	 * 25 00                       = wTotalLength = 0x0025 = 37
	 *                               = 7 (header) + 6 + 6 + 9 + 9 (jacks)
	 *                               (excludes standard endpoint + CS endpoint
	 *                                descriptors)
	 */
	0x07, 0x24, 0x01, 0x00, 0x01, 0x25, 0x00,

	/* --- MIDI IN Jack, Embedded, ID 1 (6) ---
	 * 06  bLength                 = 6
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 02  bDescriptorSubtype      = MIDI_IN_JACK
	 * 01  bJackType               = Embedded
	 * 01  bJackID                 = 1 (device MIDI input)
	 * 00  iJack                   = 0
	 */
	0x06, 0x24, 0x02, 0x01, 0x01, 0x00,

	/* --- MIDI IN Jack, External, ID 2 (6) ---
	 * 06  bLength                 = 6
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 02  bDescriptorSubtype      = MIDI_IN_JACK
	 * 02  bJackType               = External
	 * 02  bJackID                 = 2 (external MIDI input)
	 * 00  iJack                   = 0
	 */
	0x06, 0x24, 0x02, 0x02, 0x02, 0x00,

	/* --- MIDI OUT Jack, Embedded, ID 3 (9) ---
	 * 09  bLength                 = 9
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 03  bDescriptorSubtype      = MIDI_OUT_JACK
	 * 01  bJackType               = Embedded
	 * 03  bJackID                 = 3
	 * 01  bNrInputPins            = 1
	 * 02  baSourceID(0)           = source is IN jack 2 (external)
	 * 01  baSourcePin(0)          = pin 1
	 * 00  iJack                   = 0
	 */
	0x09, 0x24, 0x03, 0x01, 0x03, 0x01, 0x02, 0x01, 0x00,

	/* --- MIDI OUT Jack, External, ID 4 (9) ---
	 * 09  bLength                 = 9
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 03  bDescriptorSubtype      = MIDI_OUT_JACK
	 * 02  bJackType               = External
	 * 04  bJackID                 = 4
	 * 01  bNrInputPins            = 1
	 * 01  baSourceID(0)           = source is IN jack 1 (embedded)
	 * 01  baSourcePin(0)          = pin 1
	 * 00  iJack                   = 0
	 */
	0x09, 0x24, 0x03, 0x02, 0x04, 0x01, 0x01, 0x01, 0x00,

	/* --- EP5 OUT: Bulk, MIDI data (9) ---
	 * 09  bLength                 = 9
	 * 05  bDescriptorType         = ENDPOINT
	 * 05  bEndpointAddress        = EP5 OUT
	 * 02  bmAttributes            = Bulk
	 * 40 00                       = wMaxPacketSize = 64
	 * 00  bInterval               = 0 (bulk)
	 * 00  bRefresh                = 0
	 * 00  bSynchAddress           = 0
	 */
	0x09, 0x05, 0x05, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00,

	/* --- CS Endpoint: MIDI OUT jack association (5) ---
	 * 05  bLength                 = 5
	 * 25  bDescriptorType         = CS_ENDPOINT
	 * 01  bDescriptorSubtype      = MS_EP_GENERAL
	 * 01  bNumEmbMIDIJack         = 1 embedded jack on this endpoint
	 * 01  baAssocJackID(0)        = jack 1 (embedded IN)
	 */
	0x05, 0x25, 0x01, 0x01, 0x01,

	/* --- EP4 IN: Bulk, MIDI data (9) ---
	 * 09  bLength                 = 9
	 * 05  bDescriptorType         = ENDPOINT
	 * 84  bEndpointAddress        = EP4 IN
	 * 02  bmAttributes            = Bulk
	 * 40 00                       = wMaxPacketSize = 64
	 * 00  bInterval               = 0 (bulk)
	 * 00  bRefresh                = 0
	 * 00  bSynchAddress           = 0
	 */
	0x09, 0x05, 0x84, 0x02, 0x40, 0x00, 0x00, 0x00, 0x00,

	/* --- CS Endpoint: MIDI IN jack association (5) ---
	 * 05  bLength                 = 5
	 * 25  bDescriptorType         = CS_ENDPOINT
	 * 01  bDescriptorSubtype      = MS_EP_GENERAL
	 * 01  bNumEmbMIDIJack         = 1 embedded jack on this endpoint
	 * 03  baAssocJackID(0)        = jack 3 (embedded OUT)
	 */
	0x05, 0x25, 0x01, 0x01, 0x03,

	/* ==================== IAD: Audio function (8 bytes) ====================
	 * 08  bLength                 = 8
	 * 0B  bDescriptorType         = INTERFACE_ASSOCIATION
	 * 04  bFirstInterface         = IF4 (AudioControl)
	 * 02  bInterfaceCount         = IF4 + IF5
	 * 01  bFunctionClass          = Audio
	 * 00  bFunctionSubClass       = 0 (undefined for UAC1)
	 * 00  bFunctionProtocol       = 0
	 * 00  iFunction               = 0
	 */
	0x08, 0x0B, 0x04, 0x02, 0x01, 0x00, 0x00, 0x00,

	/* ==================== IF4: AudioControl (39 bytes) =====================
	 * --- Standard Interface Descriptor (9) ---
	 * 09  bLength                 = 9
	 * 04  bDescriptorType         = INTERFACE
	 * 04  bInterfaceNumber        = 4
	 * 00  bAlternateSetting       = 0
	 * 00  bNumEndpoints           = 0
	 * 01  bInterfaceClass         = Audio
	 * 01  bInterfaceSubClass      = AudioControl
	 * 00  bInterfaceProtocol      = 0
	 * 00  iInterface              = 0
	 */
	0x09, 0x04, 0x04, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00,

	/* --- AudioControl Header (9) ---
	 * 09  bLength                 = 9
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 01  bDescriptorSubtype      = HEADER
	 * 00 01                       = bcdADC = 1.00
	 * 1E 00                       = wTotalLength = 0x001E = 30
	 *                               = 9 (header) + 12 (input term) + 9 (output)
	 * 01  bInCollection           = 1 AudioStreaming interface
	 * 05  baInterfaceNr(0)        = IF5 (AudioStreaming)
	 */
	0x09, 0x24, 0x01, 0x00, 0x01, 0x1E, 0x00, 0x01, 0x05,

	/* --- Input Terminal: Microphone, ID 1 (12) ---
	 * 0C  bLength                 = 12
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 02  bDescriptorSubtype      = INPUT_TERMINAL
	 * 01  bTerminalID             = 1
	 * 01 02                       = wTerminalType = 0x0201 Microphone
	 * 00  bAssocTerminal          = 0
	 * 01  bNrChannels             = 1 (mono)
	 * 00 00                       = wChannelConfig = 0 (mono, no position)
	 * 00  iChannelNames           = 0
	 * 00  iTerminal               = 0
	 */
	0x0C, 0x24, 0x02, 0x01, 0x01, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,

	/* --- Output Terminal: USB Streaming, ID 2 (9) ---
	 * 09  bLength                 = 9
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 03  bDescriptorSubtype      = OUTPUT_TERMINAL
	 * 02  bTerminalID             = 2
	 * 01 01                       = wTerminalType = 0x0101 USB Streaming
	 * 00  bAssocTerminal          = 0
	 * 01  bSourceID               = 1 (microphone input terminal)
	 * 00  iTerminal               = 0
	 */
	0x09, 0x24, 0x03, 0x02, 0x01, 0x01, 0x00, 0x01, 0x00,

	/* ==================== IF5: AudioStreaming capture (52 bytes) ============
	 * --- Alternate Setting 0: no endpoint (stream stopped) (9) ---
	 * 09  bLength                 = 9
	 * 04  bDescriptorType         = INTERFACE
	 * 05  bInterfaceNumber        = 5
	 * 00  bAlternateSetting       = 0
	 * 00  bNumEndpoints           = 0
	 * 01  bInterfaceClass         = Audio
	 * 02  bInterfaceSubClass      = AudioStreaming
	 * 00  bInterfaceProtocol      = 0
	 * 00  iInterface              = 0
	 */
	0x09, 0x04, 0x05, 0x00, 0x00, 0x01, 0x02, 0x00, 0x00,

	/* --- Alternate Setting 1: one isochronous IN endpoint (9) ---
	 * 09  bLength                 = 9
	 * 04  bDescriptorType         = INTERFACE
	 * 05  bInterfaceNumber        = 5
	 * 01  bAlternateSetting       = 1
	 * 01  bNumEndpoints           = 1 (EP6 IN)
	 * 01  bInterfaceClass         = Audio
	 * 02  bInterfaceSubClass      = AudioStreaming
	 * 00  bInterfaceProtocol      = 0
	 * 00  iInterface              = 0
	 */
	0x09, 0x04, 0x05, 0x01, 0x01, 0x01, 0x02, 0x00, 0x00,

	/* --- AudioStreaming General Descriptor (7) ---
	 * 07  bLength                 = 7
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 01  bDescriptorSubtype      = AS_GENERAL
	 * 02  bTerminalLink           = 2 (USB Streaming output terminal)
	 * 10  bDelay                  = 16 frames (0.5 ms at 32 kHz)
	 * 01 00                       = wFormatTag = 0x0001 PCM
	 */
	0x07, 0x24, 0x01, 0x02, 0x10, 0x01, 0x00,

	/* --- Type I Format Type Descriptor (11) ---
	 * 0B  bLength                 = 11
	 * 24  bDescriptorType         = CS_INTERFACE
	 * 02  bDescriptorSubtype      = FORMAT_TYPE
	 * 01  bFormatType             = FORMAT_TYPE_I
	 * 01  bNrChannels             = 1 (mono)
	 * 02  bSubframeSize           = 2 bytes
	 * 10  bBitResolution          = 16 bits
	 * 01  bSamFreqType            = 1 discrete frequency
	 * 00 7D 00                    = tSamFreq(0) = 0x007D00 = 32000 Hz
	 */
	0x0B, 0x24, 0x02, 0x01, 0x01, 0x02, 0x10, 0x01, 0x00, 0x7D, 0x00,

	/* --- EP6 IN: Isochronous, Asynchronous, data (9) ---
	 * 09  bLength                 = 9
	 * 05  bDescriptorType         = ENDPOINT
	 * 86  bEndpointAddress        = EP6 IN
	 * 05  bmAttributes            = Isochronous + Asynchronous
	 *                               (bits 3:2 = 01, no feedback; the I2S
	 *                                sample clock is independent of SOF)
	 * 42 00                       = wMaxPacketSize = 66 bytes = 33 samples
	 * 01  bInterval               = 1 ms (one packet per full-speed frame)
	 * 00  bRefresh                = 0 (not a feedback endpoint)
	 * 00  bSynchAddress           = 0 (no separate sync endpoint)
	 */
	0x09, 0x05, 0x86, 0x05, 0x42, 0x00, 0x01, 0x00, 0x00,

	/* --- AudioStreaming CS Endpoint General Descriptor (7) ---
	 * 07  bLength                 = 7
	 * 25  bDescriptorType         = CS_ENDPOINT
	 * 01  bDescriptorSubtype      = EP_GENERAL
	 * 00  bmAttributes            = no special properties
	 * 00  bLockDelayUnits         = 0
	 * 00 00                       = wLockDelay = 0
	 */
	0x07, 0x25, 0x01, 0x00, 0x00, 0x00, 0x00,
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
	.conf_lsfs    = &udc_config_fs,
	.conf_bos     = NULL,
};
