/**
 * \file
 *
 * \brief USB configuration - composite CDC (debug serial) + USB-MIDI + USB Audio (mic).
 */

#ifndef _CONF_USB_H_
#define _CONF_USB_H_

#include "compiler.h"

#define  USB_DEVICE_VENDOR_ID             USB_VID_ATMEL
#define  USB_DEVICE_PRODUCT_ID            USB_PID_ATMEL_ASF_VENDOR_CLASS
#define  USB_DEVICE_MAJOR_VERSION         1
#define  USB_DEVICE_MINOR_VERSION         0
#define  USB_DEVICE_MANUFACTURE_NAME      "MusicBox"
#define  USB_DEVICE_PRODUCT_NAME          "AVR32 WaveTable Synth"
#define  USB_DEVICE_SERIAL_NAME           "MBX0001"
#define  USB_DEVICE_POWER                 100
#define  USB_DEVICE_ATTR                  (USB_CONFIG_ATTR_SELF_POWERED)

#if (UC3A3 || UC3A4)
# define  USB_DEVICE_HS_SUPPORT
#endif

/* ---- Composite totals ---- */
#define  USB_DEVICE_EP_CTRL_SIZE          64
#define  USB_DEVICE_NB_INTERFACE          6
#define  USB_DEVICE_MAX_EP                6

/* ---- CDC interface (iface 0 = comm, 1 = data) ---- */
#define  UDI_CDC_PORT_NB                  1
#define  UDI_CDC_COMM_IFACE_NUMBER_0      0
#define  UDI_CDC_DATA_IFACE_NUMBER_0      1
#define  UDI_CDC_DATA_EP_IN_0             (1 | USB_EP_DIR_IN)
#define  UDI_CDC_DATA_EP_OUT_0            (2 | USB_EP_DIR_OUT)
#define  UDI_CDC_COMM_EP_0                (3 | USB_EP_DIR_IN)

#define  UDI_CDC_ENABLE_EXT(port)         true
#define  UDI_CDC_DISABLE_EXT(port)
#define  UDI_CDC_SET_CODING_EXT(port,cfg)
#define  UDI_CDC_SET_DTR_EXT(port,set)
#define  UDI_CDC_SET_RTS_EXT(port,set)
#define  UDI_CDC_RX_NOTIFY(port)
#define  UDI_CDC_DEFAULT_RATE             115200
#define  UDI_CDC_DEFAULT_STOPBITS         CDC_STOP_BITS_1
#define  UDI_CDC_DEFAULT_PARITY           CDC_PAR_NONE
#define  UDI_CDC_DEFAULT_DATABITS         8

/* ---- MIDI interface (iface 2 = AudioControl, 3 = MIDIStreaming) ---- */
#define  UDI_MIDI_IFACE_AC                2
#define  UDI_MIDI_IFACE_MS                3
#define  UDI_MIDI_EP_IN                   (4 | USB_EP_DIR_IN)
#define  UDI_MIDI_EP_OUT                  (5 | USB_EP_DIR_OUT)

/* ---- Audio (UAC1 microphone capture, async, single ISO IN, no feedback) ----
 * iface 4 = AudioControl, 5 = AudioStreaming; EP6 IN isochronous. */
#define  UDI_AUDIO_IFACE_AC               4
#define  UDI_AUDIO_IFACE_AS               5
#define  UDI_AUDIO_EP_IN                  (6 | USB_EP_DIR_IN)
#define  UDI_AUDIO_FS_HZ                  32000
#define  UDI_AUDIO_NB_CH                  1

#endif // _CONF_USB_H_
