/**
 * \file
 *
 * \brief USB Audio (UAC1 microphone capture) interface definitions.
 *
 * Isochronous IN stream (bmAttributes 0x05, asynchronous: the I2S/SSC clock is
 * independent of the 1 ms USB SOF), no feedback endpoint.  The device sends
 * 32000 mono 16-bit samples/s; packets are normally 32 samples (64 bytes) and
 * use 31/33-sample frames only to absorb clock drift.  wMaxPacketSize is
 * 66 bytes (33 samples).
 */

#ifndef _UDI_AUDIO_H_
#define _UDI_AUDIO_H_

#include "conf_usb.h"
#include "usb_protocol.h"
#include "udd.h"
#include "udc_desc.h"
#include "udi.h"

#ifdef __cplusplus
extern "C" {
#endif

extern UDC_DESC_STORAGE udi_api_t udi_api_audio_ac;
extern UDC_DESC_STORAGE udi_api_t udi_api_audio_as;

//! Feed interleaved stereo int16 frames (L,R,L,R,...) into the capture stream.
//! \return number of frames accepted.
uint32_t udi_audio_capture_write(const int16_t *frames, uint32_t nb_frames);

//! Space available in the capture ring (frames).
uint32_t udi_audio_capture_free(void);

//! Capture diagnostics: ring drops, underrun holds, frames armed, failed submits,
//! current ring level, and how many times the host enabled the streaming alt.
void udi_audio_capture_stats(uint32_t *drops, uint32_t *underruns,
                             uint32_t *packets, uint32_t *ep_fail,
                             uint32_t *level, uint32_t *enables);

//! Asynchronous packet-size distribution: 31-, 32- and 33-sample frames.
void udi_audio_capture_pkt_stats(uint32_t *pkt31, uint32_t *pkt32,
                                 uint32_t *pkt33);

//! Number of SOF ticks seen since boot (compare with packets to see skips).
uint32_t udi_audio_capture_sofs(void);

//! Total samples accepted from the audio task (producer rate measurement).
uint32_t udi_audio_capture_written(void);

//! True while the host has the streaming alternate setting selected.
bool udi_audio_streaming(void);

#ifdef __cplusplus
}
#endif

#endif // _UDI_AUDIO_H_
