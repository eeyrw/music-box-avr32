/**
 * \file
 *
 * \brief USB Audio (UAC1 microphone capture) interface definitions.
 *
 * Asynchronous isochronous IN stream, no feedback endpoint. The device
 * decides the number of samples per 1 ms frame itself (32/33) to keep its
 * audio ring buffer balanced against the host SOF.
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

#ifdef __cplusplus
}
#endif

#endif // _UDI_AUDIO_H_
