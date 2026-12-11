/**
 * \file app_midi.c
 * \brief USB-MIDI input -> synth note events (PIC32 Player API).
 */
#include <asf.h>
#include "app_midi.h"
#include "Player.h"

static void midi_emit(uint8_t type, uint8_t note, uint8_t velocity)
{
	synth_evt_t evt;
	QueueHandle_t q = PlayerNoteQueue();

	if (q == NULL)
		return;
	evt.type = type;
	evt.note = note;
	evt.velocity = velocity;
	(void)xQueueSend(q, &evt, 0);
}

void midi_service(void)
{
	uint8_t buf[64];
	iram_size_t nb = udi_midi_read(buf, sizeof(buf));

	for (iram_size_t i = 0; i + 3 < nb; i += 4) {
		uint8_t cin    = buf[i] & 0x0F;
		uint8_t status = buf[i + 1];
		uint8_t note   = buf[i + 2];
		uint8_t vel    = buf[i + 3];

		if (cin == 0x9 && (status & 0xF0) == 0x90) {
			if (vel != 0)
				midi_emit(SYNTH_EVT_NOTE_ON, note & 0x7F, vel);
			else
				midi_emit(SYNTH_EVT_NOTE_OFF, note & 0x7F, 0);
		} else if (cin == 0x8 && (status & 0xF0) == 0x80) {
			midi_emit(SYNTH_EVT_NOTE_OFF, note & 0x7F, 0);
		}
	}
}
