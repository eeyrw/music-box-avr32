/**
 * \file app_midi.c
 * \brief USB-MIDI input -> synth note events (PIC32 Player API).
 *
 * The USB-MIDI bulk stream is a sequence of 4-byte event packets, but a bulk
 * transfer can end on a non-multiple-of-4 boundary; the leftover bytes are
 * carried into the next call instead of being dropped.
 */
#include <asf.h>
#include "app_midi.h"
#include "Player.h"
#include "app_ui.h"

static uint8_t s_tail[3];
static uint8_t s_tail_n;

static void midi_emit(uint8_t type, uint8_t note, uint8_t velocity);

static void midi_panic(void)
{
	QueueHandle_t bq = app_ui_button_queue();
	unsigned char stop = UI_KEY3_LONG;

	if (bq != NULL)
		(void)xQueueSend(bq, &stop, pdMS_TO_TICKS(2));
	midi_emit(SYNTH_EVT_ALL_OFF, 0, 0);
}

static void midi_emit(uint8_t type, uint8_t note, uint8_t velocity)
{
	synth_evt_t evt;
	QueueHandle_t q = PlayerNoteQueue();

	if (q == NULL)
		return;
	evt.type = type;
	evt.note = note;
	evt.velocity = velocity;
	/* Block briefly: the audio task (higher priority) drains this queue, so a
	 * momentarily full queue must not silently drop a NoteOff (stuck note). */
	(void)xQueueSend(q, &evt, pdMS_TO_TICKS(2));
}

void midi_service(void)
{
	uint8_t buf[64 + 3];
	iram_size_t nb;
	uint32_t total, i, j;

	for (i = 0; i < s_tail_n; i++)
		buf[i] = s_tail[i];

	nb = udi_midi_read(buf + s_tail_n, 64);
	total = (uint32_t)s_tail_n + (uint32_t)nb;
	s_tail_n = 0;

	for (i = 0; i + 3 < total; i += 4) {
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
		} else if (cin == 0xB && (status & 0xF0) == 0xB0) {
			/* Channel mode: 120 = All Sound Off, 123 = All Notes Off.
			 * Both are treated as a hard panic so an interrupted MIDI
			 * player cannot leave a voice stuck. */
			if (note == 120 || note == 123)
				midi_panic();
		} else if (status == 0xFF) {
			/* System Reset (USB-MIDI CIN 0xF). */
			midi_panic();
		}
	}

	if (i < total) {
		s_tail_n = (uint8_t)(total - i);
		for (j = 0; j < s_tail_n; j++)
			s_tail[j] = buf[i + j];
	}
}
