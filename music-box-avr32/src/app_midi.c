/**
 * \file app_midi.c
 * \brief USB-MIDI input -> synth note-on.
 */
#include <asf.h>
#include "Player.h"
#include "app_midi.h"

void midi_service(Player *p)
{
	uint8_t buf[64];
	iram_size_t nb = udi_midi_read(buf, sizeof(buf));

	for (iram_size_t i = 0; i + 3 < nb; i += 4) {
		uint8_t cin    = buf[i] & 0x0F;   /* cable / code index */
		uint8_t status = buf[i + 1];
		uint8_t note   = buf[i + 2];
		uint8_t vel    = buf[i + 3];

		/* Note-On with non-zero velocity starts a voice. Note-Off / vel 0 are
		 * ignored: the note decays via its envelope. */
		if (cin == 0x9 && (status & 0xF0) == 0x90 && vel != 0)
			NoteOnAsm(&p->mainSynthesizer, note & 0x7F);
	}
}
