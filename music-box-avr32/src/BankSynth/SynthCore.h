#ifndef __SYNTH_CORE_H__
#define __SYNTH_CORE_H__

#include <stdint.h>
#include "SynthConfig.h"

/* POLY_NUM comes from SynthConfig.h (single source of truth, shared with
 * Synth_mips.S via the C preprocessor). */

typedef struct _SoundUnit
{
	uint32_t wavetablePos;
	uint32_t waveTableAddress;
	uint32_t waveTableLen;
	uint32_t waveTableLoopLen;
	uint32_t startTick;       /* s_env_tick at NoteOn; used as the voice's age for
	                           * steal priority (was misnamed waveTableAttackLen) */
	uint32_t envelopePos;
	uint32_t increment;
	int32_t envelopeStateQ;
	int32_t envelopeStepQ;
	uint32_t envelopeLevel;
	uint8_t envelopeStage;    /* ENV_* */
	uint8_t envelopeNote;
	const void *envelopeZone;
	uint16_t voiceGainQ15;    /* velocity * pregain, folded once at NoteOn */
	int16_t filter_b0, filter_a1, filter_a2; /* biquad: b1=2*b0, b2=b0; one-pole: b0=coeff */
	int32_t lpfz1, lpfz2;
} SoundUnit; /* 64 bytes; Synth_mips.S hard-codes these offsets */

typedef struct _Synthesizer
{
	SoundUnit SoundUnitList[POLY_NUM];
	uint16_t volume;          /* status/reporting only; not used in rendering */
	uint32_t activeCount;
	uint8_t activeIndex[POLY_NUM];
	/* Block-rendered output: SynthAsm fills SYNTH_BLOCK_SAMPLES samples per
	 * call. It is zeroed by SynthAsm at the start of every call, then summed
	 * across all voices; the caller copies it out right after the call. */
	int32_t outBuf[SYNTH_BLOCK_SAMPLES];
} Synthesizer;

extern void SynthInit(Synthesizer *synth);
extern void NoteOnSelect(Synthesizer *synth, uint8_t note);
extern void SynthAsm(Synthesizer *synth);
/* Advance the synthesizer by one output block: render SYNTH_BLOCK_SAMPLES into
 * outBuf[], then run one 4 kHz envelope tick. Pure SynthCore — no playback or
 * score logic. Callers copy outBuf[] out. */
extern void SynthStep(Synthesizer *synth);
extern void BankNoteOn(Synthesizer *synth, uint8_t note, uint8_t velocity);
extern void BankNoteOff(Synthesizer *synth, uint8_t note);
extern void BankEnvelopeTick(Synthesizer *synth);
extern void BankCancelPending(void);
/* Drop the cached bank pointers so the next note re-reads the (re)programmed
 * internal-flash bank. Call after a live bank upload. */
extern void SynthBankReload(void);
extern void BankSilenceVoices(Synthesizer *synth);

#endif
