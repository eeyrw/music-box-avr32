#include <avr32/io.h>
#include "WaveTable.h"


//.set noreorder
.global SynthAsmFrame
.global GenDecayEnvlopeAsm
.global NoteOnAsm

// typedef struct _SoundUnit
// {
//     uint32_t wavetablePos;
//     uint32_t waveTableAddress;
//     uint32_t waveTableLen;
//     uint32_t waveTableLoopLen;
//     uint32_t waveTableAttackLen;
//     uint32_t envelopePos;
//     uint32_t increment;
//     int32_t val;
//     int32_t sampleVal;
//     uint32_t envelopeLevel;
// }SoundUnit;

// typedef struct _Synthesizer
// {
//     SoundUnit SoundUnitList[POLY_NUM];
//     int32_t mixOut;
//     uint32_t lastSoundUnit;
// }Synthesizer;

.equ pWavetablePos , 0
.equ pWaveTableAddress , 4
.equ pWaveTableLen , 8
.equ pWaveTableLoopLen , 12
.equ pWaveTableAttackLen , 16
.equ pEnvelopePos ,20
.equ pIncrement , 24
.equ pVal , 28
.equ pSampleVal , 32
.equ pEnvelopeLevel , 36
.equ SoundUnitSize,40


.equ ENVELOP_LEN,256
.equ POLY_NUM,24
.equ pMixOut,SoundUnitSize*POLY_NUM
.equ pLastSoundUnit,pMixOut+4
.equ pVolume,pLastSoundUnit+4

// Frames held by the int32 mix accumulator. Must be >= frameSize/2; the only
// caller passes AUDIO_BLOCK_HW = 512 halfwords -> 256 frames.
.equ SYNTH_ACCUM_FRAMES,256

#define PA_GPIO_TGL_REG (0xffff1000+0x4C)

.section .text
// void SynthAsmFrame(Synthesizer* synth, int16_t* framePtr, uint32_t frameSize)
//   r12 = synth, r11 = framePtr, r10 = frameSize (halfwords = 2 * frames)
//
// Voice-outer scheduling: each voice's per-note constants (wavetable address,
// length, increment, envelope level) are read once per block instead of once
// per sample. Each voice walks every frame accumulating envelope*sample into an
// int32 buffer; a final pass applies normalization, pre-gain, saturation, the
// volume knob and writes the raw (RawOutBuffer) and scaled (framePtr) outputs.
SynthAsmFrame:
pushm	r0-r11,lr

lsr	r10,1				// r10 = frames

// Spill the output frame pointer: the voice loop needs every scratch register.
lda.w	r0,SynthFramePtr
st.w	r0[0],r11

// Zero the int32 frame accumulator.
lda.w	r0,SynthAccum
mov	r1,0
mov	r2,r10
synthZeroLoop:
st.w	r0++,r1
sub	r2,1
brne	synthZeroLoop

// ---- Voice-outer loop -------------------------------------------------------
mov	r6,r12				// r6 = SoundUnit* (walks the list)
synthVoiceLoop:
ld.w	r5,r6[pEnvelopeLevel]		// envelope level (constant within the block)
cp.w	r5,0
breq	synthVoiceNext

ld.w	r1,r6[pWavetablePos]		// r1 = wavetablePos (24.8 fixed point)
ld.w	r2,r6[pIncrement]		// r2 = increment
ld.w	r3,r6[pWaveTableAddress]	// r3 = waveTableAddress (read per voice)
ld.w	r4,r6[pWaveTableLen]
lsl	r4,8				// r4 = waveTableLen<<8 (loop boundary)
lda.w	r0,SynthAccum			// r0 = accumulator cursor
mov	r7,r10				// r7 = frame counter
synthFrameLoop:
    mov	r8,r1
    lsr	r8,8
    lsl	r8,1
    add	r8,r3			// r8 = &WaveTable[pos>>8]
    ld.sh r9,r8[2]		// next sample
    ld.sh r8,r8			// current sample
    sub	r9,r8			// delta = next - current
    bfextu r11,r1,0,8		// fraction (big endian: low byte of pos)
    mul	r9,r11			// delta * fraction
    asr	r9,8
    add	r8,r9			// interpolated sample
    ld.w r9,r0[0]
    mac	r9,r5,r8		// acc[frame] += envelope * sample
    st.w r0[0],r9
    sub	r0,-4
    add	r1,r2			// wavetablePos += increment
    cp.w	r1,r4
    brlo	synthNoWrap
    ld.w r9,r6[pWaveTableLoopLen]
    lsl	r9,8
    sub	r1,r9			// wrapped: pos -= loopLen<<8
synthNoWrap:
    sub	r7,1
    brne	synthFrameLoop

st.w	r6[pWavetablePos],r1		// commit the advanced position

synthVoiceNext:
sub	r6,-SoundUnitSize
mov	r8,r6
sub	r8,r12
cp.w	r8,SoundUnitSize*POLY_NUM
brne	synthVoiceLoop

// ---- Final mix: normalize, pre-gain, clamp, write both outputs --------------
lda.w	r0,SynthAccum
lda.w	r3,RawOutBuffer
lda.w	r9,SynthFramePtr
ld.w	r11,r9[0]			// output frame pointer (DAC)
ld.uh	r5,r12[pVolume]			// volume knob (constant within the block)
mov	r7,r10				// frame counter
synthMixLoop:
    ld.w r1,r0[0]
    sub	r0,-4
    asr	r1,8			// normalize by envelope full-scale
    mov	r2,48
    mul	r1,r2
    asr	r1,8			// fixed pre-gain
    mov	r2,-32768			// clamp raw (pre-volume) mix to int16
    cp.w r1,r2
    brge synthRawLoOk
    mov	r1,r2
synthRawLoOk:
    mov	r2,32767
    cp.w r1,r2
    brle synthRawHiOk
    mov	r1,r2
synthRawHiOk:
    st.h r3++,r1			// raw L=R (USB mic / VU feed)
    st.h r3++,r1
    mov	r4,r1			// remember last raw mix for struct.mixOut
    mul	r1,r5
    asr	r1,10			// apply volume knob
    mov	r2,-32768			// clamp scaled output to int16
    cp.w r1,r2
    brge synthOutLoOk
    mov	r1,r2
synthOutLoOk:
    mov	r2,32767
    cp.w r1,r2
    brle synthOutHiOk
    mov	r1,r2
synthOutHiOk:
    st.h r11++,r1			// scaled L=R (I2S/DAC)
    st.h r11++,r1
    sub	r7,1
    brne	synthMixLoop

st.w	r12[pMixOut],r4

ldm	sp++,r0-r11,pc



GenDecayEnvlopeAsm:
#define pSoundUnitGenEnv r8
#define loopIndexGenEnv r9
pushm	r4-r7,lr
mov pSoundUnitGenEnv,r12
mov loopIndexGenEnv,POLY_NUM
loopGenDecayEnvlope:
// void GenDecayEnvlopeC(Synthesizer* synth)
// {
//     SoundUnit* soundUnits = synth->SoundUnitList//
//     for (uint32_t i = 0// i < POLY_NUM// i++)
//     {
//         if((soundUnits[i].wavetablePos>>8) >=soundUnits[i].waveTableAttackLen &&
//                 soundUnits[i].envelopePos <sizeof(EnvelopeTable)-1)
//         {
//             soundUnits[i].envelopeLevel = EnvelopeTable[soundUnits[i].envelopePos]//
//             soundUnits[i].envelopePos += 1//
//         }
//     }
// }
    ld.w r5,pSoundUnitGenEnv[pWavetablePos]
    ld.w r6,pSoundUnitGenEnv[pWaveTableAttackLen]
    lsl r6,8
	cp.w r5,r6
    brlo conditionEnd // brlo: unsigned"<"
    ld.w r5,pSoundUnitGenEnv[pEnvelopePos]
    mov r6,(ENVELOP_LEN-1)
	cp.w r5,r6
    brhs conditionEnd // bhs Higher or same (unsigned >= )
	lda.w r6,EnvelopeTable
    add r6,r5
    ld.ub r6,r6   // Load envelope to r6
    st.w pSoundUnitGenEnv[pEnvelopeLevel],r6
    sub r5,-1
	st.w pSoundUnitGenEnv[pEnvelopePos],r5
    conditionEnd:
sub loopIndexGenEnv,1 // set n = n-1
sub pSoundUnitGenEnv,-SoundUnitSize
cp.w loopIndexGenEnv,0
brne loopGenDecayEnvlope
ldm	sp++,r4-r7,pc



NoteOnAsm:
#define pSynth r10
#define note r11
pushm	r4-r7,lr
mov pSynth,r12
// void NoteOnC(Synthesizer* synth,uint8_t note)
// {
//     uint8_t lastSoundUnit = synth->lastSoundUnit//
//     SoundUnit* soundUnits = synth->SoundUnitList//

//     //disable_interrupts()//
//     soundUnits[lastSoundUnit].increment = WaveTable_Increment[note&0x7F]//
//     soundUnits[lastSoundUnit].wavetablePos = 0//
//     soundUnits[lastSoundUnit].waveTableAddress = (uint32_t)WaveTable//
//     soundUnits[lastSoundUnit].waveTableLen = WAVETABLE_LEN//
//     soundUnits[lastSoundUnit].waveTableLoopLen = WAVETABLE_LOOP_LEN//
//     soundUnits[lastSoundUnit].waveTableAttackLen = WAVETABLE_ATTACK_LEN//
//     //enable_interrupts()//

//     lastSoundUnit++//
//     if (lastSoundUnit== POLY_NUM)
//         lastSoundUnit = 0//

//     synth->lastSoundUnit=lastSoundUnit//
// }

ld.w r5,pSynth[pLastSoundUnit]

mov r6,SoundUnitSize
mul r5,r6
add pSynth,r5
mov r5,0x7F
and note,r5
lsl note,1
lda.w r5,WaveTable_Increment
add r5,note
ld.uh r5,r5

// Disable all interrupt
ssrf	0x10

st.w pSynth[pIncrement],r5
mov r5,0
st.w pSynth[pWavetablePos],r5
lda.w r5,WaveTable
st.w pSynth[pWaveTableAddress],r5
mov r5,WAVETABLE_LEN
st.w pSynth[pWaveTableLen],r5
mov r5,WAVETABLE_LOOP_LEN
st.w pSynth[pWaveTableLoopLen],r5
mov r5,WAVETABLE_ATTACK_LEN
st.w pSynth[pWaveTableAttackLen],r5
mov r5,0
st.w pSynth[pEnvelopePos],r5
mov r5,255
st.w pSynth[pEnvelopeLevel],r5

// Enable all interrupt
csrf	0x10

mov pSynth,r12

ld.w r5,pSynth[pLastSoundUnit]

sub r5,-1
cp.w r5,POLY_NUM
brne updateLastSoundUnitEnd
mov r5,0
updateLastSoundUnitEnd:
st.w pSynth[pLastSoundUnit],r5

ldm	sp++,r4-r7,pc


.section .bss
.balign 4
SynthAccum:
    .space SYNTH_ACCUM_FRAMES*4
.balign 4
SynthFramePtr:
    .space 4

.end
