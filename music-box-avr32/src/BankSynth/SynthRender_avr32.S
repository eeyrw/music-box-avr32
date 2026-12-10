#include "SynthConfig.h"

/* ===========================================================================
 * SynthAsm -- AVR32UC block renderer for the WaveTableBank v8 synth.
 *
 * Renders SYNTH_BLOCK_SAMPLES (=8) samples per active voice into outBuf[8],
 * summing all voices. Mirrors the PIC32 Synth_mips.S math 1:1:
 *
 *   index  = pos >> 16                      (pos is Q16 sample position)
 *   s0,s1  = PCM[index], PCM[index+1]       (signed 16-bit, big-endian in flash)
 *   frac   = (pos >> 1) & 0x7FFF            (15-bit fraction, bfextu ..,1,15)
 *   x      = s0 + ((s1 - s0) * frac >> 15)  (arithmetic shift)
 *   pos   += increment
 *   one-pole: t = (x - z) * coeff >> 15; z += t; filtered = (coeff==0) ? x : z
 *   outBuf[k] += (env * filtered + 0x4000) >> 15
 *
 * AVR32 specifics (AVR32UC Technical Reference Manual, doc32002):
 *   - mul Rd,Rx,Ry is 32x32 -> low 32, 1-cycle issue; sign is irrelevant for
 *     the low 32 bits, so it matches MIPS mul+sra exactly.
 *   - bfextu extracts+zero-extends a bitfield (single instruction).
 *   - The load/store unit has multi-cycle sequences; independent work (pos
 *     advance, coefficient load, zeroing) is scheduled between loads and their
 *     first use to hide load-use latency.
 *
 * Register plan (AVR32 ABI: r0-r7 scratch, r8-r12 callee-saved):
 *   r0 pos   r1 inc   r2 env   r3 z          (per-voice state)
 *   r10 &current SoundUnit   r11 outBuf cursor   r12 synth base
 *   r8 activeIndex cursor    r9 voices remaining
 *   r4,r5,r6,r7 temporaries
 * =========================================================================== */

.equ pWavetablePos , 0
.equ pWaveTableAddress , 4
.equ pWaveTableLen , 8
.equ pWaveTableLoopLen , 12
.equ pIncrement , 24
.equ pEnvelopeLevel , 36
.equ pEnvelopeStage , 40
.equ pFilterB0 , 50
.equ pLpfZ1 , 56
.equ SoundUnitSize , 64

/* Synthesizer after SoundUnitList[POLY_NUM]: volume(u16), activeCount(u32),
 * activeIndex[u8 x POLY_NUM], outBuf[int32 x 8]. */
.equ pVolume , SoundUnitSize * POLY_NUM
.equ pActiveCount , pVolume + 4
.equ pActiveIndex , pActiveCount + 4
.equ pOutBuf , pActiveIndex + POLY_NUM

#if SYNTH_BLOCK_SAMPLES != 8
#error "SynthAsm assumes SYNTH_BLOCK_SAMPLES == 8"
#endif
#if SYNTH_FILTER_ORDER == 2
#error "AVR32 renderer implements the one-pole filter only (set SYNTH_FILTER_ORDER 0 or 1)"
#endif

.section .text
.global SynthAsm
.type SynthAsm, @function

/* One output sample for the current voice.
 *   filt = 1 : one-pole filter path, filt = 0 : bypass (filtered = x).
 * Uses/updates r0 pos, r3 z; accumulates into outBuf via r11 cursor. */
.macro SAMPLE_BODY filt
    /* address of PCM[index] = addr + ((pos>>16)<<1) */
    mov   r4, r0
    lsr   r4, 16
    lsl   r4, 1
    ld.w  r5, r10[pWaveTableAddress]
    add   r4, r5
    ld.sh r6, r4[2]          /* s1 = pcm[index+1] (load before r4 clobber) */
    ld.sh r4, r4             /* s0 = pcm[index]                          */
    sub   r6, r4             /* diff = s1 - s0                           */
    bfextu r5, r0, 1, 15     /* frac15 = (pos>>1) & 0x7FFF               */
    mul   r6, r6, r5         /* diff * frac                              */
    add   r0, r1             /* pos += inc (independent, hides mul)      */
    asr   r6, 15
    add   r4, r6             /* x = s0 + interp                         */
  .if \filt
    ld.sh r5, r10[pFilterB0] /* coeff (independent load)                 */
    mov   r6, r4
    sub   r6, r3             /* x - z                                    */
    mul   r6, r6, r5         /* (x - z) * coeff                         */
    ld.w  r7, r11[0]         /* outBuf[k] (independent load)            */
    asr   r6, 15
    add   r3, r6             /* z += t                                  */
    mov   r6, r3             /* filtered = z                            */
  .else
    ld.w  r7, r11[0]
    mov   r6, r4             /* filtered = x                            */
  .endif
    mul   r6, r6, r2         /* filtered * env                          */
    mov   r5, 0x4000
    add   r6, r5             /* round                                   */
    asr   r6, 15
    add   r7, r6             /* outBuf[k] += contribution               */
    st.w  r11[0], r7
    sub   r11, -4            /* advance outBuf cursor                   */
    /* wrap check: pos >= len ? */
    ld.w  r5, r10[pWaveTableLen]
    cp.w  r0, r5
    brlo  .Lno_wrap\@
    ld.w  r5, r10[pWaveTableLoopLen]
    cp.w  r5, 0
    breq  .Lone_shot\@
.Lwrap\@:
    sub   r0, r5
    ld.w  r4, r10[pWaveTableLen]
    cp.w  r0, r4
    brlo  .Lno_wrap\@
    rjmp .Lwrap\@
.Lone_shot\@:
    /* SF2 one-shot end: silence this voice for the rest of the block. */
    mov   r6, 0
    st.w  r10[pEnvelopeLevel], r6
    st.b  r10[pEnvelopeStage], r6
    mov   r0, 0
    mov   r2, 0
.Lno_wrap\@:
.endm

SynthAsm:
    pushm r8-r11, lr

    /* ---- clear outBuf[8] --------------------------------------------- */
    mov   r11, r12
    mov   r5, pOutBuf
    add   r11, r5
    mov   r4, 0
    st.w  r11[0], r4
    st.w  r11[4], r4
    st.w  r11[8], r4
    st.w  r11[12], r4
    st.w  r11[16], r4
    st.w  r11[20], r4
    st.w  r11[24], r4
    st.w  r11[28], r4

    ld.w  r9, r12[pActiveCount]
    cp.w  r9, 0
    breq  .Ldone
    mov   r8, r12
    mov   r5, pActiveIndex
    add   r8, r5                   /* r8 -> activeIndex[0] */

.Lvoice_loop:
    cp.w  r9, 0
    breq  .Ldone
    ld.ub r4, r8[0]                /* voice index */
    mov   r10, r4
    lsl   r10, 6                   /* * SoundUnitSize */
    add   r10, r12                 /* &SoundUnit */
    ld.w  r2, r10[pEnvelopeLevel]
    cp.w  r2, 0
    breq  .Lskip                   /* silent voice -> contribute nothing */

    ld.w  r0, r10[pWavetablePos]
    ld.w  r1, r10[pIncrement]
    ld.w  r3, r10[pLpfZ1]
    mov   r11, r12
    mov   r5, pOutBuf
    add   r11, r5                  /* outBuf cursor for this voice */

    ld.sh r5, r10[pFilterB0]
    cp.w  r5, 0
    breq  .Lbypass

.rept 8
    SAMPLE_BODY 1
.endr
    rjmp .Lstore

.Lbypass:
.rept 8
    SAMPLE_BODY 0
.endr

.Lstore:
    st.w  r10[pWavetablePos], r0
    st.w  r10[pLpfZ1], r3

.Lskip:
    sub   r8, -1                   /* activeIndex++ */
    sub   r9, 1                    /* voices-- */
    rjmp .Lvoice_loop

.Ldone:
    ldm   sp++, r8-r11, pc
.end
