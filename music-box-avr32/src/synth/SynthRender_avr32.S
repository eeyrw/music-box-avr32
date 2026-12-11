#include "SynthConfig.h"

/* ===========================================================================
 * SynthAsm -- AVR32UC block renderer for the WaveTableBank v8 synth.
 *
 * Renders SYNTH_BLOCK_SAMPLES (=8) samples per active voice into outBuf[8],
 * summing all voices. Math matches the PIC32 Synth_mips.S:
 *
 *   index  = pos >> 16 ; s0,s1 = PCM[index], PCM[index+1]  (Q16 -> i16)
 *   frac   = (pos >> 1) & 0x7FFF
 *   x      = s0 + ((s1 - s0) * frac >> 15)
 *   pos   += increment
 *   one-pole: t = (x - z) * coeff >> 15 ; z += t ; filtered = (coeff==0)?x:z
 *   outBuf[k] += (env * filtered + 0x4000) >> 15
 *
 * ---- AVR32-native levers (AVR32UC TRM, doc32002) ---------------------------
 *  * bfextu Rd,Rs,16,16 -> index=pos>>16 ; bfextu Rd,Rs,1,15 -> 15-bit frac
 *    (no mov+shift sequences).
 *  * mul Rd,Rx,Ry = 32x32 -> low32 (1-cycle issue); low32 is sign agnostic so
 *    it equals MIPS mul + arithmetic shift. mul Rd,Rs,imm folds index*64.
 *  * 3-operand sub/add/mul remove scratch movs;  st.w Rp++ stores outBuf[k]
 *    and advances the cursor; sub r6,r6,-0x4000 folds the rounding add into one
 *    instruction (AVR32 has no add-immediate, but negative-immediate sub).
 *  * FAST / CHECKED split: if pos + 8*inc < len the whole block cannot wrap, so
 *    the 8-sample body runs WITHOUT the per-sample wrap/one-shot test; only
 *    when that fails do we use the checked body. 4 unrolled bodies (fast/slow x
 *    filter/bypass) selected once per voice.
 *  * One-pole filter vs bypass chosen once per voice (coeff==0), so the inner
 *    loop has no per-sample conditional move.
 * Independent work (pos advance, coefficient/outBuf loads) is placed after the
 * loads that feed it to hide in-order load-use latency.
 *
 * Register plan (r0-r7 scratch, r8-r12 callee-saved):
 *   r0 pos  r1 inc  r2 env  r3 z ; r10 &SoundUnit ; r11 outBuf cursor ;
 *   r8 activeIndex ; r9 voices left ; r4-r7 temporaries.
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

/* One output sample.
 *   filt = 1 : one-pole filter, filt = 0 : bypass.
 *   wrap = 1 : include per-sample wrap / one-shot test, wrap = 0 : omit it
 *              (caller proved pos + 8*inc < len so the block cannot wrap). */
.macro SAMPLE_BODY filt, wrap
    bfextu r4, r0, 16, 16
    lsl   r4, 1
    add   r4, r4, r14        /* r14 = pWaveTableAddress (hoisted once per voice) */
    ld.sh r6, r4[2]          /* s1 = pcm[index+1] */
    ld.sh r4, r4             /* s0 = pcm[index]   */
    sub   r6, r6, r4         /* diff = s1 - s0    */
    bfextu r5, r0, 1, 15     /* frac15            */
    mul   r6, r6, r5
    add   r0, r0, r1         /* pos += inc (fills mul latency) */
  .if \filt
    ld.sh r5, r10[pFilterB0] /* coeff load (fills mul latency) */
  .endif
    ld.w  r7, r11[0]         /* outBuf load (fills mul latency) */
    asr   r6, 15
    add   r4, r4, r6         /* x = s0 + interp   */
  .if \filt
    sub   r6, r4, r3         /* x - z             */
    mul   r6, r6, r5
    asr   r6, 15
    add   r3, r3, r6         /* z += t            */
    mul   r6, r3, r2         /* filtered * env    */
  .else
    mul   r6, r4, r2         /* filtered * env    */
  .endif
    sub   r6, r6, -0x4000    /* += 0x4000 rounding, one instruction */
    asr   r6, 15
    add   r7, r7, r6         /* outBuf[k] += c    */
    st.w  r11++, r7
  .if \wrap
    ld.w  r5, r10[pWaveTableLen]
    cp.w  r0, r5
    brlo  .Lno_wrap\@
    ld.w  r5, r10[pWaveTableLoopLen]
    cp.w  r5, 0
    breq  .Lone_shot\@
.Lwrap\@:
    sub   r0, r0, r5
    ld.w  r4, r10[pWaveTableLen]
    cp.w  r0, r4
    brlo  .Lno_wrap\@
    rjmp  .Lwrap\@
.Lone_shot\@:
    mov   r6, 0
    st.w  r10[pEnvelopeLevel], r6
    st.b  r10[pEnvelopeStage], r6
    mov   r0, 0
    mov   r2, 0
.Lno_wrap\@:
  .endif
.endm

SynthAsm:
    pushm r8-r11, lr
    stm   --sp, r0-r7

    /* ---- clear outBuf[8] --------------------------------------------- */
    mov   r11, r12
    mov   r5, pOutBuf
    add   r11, r11, r5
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
    cp.w  r9, POLY_NUM
    brls  .Lcount_ok
    mov   r9, POLY_NUM
.Lcount_ok:
    cp.w  r9, 0
    breq  .Ldone
    mov   r8, r12
    mov   r5, pActiveIndex
    add   r8, r8, r5               /* r8 -> activeIndex[0] */

.Lvoice_loop:
    cp.w  r9, 0
    breq  .Ldone
    ld.ub r4, r8[0]
    cp.w  r4, POLY_NUM
    brlo  .Lidx_ok
    rjmp  .Lskip
.Lidx_ok:
    mul   r10, r4, 64
    add   r10, r10, r12            /* &SoundUnit */
    ld.w  r2, r10[pEnvelopeLevel]
    cp.w  r2, 0
    breq  .Lskip

    ld.w  r0, r10[pWavetablePos]
    ld.w  r1, r10[pIncrement]
    ld.w  r3, r10[pLpfZ1]
    mov   r11, r12
    mov   r5, pOutBuf
    add   r11, r11, r5             /* outBuf cursor */
    ld.w  r14, r10[pWaveTableAddress]  /* hoist: constant for this voice */

    /* Fast path only if pos < len and 8*inc < len-pos (no 32-bit overflow). */
    ld.w  r5, r10[pWaveTableLen]
    cp.w  r0, r5
    brhs  .Lslow
    sub   r4, r5, r0
    lsr   r4, 3
    cp.w  r1, r4
    brlo  .Lfast

.Lslow:
    /* ---- checked path (may wrap / one-shot) -------------------------- */
    ld.sh r5, r10[pFilterB0]
    cp.w  r5, 0
    breq  .Lslow_bypass
.rept 8
    SAMPLE_BODY 1, 1
.endr
    rjmp  .Lstore
.Lslow_bypass:
.rept 8
    SAMPLE_BODY 0, 1
.endr
    rjmp  .Lstore

    /* ---- fast path (no wrap check needed) ---------------------------- */
.Lfast:
    ld.sh r5, r10[pFilterB0]
    cp.w  r5, 0
    breq  .Lfast_bypass
.rept 8
    SAMPLE_BODY 1, 0
.endr
    rjmp  .Lstore
.Lfast_bypass:
.rept 8
    SAMPLE_BODY 0, 0
.endr

.Lstore:
    st.w  r10[pWavetablePos], r0
    st.w  r10[pLpfZ1], r3

.Lskip:
    sub   r8, -1                   /* activeIndex++ */
    sub   r9, 1                    /* voices-- */
    rjmp  .Lvoice_loop

.Ldone:
    ldm   sp++, r0-r7
    ldm   sp++, r8-r11, pc

.end
