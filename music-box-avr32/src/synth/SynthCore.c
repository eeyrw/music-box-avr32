#include "SynthCore.h"
#include "SynthConfig.h"
#include <stddef.h>
#include <string.h>
#include "WaveTableBank.h"
#include "BankFlash.h"
#include "SynthTables.h"

volatile uint32_t g_last_inc = 0;
extern volatile unsigned long stealCount;
extern volatile unsigned long stealAmpSum;
extern volatile long stealAmpMax;

/* Layout guard: Synth_mips.S hard-codes these offsets and sizes. */
typedef char synth_layout_check_t[
    (offsetof(SoundUnit, wavetablePos)        == 0  &&
     offsetof(SoundUnit, waveTableAddress)    == 4  &&
     offsetof(SoundUnit, waveTableLen)        == 8  &&
     offsetof(SoundUnit, waveTableLoopLen)    == 12 &&
     offsetof(SoundUnit, startTick)          == 16 &&
     offsetof(SoundUnit, envelopePos)         == 20 &&
     offsetof(SoundUnit, increment)           == 24 &&
     offsetof(SoundUnit, envelopeStepQ)       == 32 &&
     offsetof(SoundUnit, envelopeLevel)       == 36 &&
     offsetof(SoundUnit, envelopeStage)       == 40 &&
     offsetof(SoundUnit, envelopeNote)        == 41 &&
     offsetof(SoundUnit, envelopeZone)        == 44 &&
     offsetof(SoundUnit, voiceGainQ15)        == 48 &&
     offsetof(SoundUnit, filter_b0)           == 50 &&
     offsetof(SoundUnit, filter_a1)           == 52 &&
     offsetof(SoundUnit, filter_a2)           == 54 &&
     offsetof(SoundUnit, lpfz1)               == 56 &&
     offsetof(SoundUnit, lpfz2)               == 60 &&
     sizeof(SoundUnit)                        == 64 &&
     offsetof(Synthesizer, volume)            == sizeof(SoundUnit) * POLY_NUM &&
     offsetof(Synthesizer, activeCount)       == sizeof(SoundUnit) * POLY_NUM + 4 &&
     offsetof(Synthesizer, activeIndex)       == sizeof(SoundUnit) * POLY_NUM + 8 &&
     offsetof(Synthesizer, outBuf)            == sizeof(SoundUnit) * POLY_NUM + 8 + POLY_NUM &&
     (offsetof(Synthesizer, outBuf) % 4)      == 0) ? 1 : -1];

/* v8 bank record sizes must match the packed C structs the parser casts. */
typedef char bank_layout_check_t[
    (sizeof(WaveTableBankHeader)     == 20 &&
     sizeof(WaveTableBankPreset)     ==  8 &&
     sizeof(WaveTableBankInstrument) ==  8 &&
     sizeof(WaveTableBankZone)       == 36) ? 1 : -1];

static void active_add(Synthesizer *synth, uint32_t index)
{
	uint32_t i;
	for (i = 0; i < synth->activeCount; i++)
		if (synth->activeIndex[i] == index)
			return;
	if (synth->activeCount < POLY_NUM)
		synth->activeIndex[synth->activeCount++] = (uint8_t)index;
}

static void active_remove(Synthesizer *synth, uint32_t index)
{
	uint32_t i;
	for (i = 0; i < synth->activeCount; i++)
	{
		if (synth->activeIndex[i] == index)
		{
			synth->activeIndex[i] = synth->activeIndex[--synth->activeCount];
			return;
		}
	}
}

void SynthInit(Synthesizer *synth)
{
	SoundUnit *soundUnits = synth->SoundUnitList;
	synth->activeCount = 0;
	for (uint8_t i = 0; i < POLY_NUM; i++)
	{
		soundUnits[i].increment = 0;
		soundUnits[i].wavetablePos = 0;
		soundUnits[i].envelopeLevel = 0;
		soundUnits[i].envelopePos = 0;
		soundUnits[i].envelopeStage = 0;
		soundUnits[i].envelopeNote = 0;
		soundUnits[i].envelopeZone = 0;
		soundUnits[i].voiceGainQ15 = 32768;
		soundUnits[i].filter_b0 = 16384;
		soundUnits[i].filter_a1 = 0;
		soundUnits[i].filter_a2 = 0;
		soundUnits[i].lpfz1 = 0;
		soundUnits[i].lpfz2 = 0;
		soundUnits[i].envelopeStateQ = 0;
		soundUnits[i].envelopeStepQ = 0;
		soundUnits[i].waveTableAddress = 0;
		soundUnits[i].waveTableLen = 0;
		soundUnits[i].waveTableLoopLen = 0;
		soundUnits[i].startTick = 0;
	}
    synth->volume = 0;
    memset(synth->outBuf, 0, sizeof synth->outBuf);
}

void NoteOnSelect(Synthesizer *synth, uint8_t note)
{
	BankNoteOn(synth, note, 127);
}

/* One synthesizer output block: render SYNTH_BLOCK_SAMPLES samples into outBuf[]
 * (SynthAsm), then advance the 4 kHz envelope by one tick. This is the whole
 * per-block work of the SynthCore component; it knows nothing about playback,
 * scores or timing — those belong to the Player/audio layer. */
void SynthStep(Synthesizer *synth)
{
	SynthAsm(synth);
	BankEnvelopeTick(synth);
}

extern volatile unsigned long stealCount;
extern volatile unsigned long stealAmpSum;
extern volatile long stealAmpMax;



/* ---- Rate-independent filter derivation ---------------------------------
 * The v6 bank stores only SF2 filter_fc_cents / filter_q_cb. The MCU builds a
 * Q14 RBJ low-pass biquad from them at NoteOn, using sine/cosine from a
 * quarter-wave table (no libm on the PIC32) and 2^x from the exp2 table above.
 * Two-pole RBJ (angular units normalised so a full turn = 65536):
 *   w0 = 2*pi*fc/fs  ->  phase p = fc/fs * 65536
 *   Q  = max(0.5, 10^(q_cb/200) * sqrt(1/2))
 *   alpha = sin(w0)/(2Q),  a0 = 1+alpha
 *   b0 = (1-cos w0)/2/a0, b1 = (1-cos w0)/a0, b2 = b0
 *   a1 = -2cos w0 / a0,   a2 = (1-alpha)/a0
 * Converting cos/sin (Q15) and Q (Q16) into the same units and scaling to Q14
 * gives, with den = Q + sin:
 *   b0 = (32768-cos)*Q/(4*den)  b1 = 2*b0
 *   a1 = -cos*Q/den             a2 = (Q-sin)*16384/den
 * (this is what the earlier generator produced inline; now derived per voice). */
#if SYNTH_FILTER_ORDER == 2
/* The sine/cosine + biquad helpers are only used by the RBJ biquad path
 * (mode 2). Compiled out for the shipped one-pole mode to save flash
 * (k_sin_q15 + the filter_coef code). */
static int32_t sin_q15(uint32_t phase)
{
    uint32_t quadrant = (phase >> 14) & 3u;
    uint32_t frac = phase & 0x3FFFu;
    int32_t s;

    if (quadrant & 1u)
        frac = 0x4000u - frac;
    s = (int32_t)k_sin_q15[frac >> 7];
    s += (((int32_t)k_sin_q15[(frac >> 7) + 1u] - s) * (int32_t)(frac & 0x7Fu)) >> 7;
    return (quadrant >= 2u) ? -s : s;
}

static int32_t cos_q15(uint32_t phase)
{
    return sin_q15((phase + 0x4000u) & 0xFFFFu);
}
#endif /* SYNTH_FILTER_ORDER == 2 */

/* 2^(x_q16) in Q16: top bits are the octave, low 16 bits the fraction. */
static uint32_t pow2_q16(int32_t x_q16)
{
    int32_t oct = x_q16 >> 16;
    uint32_t frac = (uint32_t)(x_q16 & 0xFFFF);
    uint32_t idx = frac >> 10;
    uint32_t fr = frac & 0x3FFu;
    uint32_t v = k_exp2_frac_q16[idx];
    v += ((k_exp2_frac_q16[idx + 1u] - v) * fr) >> 10;
    if (oct >= 0)
        return v << oct;
    return v >> (-oct);
}

#if SYNTH_FILTER_ORDER == 2
/* Linear Q from SF2 initialFilterQ (centibels), Q16:
 *   Q_lin = max(0.5, 10^(q_cb/200) * sqrt(1/2))
 *         = 2^(q_cb*log2(10)/200) * 0.7071
 * 1088/65536 ~= log2(10)/200; the *0.7071 is the 46341/65536 multiply. */
static uint32_t filter_q_q16(uint16_t q_cb)
{
    uint32_t q = (uint32_t)(((uint64_t)pow2_q16((int32_t)q_cb * 1088) * 46341u) >> 16);
    return q < 32768u ? 32768u : q;
}

/* Fill a voice's Q14 RBJ coefficients from fc (absolute cents) and q (cB).
 * Returns 0 when the corner is above Nyquist (filter bypassed). */
static uint8_t filter_coef(int16_t *b0, int16_t *b1, int16_t *b2,
                           int16_t *a1, int16_t *a2,
                           uint16_t fc_cents, uint16_t q_cb)
{
    uint32_t hz_q16, p;
    int32_t s, c;
    int64_t Q, den;

    /* SF2 ranges: fc_cents 0..13500, q_cb 0..960. Anything above the clamp is
     * already above Nyquist, so bypass rather than overflow the shifts. */
    if (fc_cents > 13500u)
        return 0;
    if (q_cb > 960u)
        q_cb = 960u;

    /* fc_hz_q16 = 8.176 * 2^(cents/1200) * 65536 = 535887 * 2^(cents/1200).
     * pow2_q16 interpolates the mantissa so the cutoff is not quantised to
     * 1/64 octave. */
    hz_q16 = (uint32_t)(((uint64_t)535887u *
             pow2_q16(((int32_t)fc_cents << 16) / 1200)) >> 16);
    p = hz_q16 / SYNTH_SAMPLE_RATE_HZ;      /* w0 phase, full turn = 65536 */
    if (p >= 31785u)                        /* >= ~0.97*Nyquist -> bypass */
        return 0;

    s = sin_q15(p);
    c = cos_q15(p);
    Q = (int64_t)filter_q_q16(q_cb);        /* Q16, kept 64-bit to avoid the
                                             * int32 sign flip near q_cb 934 */
    den = Q + s;

    *b0 = (int16_t)(((int64_t)(32768 - c) * Q) / (4 * den));
    *b1 = (int16_t)(2 * (int32_t)*b0);
    *b2 = *b0;
    *a1 = (int16_t)(-((int64_t)c * Q / den));
    *a2 = (int16_t)(((int64_t)(Q - s) * 16384) / den);
    return 1;
}
#endif /* SYNTH_FILTER_ORDER == 2 */

/* The one-pole low-pass coefficient is PRECOMPUTED into the v8 bank
 * (zone.filter_coeff_q15) at the target output rate, so the firmware no longer
 * derives it from fc/q here. See voice_set_filter(). */

static uint32_t env_ticks(uint16_t ms)
{
    return ((uint32_t)ms * ENV_TICKS_PER_MS);
}

/* ceil(x / d) for d > 0. */
static uint32_t ceil_div(uint32_t x, uint32_t d)
{
    return (x + d - 1u) / d;
}

/* The zone a voice is playing. envelopeZone is a const void* so the SoundUnit
 * stays a plain struct the asm can poke without strict-aliasing surprises. */
static inline const WaveTableBankZone *zone_of(const SoundUnit *u)
{
    return (const WaveTableBankZone *)u->envelopeZone;
}

/* SF2 keynumToVolEnvHold/Decay: tc += keynum * (60 - note). */
static uint32_t env_key_ticks(uint16_t ms, int16_t key_tc, uint8_t note)
{
    int32_t delta = (int32_t)key_tc * (60 - (int32_t)note);
    int32_t oct = delta / 1200;
    int32_t rem = delta - oct * 1200;
    uint32_t factor, ticks;

    if (rem < 0)
    {
        rem += 1200;
        oct--;
    }
    if (oct < -10)
        oct = -10;
    if (oct > 10)
        oct = 10;
    factor = k_exp2_frac_q16[(uint32_t)((rem * 64 + 600) / 1200)];
    ticks = (uint32_t)ms * ENV_TICKS_PER_MS;
    ticks = (uint32_t)(((uint64_t)ticks * factor) >> 16);
    if (oct >= 0)
        ticks <<= oct;
    else
        ticks >>= -oct;
    /* Large enough for the longest SF2 stage (60 s at a 4 kHz tick x key
     * scaling); the value is used as a 32-bit count, never stored in a u16. */
    if (ticks > 0x3FFFFFu)
        ticks = 0x3FFFFFu;
    return ticks;
}

/* Q20 centibels -> Q15 linear gain.
 *   x  = cb * log2(10)/200            (octaves, Q20)
 *   e  = floor(x)                     (whole octaves)
 *   f  = x - e                        (fraction, Q20)
 *   g  = 2^-f  from a 33-entry table  (Q16, 65536..32768)
 *   level = (g + 0.5) >> (1 + e)
 * cb_q is at most 1440 << 20, so cb_q>>14 stays below 2^17 and the multiply
 * cannot overflow 32 bits. */
static uint32_t env_cb_to_q15(uint32_t cb_q)
{
    uint32_t x, e, f, idx, fi, g;
    int32_t a, b;

    x = ((cb_q >> 14) * 17418u) >> 6;   /* 17418 = log2(10)/200 * 2^20 */
    e = x >> ENV_Q_SHIFT;
    if (e >= 15u)
        return 0;
    f = x & (ENV_ONE_Q - 1u);
    idx = f >> (ENV_Q_SHIFT - 5);
    fi = (f & ((1u << (ENV_Q_SHIFT - 5)) - 1u)) << 1;
    a = (int32_t)k_env_exp2_neg_q16[idx];
    b = (int32_t)k_env_exp2_neg_q16[idx + 1u];
    g = (uint32_t)(a + (((b - a) * (int32_t)fi) >> 16));
    return (g + 1u) >> (1u + e);
}

static uint32_t env_level_to_cb_q(uint16_t level)
{
    uint32_t e, norm, idx, frac, log2_q16;
    int32_t x_q16, cb_q;

    if (level == 0u)
        return ENV_FULL_CB_Q;
    if (level >= 32768u)
        return 0;
    e = 31u - (uint32_t)__builtin_clz((uint32_t)level);
    norm = (uint32_t)level << (31u - e);
    idx = (norm >> 26) & 0x1Fu;
    frac = (norm >> 10) & 0xFFFFu;
    log2_q16 = (e << 16) +
               (uint32_t)((int32_t)k_env_log2_frac[idx] +
                          (((int32_t)((idx == 31u ? 65536 : (int32_t)k_env_log2_frac[idx + 1u])
                                      - (int32_t)k_env_log2_frac[idx]) *
                            (int32_t)frac) >> 16));
    /* x_q16 is the octave distance below full scale. K*16 = 200/log2(10)*16,
     * so x_q16 * 963 gives Q20 centibels directly. */
    x_q16 = (15 << 16) - (int32_t)log2_q16;
    if (x_q16 <= 0)
        return 0;
    cb_q = x_q16 * 963;
    if ((uint32_t)cb_q > ENV_FULL_CB_Q)
        return ENV_FULL_CB_Q;
    return (uint32_t)cb_q;
}

/* Amplitude envelope levels are stored POST-gain (velocity*pregain folded in at
 * NoteOn/entry), so the per-tick handler never re-multiplies voiceGainQ15.
 *
 * DECAY and RELEASE are multiplicative ramps: each tick multiplies the level by
 * a per-voice Q15 factor (level >>= 15 after the multiply), giving the same
 * shape as the old centibel ramp but in the linear domain without any per-tick
 * table lookup. ATTACK stays additive (ENV_ONE_Q units -> level = stateQ>>5);
 * its gain is applied once when it ramps into HOLD/DECAY. */

static uint32_t env_sustain_cb_q(const WaveTableBankZone *z)
{
    uint32_t cb = z->sustain_cb > 1000u ? 1000u : z->sustain_cb;
    return cb << ENV_Q_SHIFT;
}

/* Scale a level by voiceGainQ15 (Q15 velocity*pregain), clamped to 16 bits. */
static uint32_t env_scale_gain(uint32_t level, uint32_t g)
{
    uint32_t v = (level * g) >> 15;
    return v > 0xFFFFu ? 0xFFFFu : v;
}

/* Per-tick multiplicative factor (Q15) to go from `from` to `to` in `ticks`
 * ticks:  (to/from)^(1/ticks). 0 means "reach the target immediately".
 * Uses the existing log/exp tables; only called at stage entry, never per tick. */
static uint32_t env_mul_step_q15(uint32_t from, uint32_t to, uint32_t ticks)
{
    int32_t oct_q16, step_q16, per_tick;
    uint32_t s;

    if (ticks < 2u || from == 0u || to >= from)
        return 0u;
    /* env_level_to_cb_q grows as the level shrinks, so (to - from) in cB is the
     * positive attenuation increase across the ramp. octaves = cB*log2(10)/200,
     * Q16 factor 65536*log2(10)/200 = 1088, so oct_q16 = cb_diff_q20*1088 >> 20.
     * octaves/tick = oct_q16/ticks, factor/tick = 2^-(octaves/tick) < 1. */
    oct_q16 = (int32_t)(((uint64_t)(env_level_to_cb_q((uint16_t)to) -
                                    env_level_to_cb_q((uint16_t)from)) * 1088u) >> 20);
    step_q16 = oct_q16 / (int32_t)ticks;      /* octaves per tick, Q16 */
    if (step_q16 <= 0)
        return 0u;
    per_tick = -(step_q16);                   /* factor = 2^(-step), < 1.0 */
    s = pow2_q16(per_tick) >> 1;              /* Q16 -> Q15 (tick uses >>15) */
    if (s == 0u)
        s = 1u;
    return s;
}

static void env_start_hold(SoundUnit *u, const WaveTableBankZone *z);

/* DECAY: multiplicative ramp from the current (gain-applied) attack peak down to
 * the gain-applied sustain level. The target is cached in envelopeStateQ (free in
 * multiplicative stages) so the tick does not recompute it from the tables. */
static void env_start_decay(SoundUnit *u, const WaveTableBankZone *z)
{
    uint32_t targetCb = env_sustain_cb_q(z);
    uint32_t ticks = env_key_ticks(z->decay_ms, z->keynum_to_decay, u->envelopeNote);
    uint32_t target = env_scale_gain(env_cb_to_q15(targetCb), u->voiceGainQ15);

    if (ticks <= 1u)
    {
        u->envelopeLevel = target;
        u->envelopeStage = ENV_SUSTAIN;
        return;
    }
    u->envelopeStepQ = (int32_t)env_mul_step_q15(u->envelopeLevel, target, ticks);
    if (u->envelopeStepQ == 0)
    {
        u->envelopeLevel = target;
        u->envelopeStage = ENV_SUSTAIN;
        return;
    }
    u->envelopeStateQ = (int32_t)target;   /* cached decay target for the tick */
    u->envelopeStage = ENV_DECAY;
    u->envelopePos = 0;
}

static void env_start_attack(SoundUnit *u, const WaveTableBankZone *z)
{
    uint32_t ticks = env_ticks(z->attack_ms);

    if (ticks <= 1)
    {
        u->envelopeStateQ = (int32_t)ENV_ONE_Q;
        u->envelopeLevel = env_scale_gain(ENV_MAX_Q15, u->voiceGainQ15);
        env_start_hold(u, z);
        return;
    }

    u->envelopeStepQ = (int32_t)ceil_div(ENV_ONE_Q, ticks);
    if (u->envelopeStepQ == 0)
        u->envelopeStepQ = 1;
    u->envelopeStateQ = 0;
    u->envelopeLevel = 0;
    u->envelopeStage = ENV_ATTACK;
    u->envelopePos = 0;
}

static void env_start_hold(SoundUnit *u, const WaveTableBankZone *z)
{
    /* Compute the keynum-scaled hold length ONCE and stash it in envelopeStepQ
     * (unused during HOLD) so the per-tick handler does not redo env_key_ticks
     * (which contains an integer divide) every tick. */
    uint32_t ht = env_key_ticks(z->hold_ms, z->keynum_to_hold, u->envelopeNote);
    if (ht > 1u)
    {
        u->envelopeStateQ = 0;
        u->envelopeStepQ = (int32_t)ht;
        u->envelopeLevel = env_scale_gain(ENV_MAX_Q15, u->voiceGainQ15);
        u->envelopeStage = ENV_HOLD;
        u->envelopePos = 0;
    }
    else
    {
        env_start_decay(u, z);
    }
}

/* Global 4 kHz tick counter; each voice records its start in SoundUnit.startTick
 * so the steal priority can measure its age (asm does not read that word, so the
 * SoundUnit layout / asm offsets are unaffected). */
static uint32_t s_env_tick;

/* Per-slot deferred steal START: when a voice is soft-stopped to make room, the
 * layer meant for its slot is remembered here and started once the slot reaches
 * ENV_IDLE (see the pending loop at the end of BankEnvelopeTick). */
#define STEAL_RELEASE_TICKS 80u   /* 20 ms at 4 kHz: ~1.25 dB/step */
/* TTL MUST exceed STEAL_RELEASE_TICKS: the victim only reaches ENV_IDLE after
 * its release ramp finishes (~72-80 ticks), so a shorter TTL would expire the
 * pending entry first and silently DROP the stolen note's deferred start
 * (which is what made dense playback lose notes). */
#define STEAL_PENDING_TTL   160u  /* 40 ms: comfortably after the ramp, then drop */
static struct {
    uint8_t valid;
    uint8_t note;
    uint8_t velocity;
    uint32_t deadline;
    const WaveTableBankZone *zone; /* exact layer to restart (see find_zones) */
} s_pending[POLY_NUM];

static void env_start_steal_release(SoundUnit *u);

/* Enter RELEASE: multiplicative ramp from the current (post-gain) level down to
 * zero over `ticks`. Shared by BankNoteOff (release_ms) and the steal soft-stop
 * (STEAL_RELEASE_TICKS). Retires the voice immediately if already silent. */
static void env_enter_release(SoundUnit *u, uint32_t ticks)
{
    if (u->envelopeStage == ENV_IDLE || u->envelopeLevel == 0)
    {
        u->envelopeStage = ENV_IDLE;
        u->envelopeLevel = 0;
        u->envelopeZone = 0;
        return;
    }

    u->envelopeStepQ = (int32_t)env_mul_step_q15(u->envelopeLevel, 1u, ticks);
    if (u->envelopeStepQ == 0)
    {
        /* Too short to ramp (or already at the floor): silence now. */
        u->envelopeLevel = 0;
        u->envelopeStage = ENV_IDLE;
        u->envelopeZone = 0;
        return;
    }
    u->envelopeStage = ENV_RELEASE;
    u->envelopePos = 0;
}

static void env_start_steal_release(SoundUnit *u)
{
    env_enter_release(u, STEAL_RELEASE_TICKS);
}

/* Victim score for voice stealing: LOWER = stolen first. The category (releasing
 * vs active) dominates, so a releasing voice is always reclaimed before any
 * sounding one; within a category the older voice is preferred, then the quieter.
 * Ranges: category {0, 1000000}; age 0..4000 (older -> lower); level 0..512. */
static int32_t voice_overflow_prio(const SoundUnit *u, uint32_t now)
{
    int32_t prio;
    uint32_t age_ms;

    prio = (u->envelopeStage == ENV_RELEASE) ? 0 : 1000000;

    age_ms = (now - u->startTick) >> 2;          /* 4 kHz tick -> ms */
    if (age_ms > 4000u)
        age_ms = 4000u;
    prio += (int32_t)(4000u - age_ms);           /* older -> smaller (0..4000) */

    prio += (int32_t)(u->envelopeLevel / 64u);   /* louder -> larger (0..512) */

    return prio;
}

#define MAX_LAYERS 8

/* Runtime bank base + readiness (validated in bank_ready, defined below). */
static const uint8_t *s_bank;
static uint8_t bank_ready(void);

/* Collect up to `max` zones to sound for (note, velocity): the best-matching
 * zone from EACH instrument of the first preset (or every instrument for an
 * instrument-only bank), so overlapping instruments are layered. The firmware
 * then plays all of them into the mono mix. Returns the layer count. */
static uint8_t find_zones(uint8_t note, uint8_t velocity,
                          const WaveTableBankZone **out, uint8_t max)
{
    const WaveTableBankHeader *h;
    const uint8_t *base;
    const WaveTableBankZone *zones;
    const WaveTableBankInstrument *ins;
    uint16_t first_ins = 0, n_ins = 0, i;
    uint8_t n = 0;

    if (!bank_ready())
        return 0;
    h = (const WaveTableBankHeader *)s_bank;
    base = s_bank;

    if (memcmp(h->magic, "WTB1", 4) != 0 || h->version != WAVETABLE_BANK_VERSION)
        return 0;

    if (h->preset_count != 0)
    {
        const WaveTableBankPreset *p =
            (const WaveTableBankPreset *)(base + h->header_size);
        ins = (const WaveTableBankInstrument *)(base + h->header_size
                + (uint32_t)h->preset_count * sizeof(WaveTableBankPreset));
        first_ins = p->first_instrument;
        n_ins = p->instrument_count;
        if ((uint32_t)first_ins + n_ins > h->instrument_count)
            return 0;
    }
    else if (h->instrument_count != 0)
    {
        ins = (const WaveTableBankInstrument *)(base + h->header_size);
        first_ins = 0;
        n_ins = h->instrument_count;
    }
    else
        return 0;

    zones = (const WaveTableBankZone *)(base + h->header_size
        + (uint32_t)h->preset_count * sizeof(WaveTableBankPreset)
        + (uint32_t)h->instrument_count * sizeof(WaveTableBankInstrument));

    for (i = first_ins; i < first_ins + n_ins && n < max; i++)
    {
        uint16_t z0 = ins[i].first_zone;
        uint16_t zc = ins[i].zone_count;
        uint16_t j;
        const WaveTableBankZone *best = 0;
        uint16_t best_vel_low = 0;

        if ((uint32_t)z0 + zc > h->zone_count)
            continue;
        for (j = z0; j < z0 + zc; j++)
        {
            const WaveTableBankZone *z = &zones[j];
            if ((z->flags & 4u) || z->sample_len == 0)
                continue;
            if (note < z->key_low || note > z->key_high)
                continue;
            if (velocity < z->vel_low || velocity > z->vel_high)
                continue;
            /* Prefer the highest (tightest) velocity layer within the
             * instrument; cross-instrument layers are all kept. */
            if (best == 0 || z->vel_low >= best_vel_low)
            {
                best = z;
                best_vel_low = z->vel_low;
            }
        }
        if (best != 0)
            out[n++] = best;
    }
    return n;
}

/* Pick a slot for a new note: a free one if available, else the best victim by
 * voice_overflow_prio(). `avoid` marks slots already claimed by the layers of the
 * SAME NoteOn this tick, so a multi-instrument note's layers never steal each
 * other. Returns the slot, or -1 when a soft steal was queued (the deferred START
 * fires later from BankEnvelopeTick; the caller bails for this layer). */
static int32_t voice_alloc(Synthesizer *synth, uint8_t note, uint8_t velocity,
                           const WaveTableBankZone *z, uint32_t avoid)
{
    SoundUnit *su = synth->SoundUnitList;
    uint32_t i;

    /* 1) Prefer a free slot (slots claimed by this NoteOn are excluded). */
    if (synth->activeCount < MAX_ACTIVE_VOICES)
    {
        for (i = 0; i < POLY_NUM; i++)
        {
            if (avoid & (1u << i))
                continue;
            if (su[i].envelopeStage == ENV_IDLE && !s_pending[i].valid)
                return (int32_t)i;
        }
    }

    /* 2) Otherwise steal the best victim (lowest voice_overflow_prio). */
    {
        int32_t best = -1, bestPrio = 0;
        uint32_t bestStart = 0, bestLevel = 0;

        for (i = 0; i < POLY_NUM; i++)
        {
            int32_t prio;

            if (avoid & (1u << i))
                continue;
            if (su[i].envelopeStage == ENV_IDLE || s_pending[i].valid)
                continue;                   /* idle here means not usable */
            prio = voice_overflow_prio(&su[i], s_env_tick);
            if (best < 0 || prio < bestPrio ||
                (prio == bestPrio && su[i].startTick < bestStart))
            {
                best = (int32_t)i;
                bestPrio = prio;
                bestStart = su[i].startTick;
                bestLevel = su[i].envelopeLevel;
            }
        }
        if (best < 0)
            return -1;                      /* nothing stealable (all claimed) */

        stealCount++;
        stealAmpSum += bestLevel;
        if (bestLevel > (uint32_t)stealAmpMax)
            stealAmpMax = (long)bestLevel;

        /* Soft-stop the victim and defer this START; a later NoteOn overwrites
         * the pending entry (latest-wins). */
        if (ENABLE_STEAL_SOFT)
        {
            s_pending[best].valid = 1;
            s_pending[best].note = note;
            s_pending[best].velocity = velocity;
            s_pending[best].deadline = s_env_tick + STEAL_PENDING_TTL;
            s_pending[best].zone = z;
            env_start_steal_release(&su[best]);
            return -1;
        }
        return best;
    }
}

/* Bank header/pointer cache. The bank lives in the runtime-programmed internal
 * flash region (BankFlash.c); its header is validated once and the derived
 * pointers cached instead of re-deriving them on every NoteOn. Returns 0 if no
 * valid bank is present (e.g. nothing uploaded yet). */
static uint8_t s_bank_ok;
static const uint8_t *s_pcm_base;      /* s_bank + computed PCM offset */
static uint32_t s_pcm_bytes;           /* usable PCM bytes (guard reserved) */

/* The M4K core has no data cache, so reading the freshly-programmed bank after a
 * live upload is safe; we only need to drop the cached header/pointers. */
void SynthBankReload(void)
{
    BankCancelPending();
    s_bank_ok = 0;
    s_pcm_base = NULL;
    s_pcm_bytes = 0;
}

static uint8_t bank_ready(void)
{
    const WaveTableBankHeader *h;
    uint32_t len, pcm_off;

    if (s_bank_ok)
        return 1;
    /* Only a fully verified bank is safe to play. An interrupted upload reads as
     * EMPTY and bit rot as CORRUPT; either way, stay silent rather than play
     * garbage PCM. */
    if (bank_flash_state(&len) != BANK_STATE_OK)
        return 0;
    if (len < sizeof(WaveTableBankHeader))
        return 0;
    s_bank = bank_flash_body();
    h = (const WaveTableBankHeader *)s_bank;
    if (memcmp(h->magic, "WTB1", 4) != 0 || h->version != WAVETABLE_BANK_VERSION)
        return 0;
    if (h->header_size != sizeof(WaveTableBankHeader))
        return 0;
    /* v8 bakes precomputed pitch/filter constants for a specific output rate;
     * refuse a bank built for a different rate. */
    if (h->output_rate != (uint32_t)SYNTH_SAMPLE_RATE_HZ)
        return 0;
    /* v8: PCM follows the record tables directly (no note table). The offset is
     * computed, not stored; 20 + 8*P + 8*I + 36*Z is always 4-byte aligned. Two
     * bytes are reserved for the loop interpolation guard. */
    pcm_off = (uint32_t)h->header_size
            + (uint32_t)h->preset_count     * sizeof(WaveTableBankPreset)
            + (uint32_t)h->instrument_count * sizeof(WaveTableBankInstrument)
            + (uint32_t)h->zone_count       * sizeof(WaveTableBankZone);
    if (pcm_off > len || (len - pcm_off) < 2u || (pcm_off & 3u) != 0u)
        return 0;
    /* Reject unsupported zones up front instead of silently dropping them:
     * bit2 = 8-bit PCM (the renderer is 16-bit only) and an odd sample offset
     * would trap on the aligned halfword load. */
    {
        const WaveTableBankZone *z = (const WaveTableBankZone *)
            (s_bank + (uint32_t)h->header_size
             + (uint32_t)h->preset_count     * sizeof(WaveTableBankPreset)
             + (uint32_t)h->instrument_count * sizeof(WaveTableBankInstrument));
        uint16_t i;
        for (i = 0; i < h->zone_count; i++) {
            if ((z[i].flags & 4u) || (z[i].sample_offset & 1u))
                return 0;
        }
    }
    s_pcm_base = s_bank + pcm_off;
    s_pcm_bytes = len - pcm_off - 2u;
    s_bank_ok = 1;
    return 1;
}

/* note_freq_q16(n) = round(440 * 2^((n-69)/12) * 65536), computed at run time
 * because v7 carries no note->freq table. 12 semitone ratios (Q16) + an octave
 * shift: rounding error < 0.02 cents, and 440*ratio<<4 stays below 2^32. */
static const uint32_t k_semi_ratio_q16[12] = {
    65536, 69433, 73562, 77936, 82570, 87480,
    92682, 98193, 104032, 110218, 116772, 123715
};

static uint32_t note_freq_q16(uint8_t n)
{
    int32_t r = (int32_t)n - 69;
    int32_t oct = r / 12;               /* truncates toward zero */
    int32_t semi = r - oct * 12;
    uint32_t v;

    if (semi < 0) { semi += 12; oct -= 1; }   /* make it a floor division */
    v = 440u * (uint32_t)k_semi_ratio_q16[semi];
    if (oct >= 0)
        v <<= oct;
    else
        v >>= -oct;
    return v;
}

/* Playback increment in PCM samples per output sample (Q16):
 *   increment = (note_freq_q16(note) * pitch_scale_q32) >> 32
 * pitch_scale_q32 is PRECOMPUTED in the bank (v8) from
 * base_freq, the sample's native rate and the output rate, so the note-on path
 * is a single 32x32->64 multiply: no 64-bit divide, no cache. */
static uint32_t voice_pitch_inc(const WaveTableBankZone *z, uint8_t note)
{
    uint32_t inc = (uint32_t)(((uint64_t)note_freq_q16(note & 0x7F)
                               * z->pitch_scale_q32) >> 32);

    if (inc == 0)
        inc = 1;
    g_last_inc = inc;
    return inc;
}

/* Set up this voice's low-pass and clear the filter state. v8 carries the
 * one-pole coefficient precomputed at the output rate (0 => bypass). The RBJ
 * biquad path needs fc/q, which v8 does not store -- use a biquad profile. */
static void voice_set_filter(SoundUnit *u, const WaveTableBankZone *z)
{
#if SYNTH_FILTER_ORDER == 2
#error "v8 bank stores a precomputed one-pole coeff; build with SYNTH_FILTER_ORDER 1 or 0"
#elif SYNTH_FILTER_ORDER == 1
    /* filter_coeff_q15 is a u16 in the bank; a value >= 0x8000 would become a
     * negative int16 here and make the one-pole pole unstable (z diverges).
     * Clamp to the valid Q15 range; 0 still means bypass. */
    {
        uint16_t c = z->filter_coeff_q15;
        u->filter_b0 = (int16_t)(c > 32767u ? 32767u : c);
    }
    u->filter_a1 = 0;
    u->filter_a2 = 0;
#else
    (void)z;
    u->filter_b0 = 0;
    u->filter_a1 = 0;
    u->filter_a2 = 0;
#endif
    u->lpfz1 = 0;
    u->lpfz2 = 0;
}

/* Fold velocity and zone pregain into one Q15 coefficient so the envelope path
 * stays a single multiply.
 *
 * SF2 gen17 pan is intentionally NOT applied: this is a mono synth with mono
 * (single-channel) samples, so panning has no stereo effect and would only
 * scale the level (equal-power: centre 0 dB, hard-pan -3 dB). With the banks we
 * ship (pan 0, or the mild ±0.1 E.Piano layer offsets) it is a ~0 dB no-op, so
 * dropping it just saves the per-note sin lookups. Re-add per-channel gL/gR if
 * this ever drives a real stereo output. */
static void voice_set_gain(SoundUnit *u, const WaveTableBankZone *z,
                           uint8_t velocity)
{
    uint32_t v = velocity > 127u ? 127u : velocity;
    uint32_t vel = k_velocity_q15[v];      /* <= 32768 */
    uint32_t pre = z->pregain_q15;         /* <= 32768 (bank generator clamps) */
    uint32_t g = (vel * pre + 16384u) >> 15; /* <= 32768, so no clamp needed */

    u->voiceGainQ15 = (uint16_t)g;
}

/* Start the amplitude envelope: delay then attack, or attack immediately. */
static void voice_start_env(SoundUnit *u, const WaveTableBankZone *z)
{
    if (z->delay_ms > 1u)
        u->envelopeStage = ENV_DELAY;      /* DELAY is ticked from stage 1 */
    else
        env_start_attack(u, z);            /* HOLD happens at the attack peak */
}

/* Initialise a slot for voice `slot` playing zone `z` at `note`/`velocity`. Does
 * NOT allocate a slot (voice_alloc does) so a whole layered note can reserve its
 * slots first. Returns 0 on success, -1 if the zone does not fit the bank. */
static int voice_init(Synthesizer *synth, int32_t slot, uint8_t note,
                      uint8_t velocity, const WaveTableBankZone *z)
{
    SoundUnit *u;

    if (z == 0 || slot < 0 || slot >= POLY_NUM)
        return -1;
    if (!bank_ready())
        return -1;
    if (z->sample_offset > s_pcm_bytes ||
        z->sample_len > (s_pcm_bytes - z->sample_offset) / 2u ||
        z->loop_len > z->sample_len ||
        z->pitch_scale_q32 == 0)
        return -1;

    u = &synth->SoundUnitList[slot];
    u->wavetablePos = 0;
    u->waveTableAddress = (uint32_t)(s_pcm_base + z->sample_offset);
    /* Lengths are pre-shifted to Q16; SynthAsm compares Q16 wavetablePos. */
    u->waveTableLen = z->sample_len << 16;
    u->waveTableLoopLen = ((z->flags & 1u) ? z->loop_len : 0u) << 16;
    u->startTick = s_env_tick;
    u->increment = voice_pitch_inc(z, note);
    u->envelopeStateQ = 0;
    u->envelopeStepQ = 0;
    u->envelopeLevel = 0;
    u->envelopePos = 0;
    voice_set_filter(u, z);
    u->envelopeNote = note;
    u->envelopeZone = z;
    voice_set_gain(u, z, velocity);
    active_add(synth, slot);
    voice_start_env(u, z);
    return 0;
}

/* One MIDI note may sound several zones at once (layering): one per preset
 * instrument, each with its own pitch, envelope and filter. They all render into
 * the shared mono mix (summed), and BankNoteOff releases every voice whose
 * envelopeNote matches, so all layers stop together.
 *
 * All layers of this note are allocated in one pass with a shared `avoid` mask,
 * so the layers of a single note never steal each other; only genuinely
 * different notes compete for slots. */
void BankNoteOn(Synthesizer *synth, uint8_t note, uint8_t velocity)
{
    const WaveTableBankZone *layers[MAX_LAYERS];
    uint32_t avoid = 0;
    uint8_t n, k;

    if (velocity == 0u)
    {
        BankNoteOff(synth, note);
        return;
    }
    n = find_zones(note, velocity, layers, (uint8_t)MAX_LAYERS);
    for (k = 0; k < n; k++)
    {
        int32_t slot;

        if (layers[k] == 0)
            continue;
        slot = voice_alloc(synth, note, velocity, layers[k], avoid);
        if (slot < 0)
            continue;               /* soft steal queued; its victim is now pending */
        avoid |= (1u << slot);      /* reserve it against the other layers */
        if (voice_init(synth, slot, note, velocity, layers[k]) != 0)
            avoid &= ~(1u << slot);
    }
}

void BankNoteOff(Synthesizer *synth, uint8_t note)
{
    SoundUnit *soundUnits = synth->SoundUnitList;
    uint32_t i;

    /* A NoteOff may arrive while a stolen voice is still in its soft-stop.
     * Do not let the deferred START resurrect the note. */
    {
        uint32_t k;
        for (k = 0; k < POLY_NUM; k++)
            if (s_pending[k].valid && s_pending[k].note == note)
                s_pending[k].valid = 0;
    }

    for (i = 0; i < POLY_NUM; i++)
    {
        SoundUnit *u = &soundUnits[i];
        const WaveTableBankZone *z;
        uint32_t ticks;

        if (u->envelopeStage == ENV_IDLE || u->envelopeNote != note)
            continue;
        if (u->envelopeStage == ENV_RELEASE)
            continue; /* release is one-shot; do not restart its ramp */

        z = zone_of(u);
        if (z != 0 && (z->flags & 2u))
            u->waveTableLoopLen = 0;
        if (z == 0)
        {
            u->envelopeStage = ENV_IDLE;
            u->envelopeLevel = 0;
            active_remove(synth, i);
            continue;
        }

        ticks = env_ticks(z->release_ms);
        if (ticks <= 1 || u->envelopeLevel == 0)
        {
            u->envelopeLevel = 0;
            u->envelopeStage = ENV_IDLE;
            u->envelopeZone = 0;
            active_remove(synth, i);
            continue;
        }

        env_enter_release(u, ticks);
    }
}

void BankEnvelopeTick(Synthesizer *synth)
{
    SoundUnit *soundUnits = synth->SoundUnitList;
    uint32_t active = synth->activeCount;
    uint32_t i = 0;

    s_env_tick++;

    while (i < active)
    {
        uint32_t index = synth->activeIndex[i];
        SoundUnit *u = &soundUnits[index];
        const WaveTableBankZone *z;
        uint32_t ticks;

        if (u->envelopeStage == ENV_IDLE)
        {
            synth->activeIndex[i] = synth->activeIndex[--active];
            continue;
        }

        z = zone_of(u);
        if (z == 0)
        {
            u->envelopeStage = ENV_IDLE;
            u->envelopeLevel = 0;
            synth->activeIndex[i] = synth->activeIndex[--active];
            continue;
        }

        /* SUSTAIN holds a constant (already gain-applied) level, so nothing to
         * do per tick. Only the level==0 case falls through so the voice can be
         * retired. */
        if (u->envelopeStage == ENV_SUSTAIN && u->envelopeLevel != 0u)
        {
            i++;
            continue;
        }

        switch (u->envelopeStage)
        {
        case ENV_DELAY:
            if (++u->envelopePos >= env_ticks(z->delay_ms))
            {
                u->envelopePos = 0;
                env_start_attack(u, z);
            }
            break;

        case ENV_HOLD:
            u->envelopeStateQ = 0;
            u->envelopeLevel = env_scale_gain(ENV_MAX_Q15, u->voiceGainQ15);
            /* Hold length was precomputed into envelopeStepQ on entry. */
            if (++u->envelopePos >= (uint32_t)u->envelopeStepQ)
            {
                u->envelopePos = 0;
                env_start_decay(u, z);
            }
            break;

        case ENV_ATTACK:
            u->envelopeStateQ += u->envelopeStepQ;
            if (u->envelopeStateQ >= (int32_t)ENV_ONE_Q)
            {
                u->envelopeStateQ = (int32_t)ENV_ONE_Q;
                u->envelopeLevel = env_scale_gain(ENV_MAX_Q15, u->voiceGainQ15);
                env_start_hold(u, z);
            }
            else
            {
                /* Additive ramp; gain applied to the 0..32768 level this tick. */
                u->envelopeLevel = env_scale_gain((uint32_t)u->envelopeStateQ >> 5,
                                                  u->voiceGainQ15);
            }
            break;

        case ENV_DECAY:
            /* Multiplicative ramp toward the target cached in envelopeStateQ. */
            u->envelopeLevel = (u->envelopeLevel * (uint32_t)u->envelopeStepQ) >> 15;
            if (u->envelopeLevel <= (uint32_t)u->envelopeStateQ)
            {
                u->envelopeLevel = (uint32_t)u->envelopeStateQ;
                u->envelopeStage = ENV_SUSTAIN;
            }
            break;

        case ENV_SUSTAIN:
            break; /* constant level; reached via DECAY or the fast-path above */

        case ENV_RELEASE:
            u->envelopeLevel = (u->envelopeLevel * (uint32_t)u->envelopeStepQ) >> 15;
            if (u->envelopeLevel == 0u)
            {
                u->envelopeStage = ENV_IDLE;
                u->envelopeZone = 0;
            }
            break;

        default:
            u->envelopeStage = ENV_IDLE;
            u->envelopeLevel = 0;
            break;
        }

        /* A sustain/release level below the 16-bit noise floor is inaudible;
         * retire the voice instead of holding a slot forever. */
        if (u->envelopeLevel == 0 &&
            (u->envelopeStage == ENV_DECAY ||
             u->envelopeStage == ENV_SUSTAIN ||
             u->envelopeStage == ENV_RELEASE))
        {
            u->envelopeStage = ENV_IDLE;
            u->envelopeZone = 0;
        }

        if (u->envelopeStage == ENV_IDLE)
        {
            synth->activeIndex[i] = synth->activeIndex[--active];
            continue;
        }
        i++;
    }
    synth->activeCount = active;

    /* Start any deferred note whose slot has finished its soft-stop. */
    for (i = 0; i < POLY_NUM; i++)
    {
        if (!s_pending[i].valid)
            continue;
        if (s_env_tick > s_pending[i].deadline)
        {
            s_pending[i].valid = 0;
        }
        else if (soundUnits[i].envelopeStage == ENV_IDLE)
        {
            /* Restart the exact layer that was stolen (NOT the whole note):
             * calling BankNoteOn here would re-spawn every layer and thrash the
             * voice pool under dense playback. */
            const WaveTableBankZone *zz = s_pending[i].zone;
            uint8_t n = s_pending[i].note;
            uint8_t v = s_pending[i].velocity;
            s_pending[i].valid = 0;
            if (zz != 0)
                (void)voice_init(synth, (int32_t)i, n, v, zz);
        }
    }
}

void BankCancelPending(void)
{
    uint32_t i;
    for (i = 0; i < POLY_NUM; i++)
        s_pending[i].valid = 0;
}

void BankSilenceVoices(Synthesizer *synth)
{
    uint32_t i;
    BankCancelPending();
    for (i = 0; i < POLY_NUM; i++)
    {
        SoundUnit *u = &synth->SoundUnitList[i];
        if (u->envelopeStage != ENV_IDLE)
            env_start_steal_release(u);
    }
}
