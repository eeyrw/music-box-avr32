#ifndef __PLAYER_H__
#define __PLAYER_H__

#include <stdint.h>
#include "FreeRTOS.h"
#include "queue.h"


enum PLAY_STATUS{
    STATUS_STOP=0,
    STATUS_REDAY_TO_PLAY=1,
    STATUS_PLAYING=2,
    STATUS_PAUSED=3
};

/* Score timeline state. The Player component owns this and runs it on its own
 * task at millisecond precision; it never renders audio and never touches the
 * Synthesizer. All synth changes leave this module as events on the note queue. */
typedef struct _Player
{
    volatile uint32_t status;
    uint32_t  tickAccum;        /* (elapsed_ms * tickPerSecond) accumulator */
    uint32_t  ssplTick;         /* current SSCR tick */
} Player;

/* Events passed from the Player task to the audio/synth task. */
typedef enum {
    SYNTH_EVT_NOTE_ON = 0,
    SYNTH_EVT_NOTE_OFF = 1,
    SYNTH_EVT_ALL_OFF = 2,      /* silence every voice + reset the compressor */
    SYNTH_EVT_FLUSH = 3,        /* reset the compressor look-ahead state only */
    SYNTH_EVT_BANK_RELOAD = 4   /* drop cached bank pointers (after upload) */
} synth_evt_type_t;

typedef struct {
    uint8_t type;
    uint8_t note;
    uint8_t velocity;
} synth_evt_t;

extern void PlayerInit(void);
/* Player task body: drains transport buttons, advances the score timeline from
 * elapsed wall-clock ms, emits note events. Never renders audio. */
extern void PlayerTask(void *pv);
/* Advance the score timeline by elapsed_ms; emits note on/off into the queue. */
extern void PlayerAdvance(uint32_t elapsed_ms);

extern void PlayerPlay(void);          /* from the first score */
extern void PlayerToggle(void);        /* play / pause / start current */
extern void PlayerNext(int delta);
extern void PlayerRestart(void);
extern void PlayerStop(void);          /* stop + all notes off, keep index */
extern int  PlayerScoreCount(void);
extern uint16_t PlayerScoreIndex(void);
extern uint32_t PlayerStatus(void);

/* The note-event queue drained by the audio/synth task. */
extern QueueHandle_t PlayerNoteQueue(void);

extern volatile unsigned long stealCount;
extern volatile unsigned long stealAmpSum;
extern volatile long stealAmpMax;
#endif
