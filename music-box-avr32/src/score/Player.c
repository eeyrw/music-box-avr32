/* Player component: owns the score timeline and transport, runs on its own task
 * at millisecond precision, and never touches the Synthesizer. Every note/state
 * change leaves here as an event on the note queue that the audio task drains. */
#include <stdint.h>
#include <stddef.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "Player.h"
#include "SynthConfig.h"
#include "spi_flash.h"
#include "sscr_player.c"
#include "sspl_player.h"
#include "app_audio.h"
#include "app_ui.h"

#ifndef SSPL_FLASH_OFFSET
#define SSPL_FLASH_OFFSET 0
#endif

/* Steal telemetry (owned by the synth side; kept here as the original
 * definitions, referenced by SynthCore.c). */
volatile unsigned long stealCount = 0;
volatile unsigned long stealAmpSum = 0;
volatile long stealAmpMax = 0;

static Player s_player;
static SSPL_File s_sspl;
static SSCR_Player s_sscr;
static uint16_t s_index;
static QueueHandle_t s_note_queue;

/* Most scores are small. Run them from RAM so the player never performs a
 * blocking 64-byte bit-banged SPI refill in the middle of a timeline step. */
static uint8_t s_sscr_ram[1024];

static void emit(uint8_t type, uint8_t note, uint8_t velocity)
{
    synth_evt_t evt;

    if (s_note_queue == NULL)
        return;
    evt.type = type;
    evt.note = note;
    evt.velocity = velocity;
    /* The audio task is lower priority than this one: while we wait here it
     * runs and drains the queue, so a short block lets us apply back-pressure
     * without dropping score notes. */
    (void)xQueueSend(s_note_queue, &evt, pdMS_TO_TICKS(5));
}

/* SSCR score callbacks: turn score notes into events for the audio task. */
void SSCR_SynthNoteOn(uint8_t note, uint8_t velocity)
{
    emit(SYNTH_EVT_NOTE_ON, note, velocity);
}

void SSCR_SynthNoteOff(uint8_t note)
{
    emit(SYNTH_EVT_NOTE_OFF, note, 0);
}

static void silence_voices(void)
{
    emit(SYNTH_EVT_ALL_OFF, 0, 0);
}

static void reset_timeline(void)
{
    s_player.tickAccum = 0;
    s_player.ssplTick = 0;
}

static int start_index(uint16_t index)
{
    uint32_t addr, size;
    uint16_t count = SSPL_GetCount(&s_sspl);

    if (count == 0)
        return -1;
    if (index >= count)
        index = 0;

    if (!SSPL_GetEntryFlash(&s_sspl, index, &addr, &size))
        return -1;
    if (size <= sizeof(s_sscr_ram))
    {
        spi_flash_read(addr, s_sscr_ram, size);
        if (!SSCR_Init(&s_sscr, s_sscr_ram, size))
            return -1;
    }
    else if (!SSCR_InitFlash(&s_sscr, addr, size))
        return -1;
    s_index = index;
    return 0;
}

/* Advance the score timeline by elapsed wall-clock milliseconds. Runs on the
 * player task; emits note events as the score crosses ticks. */
void PlayerAdvance(uint32_t elapsed_ms)
{
    if (s_player.status == STATUS_PLAYING && !g_flash_busy)
    {
        uint16_t tps = s_sscr.tickPerSecond;

        if (tps < 24u || tps > 1000u)
            tps = 125;
        if (elapsed_ms > 100u)          /* clamp a pathological catch-up */
            elapsed_ms = 100u;

        s_player.tickAccum += elapsed_ms * (uint32_t)tps;
        while (s_player.tickAccum >= 1000u)
        {
            s_player.tickAccum -= 1000u;
            s_player.ssplTick++;
        }

        SSCR_UpdateToTick(&s_sscr, s_player.ssplTick);

        if (SSCR_IsFinished(&s_sscr))
        {
            uint16_t count = SSPL_GetCount(&s_sspl);

            if (count != 0)
            {
                uint16_t next = (uint16_t)((s_index + 1u) % count);

                /* EOS may arrive before every note-off in the file; do not let
                 * voices from the previous score bleed into the next one. */
                silence_voices();
                reset_timeline();
                if (start_index(next) != 0)
                    s_player.status = STATUS_STOP;
            }
            else
            {
                silence_voices();
                s_player.status = STATUS_STOP;
            }
        }
    }
    else
    {
        /* Not advancing (paused/stopped, or the flash is busy). Drop the
         * fractional accumulator so clearing g_flash_busy cannot make the next
         * step treat the whole pause as one catch-up jump. */
        s_player.tickAccum = 0;
    }
}

/* Player task: drain transport buttons, then advance the timeline at ~1 kHz.
 * Millisecond precision is more than enough for score playback. */
void PlayerTask(void *pv)
{
    (void)pv;

    TickType_t last = xTaskGetTickCount();
    for (;;)
    {
        unsigned char event;

        while (xQueueReceive(app_ui_button_queue(), &event, 0) == pdPASS)
        {
            if (g_flash_busy)           /* no score control during an upload */
                continue;
            if (event)
                emit(SYNTH_EVT_FLUSH, 0, 0);

            if (event & UI_KEY1_SHORT)
                PlayerToggle();
            if (event & UI_KEY1_LONG)
                PlayerRestart();

            if (event & UI_KEY2_SHORT)
                PlayerNext(1);
            if (event & UI_KEY2_LONG)
                PlayerNext(10);

            if (event & UI_KEY3_SHORT)
                PlayerNext(-1);
            if (event & UI_KEY3_LONG)
                PlayerStop();

            if (event & UI_PLAY_FROM_START)
                PlayerPlay();
        }

        vTaskDelay(pdMS_TO_TICKS(1));

        {
            TickType_t now = xTaskGetTickCount();
            uint32_t elapsed_ms = (uint32_t)(now - last) * portTICK_PERIOD_MS;

            last = now;
            PlayerAdvance(elapsed_ms);
        }
    }
}

uint16_t PlayerScoreIndex(void)
{
    return s_index;
}

void PlayerPlay(void)
{
    reset_timeline();
    s_index = 0;
    silence_voices();

    if (SSPL_InitFlash(&s_sspl, SSPL_FLASH_OFFSET, spi_flash_size()) &&
        SSPL_GetCount(&s_sspl) > 0 &&
        start_index(0) == 0)
        s_player.status = STATUS_PLAYING;
    else
        s_player.status = STATUS_STOP;
}

void PlayerToggle(void)
{
    if (s_player.status == STATUS_PLAYING)
    {
        s_player.status = STATUS_PAUSED;
        silence_voices();
    }
    else if (s_player.status == STATUS_PAUSED)
    {
        s_player.tickAccum = 0;
        s_player.status = STATUS_PLAYING;
    }
    else
    {
        /* STOPPED: start the current score from its beginning. */
        if (SSPL_GetCount(&s_sspl) > 0)
        {
            silence_voices();
            reset_timeline();
            if (start_index(s_index) == 0)
                s_player.status = STATUS_PLAYING;
        }
    }
}

void PlayerNext(int delta)
{
    int count = (int)SSPL_GetCount(&s_sspl);
    int next;

    if (count <= 0)
    {
        s_player.status = STATUS_STOP;
        return;
    }

    next = ((int)s_index + delta) % count;
    if (next < 0)
        next += count;

    silence_voices();
    reset_timeline();
    if (start_index((uint16_t)next) == 0)
        s_player.status = STATUS_PLAYING;
    else
        s_player.status = STATUS_STOP;
}

void PlayerRestart(void)
{
    if (SSPL_GetCount(&s_sspl) <= 0)
        return;

    silence_voices();
    reset_timeline();
    if (start_index(s_index) == 0)
        s_player.status = STATUS_PLAYING;
    else
        s_player.status = STATUS_STOP;
}

void PlayerStop(void)
{
    s_player.status = STATUS_STOP;
    silence_voices();
}

void PlayerInit(void)
{
    s_player.status = STATUS_STOP;
    s_player.tickAccum = 0;
    s_player.ssplTick = 0;
    s_index = 0;

    if (s_note_queue == NULL)
        s_note_queue = xQueueCreate(32, sizeof(synth_evt_t));

    (void)SSPL_InitFlash(&s_sspl, SSPL_FLASH_OFFSET, spi_flash_size());
}

uint32_t PlayerStatus(void)
{
    return s_player.status;
}

QueueHandle_t PlayerNoteQueue(void)
{
    return s_note_queue;
}

int PlayerScoreCount(void)
{
    return (int)SSPL_GetCount(&s_sspl);
}
