#ifndef PLAYER_H
#define PLAYER_H

#include <stdint.h>
#include "SynthCore.h"


enum PlayStatus {
    STATUS_STOP = 0,
    STATUS_READY_TO_PLAY = 1,
    STATUS_PLAYING = 2
};

typedef struct _Player
{
    uint32_t  currentTick;
	uint32_t  lastScoreTick;
    uint32_t status;
	uint32_t  decayGenTick;
    uint8_t* scorePointer;
    Synthesizer mainSynthesizer;
} Player;


extern void PlayerInit(Player* player);
extern void Player32kProc(Player* player);
extern void PlayerProcess(Player* player);
extern void PlayerPlay(Player* player);

extern void UpdateTick(Player* player);
extern uint8_t PlayNoteTimingCheck(Player* player);
extern void PlayUpdateNextScoreTick(Player* player);
#endif