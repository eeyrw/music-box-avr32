/**
 * \file app_console.h
 * \brief CDC debug console: pot streaming and audio-engine statistics.
 */
#ifndef APP_CONSOLE_H
#define APP_CONSOLE_H

#include "Player.h"

/* Handle console commands. Supported keys:
 *   S - start pot/volume streaming, X - stop
 *   M - toggle DAC mute (isolation test), C - report audio stats + reset */
void console_service(Player *p);
void console_adc_stream_service(Player *p);

#endif /* APP_CONSOLE_H */
