/**
 * \file app_console.h
 * \brief CDC debug console: pot streaming and audio-engine statistics.
 */
#ifndef APP_CONSOLE_H
#define APP_CONSOLE_H

/* Handle console commands:
 *   S - start pot/volume streaming, X - stop
 *   M - toggle DAC mute (isolation test), C - report audio stats + reset */
void console_service(void);
void console_adc_stream_service(void);

#endif /* APP_CONSOLE_H */
