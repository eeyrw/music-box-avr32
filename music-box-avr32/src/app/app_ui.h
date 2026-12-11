#ifndef APP_UI_H
#define APP_UI_H

#include "FreeRTOS.h"
#include "queue.h"

/* Button events (byte queued to the audio task). */
#define UI_KEY1_SHORT        0x01
#define UI_KEY2_SHORT        0x02
#define UI_KEY3_SHORT        0x04
#define UI_KEY1_LONG         0x10
#define UI_KEY2_LONG         0x20
#define UI_KEY3_LONG         0x40
#define UI_PLAY_FROM_START   0x80

void app_ui_init(void);
QueueHandle_t app_ui_button_queue(void);
void app_ui_button_task(void *pv);
void app_ui_led_update(void);
void app_ui_led_feedback(unsigned char event);

#endif
