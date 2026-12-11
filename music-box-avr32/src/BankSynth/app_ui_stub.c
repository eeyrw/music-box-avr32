/* AVR32 has no buttons: keep the PIC32 app_ui interface but with an empty
 * event queue, so Player.c compiles unchanged. */
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "app_ui.h"

static QueueHandle_t s_btn_q;

QueueHandle_t app_ui_button_queue(void)
{
    if (s_btn_q == NULL)
        s_btn_q = xQueueCreate(8, sizeof(unsigned char));
    return s_btn_q;
}

void app_ui_init(void) { (void)app_ui_button_queue(); }
void app_ui_button_task(void *pv) { (void)pv; for (;;) vTaskDelay(pdMS_TO_TICKS(1000)); }
void app_ui_led_update(void) { }
void app_ui_led_feedback(unsigned char event) { (void)event; }
