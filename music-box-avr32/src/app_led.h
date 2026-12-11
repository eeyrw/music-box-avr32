/**
 * \file app_led.h
 * \brief Indicator LED: 3 s breathing heartbeat on PWM_0.
 */
#ifndef APP_LED_H
#define APP_LED_H

void led_init(void);
void led_breath_step(void); /* advance one 2 ms breath step */

#endif /* APP_LED_H */
