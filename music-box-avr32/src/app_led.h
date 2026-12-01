/**
 * \file app_led.h
 * \brief LED VU meter driven by PWM (INDICATOR LED on PWM_0).
 */
#ifndef APP_LED_H
#define APP_LED_H

void led_init(void);
void led_update(int peak); /* peak amplitude of the raw mix (0..32767) */

#endif /* APP_LED_H */
