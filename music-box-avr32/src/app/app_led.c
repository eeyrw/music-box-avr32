/**
 * \file app_led.c
 * \brief Indicator LED PWM setup (INDICATOR on PWM_0 / PA07).
 *
 * Only the PWM channel 0 is initialised here; the VU/breath/state update lives
 * in app_ui.c (ported from the PIC32 app_ui), and the STATUS LED uses PWM_1
 * (PA08), initialised there as well.
 */
#include <avr32/io.h>
#include <asf.h>
#include "app_led.h"

#define LED_PWM_PERIOD 12000

void led_init(void)
{
	pwm_opt_t opt = {
		.diva = AVR32_PWM_DIVA_CLK_OFF,
		.divb = AVR32_PWM_DIVB_CLK_OFF,
		.prea = AVR32_PWM_PREA_MCK,
		.preb = AVR32_PWM_PREB_MCK,
	};
	avr32_pwm_channel_t ch = { .ccnt = 0 };

	gpio_enable_module_pin(AVR32_PWM_0_0_PIN, AVR32_PWM_0_0_FUNCTION);
	pwm_init(&opt);

	ch.cdty = 0;
	ch.cprd = LED_PWM_PERIOD;
	ch.cupd = 0;
	ch.CMR.calg = PWM_MODE_LEFT_ALIGNED;
	ch.CMR.cpol = PWM_POLARITY_HIGH;
	ch.CMR.cpd  = PWM_UPDATE_DUTY;
	ch.CMR.cpre = AVR32_PWM_CPRE_MCK_DIV_4;
	pwm_channel_init(0, &ch);
	pwm_start_channels(1 << 0);
}
