/**
 * \file app_led.c
 * \brief LED VU meter: PWM brightness from the raw-mix peak.
 *
 * The INDICATOR LED is driven by PWM_0 (pin PA07) through a series resistor,
 * active high. NOTE: CUPD is write-only (reads back 0), so the smoothing state
 * is kept in RAM.
 */
#include <avr32/io.h>
#include <asf.h>
#include "app_led.h"

static int g_duty_state;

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
	ch.cprd = 1023;
	ch.cupd = 0;
	ch.CMR.calg = PWM_MODE_LEFT_ALIGNED;
	ch.CMR.cpol = PWM_POLARITY_HIGH;
	ch.CMR.cpd  = PWM_UPDATE_DUTY;
	ch.CMR.cpre = AVR32_PWM_CPRE_MCK_DIV_4;
	pwm_channel_init(0, &ch);
	pwm_start_channels(1 << 0);
}

void led_update(int peak)
{
	int duty = peak >> 4;      /* 0..~2047 */
	if (duty > 1023)
		duty = 1023;
	g_duty_state = (20 * duty + 235 * g_duty_state) >> 8;
	AVR32_PWM.channel[0].cupd = g_duty_state;
}
