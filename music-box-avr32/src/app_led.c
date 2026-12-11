/**
 * \file app_led.c
 * \brief Indicator LED: 3 s breathing heartbeat (PWM_0, pin PA07, active high).
 *
 * The breath curve (128-point sine-squared LUT with gamma) is copied verbatim
 * from the music-box-pic32 app_ui.c so both firmwares look identical.
 * Updated every 2 ms by a low-priority task: if the LED stops breathing, the
 * scheduler/tick is not running.
 */
#include <avr32/io.h>
#include <asf.h>
#include "app_led.h"

#define LED_PWM_PERIOD        12000
#define BREATH_LUT_SIZE       128
#define BREATH_PERIOD_UPDATES 1500   /* 3 s at 2 ms LED updates */
#define BREATH_STEP_ACC       128

static const unsigned short s_breath_lut[BREATH_LUT_SIZE] = {
	0, 0, 0, 0, 0, 1, 3, 5, 9, 15, 24, 36, 52, 73, 100, 134,
	175, 225, 285, 356, 439, 534, 642, 765, 904, 1058, 1228, 1416, 1620, 1842, 2081, 2338,
	2611, 2902, 3208, 3529, 3865, 4214, 4575, 4946, 5327, 5715, 6108, 6505, 6903, 7301, 7696, 8086,
	8469, 8843, 9205, 9554, 9886, 10201, 10495, 10768, 11017, 11241, 11438, 11607, 11747, 11857, 11936, 11983,
	11999, 11983, 11936, 11857, 11747, 11607, 11438, 11241, 11017, 10768, 10495, 10201, 9886, 9554, 9205, 8843,
	8469, 8086, 7696, 7301, 6903, 6505, 6108, 5715, 5327, 4946, 4575, 4214, 3865, 3529, 3208, 2902,
	2611, 2338, 2081, 1842, 1620, 1416, 1228, 1058, 904, 765, 642, 534, 439, 356, 285, 225,
	175, 134, 100, 73, 52, 36, 24, 15, 9, 5, 3, 1, 0, 0, 0, 0,
};

static unsigned char  s_breath_idx = 0;
static unsigned short s_breath_acc = 0;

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

void led_breath_step(void)
{
	s_breath_acc += BREATH_STEP_ACC;
	if (s_breath_acc >= BREATH_PERIOD_UPDATES) {
		s_breath_acc -= BREATH_PERIOD_UPDATES;
		s_breath_idx = (unsigned char)((s_breath_idx + 1u) % BREATH_LUT_SIZE);
	}
	AVR32_PWM.channel[0].cupd = s_breath_lut[s_breath_idx];
}
