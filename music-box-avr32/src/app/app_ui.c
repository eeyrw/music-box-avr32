/* User interface: keys (debounced, queued as events) and the two PWM LEDs.
 * Ported from the PIC32 app_ui.c. KEY1/2/3 are PA05/PB02/PB03 (active-low,
 * internal pull-ups); INDICATOR is PWM_0 (PA07), STATUS is PWM_1 (PA08). */
#include <avr32/io.h>
#include <asf.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "app_ui.h"
#include "app_audio.h"
#include "audio_gain.h"
#include "Player.h"
#include "udi_audio.h"

#define LED_PWM_PERIOD    12000
#define LED_PWM_MAX       (LED_PWM_PERIOD - 1u)

#define KEY_SAMPLE_MS     5
#define KEY_DEBOUNCE      3
#define KEY_LONG_MS       600

static QueueHandle_t s_btn_q = NULL;

/* ---- buttons ---------------------------------------------------------- */
static const uint32_t s_key_pin[3] = {
	AVR32_PIN_PA05, AVR32_PIN_PB02, AVR32_PIN_PB03
};
static const unsigned char s_short_bit[3] = {
	UI_KEY1_SHORT, UI_KEY2_SHORT, UI_KEY3_SHORT
};
static const unsigned char s_long_bit[3] = {
	UI_KEY1_LONG, UI_KEY2_LONG, UI_KEY3_LONG
};
static unsigned char s_key_stable = 0;
static unsigned char s_key_count[3] = {0, 0, 0};
static unsigned char s_key_long_fired[3] = {0, 0, 0};
static unsigned char s_key_event = 0;
static TickType_t s_key_press_tick[3];

static unsigned char read_key(unsigned char index)
{
	return (unsigned char)gpio_get_pin_value(s_key_pin[index]);
}

static void buttons_init(void)
{
	unsigned char i;

	for (i = 0; i < 3; i++) {
		gpio_enable_gpio_pin(s_key_pin[i]);
		gpio_enable_pin_pull_up(s_key_pin[i]);
	}
}

static void buttons_poll(void)
{
	unsigned char i;
	TickType_t now = xTaskGetTickCount();

	for (i = 0; i < 3; i++) {
		unsigned char pressed = (read_key(i) == 0);   /* active-low */
		unsigned char was = (unsigned char)((s_key_stable >> i) & 1u);

		if (pressed == was) {
			s_key_count[i] = 0;
			/* Fire the long action while still held; release then emits no
			 * short action. */
			if (pressed && !s_key_long_fired[i] &&
			    (TickType_t)(now - s_key_press_tick[i]) >= pdMS_TO_TICKS(KEY_LONG_MS)) {
				s_key_long_fired[i] = 1;
				s_key_event |= s_long_bit[i];
			}
			continue;
		}
		if (++s_key_count[i] >= KEY_DEBOUNCE) {
			s_key_count[i] = 0;
			if (pressed) {
				s_key_stable |= (unsigned char)(1u << i);
				s_key_press_tick[i] = now;
				s_key_long_fired[i] = 0;
			} else {
				s_key_stable &= (unsigned char)~(1u << i);
				if (!s_key_long_fired[i])
					s_key_event |= s_short_bit[i];
				s_key_long_fired[i] = 0;
			}
		}
	}
}

void app_ui_button_task(void *pv)
{
	TickType_t last = xTaskGetTickCount();
	(void)pv;

	for (;;) {
		unsigned char event;

		buttons_poll();
		event = s_key_event;
		s_key_event = 0;
		if (event && !g_flash_busy) {
			app_ui_led_feedback(event);
			(void)xQueueSend(s_btn_q, &event, 0);
		}

		vTaskDelayUntil(&last, pdMS_TO_TICKS(KEY_SAMPLE_MS));
	}
}

QueueHandle_t app_ui_button_queue(void)
{
	return s_btn_q;
}

/* ---- LEDs ------------------------------------------------------------- */
/* INDICATOR: dB VU off the pre-compressor synth peak (the compressor output is
 * near-constant), -40 dBFS..0 dBFS mapped linearly in dB; duty is squared so
 * brightness tracks dB. */
#define LED_FLOOR_DB_Q8 (40u * 256u)
#define LED_RELEASE_Q8  45u

static uint32_t s_led_att_q8 = LED_FLOOR_DB_Q8;

static unsigned int duty_from_att(uint32_t att_q8)
{
	uint32_t d = (att_q8 >= LED_FLOOR_DB_Q8) ? 0u
	    : (uint32_t)(((uint64_t)(LED_FLOOR_DB_Q8 - att_q8) * LED_PWM_MAX) / LED_FLOOR_DB_Q8);

	return (unsigned int)((d * d) / LED_PWM_MAX);   /* gamma 2 */
}

static void write_duty(unsigned int ch, unsigned int duty)
{
	AVR32_PWM.channel[ch].cupd = duty;
}

/* 128-point sine-squared breath curve with gamma, scaled to the PWM period. */
#define BREATH_LUT_SIZE       128
#define BREATH_PERIOD_UPDATES 1500   /* 3 s at 2 ms updates */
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

static volatile TickType_t s_feedback_until = 0;
static volatile unsigned char s_feedback_long = 0;

void app_ui_led_feedback(unsigned char event)
{
	unsigned char is_long =
	    (event & (UI_KEY1_LONG | UI_KEY2_LONG | UI_KEY3_LONG)) ? 1u : 0u;

	taskENTER_CRITICAL();
	s_feedback_long = is_long;
	s_feedback_until = xTaskGetTickCount() + (is_long ? 180u : 100u);
	taskEXIT_CRITICAL();
}

static int feedback_duty(TickType_t now)
{
	TickType_t until;
	unsigned char is_long;
	uint32_t total, elapsed;

	taskENTER_CRITICAL();
	until = s_feedback_until;
	is_long = s_feedback_long;
	taskEXIT_CRITICAL();

	if (until == 0)
		return -1;
	if ((int32_t)(now - until) >= 0)
		return -1;

	total = is_long ? 180u : 100u;
	elapsed = total - (uint32_t)(until - now);

	if (!is_long)
		return (elapsed < 100u) ? (int)LED_PWM_MAX : -1;
	if (elapsed < 60u)  return (int)LED_PWM_MAX;
	if (elapsed < 120u) return 0;
	return (int)LED_PWM_MAX;
}

static void leds_update(void)
{
	unsigned int breath;
	TickType_t now = xTaskGetTickCount();
	int fb = feedback_duty(now);
	int state;

	/* INDICATOR: instant attack, dB-linear release. */
	{
		uint32_t att = audio_atten_q8_from_linear(app_audio_synth_peak());

		if (att < s_led_att_q8)
			s_led_att_q8 = att;                 /* instant attack */
		else if (s_led_att_q8 < LED_FLOOR_DB_Q8) {
			s_led_att_q8 += LED_RELEASE_Q8;
			if (s_led_att_q8 > LED_FLOOR_DB_Q8)
				s_led_att_q8 = LED_FLOOR_DB_Q8;
		}
		write_duty(0, duty_from_att(s_led_att_q8));
	}

	/* Advance the breath phase: 128 steps over 3 s, updated every 2 ms. */
	s_breath_acc += BREATH_STEP_ACC;
	if (s_breath_acc >= BREATH_PERIOD_UPDATES) {
		s_breath_acc -= BREATH_PERIOD_UPDATES;
		s_breath_idx = (unsigned char)((s_breath_idx + 1u) % BREATH_LUT_SIZE);
	}
	breath = s_breath_lut[s_breath_idx];

	/* STATUS priority: button feedback > host recording > player state. */
	if (fb >= 0)
		write_duty(1, (unsigned int)fb);
	else if (udi_audio_streaming())
		write_duty(1, (LED_PWM_MAX * 70u) / 100u);
	else {
		state = (int)PlayerStatus();
		if (state == STATUS_PAUSED) {
			unsigned int d = ((now / 500u) & 1u)
			    ? ((LED_PWM_MAX * 12u) / 100u) : 0u;
			write_duty(1, d);
		} else if (state == STATUS_PLAYING)
			write_duty(1, breath);
		else
			write_duty(1, breath / 8u);
	}
}

void app_ui_led_update(void)
{
	leds_update();
}

void app_ui_init(void)
{
	avr32_pwm_channel_t ch = { .ccnt = 0 };

	buttons_init();
	if (s_btn_q == NULL)
		s_btn_q = xQueueCreate(8, sizeof(unsigned char));

	/* STATUS LED on PWM_1 (PA08). The INDICATOR PWM_0 is initialised by
	 * app_led's led_init(); this only adds the second channel. */
	gpio_enable_module_pin(AVR32_PWM_1_0_PIN, AVR32_PWM_1_0_FUNCTION);
	ch.cdty = 0;
	ch.cprd = LED_PWM_PERIOD;
	ch.cupd = 0;
	ch.CMR.calg = PWM_MODE_LEFT_ALIGNED;
	ch.CMR.cpol = PWM_POLARITY_HIGH;
	ch.CMR.cpd  = PWM_UPDATE_DUTY;
	ch.CMR.cpre = AVR32_PWM_CPRE_MCK_DIV_4;
	pwm_channel_init(1, &ch);
	pwm_start_channels(1 << 1);
}
