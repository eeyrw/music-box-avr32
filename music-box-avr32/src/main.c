/**
 * \file main.c
 * \brief AVR32 wavetable music-box: FreeRTOS entry point.
 */
#include <avr32/io.h>
#include <asf.h>
#include "FreeRTOS.h"
#include "task.h"
#include "Player.h"
#include "app_ui.h"
#include "SynthCore.h"
#include "app_audio.h"
#include "app_pot.h"
#include "app_led.h"
#include "app_console.h"
#include "app_midi.h"
#include "print_funcs.h"

Synthesizer g_synth;

static void amp_enable(void)
{
	gpio_set_gpio_pin(CODEC_SD_PIN);
}

/* Low-priority housekeeping: CDC console, USB-MIDI, volume pot. */
static void control_task(void *pv)
{
	uint32_t div = 0;
	static uint8_t started;

	(void)pv;
	for (;;) {
		if (!started) {
			started = 1;
			PlayerPlay();          /* internal-flash SSPL: start on boot */
		}
		console_service();
		midi_service();
		if (++div >= 10) {          /* ~100 Hz pot sampling */
			div = 0;
			g_volume = (uint32_t)pot_read_filtered(POT_ADC_CHANNEL);
		}
		console_adc_stream_service();
		vTaskDelay(pdMS_TO_TICKS(1));
	}
}

/* Heartbeat: breath the indicator LED so liveness is visible without a debugger. */
static void led_task(void *pv)
{
	(void)pv;
	for (;;) {
		led_breath_step();
		vTaskDelay(pdMS_TO_TICKS(2));
	}
}

int main(void)
{
	sysclk_init();
	init_dbg_rs232(sysclk_get_pba_hz());
	print_dbg("RC=");
	print_dbg_hex((unsigned long)pm_get_reset_cause(&AVR32_PM));
	print_dbg("\r\n");

	led_init();
	pot_init();
	audio_init();
	amp_enable();

	cpu_irq_disable();
	INTC_init_interrupts();
	audio_register_interrupts();
	cpu_irq_enable();

	udc_start();
	udc_attach();

	SynthInit(&g_synth);
	PlayerInit();
	app_ui_init();
	audio_start();

	xTaskCreate(audio_task, "audio", 1536, NULL, 4, NULL);
	xTaskCreate(PlayerTask, "player", 512, NULL, 2, NULL);
	xTaskCreate(control_task, "ctl", 2048, NULL, 2, NULL);
	xTaskCreate(led_task, "led", 256, NULL, 5, NULL);

	vTaskStartScheduler();
	for (;;) { }
}
