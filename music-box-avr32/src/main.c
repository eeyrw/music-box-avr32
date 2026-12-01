/**
 * \file main.c
 * \brief AVR32 wavetable music-box: application entry and main loop.
 */
#include <avr32/io.h>
#include <stdio.h>
#include <asf.h>
#include "Player.h"
#include "app_audio.h"
#include "app_pot.h"
#include "app_led.h"
#include "app_console.h"
#include "app_midi.h"

/* Defined by ISR() in app_audio.c. */
static Player g_player;

static void amp_enable(void)
{
	gpio_set_gpio_pin(CODEC_SD_PIN);
}

int main(void)
{
	sysclk_init();
	led_init();
	pot_init();
	audio_init();
	init_dbg_rs232(sysclk_get_pba_hz());
	amp_enable();

	cpu_irq_disable();
	INTC_init_interrupts();
	audio_register_interrupts();
	cpu_irq_enable();

	udc_start();
	udc_attach();

	audio_start();

	PlayerInit(&g_player);
	PlayerPlay(&g_player);

	printf("AVR32 wavetable synth ready\r\n");

	while (1) {
		audio_recover_if_stalled();
		console_service(&g_player);
		midi_service(&g_player);

		if (audio_fill_pending())
			audio_fill_block(&g_player);

		PlayerProcess(&g_player);
		g_player.mainSynthesizer.volume = pot_read_filtered(POT_ADC_CHANNEL);
		console_adc_stream_service(&g_player);
	}
}
