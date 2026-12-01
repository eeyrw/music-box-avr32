/**
 * \file app_pot.c
 * \brief Volume potentiometer ADC sampling with IIR smoothing.
 */
#include <avr32/io.h>
#include <asf.h>
#include "app_pot.h"

#define POT_ADC_TARGET_HZ 2000000u  /* < 5 MHz limit for 10-bit conversions */
#define POT_LPF_SHIFT     4         /* IIR smoothing (larger = smoother) */

static volatile int16_t g_pot_raw;

void pot_init(void)
{
	const gpio_map_t ADC_GPIO_MAP = {
		{AVR32_ADC_AD_0_PIN, AVR32_ADC_AD_0_FUNCTION}
	};
	gpio_enable_module(ADC_GPIO_MAP, sizeof(ADC_GPIO_MAP) / sizeof(ADC_GPIO_MAP[0]));

	/* f_ADC = f_PBA / (2 * (PRESCAL + 1)); keep it low for less noise. */
	uint32_t prescal = (sysclk_get_pba_hz() + 2 * POT_ADC_TARGET_HZ - 1) /
	                   (2 * POT_ADC_TARGET_HZ) - 1;
	if (prescal > 0xFF)
		prescal = 0xFF;
	AVR32_ADC.mr = (AVR32_ADC.mr & ~AVR32_ADC_MR_PRESCAL_MASK) |
	               (prescal << AVR32_ADC_MR_PRESCAL_OFFSET);
	adc_configure(&AVR32_ADC);
}

static int16_t pot_adc_read(uint16_t channel)
{
	if (!adc_get_status(&AVR32_ADC, channel))
		adc_enable(&AVR32_ADC, channel);
	adc_start(&AVR32_ADC);
	return adc_get_value(&AVR32_ADC, channel);
}

int16_t pot_read_filtered(uint16_t channel)
{
	static int32_t state_q8;
	static uint8_t primed;
	int32_t raw = pot_adc_read(channel);
	g_pot_raw = (int16_t)raw;

	if (!primed) {
		state_q8 = raw << 8;
		primed = 1;
		return (int16_t)raw;
	}
	state_q8 += (((raw << 8) - state_q8) >> POT_LPF_SHIFT);
	return (int16_t)((state_q8 + (1 << 7)) >> 8);
}

int16_t pot_last_raw(void)
{
	return g_pot_raw;
}
