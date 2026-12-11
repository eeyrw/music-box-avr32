/* S2 bring-up: clock + FreeRTOS + two dummy tasks, printing over USART1. */
#include <avr32/io.h>
#include <asf.h>
#include "FreeRTOS.h"
#include "task.h"
#include "print_funcs.h"

#define DBG ((volatile uint32_t *)0x00017000u)

static void dummy_task(void *pv)
{
	uint32_t prev = Get_system_register(AVR32_COUNT);
	uint32_t last_report = 0;
	(void)pv;
	for (;;) {
		uint32_t c = Get_system_register(AVR32_COUNT);
		uint32_t tick;

		DBG[10] = c - prev;
		prev = c;
		DBG[1]++;
		tick = (uint32_t)xTaskGetTickCount();
		DBG[7] = tick;

		if (tick - last_report >= 100) {
			last_report = tick;
			print_dbg("tick=");
			print_dbg_ulong(tick);
			print_dbg(" loops=");
			print_dbg_ulong(DBG[1]);
			print_dbg(" cntPerTick=");
			print_dbg_ulong(DBG[10]);
			print_dbg(" count=");
			print_dbg_ulong(c);
			print_dbg("\r\n");
		}

		vTaskDelay(pdMS_TO_TICKS(1));
		DBG[2]++;
	}
}

int main(void)
{
	uint32_t i;

	for (i = 0; i < 32; i++)
		DBG[i] = 0;

	sysclk_init();
	DBG[0] = 1;
	init_dbg_rs232(sysclk_get_pba_hz());
	print_dbg("\r\nS2 boot cpu=");
	print_dbg_ulong(sysclk_get_cpu_hz());
	print_dbg(" pba=");
	print_dbg_ulong(sysclk_get_pba_hz());
	print_dbg("\r\n");

	xTaskCreate(dummy_task, "d1", 256, NULL, 2, NULL);
	DBG[0] = 2;

	xTaskCreate(dummy_task, "d2", 256, NULL, 1, NULL);
	DBG[0] = 3;

	vTaskStartScheduler();

	DBG[0] = 0xEE;
	for (;;) { }
}
