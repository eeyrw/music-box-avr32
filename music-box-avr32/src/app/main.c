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
#include "app_download.h"
#include "app_fault.h"
#include "spi_flash.h"
#include "app_midi.h"
#include "synth_bench.h"
#include "print_funcs.h"
#include "prof_timer.h"
#include "udi_audio.h"

/* The FreeRTOS COUNT/COMPARE tick is derived from configCPU_CLOCK_HZ, so a
 * stale value silently changes the whole system time base.  Keep it locked to
 * the PLL0 setting in conf_clock.h at compile time. */
#if (configCPU_CLOCK_HZ != (BOARD_OSC0_HZ * CONFIG_PLL0_MUL / CONFIG_PLL0_DIV))
#error "configCPU_CLOCK_HZ does not match BOARD_OSC0_HZ * PLL0_MUL / PLL0_DIV"
#endif

Synthesizer g_synth;

/* TC2 at MCK/8: a free-running cycle counter for profiling that does not
 * interfere with the FreeRTOS tick (COUNT/COMPARE, SYSTIMER). */
void prof_timer_init(void)
{
	sysclk_enable_peripheral_clock(&AVR32_TC);
	AVR32_TC.channel[PROF_TC_CH].ccr = 0;                                 /* disable */
	AVR32_TC.channel[PROF_TC_CH].cmr = AVR32_TC_CMR2_TCCLKS_TIMER_CLOCK3; /* MCK/32 */
	AVR32_TC.channel[PROF_TC_CH].ccr = (1u << 0) | (1u << 2);             /* CLKEN | SWTRG */
}

static void amp_enable(void)
{
	gpio_set_gpio_pin(CODEC_SD_PIN);
}

static TaskHandle_t s_audio_task;
static TaskHandle_t s_player_task;
static TaskHandle_t s_ctl_task;
static TaskHandle_t s_btn_task;
static TaskHandle_t s_led_task;
static TaskHandle_t s_dl_task;

/* Low-priority housekeeping: USB-MIDI, volume pot, 1 s debug line. */
static void control_task(void *pv)
{
	uint32_t div = 0;
	uint32_t rep = 0;
	TickType_t last = xTaskGetTickCount();

	(void)pv;
	for (;;) {
		midi_service();
		if (++div >= 10) {          /* ~100 Hz pot sampling */
			div = 0;
			g_volume = (uint32_t)pot_read_filtered(POT_ADC_CHANNEL);
		}
		if (++rep >= 1000) {        /* 1 s profile line on the debug UART */
			audio_stats_t st;
			rep = 0;
			audio_stats_take(&st);
			{
				/* Core render %: synth_avg now covers one SynthStep (8 samples). */
				uint32_t per = SYNTH_BLOCK_SAMPLES * (sysclk_get_cpu_hz() / 32000u);
				print_dbg("cpu=");
				print_dbg_ulong(per ? (st.synth_avg * 100u) / per : 0);
				print_dbg("% s=");  print_dbg_ulong(st.synth_avg);
				print_dbg(" i=");   print_dbg_ulong(st.int_avg);
				print_dbg(" pk=");  print_dbg_ulong(st.dac_max_abs);
				print_dbg(" cl=");  print_dbg_ulong(st.dac_clips);
				print_dbg(" vol="); print_dbg_ulong(g_volume);
				print_dbg(" v=");   print_dbg_ulong(st.max_voices);
				print_dbg(" u=");   print_dbg_ulong(st.underruns);
				print_dbg(" fc=");  print_dbg_ulong(st.fill_count);
				print_dbg(" imax="); print_dbg_ulong(st.int_max);
				print_dbg(" fmax="); print_dbg_ulong(st.fill_max);
				{
					uint32_t ud, uu, up, ef, lv, en;
					udi_audio_capture_stats(&ud, &uu, &up, &ef, &lv, &en);
					print_dbg(" ud="); print_dbg_ulong(ud);
					print_dbg(" uu="); print_dbg_ulong(uu);
					print_dbg(" up="); print_dbg_ulong(up);
					print_dbg(" ef="); print_dbg_ulong(ef);
					print_dbg(" lv="); print_dbg_ulong(lv);
					print_dbg(" en="); print_dbg_ulong(en);
					print_dbg(" sf="); print_dbg_ulong(udi_audio_capture_sofs());
					print_dbg(" wr="); print_dbg_ulong(udi_audio_capture_written());
				}
				print_dbg(" heap=");  print_dbg_ulong((unsigned long)xPortGetFreeHeapSize());
				print_dbg(" hwa=");   print_dbg_ulong((unsigned long)uxTaskGetStackHighWaterMark(s_audio_task));
				print_dbg(" hwp=");   print_dbg_ulong((unsigned long)uxTaskGetStackHighWaterMark(s_player_task));
				print_dbg(" hwc=");   print_dbg_ulong((unsigned long)uxTaskGetStackHighWaterMark(s_ctl_task));
				print_dbg(" hwd=");   print_dbg_ulong((unsigned long)uxTaskGetStackHighWaterMark(s_dl_task));
				print_dbg(" hwb=");   print_dbg_ulong((unsigned long)uxTaskGetStackHighWaterMark(s_btn_task));
				print_dbg(" hwl=");   print_dbg_ulong((unsigned long)uxTaskGetStackHighWaterMark(s_led_task));
				print_dbg("\r\n");
			}
		}
		vTaskDelayUntil(&last, pdMS_TO_TICKS(1));
	}
}

/* Heartbeat/LED task: drives the VU + breath + status LEDs (PIC32 app_ui). */
static void led_task(void *pv)
{
	TickType_t last = xTaskGetTickCount();

	(void)pv;
	for (;;) {
		app_ui_led_update();
		vTaskDelayUntil(&last, pdMS_TO_TICKS(2));
	}
}

/* Create a task and stop loudly if the heap is exhausted. */
static TaskHandle_t create_task(TaskFunction_t fn, const char *name,
                                configSTACK_DEPTH_TYPE depth, UBaseType_t prio)
{
	TaskHandle_t handle = NULL;

	if (xTaskCreate(fn, name, depth, NULL, prio, &handle) != pdPASS)
		mb_fault_halt(MB_FAULT_TASK_CREATE, name);
	return handle;
}

int main(void)
{
	mb_wdt_disable();
	sysclk_init();
	prof_timer_init();
	/* COUNT/COMPARE (the FreeRTOS tick) live in the SYSTIMER clock domain. */
	sysclk_enable_cpu_module(SYSCLK_SYSTIMER);
	sleepmgr_init();          /* initialise the sleep-mode lock table */
	init_dbg_rs232_ex(1000000, sysclk_get_pba_hz());  /* explicit: 1 Mbps debug UART */
	print_dbg("RC=");
	print_dbg_hex((unsigned long)pm_get_reset_cause(&AVR32_PM));
	print_dbg("\r\n");
	mb_fault_report_boot();

#if SYNTH_BENCH
	synth_bench_run();
#endif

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

	spi_flash_init();
	SynthInit(&g_synth);
	PlayerInit();
	app_ui_init();
	audio_start();

	s_audio_task  = create_task(audio_task, "audio", 1536, 4);
	s_player_task = create_task(PlayerTask, "player", 512, 2);
	s_ctl_task    = create_task(control_task, "ctl", 1024, 2);
	s_btn_task    = create_task(app_ui_button_task, "btn", 256, 3);
	s_led_task    = create_task(led_task, "led", 256, 3);
	s_dl_task     = create_task(download_task, "dl", 384, 1);

	vTaskStartScheduler();
	mb_fault_halt(MB_FAULT_SCHED_RET, "scheduler");
}
