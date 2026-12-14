/**
 * \file app_fault.c
 * \brief Fatal-fault latch, debug report and watchdog reset.
 *
 * The latch is a fixed SRAM location just below the 4 KB main stack.  It must
 * stay outside both the .data copy range and the .bss clear range of the C
 * startup; the default linker script cannot express a NOLOAD section without
 * a custom script, and an orphan .noinit ends up inside _edata and is
 * overwritten on every boot (verified on hardware).  A fixed address avoids
 * all linker-script and hex-file complications:
 *
 *   0x00016F00 .. 0x00016F27   fault record (40 bytes)
 *   0x00017000 .. 0x00017FFF   4 KB main stack
 *
 * .bss currently ends around 0x0000A090, so the gap is free.  Update this
 * address if the linker layout ever grows into it.
 */
#include "asf.h"
#include "print_funcs.h"
#include "app_fault.h"

#define MB_FAULT_ADDR    0x00016F00u
#define MB_FAULT_MAGIC   0x4D424651u   /* "MBFQ" */
#define MB_FAULT_WHERE   20

typedef struct {
	uint32_t    magic;
	uint32_t    magic_inv;
	uint32_t    code;
	const char *file;
	uint32_t    line;
	char        where[MB_FAULT_WHERE];
} mb_fault_record_t;

#define s_fault (*(volatile mb_fault_record_t *)(uintptr_t)MB_FAULT_ADDR)

/* Linker-provided end of .bss; used to catch a future layout that grows into
 * the reserved fault-record address. */
extern char _end[];

/* Reset the MCU through the watchdog.  PSEL=18 gives 2^19 / 115200 Hz ~=
 * 4.5 s.  It must stay well above the *cold* startup time: _stext runs from
 * flash at the 115 kHz RC clock and clears ~40 KB of .bss before main() can
 * disable the WDT, which takes roughly 0.35 s.  If a WDT reset occurs with a
 * timeout shorter than that, the chip loops in reset forever.  The CLR write
 * is also essential: a WDT left enabled by an earlier fault has its counter
 * close to the terminal value, so re-enabling without clearing would reset
 * before the report is printed. */
static void wdt_reset(void)
{
	uint32_t ctrl = AVR32_WDT_CTRL_EN_MASK |
	                (18u << AVR32_WDT_CTRL_PSEL_OFFSET);

	AVR32_WDT.ctrl = ctrl |
	                 (AVR32_WDT_KEY_VALUE << AVR32_WDT_CTRL_KEY_OFFSET);
	AVR32_WDT.ctrl = ctrl |
	                 (((uint32_t)~AVR32_WDT_KEY_VALUE <<
	                   AVR32_WDT_CTRL_KEY_OFFSET) & AVR32_WDT_CTRL_KEY_MASK);
	AVR32_WDT.clr = 0;
}

static void copy_where(volatile char *dst, const char *src)
{
	unsigned i = 0;

	if (src) {
		while (src[i] && i < MB_FAULT_WHERE - 1) {
			dst[i] = src[i];
			i++;
		}
	}
	dst[i] = '\0';
}

static void latch(uint32_t code, const char *where, const char *file,
                  uint32_t line)
{
	s_fault.code = code;
	s_fault.file = file;
	s_fault.line = line;
	copy_where(s_fault.where, where);
	s_fault.magic_inv = ~MB_FAULT_MAGIC;
	s_fault.magic = MB_FAULT_MAGIC;
}

static void fault_report(void)
{
	uint32_t code = s_fault.code;

	print_dbg("FAULT code=");
	print_dbg_ulong((unsigned long)code);
	if (s_fault.where[0]) {
		print_dbg(" where=");
		print_dbg((const char *)(uintptr_t)s_fault.where);
	}
	if (s_fault.file) {
		print_dbg(" at=");
		print_dbg(s_fault.file);
		print_dbg(":");
		print_dbg_ulong((unsigned long)s_fault.line);
	}
	print_dbg(" - watchdog reset\r\n");
}

void mb_wdt_disable(void)
{
	AVR32_WDT.ctrl = (AVR32_WDT_KEY_VALUE << AVR32_WDT_CTRL_KEY_OFFSET);
	AVR32_WDT.ctrl = (((uint32_t)~AVR32_WDT_KEY_VALUE <<
	                   AVR32_WDT_CTRL_KEY_OFFSET) & AVR32_WDT_CTRL_KEY_MASK);
	AVR32_WDT.clr = 0;
}

void mb_fault_halt(uint32_t code, const char *where)
{
	latch(code, where, 0, 0);

	cpu_irq_disable();
	wdt_reset();
	fault_report();
	for (;;)
		;
}

void mb_fault_assert(const char *file, int line)
{
	latch(MB_FAULT_ASSERT, "", file, (uint32_t)line);

	cpu_irq_disable();
	wdt_reset();
	fault_report();
	for (;;)
		;
}

void mb_fault_report_boot(void)
{
	if ((uintptr_t)_end > MB_FAULT_ADDR) {
		print_dbg("FAULT RECORD OVERLAP _end=");
		print_dbg_hex((unsigned long)(uintptr_t)_end);
		print_dbg("\r\n");
	}

	if (s_fault.magic != MB_FAULT_MAGIC ||
	    s_fault.magic_inv != ~MB_FAULT_MAGIC)
		return;

	print_dbg("PREV ");
	fault_report();
	s_fault.magic = 0;
	s_fault.magic_inv = 0;
}
