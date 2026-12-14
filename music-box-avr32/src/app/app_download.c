/**
 * \file app_download.c
 * \brief CDC ACM download shell (PIC32 flash_task protocol).
 *
 * The CDC port is a download port now, not a debug console.  Debug telemetry
 * stays on the physical USART1 (print_dbg).  The protocol matches the PIC32
 * tooling:
 *
 *   I                     -> INFO size=<spi bytes> count=<scores>
 *   X <len> <crc32>       -> erase bank region, "R", stream body bytes,
 *                            verify CRC, write metadata, "OK"
 *   W <addr> <len> <crc>  -> external SPI-flash score upload (reserved)
 *   K                     -> bank state=<0|1|2> len=<bytes>
 *   P/S/N/B/T             -> playback controls
 *   F                     -> inject a test fault (WDT reset + PREV report)
 *
 * No snprintf/newlib stdio is used here; replies are built with a tiny
 * decimal/hex formatter.
 */
#include "asf.h"
#include "FreeRTOS.h"
#include "task.h"
#include "udi_cdc.h"
#include "app_download.h"
#include "app_fault.h"
#include "app_audio.h"
#include "app_ui.h"
#include "BankFlash.h"
#include "Player.h"
#include "SynthCore.h"
#include "spi_flash.h"
#include <string.h>

#define DL_LINE_SIZE       64
#define DL_PAGE_SIZE       512
#define DL_SPI_PAGE_SIZE   256
#define DL_RX_TIMEOUT_MS   10000

enum dl_mode {
    DL_IDLE = 0,
    DL_BANK_RX,
    DL_SPI_RX
};

static char s_line[DL_LINE_SIZE];
static uint16_t s_line_len;
static uint8_t s_page[DL_PAGE_SIZE];

static uint8_t s_mode;
static uint32_t s_remaining;
static uint32_t s_total;
static uint32_t s_written;
static uint32_t s_crc;
static uint32_t s_expect_crc;
static uint16_t s_page_len;
static TickType_t s_last_rx;

static uint32_t s_spi_addr;
static uint32_t s_spi_remaining;
static uint32_t s_spi_written;
static uint32_t s_spi_crc;
static uint32_t s_spi_expect_crc;
static uint16_t s_spi_page_len;

/* ---------------- tiny output helpers ---------------- */

static void dl_write(const void *buf, uint16_t len)
{
    if (len)
        (void)udi_cdc_write_buf(buf, len);
}

static void dl_puts(const char *s)
{
    while (*s) {
        uint16_t n = 0;
        while (s[n] && n < 64)
            n++;
        dl_write(s, n);
        s += n;
    }
}

static void dl_u32(uint32_t v)
{
    char buf[10];
    int n = 0;

    if (v == 0) {
        dl_puts("0");
        return;
    }
    while (v) {
        buf[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n)
        dl_write(&buf[--n], 1);
}

/* ---------------- line parsing ---------------- */

static int parse_u32(const char **pp, uint32_t *out)
{
    const char *p = *pp;
    uint32_t v = 0;
    int base = 10;
    int any = 0;

    while (*p == ' ' || *p == '\t')
        p++;
    if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
        base = 16;
        p += 2;
    }
    for (;;) {
        int d;
        if (*p >= '0' && *p <= '9')
            d = *p - '0';
        else if (base == 16 && *p >= 'a' && *p <= 'f')
            d = *p - 'a' + 10;
        else if (base == 16 && *p >= 'A' && *p <= 'F')
            d = *p - 'A' + 10;
        else
            break;
        if (v > (0xFFFFFFFFu - (uint32_t)d) / (uint32_t)base)
            return 0;
        v = v * (uint32_t)base + (uint32_t)d;
        any = 1;
        p++;
    }
    if (!any)
        return 0;
    *out = v;
    *pp = p;
    return 1;
}

static int rx_get(uint8_t *c)
{
    if (!udi_cdc_is_rx_ready())
        return 0;
    *c = (uint8_t)udi_cdc_getc();
    return 1;
}

/* Transport commands are serialized through the Player task; the download
 * task must not call PlayerPlay/Stop directly while PlayerTask is advancing
 * the timeline. */
static int player_cmd(unsigned char event)
{
    QueueHandle_t q = app_ui_button_queue();

    if (q == NULL)
        return 0;
    return xQueueSend(q, &event, pdMS_TO_TICKS(10)) == pdPASS;
}

static int player_stop_wait(void)
{
    uint32_t i;

    if (g_flash_busy)
        return 0;
    if (!player_cmd(UI_KEY3_LONG))
        return 0;
    for (i = 0; i < 100; i++) {
        if (PlayerStatus() == STATUS_STOP)
            return 1;
        vTaskDelay(1);
    }
    return 0;
}

static int queue_all_off(void)
{
    synth_evt_t evt;
    QueueHandle_t q = PlayerNoteQueue();

    if (q == NULL)
        return 0;
    evt.type = SYNTH_EVT_ALL_OFF;
    evt.note = 0;
    evt.velocity = 0;
    return xQueueSend(q, &evt, pdMS_TO_TICKS(20)) == pdPASS;
}

static int queue_bank_reload(void)
{
    synth_evt_t evt;
    QueueHandle_t q = PlayerNoteQueue();

    if (q == NULL)
        return 0;
    evt.type = SYNTH_EVT_BANK_RELOAD;
    evt.note = 0;
    evt.velocity = 0;
    return xQueueSend(q, &evt, pdMS_TO_TICKS(20)) == pdPASS;
}

static void bank_abort(const char *why)
{
    dl_puts(why);
    dl_puts("\r\n");
    s_mode = DL_IDLE;
    s_page_len = 0;
    g_flash_busy = 0;
}

static void bank_start(uint32_t len, uint32_t expected_crc)
{
    uint32_t i;

    if (len == 0 || len > BANK_FLASH_MAX_IMAGE) {
        dl_puts("ERR range\r\n");
        return;
    }

    /* Stop through the Player task, wait until it reports STOP, then latch
     * busy and let the audio task drain the all-off event. */
    if (!player_stop_wait()) {
        dl_puts("ERR busy\r\n");
        return;
    }
    g_flash_busy = 1;
    for (i = 0; i < 20; i++)
        vTaskDelay(1);

    /* Invalidate the metadata first: an interrupted upload must read EMPTY,
     * never a half-written bank. */
    if (bank_flash_erase_meta() != 0) {
        bank_abort("ERR erase-nvm");
        return;
    }
    if (bank_flash_erase(0, len) != 0) {
        bank_abort("ERR erase-nvm");
        return;
    }

    s_mode = DL_BANK_RX;
    s_remaining = len;
    s_total = len;
    s_written = 0;
    s_page_len = 0;
    s_crc = 0xFFFFFFFFu;
    s_expect_crc = expected_crc;
    s_last_rx = xTaskGetTickCount();
    dl_puts("R\r\n");
}

static void bank_finish(void)
{
    uint32_t crc = s_crc ^ 0xFFFFFFFFu;

    if (crc != s_expect_crc) {
        bank_abort("ERR crc-data");
        return;
    }
    if (bank_flash_crc32(bank_flash_body(), s_total) != s_expect_crc) {
        bank_abort("ERR crc-flash");
        return;
    }
    if (!bank_flash_body_ok(s_total)) {
        bank_abort("ERR bank");
        return;
    }
    if (bank_flash_write_meta(s_total, s_expect_crc) != 0) {
        bank_abort("ERR meta");
        return;
    }

    if (!queue_bank_reload())
        SynthBankReload();      /* fallback if the audio queue is full */
    s_mode = DL_IDLE;
    s_page_len = 0;
    g_flash_busy = 0;
    dl_puts("OK\r\n");
}

static void spi_abort(const char *why)
{
    dl_puts(why);
    dl_puts("\r\n");
    s_mode = DL_IDLE;
    s_spi_page_len = 0;
    spi_flash_set_yield(0);
    g_flash_busy = 0;
}

static void spi_start(uint32_t addr, uint32_t len, uint32_t expected_crc)
{
    uint32_t i;

    if (!spi_flash_present()) {
        dl_puts("ERR no-spi\r\n");
        return;
    }
    if (len == 0 || addr >= spi_flash_size() ||
        len > spi_flash_size() - addr) {
        dl_puts("ERR range\r\n");
        return;
    }

    if (!player_stop_wait()) {
        dl_puts("ERR busy\r\n");
        return;
    }
    g_flash_busy = 1;
    for (i = 0; i < 20; i++)
        vTaskDelay(1);

    spi_flash_set_yield(1);
    if (spi_flash_erase_range(addr, len) != 0) {
        spi_abort("ERR erase");
        return;
    }

    s_mode = DL_SPI_RX;
    s_spi_addr = addr;
    s_spi_remaining = len;
    s_spi_written = 0;
    s_spi_page_len = 0;
    s_spi_crc = 0xFFFFFFFFu;
    s_spi_expect_crc = expected_crc;
    s_last_rx = xTaskGetTickCount();
    dl_puts("R\r\n");
}

static void spi_finish(void)
{
    uint32_t crc = s_spi_crc ^ 0xFFFFFFFFu;
    uint32_t total = s_spi_written;
    uint32_t done = 0;

    if (crc != s_spi_expect_crc) {
        spi_abort("ERR crc-data");
        return;
    }

    /* Re-read the programmed range and CRC it. */
    s_spi_crc = 0xFFFFFFFFu;
    while (done < total) {
        uint32_t n = total - done;
        if (n > sizeof(s_page))
            n = sizeof(s_page);
        if (spi_flash_read(s_spi_addr + done, s_page, n) != 0) {
            spi_abort("ERR read");
            return;
        }
        s_spi_crc = bank_flash_crc32_update(s_spi_crc, s_page, n);
        done += n;
    }
    crc = s_spi_crc ^ 0xFFFFFFFFu;
    if (crc != s_spi_expect_crc) {
        spi_abort("ERR crc-flash");
        return;
    }

    s_mode = DL_IDLE;
    s_spi_page_len = 0;
    spi_flash_set_yield(0);
    g_flash_busy = 0;
    dl_puts("OK\r\n");
    (void)player_cmd(UI_PLAY_FROM_START);   /* PIC32 do_write restarts score 0 */
}

static void spi_service(void)
{
    uint8_t c;

    while (s_spi_remaining) {
        if (!rx_get(&c)) {
            if ((xTaskGetTickCount() - s_last_rx) >
                pdMS_TO_TICKS(DL_RX_TIMEOUT_MS)) {
                spi_abort("ERR timeout");
                return;
            }
            return;
        }
        s_last_rx = xTaskGetTickCount();
        s_page[s_spi_page_len++] = c;
        s_spi_crc = bank_flash_crc32_update(s_spi_crc, &c, 1);
        s_spi_written++;
        s_spi_remaining--;

        if (s_spi_page_len == DL_SPI_PAGE_SIZE || s_spi_remaining == 0) {
            if (spi_flash_program(s_spi_addr + s_spi_written - s_spi_page_len,
                                  s_page, s_spi_page_len) != 0) {
                spi_abort("ERR program-flash");
                return;
            }
            s_spi_page_len = 0;
        }
    }

    spi_finish();
}

static void handle_line(char *line)
{
    const char *p = line;

    while (*p == ' ' || *p == '\t')
        p++;
    if (*p == '\0')
        return;

    if (*p == 'I' || *p == 'i') {
        uint32_t size = spi_flash_present() ? spi_flash_size() : 0;
        dl_puts("INFO size=");
        dl_u32(size);
        dl_puts(" count=");
        dl_u32((uint32_t)PlayerScoreCount());
        dl_puts("\r\n");
    } else if (*p == 'X' || *p == 'x') {
        uint32_t len, crc;
        p++;
        if (!parse_u32(&p, &len) || !parse_u32(&p, &crc))
            dl_puts("ERR syntax\r\n");
        else
            bank_start(len, crc);
    } else if (*p == 'W' || *p == 'w') {
        uint32_t addr, len, crc;
        p++;
        if (!parse_u32(&p, &addr) || !parse_u32(&p, &len) ||
            !parse_u32(&p, &crc))
            dl_puts("ERR syntax\r\n");
        else
            spi_start(addr, len, crc);
    } else if (*p == 'K' || *p == 'k') {
        uint32_t blen = 0;
        bank_state_t st = bank_flash_state(&blen);
        dl_puts("bank state=");
        dl_u32((uint32_t)st);
        dl_puts(" len=");
        dl_u32(blen);
        dl_puts("\r\n");
    } else if (*p == 'P' || *p == 'p') {
        dl_puts(player_cmd(UI_PLAY_FROM_START) ? "OK\r\n" : "ERR busy\r\n");
    } else if (*p == 'S' || *p == 's') {
        dl_puts(player_cmd(UI_KEY3_LONG) ? "OK\r\n" : "ERR busy\r\n");
    } else if (*p == 'N' || *p == 'n') {
        dl_puts(player_cmd(UI_KEY2_SHORT) ? "OK\r\n" : "ERR busy\r\n");
    } else if (*p == 'B' || *p == 'b') {
        dl_puts(player_cmd(UI_KEY3_SHORT) ? "OK\r\n" : "ERR busy\r\n");
    } else if (*p == 'T' || *p == 't') {
        dl_puts(player_cmd(UI_KEY1_SHORT) ? "OK\r\n" : "ERR busy\r\n");
    } else if (*p == 'A' || *p == 'a' || *p == '!') {
        /* Panic: stop the score and hard-silence every voice.  This works
         * even when the MIDI port is held open by a player or a stuck host. */
        (void)player_cmd(UI_KEY3_LONG);
        dl_puts(queue_all_off() ? "OK\r\n" : "ERR busy\r\n");
    } else if (*p == 'F' || *p == 'f') {
        /* The reset follows immediately; a CDC reply cannot be flushed with
         * interrupts disabled, so the UART fault report is the acknowledgement. */
        mb_fault_halt(MB_FAULT_TEST, "cdc");
    } else if (*p == 'H' || *p == 'h') {
        dl_puts("I | X <len> <crc32> | W <addr> <len> <crc32> | K | P S N B T | A | F\r\n");
    } else {
        dl_puts("ERR cmd\r\n");
    }
}

static void bank_service(void)
{
    uint8_t c;

    while (s_remaining) {
        if (!rx_get(&c)) {
            if ((xTaskGetTickCount() - s_last_rx) >
                pdMS_TO_TICKS(DL_RX_TIMEOUT_MS)) {
                bank_abort("ERR timeout");
                return;
            }
            return;
        }
        s_last_rx = xTaskGetTickCount();
        s_page[s_page_len++] = c;
        s_crc = bank_flash_crc32_update(s_crc, &c, 1);
        s_written++;
        s_remaining--;

        if (s_page_len == DL_PAGE_SIZE || s_remaining == 0) {
            if (bank_flash_program(s_written - s_page_len, s_page,
                                   s_page_len) != 0) {
                bank_abort("ERR program-nvm");
                return;
            }
            s_page_len = 0;
        }
    }

    bank_finish();
}

void download_task(void *pv)
{
    (void)pv;
    for (;;) {
        download_service();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void download_service(void)
{
    uint8_t c;

    if (s_mode == DL_BANK_RX) {
        bank_service();
        return;
    }
    if (s_mode == DL_SPI_RX) {
        spi_service();
        return;
    }

    while (rx_get(&c)) {
        if (c == '\r')
            continue;
        if (c == '\n') {
            s_line[s_line_len] = '\0';
            s_line_len = 0;
            handle_line(s_line);
            if (s_mode != DL_IDLE)
                return;
        } else if (s_line_len < DL_LINE_SIZE - 1) {
            s_line[s_line_len++] = (char)c;
        } else {
            s_line_len = 0;   /* runaway line: drop it */
        }
    }
}
