/* External SPI NOR flash (score library), bit-banged on the board nets.
 *
 * The AVR32 schematic names the nets from the flash side:
 *   CS   -> PA16  (net SS2)
 *   CLK  -> PA15  (net SCK2)
 *   MOSI -> PA25  (net SDI2 -> flash SI)
 *   MISO <- PA14  (net SDO2 <- flash SO)
 *
 * PA14 is therefore an input and PA25 an output; hardware SPI0 cannot be used
 * because its fixed MOSI/MISO pins are the opposite way round.  WP#/HOLD# are
 * tied high, so the standard 0x03/0x02/0x20/0xD8/0x9F commands are enough.
 *
 * The chip is optional.  If no valid JEDEC ID is read, all reads fall back to
 * the compiled-in SSPL image (sspl_data.c) and write/erase paths fail safely.
 */
#include "asf.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "spi_flash.h"
#include "sspl_data.h"
#include <string.h>

#define FLASH_CS_PIN    AVR32_PIN_PA16
#define FLASH_SCK_PIN   AVR32_PIN_PA15
#define FLASH_MOSI_PIN  AVR32_PIN_PA25
#define FLASH_MISO_PIN  AVR32_PIN_PA14

#define FLASH_PAGE_SIZE 256u
#define FLASH_SECTOR    4096u
#define FLASH_BLOCK     65536u

#define CMD_WRITE_ENABLE  0x06
#define CMD_READ_STATUS   0x05
#define CMD_READ_DATA     0x03
#define CMD_PAGE_PROGRAM  0x02
#define CMD_SECTOR_ERASE  0x20
#define CMD_BLOCK_ERASE   0xD8
#define CMD_JEDEC_ID      0x9F

volatile int g_flash_busy = 0;

static spi_flash_test_result_t s_result;
static volatile int s_yield_enable = 0;
static SemaphoreHandle_t s_bus = NULL;

static void flash_lock(void)
{
    if (s_bus && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
        (void)xSemaphoreTakeRecursive(s_bus, portMAX_DELAY);
}

static void flash_unlock(void)
{
    if (s_bus && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
        (void)xSemaphoreGiveRecursive(s_bus);
}

void spi_flash_set_yield(int enable)
{
    s_yield_enable = enable;
}

static uint8_t spi_xfer(uint8_t out)
{
    uint8_t in = 0;
    int i;

    for (i = 7; i >= 0; i--) {
        if (out & (1u << i))
            gpio_set_gpio_pin(FLASH_MOSI_PIN);
        else
            gpio_clr_gpio_pin(FLASH_MOSI_PIN);
        __asm__ __volatile__("nop");
        __asm__ __volatile__("nop");
        gpio_set_gpio_pin(FLASH_SCK_PIN);
        in = (uint8_t)((in << 1) | (gpio_get_pin_value(FLASH_MISO_PIN) ? 1u : 0u));
        __asm__ __volatile__("nop");
        __asm__ __volatile__("nop");
        gpio_clr_gpio_pin(FLASH_SCK_PIN);
    }
    return in;
}

void spi_flash_init(void)
{
    gpio_configure_pin(FLASH_CS_PIN, GPIO_DIR_OUTPUT | GPIO_INIT_HIGH);
    gpio_configure_pin(FLASH_SCK_PIN, GPIO_DIR_OUTPUT | GPIO_INIT_LOW);
    gpio_configure_pin(FLASH_MOSI_PIN, GPIO_DIR_OUTPUT | GPIO_INIT_LOW);
    gpio_configure_pin(FLASH_MISO_PIN, GPIO_DIR_INPUT);

    if (s_bus == NULL)
        s_bus = xSemaphoreCreateRecursiveMutex();

    spi_flash_self_test();
}

static void flash_send_addr(uint32_t addr)
{
    spi_xfer((uint8_t)(addr >> 16));
    spi_xfer((uint8_t)(addr >> 8));
    spi_xfer((uint8_t)addr);
}

static void flash_write_enable(void)
{
    gpio_clr_gpio_pin(FLASH_CS_PIN);
    spi_xfer(CMD_WRITE_ENABLE);
    gpio_set_gpio_pin(FLASH_CS_PIN);
}

int spi_flash_read_jedec(uint8_t id[3])
{
    flash_lock();
    gpio_clr_gpio_pin(FLASH_CS_PIN);
    spi_xfer(CMD_JEDEC_ID);
    id[0] = spi_xfer(0xFF);
    id[1] = spi_xfer(0xFF);
    id[2] = spi_xfer(0xFF);
    gpio_set_gpio_pin(FLASH_CS_PIN);
    flash_unlock();
    return 0;
}

uint8_t spi_flash_read_status(void)
{
    uint8_t status;

    flash_lock();
    gpio_clr_gpio_pin(FLASH_CS_PIN);
    spi_xfer(CMD_READ_STATUS);
    status = spi_xfer(0xFF);
    gpio_set_gpio_pin(FLASH_CS_PIN);
    flash_unlock();
    return status;
}

int spi_flash_present(void)
{
    return s_result.present;
}

uint32_t spi_flash_size(void)
{
    return s_result.present ? s_result.size : g_sspl_data_size;
}

int spi_flash_read(uint32_t addr, void *buf, uint32_t len)
{
    uint8_t *p = (uint8_t *)buf;
    uint32_t i;

    if (!s_result.present) {
        if (addr >= g_sspl_data_size)
            return -1;
        if (len > g_sspl_data_size - addr)
            len = g_sspl_data_size - addr;
        memcpy(buf, g_sspl_data + addr, len);
        return 0;
    }
    if (len == 0)
        return 0;
    if (addr >= s_result.size || len > s_result.size - addr)
        return -1;

    flash_lock();
    gpio_clr_gpio_pin(FLASH_CS_PIN);
    spi_xfer(CMD_READ_DATA);
    flash_send_addr(addr);
    for (i = 0; i < len; i++)
        p[i] = spi_xfer(0xFF);
    gpio_set_gpio_pin(FLASH_CS_PIN);
    flash_unlock();
    return 0;
}

static int flash_wait_ready(uint32_t timeout_ms)
{
    uint32_t i;

    if (s_yield_enable &&
        xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        for (i = 0; i < timeout_ms; i++) {
            if ((spi_flash_read_status() & 0x01u) == 0)
                return 0;
            vTaskDelay(1);
        }
    } else {
        uint32_t limit = timeout_ms * 500u;
        for (i = 0; i < limit; i++) {
            if ((spi_flash_read_status() & 0x01u) == 0)
                return 0;
        }
    }
    return -1;
}

int spi_flash_write_page(uint32_t addr, const void *buf, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)buf;
    uint32_t i;
    int rc;

    if (!s_result.present)
        return -1;
    if (len > FLASH_PAGE_SIZE)
        len = FLASH_PAGE_SIZE;
    if (len == 0)
        return 0;
    if ((addr & (FLASH_PAGE_SIZE - 1u)) + len > FLASH_PAGE_SIZE)
        return -1;

    flash_lock();
    flash_write_enable();
    gpio_clr_gpio_pin(FLASH_CS_PIN);
    spi_xfer(CMD_PAGE_PROGRAM);
    flash_send_addr(addr);
    for (i = 0; i < len; i++)
        spi_xfer(p[i]);
    gpio_set_gpio_pin(FLASH_CS_PIN);

    rc = flash_wait_ready(10);
    flash_unlock();
    return rc;
}

int spi_flash_erase_sector(uint32_t addr)
{
    int rc;

    if (!s_result.present)
        return -1;
    flash_lock();
    flash_write_enable();
    gpio_clr_gpio_pin(FLASH_CS_PIN);
    spi_xfer(CMD_SECTOR_ERASE);
    flash_send_addr(addr & ~(uint32_t)(FLASH_SECTOR - 1u));
    gpio_set_gpio_pin(FLASH_CS_PIN);
    rc = flash_wait_ready(1000);
    flash_unlock();
    return rc;
}

int spi_flash_erase_block(uint32_t addr)
{
    int rc;

    if (!s_result.present)
        return -1;
    flash_lock();
    flash_write_enable();
    gpio_clr_gpio_pin(FLASH_CS_PIN);
    spi_xfer(CMD_BLOCK_ERASE);
    flash_send_addr(addr & ~(uint32_t)(FLASH_BLOCK - 1u));
    gpio_set_gpio_pin(FLASH_CS_PIN);
    rc = flash_wait_ready(3000);
    flash_unlock();
    return rc;
}

int spi_flash_erase_range(uint32_t addr, uint32_t len)
{
    uint32_t size = s_result.size;
    uint32_t start, end, s;

    if (!s_result.present)
        return -1;
    if (len == 0)
        return 0;
    if (addr >= size || len > size - addr)
        return -1;

    start = addr & ~(uint32_t)(FLASH_SECTOR - 1u);
    end = (addr + len + FLASH_SECTOR - 1u) & ~(uint32_t)(FLASH_SECTOR - 1u);
    if (end > size)
        end = size;

    flash_lock();
    s = start;
    while (s < end) {
        if ((s & (FLASH_BLOCK - 1u)) == 0 && (end - s) >= FLASH_BLOCK) {
            if (spi_flash_erase_block(s) != 0) {
                flash_unlock();
                return -1;
            }
            s += FLASH_BLOCK;
        } else {
            if (spi_flash_erase_sector(s) != 0) {
                flash_unlock();
                return -1;
            }
            s += FLASH_SECTOR;
        }
    }
    flash_unlock();
    return 0;
}

int spi_flash_program(uint32_t addr, const void *buf, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)buf;
    uint32_t size = s_result.size;

    if (!s_result.present)
        return -1;
    if (len == 0)
        return 0;
    if (addr >= size || len > size - addr)
        return -1;

    flash_lock();
    while (len > 0) {
        uint32_t page_off = addr & (FLASH_PAGE_SIZE - 1u);
        uint32_t n = FLASH_PAGE_SIZE - page_off;

        if (n > len)
            n = len;
        if (spi_flash_write_page(addr, p, n) != 0) {
            flash_unlock();
            return -1;
        }
        addr += n;
        p += n;
        len -= n;
    }
    flash_unlock();
    return 0;
}

int spi_flash_write(uint32_t addr, const void *buf, uint32_t len)
{
    int rc;

    flash_lock();
    rc = spi_flash_erase_range(addr, len);
    if (rc == 0)
        rc = spi_flash_program(addr, buf, len);
    flash_unlock();
    return rc;
}

int spi_flash_verify(uint32_t addr, const void *buf, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)buf;
    uint8_t tmp[64];
    uint32_t n, i;

    if (!s_result.present)
        return -1;
    if (len == 0)
        return 0;
    if (addr >= s_result.size || len > s_result.size - addr)
        return -1;

    flash_lock();
    while (len > 0) {
        n = (len > sizeof(tmp)) ? sizeof(tmp) : len;
        if (spi_flash_read(addr, tmp, n) != 0) {
            flash_unlock();
            return -1;
        }
        for (i = 0; i < n; i++) {
            if (tmp[i] != p[i]) {
                flash_unlock();
                return -1;
            }
        }
        addr += n;
        p += n;
        len -= n;
    }
    flash_unlock();
    return 0;
}

void spi_flash_self_test(void)
{
    uint8_t id[3];
    uint32_t i;
    uint8_t *p = (uint8_t *)&s_result;

    for (i = 0; i < sizeof(s_result); i++)
        p[i] = 0;
    s_result.ran = 1;

    spi_flash_read_jedec(id);
    s_result.jedec[0] = id[0];
    s_result.jedec[1] = id[1];
    s_result.jedec[2] = id[2];

    /* Floating MISO reads 0x00 or 0xFF; a real JEDEC ID is neither. */
    if ((id[0] == 0x00u || id[0] == 0xFFu) &&
        id[0] == id[1] && id[1] == id[2])
        return;

    s_result.present = 1;
    s_result.status = spi_flash_read_status();
    if (id[2] >= 0x10u && id[2] <= 0x18u)
        s_result.size = 1UL << id[2];
}

const spi_flash_test_result_t *spi_flash_result(void)
{
    return &s_result;
}
