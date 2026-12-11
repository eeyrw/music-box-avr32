/* spi_flash API backed by the internal-flash SSPL image.
 *
 * The PIC32 player talks to an external SPI NOR flash through this interface.
 * The AVR32 board has no external flash, so the same signatures are kept but
 * the data lives in a const array in internal flash (sspl_data.c).
 */
#include "spi_flash.h"
#include "sspl_data.h"
#include <string.h>

volatile int g_flash_busy = 0;

void spi_flash_init(void) { }

int spi_flash_read(uint32_t addr, void *buf, uint32_t len)
{
    if (addr >= g_sspl_data_size)
        return 0;
    if (len > g_sspl_data_size - addr)
        len = g_sspl_data_size - addr;
    memcpy(buf, g_sspl_data + addr, len);
    return 1;
}

uint32_t spi_flash_size(void)
{
    return g_sspl_data_size;
}

int spi_flash_read_jedec(uint8_t id[3]) { (void)id; return 0; }
uint8_t spi_flash_read_status(void) { return 0; }
int spi_flash_write_page(uint32_t a, const void *b, uint32_t l) { (void)a; (void)b; (void)l; return 0; }
int spi_flash_erase_sector(uint32_t a) { (void)a; return 0; }
int spi_flash_erase_block(uint32_t a) { (void)a; return 0; }
int spi_flash_erase_range(uint32_t a, uint32_t l) { (void)a; (void)l; return 0; }
int spi_flash_program(uint32_t a, const void *b, uint32_t l) { (void)a; (void)b; (void)l; return 0; }
int spi_flash_write(uint32_t a, const void *b, uint32_t l) { (void)a; (void)b; (void)l; return 0; }
int spi_flash_verify(uint32_t a, const void *b, uint32_t l) { (void)a; (void)b; (void)l; return 0; }
void spi_flash_set_yield(int e) { (void)e; }
void spi_flash_self_test(void) { }
const spi_flash_test_result_t *spi_flash_result(void) { return NULL; }
