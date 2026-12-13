/* External SPI NOR flash for the score library (SSPL).
 *
 * The AVR32 board netlist names the nets from the flash side:
 *   CS#  -> PA16 (SS2)
 *   SO   -> PA14 (SDO2) -> MCU MISO input
 *   SI   -> PA25 (SDI2) -> MCU MOSI output
 *   SCLK -> PA15 (SCK2)
 * Hardware SPI0 cannot be used (its fixed MOSI/MISO pins are the opposite
 * way round), so the driver bit-bangs these GPIOs.  The chip is optional;
 * when absent, reads fall back to the compiled-in SSPL image. */
#ifndef SPI_FLASH_H
#define SPI_FLASH_H

#include <stdint.h>

#ifndef SPI_FLASH_RUN_SELF_TEST
#define SPI_FLASH_RUN_SELF_TEST 1
#endif

/* Destructive erase/program/verify pass (off by default). Keep it off when the
 * flash holds score data. */
#ifndef SPI_FLASH_DESTRUCTIVE_TEST
#define SPI_FLASH_DESTRUCTIVE_TEST 0
#endif

typedef struct
{
    int ran;
    int present;
    int rw_tested;
    uint8_t jedec[3];
    uint32_t size;
    uint8_t status;
    int erase_ok;
    int program_ok;
    int verify_ok;
    uint32_t test_addr;
    uint32_t fail_addr;
    uint8_t fail_expected;
    uint8_t fail_actual;
} spi_flash_test_result_t;

void spi_flash_init(void);
/* True when a real external SPI NOR flash answered its JEDEC ID.  The
 * compiled-in SSPL fallback reports false. */
int spi_flash_present(void);
int spi_flash_read_jedec(uint8_t id[3]);
uint8_t spi_flash_read_status(void);
int spi_flash_read(uint32_t addr, void *buf, uint32_t len);
int spi_flash_write_page(uint32_t addr, const void *buf, uint32_t len);
int spi_flash_erase_sector(uint32_t addr);
int spi_flash_erase_block(uint32_t addr);
int spi_flash_erase_range(uint32_t addr, uint32_t len);
int spi_flash_program(uint32_t addr, const void *buf, uint32_t len);
int spi_flash_write(uint32_t addr, const void *buf, uint32_t len);
int spi_flash_verify(uint32_t addr, const void *buf, uint32_t len);
uint32_t spi_flash_size(void);
void spi_flash_set_yield(int enable);
void spi_flash_self_test(void);
const spi_flash_test_result_t *spi_flash_result(void);

#endif
