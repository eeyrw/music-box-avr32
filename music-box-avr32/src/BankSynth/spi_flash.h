/* SPI NOR flash. The schematic labels it ZD25WQ80B (8 Mbit), but the measured
 * JEDEC ID is BA 60 15 -> 16 Mbit / 2 MB (likely ZD25WQ16B); see
 * docs/HARDWARE_DESIGN_ERRORS.md. Access is bit-banged: CS=RB0, SCK=RB15,
 * MOSI=RA4, MISO=RA9. The boot probe is non-destructive. */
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
