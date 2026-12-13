#ifndef BANK_FLASH_H
#define BANK_FLASH_H

#include <stdint.h>

/* AVR32 internal-flash layout for the WaveTable bank.
 *
 * 512 KB flash, split into a fixed app partition and a large bank partition:
 *
 *   0x80000000 .. 0x80017FFF    96 KB   application
 *   0x80018000 .. 0x8007FFFF   416 KB   bank region
 *
 * The bank image is linked at BANK_FLASH_START (g_waveTableBank is placed in
 * the .bank output section by the linker).  The last 512-byte page of the
 * region is reserved as a scratch page for the FLASHC self-test, so a bank
 * image may use up to BANK_FLASH_MAX_IMAGE bytes.  USB upload can later
 * rewrite the region without touching the application.
 *
 * The application must not grow into 0x80018000: the linker will report an
 * overlap because .bank has an absolute address.
 */
#define BANK_FLASH_START        0x80018000u
#define BANK_FLASH_SIZE         0x00068000u  /* 416 KB */
#define BANK_FLASH_PAGE_SIZE    512u
#define BANK_FLASH_SCRATCH_SIZE 512u
#define BANK_FLASH_MAX_IMAGE    (BANK_FLASH_SIZE - BANK_FLASH_SCRATCH_SIZE)
#define BANK_FLASH_SCRATCH_ADDR (BANK_FLASH_START + BANK_FLASH_SIZE - BANK_FLASH_SCRATCH_SIZE)

typedef enum {
    BANK_STATE_EMPTY = 0,
    BANK_STATE_OK = 1,
    BANK_STATE_CORRUPT = 2
} bank_state_t;

/* Cached pointer to the bank body for PCM reads. */
const uint8_t *bank_flash_body(void);

/* Validate the bank in the fixed flash region and return its computed length.
 * The length is derived from the v8 header/zone table and the PCM extents, so
 * a larger bank uploaded later does not need a compile-time size. */
bank_state_t bank_flash_state(uint32_t *len_out);

int bank_flash_valid(uint32_t *len_out);

/* Non-destructive FLASHC erase/write/verify test on the reserved scratch page.
 * Returns 0 on success, negative on failure; *bad_offset gets the first
 * mismatching byte if a verify failed.  The test briefly stalls the CPU
 * (audio/USB may hiccup while it runs). */
int bank_flash_self_test(uint32_t *bad_offset);

#endif /* BANK_FLASH_H */
