#ifndef BANK_FLASH_H
#define BANK_FLASH_H

#include <stdint.h>

/* AVR32 internal-flash layout for the WaveTableBank.
 *
 * 512 KB flash:
 *   0x80000000 .. 0x80017FFF    96 KB   application
 *   0x80018000 .. 0x8007FFFF   416 KB   WaveTableBank region
 *
 * Bank region layout (matches the PIC32 upload protocol):
 *   0x80018000 .. 0x800181FF    512 B   metadata page (magic/version/len/crc)
 *   0x80018200 .. 0x8007FDFF    ...     bank body (WTB1 image)
 *   0x8007FE00 .. 0x8007FFFF    512 B   scratch page for FLASHC self-test
 *
 * Metadata is written last, so an interrupted upload reads as EMPTY instead
 * of a half-written bank.  A compiled-in default bank is also linked at the
 * body start and is accepted only when its embedded length+CRC match, so a
 * partial upload cannot be mistaken for the factory bank.
 */
#define BANK_FLASH_START        0x80018000u
#define BANK_FLASH_SIZE         0x00068000u  /* 416 KB */
#define BANK_FLASH_META_OFFSET  0x000u
#define BANK_FLASH_BODY_OFFSET  0x200u
#define BANK_FLASH_PAGE_SIZE    512u
#define BANK_FLASH_SCRATCH_SIZE 512u
#define BANK_FLASH_BODY_ADDR    (BANK_FLASH_START + BANK_FLASH_BODY_OFFSET)
#define BANK_FLASH_MAX_IMAGE    (BANK_FLASH_SIZE - BANK_FLASH_BODY_OFFSET - BANK_FLASH_SCRATCH_SIZE)
#define BANK_FLASH_SCRATCH_ADDR (BANK_FLASH_START + BANK_FLASH_SIZE - BANK_FLASH_SCRATCH_SIZE)

#define BANK_META_MAGIC         0x574D4231u  /* 'WMB1' in AVR32 memory order */
#define BANK_META_VERSION       1u

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t rsvd;
    uint32_t length;   /* bank body length in bytes */
    uint32_t crc;      /* CRC32 of the body (same variant as the CDC protocol) */
} bank_meta_t;

typedef enum {
    BANK_STATE_EMPTY = 0,   /* never programmed, or metadata erased by an
                             * interrupted upload */
    BANK_STATE_OK = 1,      /* metadata valid AND body CRC matches */
    BANK_STATE_CORRUPT = 2  /* metadata says a bank exists but body CRC fails */
} bank_state_t;

/* Pointer to the bank body (0x80018200). */
const uint8_t *bank_flash_body(void);

/* Validate metadata + body CRC; sets *len_out to the stored body length.
 * The compiled-in factory bank is accepted via its embedded size+CRC when the
 * metadata page is still erased. */
bank_state_t bank_flash_state(uint32_t *len_out);

int bank_flash_valid(uint32_t *len_out);

/* True when the body begins with a valid v8 WTB1 header (does not CRC it). */
int bank_flash_header_ok(void);

/* Full v8 image validation up to `len` bytes: header, output rate, preset /
 * instrument indices and every zone's PCM bounds.  Does not CRC. */
int bank_flash_body_ok(uint32_t len);

/* Erase/program helpers for the upload protocol.  Offsets are relative to the
 * bank body start and are rounded to 512-byte pages. */
int bank_flash_erase(uint32_t offset, uint32_t len);
int bank_flash_program(uint32_t offset, const void *data, uint32_t len);
int bank_flash_write_meta(uint32_t length, uint32_t crc);
int bank_flash_erase_meta(void);

/* CRC32/ISO-HDLC, same variant as zlib.crc32().  update() takes a running
 * value (initialize with 0xFFFFFFFF); the final value is XORed with 0xFFFFFFFF. */
uint32_t bank_flash_crc32_update(uint32_t crc, const void *data, uint32_t len);
uint32_t bank_flash_crc32(const void *data, uint32_t len);

/* Non-destructive FLASHC erase/write/verify test on the reserved scratch page. */
int bank_flash_self_test(uint32_t *bad_offset);

#endif /* BANK_FLASH_H */
