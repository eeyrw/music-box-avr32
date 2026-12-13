#include "BankFlash.h"
#include "WaveTableBank.h"
#include "flashc.h"
#include <string.h>

/* The generated big-endian bank image is linked into the .bank output section
 * at BANK_FLASH_START (see the --section-start=.bank linker flag). */
extern const uint8_t g_waveTableBank[];

#define BANK_PCM_GUARD_BYTES 2u

const uint8_t *bank_flash_body(void)
{
    return g_waveTableBank;
}

bank_state_t bank_flash_state(uint32_t *len_out)
{
    const uint8_t *bank = bank_flash_body();
    const WaveTableBankHeader *h = (const WaveTableBankHeader *)bank;
    const WaveTableBankZone *z;
    uint32_t table_bytes, pcm_off, max_end, len;
    uint16_t i;

    if (len_out)
        *len_out = 0;

    /* Link-time placement check: the bank must really live in the fixed
     * region, otherwise the flash self-test / future USB upload would target
     * a different address than the synth reads. */
    if (bank != (const uint8_t *)BANK_FLASH_START)
        return BANK_STATE_CORRUPT;

    if (bank[0] == 0xFFu && bank[1] == 0xFFu &&
        bank[2] == 0xFFu && bank[3] == 0xFFu)
        return BANK_STATE_EMPTY;

    if (memcmp(h->magic, "WTB1", 4) != 0 ||
        h->version != WAVETABLE_BANK_VERSION ||
        h->header_size != sizeof(WaveTableBankHeader))
        return BANK_STATE_CORRUPT;

    table_bytes = (uint32_t)h->header_size
                + (uint32_t)h->preset_count    * sizeof(WaveTableBankPreset)
                + (uint32_t)h->instrument_count * sizeof(WaveTableBankInstrument)
                + (uint32_t)h->zone_count      * sizeof(WaveTableBankZone);
    if (table_bytes > BANK_FLASH_MAX_IMAGE)
        return BANK_STATE_CORRUPT;

    pcm_off = table_bytes;
    z = (const WaveTableBankZone *)(bank + (uint32_t)h->header_size
            + (uint32_t)h->preset_count     * sizeof(WaveTableBankPreset)
            + (uint32_t)h->instrument_count * sizeof(WaveTableBankInstrument));

    max_end = 0;
    for (i = 0; i < h->zone_count; i++) {
        uint32_t off = z[i].sample_offset;
        uint32_t bytes = ((uint32_t)z[i].sample_len + 1u) * 2u; /* + guard */
        uint32_t end;

        if (off > BANK_FLASH_MAX_IMAGE - pcm_off)
            return BANK_STATE_CORRUPT;
        if (bytes > BANK_FLASH_MAX_IMAGE - pcm_off - off)
            return BANK_STATE_CORRUPT;
        end = off + bytes;
        if (end > max_end)
            max_end = end;
    }

    len = pcm_off + max_end + BANK_PCM_GUARD_BYTES;
    len = (len + 3u) & ~3u;
    if (len > BANK_FLASH_MAX_IMAGE)
        return BANK_STATE_CORRUPT;

    if (len_out)
        *len_out = len;
    return BANK_STATE_OK;
}

int bank_flash_valid(uint32_t *len_out)
{
    return bank_flash_state(len_out) == BANK_STATE_OK;
}

int bank_flash_self_test(uint32_t *bad_offset)
{
    static uint8_t pattern[BANK_FLASH_PAGE_SIZE] __attribute__((aligned(8)));
    const uint32_t page = (BANK_FLASH_SCRATCH_ADDR - 0x80000000u)
                        / AVR32_FLASHC_PAGE_SIZE;
    volatile const uint8_t *flash =
        (volatile const uint8_t *)BANK_FLASH_SCRATCH_ADDR;
    uint32_t i;

    if (bad_offset)
        *bad_offset = 0;

    if (bank_flash_body() != (const uint8_t *)BANK_FLASH_START)
        return -1;

    for (i = 0; i < BANK_FLASH_PAGE_SIZE; i++)
        pattern[i] = (uint8_t)(i * 37u + 0x5Au);

    /* Erase, write, verify, then leave the scratch page erased again. */
    if (!flashc_erase_page(page, false) ||
        flashc_is_lock_error() || flashc_is_programming_error())
        return -2;

    for (i = 0; i < BANK_FLASH_PAGE_SIZE; i++) {
        if (flash[i] != 0xFFu) {
            if (bad_offset)
                *bad_offset = i;
            return -3;
        }
    }

    flashc_memcpy((volatile void *)BANK_FLASH_SCRATCH_ADDR, pattern,
                  sizeof(pattern), true);
    if (flashc_is_lock_error() || flashc_is_programming_error())
        return -4;

    for (i = 0; i < BANK_FLASH_PAGE_SIZE; i++) {
        if (flash[i] != pattern[i]) {
            if (bad_offset)
                *bad_offset = i;
            return -5;
        }
    }

    if (!flashc_erase_page(page, false) ||
        flashc_is_lock_error() || flashc_is_programming_error())
        return -6;

    for (i = 0; i < BANK_FLASH_PAGE_SIZE; i++) {
        if (flash[i] != 0xFFu) {
            if (bad_offset)
                *bad_offset = i;
            return -7;
        }
    }

    return 0;
}
