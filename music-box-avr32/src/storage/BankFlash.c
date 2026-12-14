#include "BankFlash.h"
#include "WaveTableBank.h"
#include "SynthTables.h"
#include "flashc.h"
#include <string.h>

/* The generated big-endian bank image is linked into the .bank output section
 * at BANK_FLASH_BODY_ADDR.  The size/CRC constants describe that factory image
 * and are used only as a fallback while the metadata page is still erased. */
extern const uint8_t g_waveTableBank[];
extern const uint32_t g_waveTableBankSize;
extern const uint32_t g_waveTableBankCrc;

#define BANK_PAGE_MASK (BANK_FLASH_PAGE_SIZE - 1u)

uint32_t bank_flash_crc32_update(uint32_t crc, const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t i;
    int k;

    for (i = 0; i < len; i++) {
        crc ^= p[i];
        for (k = 0; k < 8; k++)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return crc;
}

uint32_t bank_flash_crc32(const void *data, uint32_t len)
{
    return bank_flash_crc32_update(0xFFFFFFFFu, data, len) ^ 0xFFFFFFFFu;
}

static int bank_header_ok(const uint8_t *body)
{
    const WaveTableBankHeader *h = (const WaveTableBankHeader *)body;

    return memcmp(h->magic, "WTB1", 4) == 0 &&
           h->version == WAVETABLE_BANK_VERSION &&
           h->header_size == sizeof(WaveTableBankHeader);
}

/* Full v8 image check: header, output rate, preset/instrument indices and
 * every zone's PCM bounds.  BankFlash only sees bytes, so this must reject
 * an incompatible image before it is accepted as the live bank; otherwise
 * bank_flash_state() says OK and the synth later refuses to play it. */
static int bank_image_ok(const uint8_t *body, uint32_t len)
{
    const WaveTableBankHeader *h = (const WaveTableBankHeader *)body;
    const WaveTableBankPreset *p;
    const WaveTableBankInstrument *ins;
    const WaveTableBankZone *z;
    uint32_t p_off, i_off, z_off, pcm_off, i;

    if (len < sizeof(*h) || !bank_header_ok(body))
        return 0;
    if (h->output_rate != SYNTH_SAMPLE_RATE_HZ)
        return 0;

    p_off = sizeof(*h);
    i_off = p_off + (uint32_t)h->preset_count * sizeof(*p);
    z_off = i_off + (uint32_t)h->instrument_count * sizeof(*ins);
    pcm_off = z_off + (uint32_t)h->zone_count * sizeof(*z);
    if (pcm_off > len)
        return 0;

    p = (const WaveTableBankPreset *)(body + p_off);
    for (i = 0; i < h->preset_count; i++, p++) {
        if (p->first_instrument > h->instrument_count ||
            p->instrument_count > h->instrument_count - p->first_instrument)
            return 0;
    }

    ins = (const WaveTableBankInstrument *)(body + i_off);
    for (i = 0; i < h->instrument_count; i++, ins++) {
        if (ins->first_zone > h->zone_count ||
            ins->zone_count > h->zone_count - ins->first_zone)
            return 0;
    }

    z = (const WaveTableBankZone *)(body + z_off);
    for (i = 0; i < h->zone_count; i++, z++) {
        uint32_t width = (z->flags & 4u) ? 1u : 2u;
        uint32_t need;

        if (z->sample_len == 0u || z->loop_len > z->sample_len ||
            z->pitch_scale_q32 == 0u)
            return 0;
        need = (uint32_t)z->sample_len + (z->loop_len ? 2u : 1u);
        if (z->sample_offset > len - pcm_off)
            return 0;
        if (need > (len - pcm_off - z->sample_offset) / width)
            return 0;
    }

    return 1;
}

const uint8_t *bank_flash_body(void)
{
    return g_waveTableBank;
}

bank_state_t bank_flash_state(uint32_t *len_out)
{
    const uint8_t *body = bank_flash_body();
    const bank_meta_t *m = (const bank_meta_t *)(uintptr_t)BANK_FLASH_START;

    if (len_out)
        *len_out = 0;

    /* Placement check: the uploader and the synth must agree on the address. */
    if (body != (const uint8_t *)BANK_FLASH_BODY_ADDR)
        return BANK_STATE_CORRUPT;

    /* 1. A valid upload: metadata length+CRC match the body. */
    if (m->magic == BANK_META_MAGIC && m->version == BANK_META_VERSION &&
        m->length >= sizeof(WaveTableBankHeader) &&
        m->length <= BANK_FLASH_MAX_IMAGE &&
        bank_image_ok(body, m->length) &&
        bank_flash_crc32(body, m->length) == m->crc) {
        if (len_out)
            *len_out = m->length;
        return BANK_STATE_OK;
    }

    /* 2. Factory fallback.  This also covers the one-time migration from the
     * old layout where the first 512 body bytes sat at BANK_FLASH_START and
     * now look like "invalid metadata".  A partial upload will not match the
     * factory CRC, so it cannot be mistaken for a valid bank. */
    {
        uint32_t len = g_waveTableBankSize;

        if (len >= sizeof(WaveTableBankHeader) && len <= BANK_FLASH_MAX_IMAGE &&
            bank_image_ok(body, len) &&
            bank_flash_crc32(body, len) == g_waveTableBankCrc) {
            if (len_out)
                *len_out = len;
            return BANK_STATE_OK;
        }
    }

    /* 3. Metadata says a bank exists, but the body is neither that bank nor
     * the factory image: corrupt. */
    if (m->magic == BANK_META_MAGIC && m->version == BANK_META_VERSION)
        return BANK_STATE_CORRUPT;

    /* 4. Erased/invalid metadata and no factory body: empty. */
    if (m->magic == 0xFFFFFFFFu && m->length == 0xFFFFFFFFu &&
        m->crc == 0xFFFFFFFFu)
        return BANK_STATE_EMPTY;

    return BANK_STATE_CORRUPT;
}

int bank_flash_valid(uint32_t *len_out)
{
    return bank_flash_state(len_out) == BANK_STATE_OK;
}

int bank_flash_header_ok(void)
{
    return bank_header_ok(bank_flash_body());
}

int bank_flash_body_ok(uint32_t len)
{
    return bank_image_ok(bank_flash_body(), len);
}

static uint32_t bank_page_number(uint32_t offset)
{
    return (BANK_FLASH_BODY_ADDR + offset - 0x80000000u) / BANK_FLASH_PAGE_SIZE;
}

int bank_flash_erase(uint32_t offset, uint32_t len)
{
    uint32_t start, end, off;

    if (len == 0 || offset >= BANK_FLASH_MAX_IMAGE ||
        len > BANK_FLASH_MAX_IMAGE - offset)
        return -1;

    start = offset & ~BANK_PAGE_MASK;
    end = (offset + len + BANK_PAGE_MASK) & ~BANK_PAGE_MASK;

    for (off = start; off < end; off += BANK_FLASH_PAGE_SIZE) {
        if (!flashc_erase_page(bank_page_number(off), false) ||
            flashc_is_lock_error() || flashc_is_programming_error())
            return -1;
    }
    return 0;
}

int bank_flash_program(uint32_t offset, const void *data, uint32_t len)
{
    if (len == 0 || offset >= BANK_FLASH_MAX_IMAGE ||
        len > BANK_FLASH_MAX_IMAGE - offset)
        return -1;

    flashc_memcpy((volatile void *)(uintptr_t)(BANK_FLASH_BODY_ADDR + offset),
                  data, len, false);
    if (flashc_is_lock_error() || flashc_is_programming_error())
        return -1;
    return 0;
}

int bank_flash_erase_meta(void)
{
    uint32_t page = (BANK_FLASH_START - 0x80000000u) / BANK_FLASH_PAGE_SIZE;

    if (!flashc_erase_page(page, false) ||
        flashc_is_lock_error() || flashc_is_programming_error())
        return -1;
    return 0;
}

int bank_flash_write_meta(uint32_t length, uint32_t crc)
{
    uint8_t page[BANK_FLASH_PAGE_SIZE];
    bank_meta_t *m = (bank_meta_t *)page;

    memset(page, 0xFF, sizeof(page));
    m->magic = BANK_META_MAGIC;
    m->version = BANK_META_VERSION;
    m->rsvd = 0xFFFFu;
    m->length = length;
    m->crc = crc;

    flashc_memcpy((volatile void *)(uintptr_t)BANK_FLASH_START,
                  page, sizeof(page), true);
    if (flashc_is_lock_error() || flashc_is_programming_error())
        return -1;
    return 0;
}

int bank_flash_self_test(uint32_t *bad_offset)
{
    static uint8_t pattern[BANK_FLASH_PAGE_SIZE] __attribute__((aligned(8)));
    const uint32_t page = (BANK_FLASH_SCRATCH_ADDR - 0x80000000u)
                        / BANK_FLASH_PAGE_SIZE;
    volatile const uint8_t *flash =
        (volatile const uint8_t *)BANK_FLASH_SCRATCH_ADDR;
    uint32_t i;

    if (bad_offset)
        *bad_offset = 0;

    if (bank_flash_body() != (const uint8_t *)BANK_FLASH_BODY_ADDR)
        return -1;

    for (i = 0; i < BANK_FLASH_PAGE_SIZE; i++)
        pattern[i] = (uint8_t)(i * 37u + 0x5Au);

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
