#if !defined(TARGET_RENODE)
#error "storage_renode.c must only be compiled when TARGET_RENODE is defined"
#endif

#include "storage.h"
#include "mem_layout.h"

#include <string.h>

/* ============================================================================
 * Renode Simulation Backend for Persistent Storage (D2 SRAM backed)
 * Exercises identical header + CRC32 validation as STM32H7 Bank 2 Flash.
 * ============================================================================ */

#define SIM_MAIN_MAX    (4096U)
#define SIM_CFG_MAX     (1024U)

MEM_SECTION_D2_DMA static uint8_t s_sim_main_slot[STORAGE_HEADER_SIZE + SIM_MAIN_MAX + 1U];
MEM_SECTION_D2_DMA static uint8_t s_sim_cfg_slot[STORAGE_HEADER_SIZE + SIM_CFG_MAX + 1U];

static int sim_validate(const uint8_t *slot, size_t max_bytes, size_t *out_len) {
    const storage_header_t *hdr = (const storage_header_t *)slot;
    if (hdr->magic != STORAGE_MAGIC || hdr->version != STORAGE_VERSION) {
        return 0;
    }
    if (hdr->length == 0U || hdr->length > max_bytes) {
        return 0;
    }
    const uint8_t *payload = slot + STORAGE_HEADER_SIZE;
    if (payload[hdr->length] != 0U) {
        return 0;
    }
    if (storage_crc32(payload, hdr->length) != hdr->crc32) {
        return 0;
    }
    if (out_len != NULL) {
        *out_len = (size_t)hdr->length;
    }
    return 1;
}

static int sim_save(uint8_t *slot, size_t max_bytes, const char *src, size_t len) {
    if (src == NULL || len == 0U) {
        return STORAGE_ERR_INVALID;
    }
    if (len > max_bytes) {
        return STORAGE_ERR_TOO_LARGE;
    }

    storage_header_t hdr;
    hdr.magic       = STORAGE_MAGIC;
    hdr.version     = STORAGE_VERSION;
    hdr.length      = (uint32_t)len;
    hdr.crc32       = storage_crc32((const uint8_t *)src, len);
    hdr.reserved[0] = 0xFFFFFFFFUL;
    hdr.reserved[1] = 0xFFFFFFFFUL;
    hdr.reserved[2] = 0xFFFFFFFFUL;
    hdr.reserved[3] = 0xFFFFFFFFUL;

    memcpy(slot, &hdr, STORAGE_HEADER_SIZE);
    memcpy(slot + STORAGE_HEADER_SIZE, src, len);
    slot[STORAGE_HEADER_SIZE + len] = 0U;
    return STORAGE_OK;
}

int storage_has_main(void) {
    return sim_validate(s_sim_main_slot, SIM_MAIN_MAX, NULL);
}

const char *storage_get_main(size_t *out_len) {
    if (!sim_validate(s_sim_main_slot, SIM_MAIN_MAX, out_len)) {
        if (out_len != NULL) { *out_len = 0U; }
        return NULL;
    }
    return (const char *)(s_sim_main_slot + STORAGE_HEADER_SIZE);
}

int storage_save_main(const char *src, size_t len) {
    return sim_save(s_sim_main_slot, SIM_MAIN_MAX, src, len);
}

int storage_clear_main(void) {
    memset(s_sim_main_slot, 0xFF, STORAGE_HEADER_SIZE);
    return STORAGE_OK;
}

int storage_has_config(void) {
    return sim_validate(s_sim_cfg_slot, SIM_CFG_MAX, NULL);
}

const char *storage_get_config(size_t *out_len) {
    if (!sim_validate(s_sim_cfg_slot, SIM_CFG_MAX, out_len)) {
        if (out_len != NULL) { *out_len = 0U; }
        return NULL;
    }
    return (const char *)(s_sim_cfg_slot + STORAGE_HEADER_SIZE);
}

int storage_save_config(const char *src, size_t len) {
    return sim_save(s_sim_cfg_slot, SIM_CFG_MAX, src, len);
}

int storage_clear_config(void) {
    memset(s_sim_cfg_slot, 0xFF, STORAGE_HEADER_SIZE);
    return STORAGE_OK;
}
