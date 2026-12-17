#if !defined(TARGET_STM32H7_HW)
#error "storage_stm32h7.c must only be compiled when TARGET_STM32H7_HW is defined"
#endif

#include "storage.h"
#include "board.h"
#include "cortex_m7_cache.h"
#include "stm32h743_regs.h"

#include <string.h>

/* ============================================================================
 * STM32H743 Internal Flash Bank 2 Persistent Storage (Zero-HAL)
 *
 *   - Bank 2 Sector 6 (0x081C0000, 128 KB): User Config Slot
 *   - Bank 2 Sector 7 (0x081E0000, 128 KB): User main.py Script Slot
 *
 * Firmware resides in Bank 1 (0x08000000), so Bank 2 erase/program leverages
 * STM32H743 Read-While-Write (RWW) without stalling instruction fetches!
 * Flash writes strictly use 256-bit (32-byte) aligned Flash Words.
 * ============================================================================ */

#define USER_CFG_ADDR       (0x081C0000UL)
#define USER_CFG_SECTOR     (6U)

#define USER_SCRIPT_ADDR    (0x081E0000UL)
#define USER_SCRIPT_SECTOR  (7U)

#define FLASH_WORD_BYTES    (32U)

static inline uint32_t flash_irq_lock(void) {
    uint32_t primask;
    __asm__ volatile("mrs %0, primask\ncpsid i\n" : "=r"(primask) :: "memory");
    return primask;
}

static inline void flash_irq_unlock(uint32_t primask) {
    __asm__ volatile("msr primask, %0\n" :: "r"(primask) : "memory");
}

static int flash_bank2_wait_ready(uint32_t timeout_ms) {
    uint32_t t0 = board_millis();
    uint32_t guard = 500000000UL;
    while ((FLASH->SR2 & (FLASH_SR_BSY | FLASH_SR_QW)) != 0U) {
        board_wdt_feed();
        if ((uint32_t)(board_millis() - t0) > timeout_ms || --guard == 0U) {
            return STORAGE_ERR_HW;
        }
    }
    return STORAGE_OK;
}

static void flash_bank2_unlock(void) {
    if ((FLASH->CR2 & FLASH_CR_LOCK) != 0U) {
        FLASH->KEYR2 = FLASH_KEY1;
        FLASH->KEYR2 = FLASH_KEY2;
        __asm__ volatile("dsb" ::: "memory");
    }
}

static void flash_bank2_lock(void) {
    FLASH->CR2 = FLASH_CR_LOCK;
    __asm__ volatile("dsb" ::: "memory");
}

static int flash_bank2_erase_sector(uint32_t sector, uintptr_t base_addr) {
    if (flash_bank2_wait_ready(5000U) != STORAGE_OK) {
        return STORAGE_ERR_HW;
    }

    flash_bank2_unlock();
    FLASH->CCR2 = FLASH_CCR_CLR_ALL;

    /* Select 32-bit parallelism, sector number, and SER */
    FLASH->CR2 = FLASH_CR_PSIZE_32
               | ((sector & 0x7UL) << FLASH_CR_SNB_Pos)
               | FLASH_CR_SER;
    __asm__ volatile("dsb" ::: "memory");
    FLASH->CR2 |= FLASH_CR_START;
    __asm__ volatile("dsb\nisb" ::: "memory");

    /* DS12110: 128 KB Bank 2 sector erase is typ 1-2 s, max 4 s at PSIZE=32 */
    int rc = flash_bank2_wait_ready(5000U);
    uint32_t sr = FLASH->SR2;
    FLASH->CR2 &= ~FLASH_CR_SER;
    FLASH->CCR2 = FLASH_CCR_CLR_ALL;
    flash_bank2_lock();

    /* Invalidate D-Cache over erased header + slot so CPU sees 0xFF */
    scb_invalidate_dcache_by_addr((void *)base_addr, 128U * 1024U);
    __asm__ volatile("dsb\nisb" ::: "memory");

    if (rc != STORAGE_OK || (sr & FLASH_SR_ERR_MASK) != 0U) {
        return STORAGE_ERR_HW;
    }
    return STORAGE_OK;
}

static int flash_bank2_program_word32(uintptr_t dst_addr, const uint32_t word8[8]) {
    if ((dst_addr & 31U) != 0U) {
        return STORAGE_ERR_INVALID;
    }
    if (flash_bank2_wait_ready(200U) != STORAGE_OK) {
        return STORAGE_ERR_HW;
    }

    volatile uint32_t *dst = (volatile uint32_t *)dst_addr;
    uint32_t key = flash_irq_lock();
    for (uint32_t i = 0U; i < 8U; ++i) {
        dst[i] = word8[i];
    }
    __asm__ volatile("dsb\nisb" ::: "memory");
    flash_irq_unlock(key);

    if (flash_bank2_wait_ready(200U) != STORAGE_OK) {
        return STORAGE_ERR_HW;
    }
    if ((FLASH->SR2 & FLASH_SR_ERR_MASK) != 0U) {
        return STORAGE_ERR_HW;
    }
    return STORAGE_OK;
}

static int slot_validate(uintptr_t base_addr, size_t max_bytes, size_t *out_len) {
    const storage_header_t *hdr = (const storage_header_t *)base_addr;
    if (hdr->magic != STORAGE_MAGIC || hdr->version != STORAGE_VERSION) {
        return 0;
    }
    if (hdr->length == 0U || hdr->length > max_bytes) {
        return 0;
    }
    const uint8_t *payload = (const uint8_t *)(base_addr + STORAGE_HEADER_SIZE);
    if (payload[hdr->length] != 0U) {
        return 0;
    }
    uint32_t calc = storage_crc32(payload, hdr->length);
    if (calc != hdr->crc32) {
        return 0;
    }
    if (out_len != NULL) {
        *out_len = (size_t)hdr->length;
    }
    return 1;
}

static int slot_save(uintptr_t base_addr, uint32_t sector, size_t max_bytes,
                     const char *src, size_t len) {
    if (src == NULL || len == 0U) {
        return STORAGE_ERR_INVALID;
    }
    if (len > max_bytes) {
        return STORAGE_ERR_TOO_LARGE;
    }

    int rc = flash_bank2_erase_sector(sector, base_addr);
    if (rc != STORAGE_OK) {
        return rc;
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

    flash_bank2_unlock();
    FLASH->CCR2 = FLASH_CCR_CLR_ALL;
    FLASH->CR2  = FLASH_CR_PSIZE_32 | FLASH_CR_PG;
    __asm__ volatile("dsb" ::: "memory");

    /* 1. Program payload + trailing NUL in 32-byte Flash Words FIRST */
    uint32_t word8[8];
    size_t total_payload = len + 1U;
    size_t off = 0U;
    rc = STORAGE_OK;
    while (rc == STORAGE_OK && off < total_payload) {
        uint8_t chunk[FLASH_WORD_BYTES];
        memset(chunk, 0xFF, sizeof(chunk));

        size_t remain = total_payload - off;
        size_t copy_n = (remain > FLASH_WORD_BYTES) ? FLASH_WORD_BYTES : remain;
        for (size_t i = 0U; i < copy_n; ++i) {
            size_t idx = off + i;
            chunk[i] = (idx < len) ? (uint8_t)src[idx] : 0U;
        }
        memcpy(word8, chunk, FLASH_WORD_BYTES);
        rc = flash_bank2_program_word32(base_addr + STORAGE_HEADER_SIZE + off, word8);
        off += FLASH_WORD_BYTES;
    }

    /* 2. Commit 32-byte header (magic + length + CRC32) LAST for power-loss atomicity */
    if (rc == STORAGE_OK) {
        memcpy(word8, &hdr, FLASH_WORD_BYTES);
        rc = flash_bank2_program_word32(base_addr, word8);
    }

    FLASH->CR2 &= ~FLASH_CR_PG;
    FLASH->CCR2 = FLASH_CCR_CLR_ALL;
    flash_bank2_lock();

    size_t total_span = STORAGE_HEADER_SIZE + ((total_payload + 31U) & ~31U);
    scb_invalidate_dcache_by_addr((void *)base_addr, total_span);
    __asm__ volatile("dsb\nisb" ::: "memory");

    if (rc != STORAGE_OK) {
        return rc;
    }
    if (!slot_validate(base_addr, max_bytes, NULL)) {
        return STORAGE_ERR_VERIFY;
    }
    return STORAGE_OK;
}

int storage_has_main(void) {
    return slot_validate(USER_SCRIPT_ADDR, STORAGE_MAX_MAIN_BYTES, NULL);
}

const char *storage_get_main(size_t *out_len) {
    if (!slot_validate(USER_SCRIPT_ADDR, STORAGE_MAX_MAIN_BYTES, out_len)) {
        if (out_len != NULL) { *out_len = 0U; }
        return NULL;
    }
    return (const char *)(USER_SCRIPT_ADDR + STORAGE_HEADER_SIZE);
}

int storage_save_main(const char *src, size_t len) {
    return slot_save(USER_SCRIPT_ADDR, USER_SCRIPT_SECTOR, STORAGE_MAX_MAIN_BYTES, src, len);
}

int storage_clear_main(void) {
    return flash_bank2_erase_sector(USER_SCRIPT_SECTOR, USER_SCRIPT_ADDR);
}

int storage_has_config(void) {
    return slot_validate(USER_CFG_ADDR, STORAGE_MAX_CFG_BYTES, NULL);
}

const char *storage_get_config(size_t *out_len) {
    if (!slot_validate(USER_CFG_ADDR, STORAGE_MAX_CFG_BYTES, out_len)) {
        if (out_len != NULL) { *out_len = 0U; }
        return NULL;
    }
    return (const char *)(USER_CFG_ADDR + STORAGE_HEADER_SIZE);
}

int storage_save_config(const char *src, size_t len) {
    return slot_save(USER_CFG_ADDR, USER_CFG_SECTOR, STORAGE_MAX_CFG_BYTES, src, len);
}

int storage_clear_config(void) {
    return flash_bank2_erase_sector(USER_CFG_SECTOR, USER_CFG_ADDR);
}
