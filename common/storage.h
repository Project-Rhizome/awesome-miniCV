#ifndef MINORCV_STORAGE_H
#define MINORCV_STORAGE_H

#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * Persistent User Script & Config Storage (Bank 2 Flash on STM32H743)
 *
 * Layout per 128 KB Flash sector (32-byte Flash Word aligned header):
 *   Offset 0x00 : magic    (uint32_t = STORAGE_MAGIC)
 *   Offset 0x04 : version  (uint32_t = STORAGE_VERSION)
 *   Offset 0x08 : length   (uint32_t, payload bytes excluding trailing NUL)
 *   Offset 0x0C : crc32    (uint32_t, standard IEEE CRC-32 of payload[0..length-1])
 *   Offset 0x10 : reserved (16 bytes, 0xFFFFFFFF)
 *   Offset 0x20 : payload  (UTF-8 bytes + trailing '\0', padded to 32-byte Flash words)
 * ============================================================================ */

#define STORAGE_MAGIC           (0x4D435631UL) /* "MCV1" */
#define STORAGE_VERSION         (1UL)
#define STORAGE_HEADER_SIZE     (32U)

#define STORAGE_MAX_MAIN_BYTES  (65536U) /* Up to 64 KB main.py in Bank2 Sector 7 */
#define STORAGE_MAX_CFG_BYTES   (16384U) /* Up to 16 KB config  in Bank2 Sector 6 */

#define STORAGE_OK              (0)
#define STORAGE_ERR_INVALID     (-1)
#define STORAGE_ERR_TOO_LARGE   (-2)
#define STORAGE_ERR_HW          (-3)
#define STORAGE_ERR_VERIFY      (-4)

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t length;
    uint32_t crc32;
    uint32_t reserved[4];
} storage_header_t;

/* Standard IEEE 802.3 CRC-32 (0xEDB88320 reflected polynomial) */
static inline uint32_t storage_crc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (uint32_t b = 0U; b < 8U; ++b) {
            uint32_t mask = (uint32_t)(-(int32_t)(crc & 1UL));
            crc = (crc >> 1) ^ (0xEDB88320UL & mask);
        }
    }
    return ~crc;
}

/* Main script slot (main.py) */
int         storage_has_main(void);
const char *storage_get_main(size_t *out_len);
int         storage_save_main(const char *src, size_t len);
int         storage_clear_main(void);

/* Persistent configuration slot (JSON / key-value / Lab thresholds) */
int         storage_has_config(void);
const char *storage_get_config(size_t *out_len);
int         storage_save_config(const char *src, size_t len);
int         storage_clear_config(void);

#endif /* MINORCV_STORAGE_H */
