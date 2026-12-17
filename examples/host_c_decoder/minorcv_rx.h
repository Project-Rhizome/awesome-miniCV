/* ============================================================================
 * minorcv_rx.h — Zero-Dependency Single-Header C99 Telemetry Decoder
 *
 * Drop this file into any STM32 / ESP32 / Arduino / Linux robot controller to
 * decode 0xAA55 + CRC-16/CCITT-FALSE packets emitted by minorCV over UART:
 *   - CMD 0x10 (BLOB_REPORT): up to 16 detected color blobs
 *   - CMD 0x11 (LINE_REPORT): fitted regression line (x1,y1,x2,y2,theta,rho,mag)
 *
 * Usage:
 *   minorcv_rx_t rx;
 *   minorcv_rx_init(&rx);
 *   // Feed each byte received from UART ISR / ring buffer:
 *   int cmd = minorcv_rx_feed(&rx, byte);
 *   if (cmd == MINORCV_CMD_BLOB_REPORT) { ... use rx.blobs ... }
 *   if (cmd == MINORCV_CMD_LINE_REPORT) { ... use rx.line  ... }
 * ============================================================================ */

#ifndef MINORCV_RX_H
#define MINORCV_RX_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define MINORCV_SYNC0           (0xAAU)
#define MINORCV_SYNC1           (0x55U)
#define MINORCV_CMD_BLOB_REPORT (0x10U)
#define MINORCV_CMD_LINE_REPORT (0x11U)
#define MINORCV_MAX_BLOBS       (16U)
#define MINORCV_RX_BUF_SIZE     (320U)

typedef struct {
    uint16_t x;
    uint16_t y;
    uint16_t w;
    uint16_t h;
    uint16_t cx;
    uint16_t cy;
    uint32_t pixels;
    uint16_t code;
} minorcv_blob_t;

typedef struct {
    uint32_t seq;
    uint16_t img_w;
    uint16_t img_h;
    uint8_t  count;
    minorcv_blob_t items[MINORCV_MAX_BLOBS];
} minorcv_blob_report_t;

typedef struct {
    uint32_t seq;
    uint16_t img_w;
    uint16_t img_h;
    uint16_t x1;
    uint16_t y1;
    uint16_t x2;
    uint16_t y2;
    uint16_t theta;
    int16_t  rho;
    uint16_t magnitude;
    uint32_t pixels;
} minorcv_line_report_t;

typedef struct {
    uint8_t  buf[MINORCV_RX_BUF_SIZE];
    uint16_t idx;
    uint16_t expected_len;
    uint32_t crc_errors;
    minorcv_blob_report_t blobs;
    minorcv_line_report_t line;
} minorcv_rx_t;

static inline uint16_t minorcv_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t b = 0U; b < 8U; ++b) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static inline uint16_t minorcv_rd_u16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t minorcv_rd_u32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void minorcv_rx_init(minorcv_rx_t *rx) {
    memset(rx, 0, sizeof(*rx));
}

static inline int minorcv_rx_cmd_valid(uint8_t cmd, uint16_t plen) {
    if (cmd == MINORCV_CMD_BLOB_REPORT) {
        return (plen >= 9U && plen <= (uint16_t)(9U + MINORCV_MAX_BLOBS * 18U) &&
                ((uint16_t)(plen - 9U) % 18U) == 0U);
    }
    if (cmd == MINORCV_CMD_LINE_REPORT) {
        return (plen == 26U);
    }
    return 0;
}

static inline int minorcv_rx_decode_frame(minorcv_rx_t *rx, const uint8_t *frame, uint16_t total) {
    uint16_t calc = minorcv_crc16(frame, (size_t)(total - 2U));
    uint16_t wire = minorcv_rd_u16(&frame[total - 2U]);
    if (calc != wire) {
        return -1;
    }

    uint8_t cmd = frame[2];
    uint16_t plen = minorcv_rd_u16(&frame[3]);
    const uint8_t *p = &frame[5];

    if (cmd == MINORCV_CMD_BLOB_REPORT && plen >= 9U) {
        uint8_t cnt = p[8];
        if (cnt > MINORCV_MAX_BLOBS || (uint16_t)(9U + (uint16_t)cnt * 18U) != plen) {
            return 0;
        }
        rx->blobs.seq   = minorcv_rd_u32(&p[0]);
        rx->blobs.img_w = minorcv_rd_u16(&p[4]);
        rx->blobs.img_h = minorcv_rd_u16(&p[6]);
        rx->blobs.count = cnt;
        for (uint8_t i = 0U; i < cnt; ++i) {
            const uint8_t *b = &p[9U + (uint16_t)i * 18U];
            rx->blobs.items[i].x      = minorcv_rd_u16(&b[0]);
            rx->blobs.items[i].y      = minorcv_rd_u16(&b[2]);
            rx->blobs.items[i].w      = minorcv_rd_u16(&b[4]);
            rx->blobs.items[i].h      = minorcv_rd_u16(&b[6]);
            rx->blobs.items[i].cx     = minorcv_rd_u16(&b[8]);
            rx->blobs.items[i].cy     = minorcv_rd_u16(&b[10]);
            rx->blobs.items[i].pixels = minorcv_rd_u32(&b[12]);
            rx->blobs.items[i].code   = minorcv_rd_u16(&b[16]);
        }
        return (int)MINORCV_CMD_BLOB_REPORT;
    }
    if (cmd == MINORCV_CMD_LINE_REPORT && plen == 26U) {
        rx->line.seq       = minorcv_rd_u32(&p[0]);
        rx->line.img_w     = minorcv_rd_u16(&p[4]);
        rx->line.img_h     = minorcv_rd_u16(&p[6]);
        rx->line.x1        = minorcv_rd_u16(&p[8]);
        rx->line.y1        = minorcv_rd_u16(&p[10]);
        rx->line.x2        = minorcv_rd_u16(&p[12]);
        rx->line.y2        = minorcv_rd_u16(&p[14]);
        rx->line.theta     = minorcv_rd_u16(&p[16]);
        rx->line.rho       = (int16_t)minorcv_rd_u16(&p[18]);
        rx->line.magnitude = minorcv_rd_u16(&p[20]);
        rx->line.pixels    = minorcv_rd_u32(&p[22]);
        return (int)MINORCV_CMD_LINE_REPORT;
    }
    return 0;
}

/* Shift buffer to the next embedded 0xAA sync candidate after a false header or CRC error.
 * If a complete valid frame is already embedded in rx->buf[1..count-1], decodes it
 * immediately and preserves any trailing bytes for subsequent feed() calls. */
static inline int minorcv_rx_resync(minorcv_rx_t *rx, uint16_t count) {
    uint16_t start = 1U;
    rx->idx = 0U;
    rx->expected_len = 0U;

    while (start < count) {
        uint16_t s = start;
        while (s < count && rx->buf[s] != MINORCV_SYNC0) {
            s++;
        }
        if (s >= count) {
            return 0;
        }
        uint16_t rem = (uint16_t)(count - s);
        if (rem >= 2U && rx->buf[s + 1U] != MINORCV_SYNC1) {
            start = (uint16_t)(s + 1U);
            continue;
        }
        uint16_t exp = 0U;
        if (rem >= 5U) {
            uint8_t  cmd  = rx->buf[s + 2U];
            uint16_t plen = minorcv_rd_u16(&rx->buf[s + 3U]);
            if (!minorcv_rx_cmd_valid(cmd, plen) ||
                plen > (uint16_t)(MINORCV_RX_BUF_SIZE - 7U)) {
                start = (uint16_t)(s + 1U);
                continue;
            }
            exp = (uint16_t)(7U + plen);
            if (rem >= exp) {
                int decoded = minorcv_rx_decode_frame(rx, &rx->buf[s], exp);
                if (decoded > 0) {
                    /* Preserve any trailing bytes after the decoded embedded frame */
                    uint16_t tail = (uint16_t)(rem - exp);
                    if (tail > 0U) {
                        memmove(rx->buf, &rx->buf[s + exp], tail);
                        /* Re-sync trailing bytes to next 0xAA without decoding a second frame */
                        uint16_t tpos = 0U;
                        while (tpos < tail && rx->buf[tpos] != MINORCV_SYNC0) {
                            tpos++;
                        }
                        if (tpos < tail) {
                            uint16_t tremain = (uint16_t)(tail - tpos);
                            if (tpos > 0U) {
                                memmove(rx->buf, &rx->buf[tpos], tremain);
                            }
                            rx->idx = tremain;
                            if (tremain >= 5U) {
                                uint16_t tplen = minorcv_rd_u16(&rx->buf[3]);
                                if (minorcv_rx_cmd_valid(rx->buf[2], tplen) &&
                                    tplen <= (uint16_t)(MINORCV_RX_BUF_SIZE - 7U)) {
                                    rx->expected_len = (uint16_t)(7U + tplen);
                                }
                            }
                        }
                    }
                    return decoded;
                }
                start = (uint16_t)(s + 1U);
                continue;
            }
        }
        memmove(rx->buf, &rx->buf[s], rem);
        rx->idx = rem;
        rx->expected_len = exp;
        return 0;
    }
    return 0;
}

/* Feed one byte; returns 0 while accumulating, or CMD_BLOB_REPORT / CMD_LINE_REPORT on valid frame. */
static inline int minorcv_rx_feed(minorcv_rx_t *rx, uint8_t byte) {
    if (rx->idx == 0U) {
        if (byte == MINORCV_SYNC0) {
            rx->buf[rx->idx++] = byte;
        }
        return 0;
    }
    if (rx->idx == 1U) {
        if (byte == MINORCV_SYNC1) {
            rx->buf[rx->idx++] = byte;
        } else {
            rx->idx = (byte == MINORCV_SYNC0) ? 1U : 0U;
        }
        return 0;
    }

    if (rx->idx >= MINORCV_RX_BUF_SIZE) {
        int res = minorcv_rx_resync(rx, rx->idx);
        if (res > 0) {
            return res;
        }
        if (rx->idx >= MINORCV_RX_BUF_SIZE) {
            rx->idx = 0U;
            rx->expected_len = 0U;
        }
        return 0;
    }
    rx->buf[rx->idx++] = byte;

    /* Header: [0]=AA [1]=55 [2]=CMD [3..4]=PAYLOAD_LEN */
    if (rx->idx == 5U) {
        uint8_t  cmd         = rx->buf[2];
        uint16_t payload_len = minorcv_rd_u16(&rx->buf[3]);
        uint32_t total       = 7UL + (uint32_t)payload_len;
        if (!minorcv_rx_cmd_valid(cmd, payload_len) ||
            payload_len > (uint16_t)(MINORCV_RX_BUF_SIZE - 7U) ||
            total > MINORCV_RX_BUF_SIZE) {
            return minorcv_rx_resync(rx, 5U);
        }
        rx->expected_len = (uint16_t)total;
        return 0;
    }

    if (rx->idx >= 5U && rx->expected_len >= 7U && rx->idx == rx->expected_len) {
        uint16_t total = rx->expected_len;
        int decoded = minorcv_rx_decode_frame(rx, rx->buf, total);
        if (decoded < 0) {
            rx->crc_errors++;
            return minorcv_rx_resync(rx, total);
        }
        if (decoded == 0) {
            return minorcv_rx_resync(rx, total);
        }
        rx->idx = 0U;
        rx->expected_len = 0U;
        return decoded;
    }
    return 0;
}

#endif /* MINORCV_RX_H */
