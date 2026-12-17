#ifndef MINORCV_PROTO_H
#define MINORCV_PROTO_H

#include "imlib.h"

#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * Minimal Binary Frame Communication Protocol (protocol/)
 *
 * Wire Format (Little-Endian multi-byte integers):
 *   +------+------+-----+-------+-------+-----------------+-------+-------+
 *   | 0xAA | 0x55 | CMD | LEN_L | LEN_H | PAYLOAD (0..N)  | CRC_L | CRC_H |
 *   +------+------+-----+-------+-------+-----------------+-------+-------+
 *    [0]    [1]    [2]   [3]     [4]     [5 .. 5+LEN-1]    [5+LEN] [6+LEN]
 *
 *   - Frame Header : 0xAA, 0x55 (0xAA55 on wire)
 *   - CMD          : 1-byte command ID
 *   - LEN          : 2-byte LE payload byte length
 *   - CRC16        : 2-byte LE CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)
 *                    computed over bytes [0 .. 5+LEN-1] (Header + CMD + LEN + Payload)
 * ============================================================================ */

#define PROTO_SOF_0                 (0xAAU)
#define PROTO_SOF_1                 (0x55U)
#define PROTO_HEADER_SIZE           (5U)  /* SOF(2) + CMD(1) + LEN(2)         */
#define PROTO_CRC_SIZE              (2U)  /* CRC16(2)                         */
#define PROTO_OVERHEAD_SIZE         (PROTO_HEADER_SIZE + PROTO_CRC_SIZE)

#define PROTO_MAX_PAYLOAD_SIZE      (297U) /* 9 + 16 * 18 = full 16-blob report */
#define PROTO_MAX_FRAME_SIZE        (PROTO_OVERHEAD_SIZE + PROTO_MAX_PAYLOAD_SIZE)

#define PROTO_CMD_HEARTBEAT         (0x01U)
#define PROTO_CMD_BLOB_REPORT       (0x10U)
#define PROTO_CMD_LINE_REPORT       (0x11U)

#define PROTO_BLOB_HDR_SIZE         (9U)  /* seq(4) + img_w(2) + img_h(2) + cnt(1) */
#define PROTO_BLOB_ENTRY_SIZE       (18U) /* x,y,w,h,cx,cy(2 each) + pixels(4) + code(2) */
#define PROTO_LINE_PAYLOAD_SIZE     (26U) /* seq(4)+w(2)+h(2)+x1,y1,x2,y2,th,rho,mag(2x7)+px(4) */

#define PROTO_OK                    (0)
#define PROTO_ERR_INVALID           (-1)
#define PROTO_ERR_BUFFER_TOO_SMALL  (-2)
#define PROTO_ERR_BAD_HEADER        (-3)
#define PROTO_ERR_BAD_LENGTH        (-4)
#define PROTO_ERR_BAD_CRC           (-5)

/* Standard CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, no reflection/xorout) */
uint16_t proto_crc16_ccitt(const uint8_t *data, size_t len);

/* Generic frame packer: returns total frame size (>0) or negative error code */
int proto_pack_frame(
    uint8_t        cmd,
    const uint8_t *payload,
    uint16_t       payload_len,
    uint8_t       *out_buf,
    size_t         out_cap
);

/* Pack blob detection results into PROTO_CMD_BLOB_REPORT frame.
 * Returns total wire frame length (>0) or negative error code. */
int proto_pack_blobs(
    uint32_t            frame_seq,
    uint16_t            img_w,
    uint16_t            img_h,
    const imlib_blob_t *blobs,
    uint8_t             blob_count,
    uint8_t            *out_buf,
    size_t              out_cap
);

/* Verify frame header, length, and CRC16; returns PROTO_OK (0) on success */
int proto_verify_frame(
    const uint8_t  *frame,
    size_t          frame_len,
    uint8_t        *out_cmd,
    const uint8_t **out_payload,
    uint16_t       *out_payload_len
);

/* Decode a verified PROTO_CMD_BLOB_REPORT payload back into imlib_blob_t array */
int proto_unpack_blobs(
    const uint8_t *payload,
    uint16_t       payload_len,
    uint32_t      *out_frame_seq,
    uint16_t      *out_img_w,
    uint16_t      *out_img_h,
    imlib_blob_t  *out_blobs,
    size_t         max_blobs,
    uint8_t       *out_blob_count
);

/* Pack into D2 SRAM TX buffer and transmit raw binary frame over UART.
 * Optionally exposes pointer to the packed wire buffer for diagnostics. */
int proto_uart_send_blobs(
    uint32_t            frame_seq,
    uint16_t            img_w,
    uint16_t            img_h,
    const imlib_blob_t *blobs,
    uint8_t             blob_count,
    const uint8_t     **out_wire_buf
);

/* Pack & send linear regression line result (PROTO_CMD_LINE_REPORT 0x11) */
int proto_pack_line(
    uint32_t            frame_seq,
    uint16_t            img_w,
    uint16_t            img_h,
    const imlib_line_t *line,
    uint8_t            *out_buf,
    size_t              out_cap
);

int proto_uart_send_line(
    uint32_t            frame_seq,
    uint16_t            img_w,
    uint16_t            img_h,
    const imlib_line_t *line,
    const uint8_t     **out_wire_buf
);

#endif /* MINORCV_PROTO_H */
