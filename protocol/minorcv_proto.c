#include "minorcv_proto.h"
#include "board.h"
#include "mem_layout.h"

#include <string.h>

/* Protocol UART TX staging buffer strictly placed in D2 SRAM DMA pool */
MEM_SECTION_D2_DMA static uint8_t s_proto_tx_buf[PROTO_MAX_FRAME_SIZE];

static inline void put_u16_le(uint8_t *dst, uint16_t v) {
    dst[0] = (uint8_t)(v & 0xFFU);
    dst[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static inline void put_u32_le(uint8_t *dst, uint32_t v) {
    dst[0] = (uint8_t)(v & 0xFFU);
    dst[1] = (uint8_t)((v >> 8) & 0xFFU);
    dst[2] = (uint8_t)((v >> 16) & 0xFFU);
    dst[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static inline uint16_t get_u16_le(const uint8_t *src) {
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

static inline uint32_t get_u32_le(const uint8_t *src) {
    return ((uint32_t)src[0]) |
           ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

uint16_t proto_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

int proto_pack_frame(
    uint8_t        cmd,
    const uint8_t *payload,
    uint16_t       payload_len,
    uint8_t       *out_buf,
    size_t         out_cap
) {
    if (out_buf == NULL || (payload_len > 0U && payload == NULL)) {
        return PROTO_ERR_INVALID;
    }
    if (payload_len > PROTO_MAX_PAYLOAD_SIZE) {
        return PROTO_ERR_BAD_LENGTH;
    }

    size_t total_len = (size_t)PROTO_OVERHEAD_SIZE + (size_t)payload_len;
    if (total_len > out_cap) {
        return PROTO_ERR_BUFFER_TOO_SMALL;
    }

    out_buf[0] = PROTO_SOF_0;
    out_buf[1] = PROTO_SOF_1;
    out_buf[2] = cmd;
    put_u16_le(&out_buf[3], payload_len);

    if (payload_len > 0U) {
        memcpy(&out_buf[PROTO_HEADER_SIZE], payload, payload_len);
    }

    size_t crc_input_len = (size_t)PROTO_HEADER_SIZE + (size_t)payload_len;
    uint16_t crc = proto_crc16_ccitt(out_buf, crc_input_len);
    put_u16_le(&out_buf[crc_input_len], crc);

    return (int)total_len;
}

int proto_pack_blobs(
    uint32_t            frame_seq,
    uint16_t            img_w,
    uint16_t            img_h,
    const imlib_blob_t *blobs,
    uint8_t             blob_count,
    uint8_t            *out_buf,
    size_t              out_cap
) {
    if (out_buf == NULL || (blob_count > 0U && blobs == NULL)) {
        return PROTO_ERR_INVALID;
    }

    size_t payload_len = (size_t)PROTO_BLOB_HDR_SIZE +
                         ((size_t)blob_count * (size_t)PROTO_BLOB_ENTRY_SIZE);
    if (payload_len > PROTO_MAX_PAYLOAD_SIZE) {
        return PROTO_ERR_BAD_LENGTH;
    }
    if ((payload_len + PROTO_OVERHEAD_SIZE) > out_cap) {
        return PROTO_ERR_BUFFER_TOO_SMALL;
    }

    /* Serialize directly into out_buf payload slot to avoid extra stack copy */
    uint8_t *p = &out_buf[PROTO_HEADER_SIZE];
    put_u32_le(&p[0], frame_seq);
    put_u16_le(&p[4], img_w);
    put_u16_le(&p[6], img_h);
    p[8] = blob_count;

    size_t off = PROTO_BLOB_HDR_SIZE;
    for (uint8_t i = 0U; i < blob_count; ++i) {
        put_u16_le(&p[off + 0U],  blobs[i].x);
        put_u16_le(&p[off + 2U],  blobs[i].y);
        put_u16_le(&p[off + 4U],  blobs[i].w);
        put_u16_le(&p[off + 6U],  blobs[i].h);
        put_u16_le(&p[off + 8U],  blobs[i].cx);
        put_u16_le(&p[off + 10U], blobs[i].cy);
        put_u32_le(&p[off + 12U], blobs[i].pixels);
        put_u16_le(&p[off + 16U], blobs[i].code);
        off += PROTO_BLOB_ENTRY_SIZE;
    }

    /* Wrap header + CRC16 around serialized payload */
    out_buf[0] = PROTO_SOF_0;
    out_buf[1] = PROTO_SOF_1;
    out_buf[2] = PROTO_CMD_BLOB_REPORT;
    put_u16_le(&out_buf[3], (uint16_t)payload_len);

    size_t crc_input_len = (size_t)PROTO_HEADER_SIZE + payload_len;
    uint16_t crc = proto_crc16_ccitt(out_buf, crc_input_len);
    put_u16_le(&out_buf[crc_input_len], crc);

    return (int)(crc_input_len + PROTO_CRC_SIZE);
}

int proto_verify_frame(
    const uint8_t  *frame,
    size_t          frame_len,
    uint8_t        *out_cmd,
    const uint8_t **out_payload,
    uint16_t       *out_payload_len
) {
    if (frame == NULL || frame_len < PROTO_OVERHEAD_SIZE) {
        return PROTO_ERR_BAD_LENGTH;
    }
    if (frame[0] != PROTO_SOF_0 || frame[1] != PROTO_SOF_1) {
        return PROTO_ERR_BAD_HEADER;
    }

    uint16_t payload_len = get_u16_le(&frame[3]);
    size_t expected_len  = (size_t)PROTO_OVERHEAD_SIZE + (size_t)payload_len;
    if (frame_len != expected_len) {
        return PROTO_ERR_BAD_LENGTH;
    }

    size_t crc_input_len = (size_t)PROTO_HEADER_SIZE + (size_t)payload_len;
    uint16_t calc_crc    = proto_crc16_ccitt(frame, crc_input_len);
    uint16_t wire_crc    = get_u16_le(&frame[crc_input_len]);
    if (calc_crc != wire_crc) {
        return PROTO_ERR_BAD_CRC;
    }

    if (out_cmd != NULL)         { *out_cmd         = frame[2]; }
    if (out_payload != NULL)     { *out_payload     = &frame[PROTO_HEADER_SIZE]; }
    if (out_payload_len != NULL) { *out_payload_len = payload_len; }
    return PROTO_OK;
}

int proto_unpack_blobs(
    const uint8_t *payload,
    uint16_t       payload_len,
    uint32_t      *out_frame_seq,
    uint16_t      *out_img_w,
    uint16_t      *out_img_h,
    imlib_blob_t  *out_blobs,
    size_t         max_blobs,
    uint8_t       *out_blob_count
) {
    if (payload == NULL || payload_len < PROTO_BLOB_HDR_SIZE) {
        return PROTO_ERR_BAD_LENGTH;
    }

    uint32_t seq   = get_u32_le(&payload[0]);
    uint16_t img_w = get_u16_le(&payload[4]);
    uint16_t img_h = get_u16_le(&payload[6]);
    uint8_t  cnt   = payload[8];

    size_t expected_len = (size_t)PROTO_BLOB_HDR_SIZE +
                          ((size_t)cnt * (size_t)PROTO_BLOB_ENTRY_SIZE);
    if ((size_t)payload_len != expected_len) {
        return PROTO_ERR_BAD_LENGTH;
    }
    if ((size_t)cnt > max_blobs || (cnt > 0U && out_blobs == NULL)) {
        return PROTO_ERR_BUFFER_TOO_SMALL;
    }

    size_t off = PROTO_BLOB_HDR_SIZE;
    for (uint8_t i = 0U; i < cnt; ++i) {
        out_blobs[i].x      = get_u16_le(&payload[off + 0U]);
        out_blobs[i].y      = get_u16_le(&payload[off + 2U]);
        out_blobs[i].w      = get_u16_le(&payload[off + 4U]);
        out_blobs[i].h      = get_u16_le(&payload[off + 6U]);
        out_blobs[i].cx     = get_u16_le(&payload[off + 8U]);
        out_blobs[i].cy     = get_u16_le(&payload[off + 10U]);
        out_blobs[i].pixels = get_u32_le(&payload[off + 12U]);
        out_blobs[i].code   = get_u16_le(&payload[off + 16U]);
        off += PROTO_BLOB_ENTRY_SIZE;
    }

    if (out_frame_seq != NULL)  { *out_frame_seq  = seq; }
    if (out_img_w != NULL)      { *out_img_w      = img_w; }
    if (out_img_h != NULL)      { *out_img_h      = img_h; }
    if (out_blob_count != NULL) { *out_blob_count = cnt; }
    return PROTO_OK;
}

int proto_uart_send_blobs(
    uint32_t            frame_seq,
    uint16_t            img_w,
    uint16_t            img_h,
    const imlib_blob_t *blobs,
    uint8_t             blob_count,
    const uint8_t     **out_wire_buf
) {
    int frame_len = proto_pack_blobs(
        frame_seq, img_w, img_h, blobs, blob_count,
        s_proto_tx_buf, sizeof(s_proto_tx_buf)
    );
    if (frame_len < 0) {
        return frame_len;
    }

    board_uart_write_raw(s_proto_tx_buf, (size_t)frame_len);

    if (out_wire_buf != NULL) {
        *out_wire_buf = s_proto_tx_buf;
    }
    return frame_len;
}

int proto_pack_line(
    uint32_t            frame_seq,
    uint16_t            img_w,
    uint16_t            img_h,
    const imlib_line_t *line,
    uint8_t            *out_buf,
    size_t              out_cap
) {
    if (line == NULL || out_buf == NULL) {
        return PROTO_ERR_INVALID;
    }
    if ((PROTO_LINE_PAYLOAD_SIZE + PROTO_OVERHEAD_SIZE) > out_cap) {
        return PROTO_ERR_BUFFER_TOO_SMALL;
    }

    uint8_t payload[PROTO_LINE_PAYLOAD_SIZE];
    put_u32_le(&payload[0],  frame_seq);
    put_u16_le(&payload[4],  img_w);
    put_u16_le(&payload[6],  img_h);
    put_u16_le(&payload[8],  line->x1);
    put_u16_le(&payload[10], line->y1);
    put_u16_le(&payload[12], line->x2);
    put_u16_le(&payload[14], line->y2);
    put_u16_le(&payload[16], line->theta);
    put_u16_le(&payload[18], (uint16_t)line->rho);
    put_u16_le(&payload[20], line->magnitude);
    put_u32_le(&payload[22], line->pixels);

    return proto_pack_frame(PROTO_CMD_LINE_REPORT, payload, PROTO_LINE_PAYLOAD_SIZE, out_buf, out_cap);
}

int proto_uart_send_line(
    uint32_t            frame_seq,
    uint16_t            img_w,
    uint16_t            img_h,
    const imlib_line_t *line,
    const uint8_t     **out_wire_buf
) {
    int frame_len = proto_pack_line(frame_seq, img_w, img_h, line, s_proto_tx_buf, sizeof(s_proto_tx_buf));
    if (frame_len < 0) {
        return frame_len;
    }
    board_uart_write_raw(s_proto_tx_buf, (size_t)frame_len);
    if (out_wire_buf != NULL) {
        *out_wire_buf = s_proto_tx_buf;
    }
    return frame_len;
}
