#include "minorcv_proto.h"
#include "board.h"
#include "jpeg.h"
#include "mem_layout.h"
#include "py_image.h"

#include "py/obj.h"
#include "py/runtime.h"

#define PY_PROTO_CMD_IMAGE_FRAME    (0x20U)
#define PY_PROTO_CMD_JPEG_FRAME     (0x21U)

/* ============================================================================
 * Built-in `proto` Python Module
 *
 * Exposes binary frame protocol (0xAA55 + CMD + LEN + Payload + CRC16) to Python:
 *   - proto.pack_blobs(blobs, seq=0, width=320, height=240) -> bytes
 *   - proto.send_blobs(blobs, seq=0, width=320, height=240) -> int (bytes sent)
 *   - proto.pack_line(line, seq=0, width=320, height=240) -> bytes
 *   - proto.send_line(line, seq=0, width=320, height=240) -> int (bytes sent)
 *   - proto.crc16(buf) -> int (CRC-16/CCITT-FALSE)
 * ============================================================================ */

#define PY_PROTO_MAX_BLOBS  (16U)

static uint8_t extract_blob_list(mp_obj_t list_obj, imlib_blob_t *out_blobs) {
    size_t len = 0;
    mp_obj_t *items = NULL;
    mp_obj_get_array(list_obj, &len, &items);

    if (len > PY_PROTO_MAX_BLOBS) {
        len = PY_PROTO_MAX_BLOBS;
    }

    for (size_t i = 0; i < len; ++i) {
        if (py_blob_extract(items[i], &out_blobs[i]) != 0) {
            mp_raise_TypeError(MP_ERROR_TEXT("blobs list must contain Blob objects"));
        }
    }
    return (uint8_t)len;
}

/* proto.pack_blobs(blobs, seq=0, width=320, height=240) -> bytes */
static mp_obj_t py_proto_pack_blobs(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_blobs, ARG_seq, ARG_width, ARG_height };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_blobs,  MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = mp_const_none } },
        { MP_QSTR_seq,    MP_ARG_INT,                   { .u_int = 0 } },
        { MP_QSTR_width,  MP_ARG_INT,                   { .u_int = 320 } },
        { MP_QSTR_height, MP_ARG_INT,                   { .u_int = 240 } },
    };

    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    imlib_blob_t blobs[PY_PROTO_MAX_BLOBS];
    uint8_t cnt = extract_blob_list(args[ARG_blobs].u_obj, blobs);

    uint8_t frame[PROTO_MAX_FRAME_SIZE];
    int frame_len = proto_pack_blobs(
        (uint32_t)args[ARG_seq].u_int,
        (uint16_t)args[ARG_width].u_int,
        (uint16_t)args[ARG_height].u_int,
        blobs, cnt,
        frame, sizeof(frame)
    );
    if (frame_len < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("proto_pack_blobs failed"));
    }

    return mp_obj_new_bytes(frame, (size_t)frame_len);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_proto_pack_blobs_obj, 1, py_proto_pack_blobs);

/* proto.send_blobs(blobs, seq=0, width=320, height=240) -> int (bytes sent) */
static mp_obj_t py_proto_send_blobs(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_blobs, ARG_seq, ARG_width, ARG_height };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_blobs,  MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = mp_const_none } },
        { MP_QSTR_seq,    MP_ARG_INT,                   { .u_int = 0 } },
        { MP_QSTR_width,  MP_ARG_INT,                   { .u_int = 320 } },
        { MP_QSTR_height, MP_ARG_INT,                   { .u_int = 240 } },
    };

    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    imlib_blob_t blobs[PY_PROTO_MAX_BLOBS];
    uint8_t cnt = extract_blob_list(args[ARG_blobs].u_obj, blobs);

    int frame_len = proto_uart_send_blobs(
        (uint32_t)args[ARG_seq].u_int,
        (uint16_t)args[ARG_width].u_int,
        (uint16_t)args[ARG_height].u_int,
        blobs, cnt, NULL
    );
    if (frame_len < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("proto_uart_send_blobs failed"));
    }

    return mp_obj_new_int(frame_len);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_proto_send_blobs_obj, 1, py_proto_send_blobs);

/* proto.crc16(buf) -> int */
static mp_obj_t py_proto_crc16(mp_obj_t buf_obj) {
    mp_buffer_info_t info;
    mp_get_buffer_raise(buf_obj, &info, MP_BUFFER_READ);
    uint16_t crc = proto_crc16_ccitt((const uint8_t *)info.buf, info.len);
    return mp_obj_new_int_from_uint(crc);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_proto_crc16_obj, py_proto_crc16);

static void extract_line_dict(mp_obj_t dict_obj, imlib_line_t *out) {
    out->x1        = (uint16_t)mp_obj_get_int(mp_obj_subscr(dict_obj, MP_ROM_QSTR(MP_QSTR_x1), MP_OBJ_SENTINEL));
    out->y1        = (uint16_t)mp_obj_get_int(mp_obj_subscr(dict_obj, MP_ROM_QSTR(MP_QSTR_y1), MP_OBJ_SENTINEL));
    out->x2        = (uint16_t)mp_obj_get_int(mp_obj_subscr(dict_obj, MP_ROM_QSTR(MP_QSTR_x2), MP_OBJ_SENTINEL));
    out->y2        = (uint16_t)mp_obj_get_int(mp_obj_subscr(dict_obj, MP_ROM_QSTR(MP_QSTR_y2), MP_OBJ_SENTINEL));
    out->theta     = (uint16_t)mp_obj_get_int(mp_obj_subscr(dict_obj, MP_ROM_QSTR(MP_QSTR_theta), MP_OBJ_SENTINEL));
    out->rho       = (int16_t)mp_obj_get_int(mp_obj_subscr(dict_obj, MP_ROM_QSTR(MP_QSTR_rho), MP_OBJ_SENTINEL));
    out->magnitude = (uint16_t)mp_obj_get_int(mp_obj_subscr(dict_obj, MP_ROM_QSTR(MP_QSTR_magnitude), MP_OBJ_SENTINEL));
    out->pixels    = (uint32_t)mp_obj_get_int(mp_obj_subscr(dict_obj, MP_ROM_QSTR(MP_QSTR_pixels), MP_OBJ_SENTINEL));
}

/* proto.pack_line(line_dict, seq=0, width=320, height=240) -> bytes */
static mp_obj_t py_proto_pack_line(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_line, ARG_seq, ARG_width, ARG_height };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_line,   MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = mp_const_none } },
        { MP_QSTR_seq,    MP_ARG_INT,                   { .u_int = 0 } },
        { MP_QSTR_width,  MP_ARG_INT,                   { .u_int = 320 } },
        { MP_QSTR_height, MP_ARG_INT,                   { .u_int = 240 } },
    };

    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    imlib_line_t line;
    extract_line_dict(args[ARG_line].u_obj, &line);

    uint8_t frame[PROTO_MAX_FRAME_SIZE];
    int frame_len = proto_pack_line(
        (uint32_t)args[ARG_seq].u_int,
        (uint16_t)args[ARG_width].u_int,
        (uint16_t)args[ARG_height].u_int,
        &line, frame, sizeof(frame)
    );
    if (frame_len < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("proto_pack_line failed"));
    }
    return mp_obj_new_bytes(frame, (size_t)frame_len);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_proto_pack_line_obj, 1, py_proto_pack_line);

/* proto.send_line(line_dict, seq=0, width=320, height=240) -> int */
static mp_obj_t py_proto_send_line(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_line, ARG_seq, ARG_width, ARG_height };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_line,   MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = mp_const_none } },
        { MP_QSTR_seq,    MP_ARG_INT,                   { .u_int = 0 } },
        { MP_QSTR_width,  MP_ARG_INT,                   { .u_int = 320 } },
        { MP_QSTR_height, MP_ARG_INT,                   { .u_int = 240 } },
    };

    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    imlib_line_t line;
    extract_line_dict(args[ARG_line].u_obj, &line);

    int frame_len = proto_uart_send_line(
        (uint32_t)args[ARG_seq].u_int,
        (uint16_t)args[ARG_width].u_int,
        (uint16_t)args[ARG_height].u_int,
        &line, NULL
    );
    if (frame_len < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("proto_uart_send_line failed"));
    }
    return mp_obj_new_int(frame_len);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_proto_send_line_obj, 1, py_proto_send_line);

/* Running CRC-16/CCITT-FALSE accumulator for streaming raw image frames */
static uint16_t crc16_update(uint16_t crc, const uint8_t *data, size_t len) {
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* proto.send_image(img, scale=1) -> int (bytes sent)
 * Streams raw AXI SRAM pixel bytes with 0xAA 0x55 0x20 header + CRC16-CCITT.
 * Header (13 B): [AA, 55, 20, w_lo, w_hi, h_lo, h_hi, pixfmt, 0, len0..len3] */
static mp_obj_t py_proto_send_image(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_img, ARG_scale };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_img,   MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = mp_const_none } },
        { MP_QSTR_scale, MP_ARG_INT,                   { .u_int = 1 } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    const image_t *img = py_image_get_c(args[ARG_img].u_obj);
    if (img == NULL || img->data == NULL) {
        mp_raise_TypeError(MP_ERROR_TEXT("expected Image object"));
    }

    uint32_t scale = (args[ARG_scale].u_int >= 2) ? (uint32_t)args[ARG_scale].u_int : 1U;
    uint32_t out_w = img->w / scale;
    uint32_t out_h = img->h / scale;
    if (out_w == 0U || out_h == 0U) {
        mp_raise_ValueError(MP_ERROR_TEXT("scale exceeds image dimensions"));
    }
    uint32_t bpp   = (img->pixfmt == PIXFORMAT_RGB565) ? 2U : 1U;
    uint32_t payload_bytes = out_w * out_h * bpp;
    if (scale > 1U && (out_w * bpp) > 640U) {
        mp_raise_ValueError(MP_ERROR_TEXT("scaled row exceeds 640-byte staging buffer"));
    }

    uint8_t hdr[13] = {
        0xAAU, 0x55U, PY_PROTO_CMD_IMAGE_FRAME,
        (uint8_t)(out_w & 0xFFU), (uint8_t)(out_w >> 8),
        (uint8_t)(out_h & 0xFFU), (uint8_t)(out_h >> 8),
        (uint8_t)img->pixfmt, 0U,
        (uint8_t)(payload_bytes & 0xFFU),
        (uint8_t)((payload_bytes >> 8) & 0xFFU),
        (uint8_t)((payload_bytes >> 16) & 0xFFU),
        (uint8_t)((payload_bytes >> 24) & 0xFFU),
    };

    uint16_t crc = crc16_update(0xFFFFU, hdr, sizeof(hdr));
    board_uart_write_raw(hdr, sizeof(hdr));

    if (scale == 1U) {
        crc = crc16_update(crc, img->data, payload_bytes);
        board_uart_write_raw(img->data, payload_bytes);
    } else {
        uint8_t row_buf[640U];
        for (uint32_t y = 0U; y < out_h; ++y) {
            uint32_t sy = y * scale;
            if (img->pixfmt == PIXFORMAT_RGB565) {
                const uint16_t *src = &((const uint16_t *)img->data)[sy * img->w];
                uint16_t *dst = (uint16_t *)(void *)row_buf;
                for (uint32_t x = 0U; x < out_w; ++x) {
                    dst[x] = src[x * scale];
                }
            } else {
                const uint8_t *src = &img->data[sy * img->w];
                for (uint32_t x = 0U; x < out_w; ++x) {
                    row_buf[x] = src[x * scale];
                }
            }
            uint32_t row_bytes = out_w * bpp;
            crc = crc16_update(crc, row_buf, row_bytes);
            board_uart_write_raw(row_buf, row_bytes);
        }
    }

    uint8_t tail[2] = { (uint8_t)(crc & 0xFFU), (uint8_t)(crc >> 8) };
    board_uart_write_raw(tail, 2U);
    return mp_obj_new_int_from_uint(sizeof(hdr) + payload_bytes + 2U);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_proto_send_image_obj, 1, py_proto_send_image);

/* proto.encode_jpeg(img, quality=75, scale=1) -> bytes
 * Encodes into the 112 KB .axi_reserved buffer (zero .fb_memory / heap impact). */
static mp_obj_t py_proto_encode_jpeg(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_img, ARG_quality, ARG_scale };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_img,     MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = mp_const_none } },
        { MP_QSTR_quality, MP_ARG_INT,                   { .u_int = 75 } },
        { MP_QSTR_scale,   MP_ARG_INT,                   { .u_int = 1 } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    const image_t *img = py_image_get_c(args[ARG_img].u_obj);
    if (img == NULL || img->data == NULL) {
        mp_raise_TypeError(MP_ERROR_TEXT("expected Image object"));
    }

    uint8_t *jbuf = (uint8_t *)__axi_reserved_start__;
    size_t   jcap = mem_span(__axi_reserved_start__, __axi_reserved_end__);
    size_t   jlen = 0U;
    mp_int_t sc_i = args[ARG_scale].u_int;
    if (sc_i != 1 && sc_i != 2) {
        mp_raise_ValueError(MP_ERROR_TEXT("JPEG scale must be 1 or 2"));
    }
    uint8_t  qual = (uint8_t)((args[ARG_quality].u_int < 1) ? 1 : (args[ARG_quality].u_int > 95 ? 95 : args[ARG_quality].u_int));
    uint8_t  sc   = (uint8_t)sc_i;

    int rc = imlib_jpeg_encode(img, jbuf, jcap, qual, sc, &jlen);
    if (rc != IMLIB_JPEG_OK) {
        mp_raise_ValueError(MP_ERROR_TEXT("JPEG encode failed"));
    }
    return mp_obj_new_bytes(jbuf, jlen);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_proto_encode_jpeg_obj, 1, py_proto_encode_jpeg);

/* proto.send_jpeg(img, quality=75, scale=1) -> int (bytes sent)
 * Header (13 B): [AA, 55, 21, w_lo, w_hi, h_lo, h_hi, quality, 0, len0..len3] */
static mp_obj_t py_proto_send_jpeg(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_img, ARG_quality, ARG_scale };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_img,     MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = mp_const_none } },
        { MP_QSTR_quality, MP_ARG_INT,                   { .u_int = 75 } },
        { MP_QSTR_scale,   MP_ARG_INT,                   { .u_int = 1 } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    const image_t *img = py_image_get_c(args[ARG_img].u_obj);
    if (img == NULL || img->data == NULL) {
        mp_raise_TypeError(MP_ERROR_TEXT("expected Image object"));
    }

    uint8_t *jbuf = (uint8_t *)__axi_reserved_start__;
    size_t   jcap = mem_span(__axi_reserved_start__, __axi_reserved_end__);
    size_t   jlen = 0U;
    mp_int_t sc_i = args[ARG_scale].u_int;
    if (sc_i != 1 && sc_i != 2) {
        mp_raise_ValueError(MP_ERROR_TEXT("JPEG scale must be 1 or 2"));
    }
    uint8_t  qual = (uint8_t)((args[ARG_quality].u_int < 1) ? 1 : (args[ARG_quality].u_int > 95 ? 95 : args[ARG_quality].u_int));
    uint8_t  sc   = (uint8_t)sc_i;

    int rc = imlib_jpeg_encode(img, jbuf, jcap, qual, sc, &jlen);
    if (rc != IMLIB_JPEG_OK) {
        mp_raise_ValueError(MP_ERROR_TEXT("JPEG encode failed"));
    }

    uint32_t out_w = img->w / sc;
    uint32_t out_h = img->h / sc;
    uint32_t plen  = (uint32_t)jlen;

    uint8_t hdr[13] = {
        0xAAU, 0x55U, PY_PROTO_CMD_JPEG_FRAME,
        (uint8_t)(out_w & 0xFFU), (uint8_t)(out_w >> 8),
        (uint8_t)(out_h & 0xFFU), (uint8_t)(out_h >> 8),
        qual, 0U,
        (uint8_t)(plen & 0xFFU),
        (uint8_t)((plen >> 8) & 0xFFU),
        (uint8_t)((plen >> 16) & 0xFFU),
        (uint8_t)((plen >> 24) & 0xFFU),
    };

    uint16_t crc = crc16_update(0xFFFFU, hdr, sizeof(hdr));
    crc = crc16_update(crc, jbuf, jlen);
    uint8_t tail[2] = { (uint8_t)(crc & 0xFFU), (uint8_t)(crc >> 8) };

    board_uart_write_raw(hdr, sizeof(hdr));
    board_uart_write_raw(jbuf, jlen);
    board_uart_write_raw(tail, 2U);
    return mp_obj_new_int_from_uint(sizeof(hdr) + jlen + 2U);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_proto_send_jpeg_obj, 1, py_proto_send_jpeg);

/* proto.poll_rx() -> int (0..255 byte from active USB/UART console, or -1 if empty)
 * Enables zero-overhead non-blocking stream control & clean Ctrl-C exit. */
static mp_obj_t py_proto_poll_rx(void) {
    return mp_obj_new_int(board_uart_try_getc());
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_proto_poll_rx_obj, py_proto_poll_rx);

static const mp_rom_map_elem_t proto_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),        MP_ROM_QSTR(MP_QSTR_proto) },
    { MP_ROM_QSTR(MP_QSTR_pack_blobs),      MP_ROM_PTR(&py_proto_pack_blobs_obj) },
    { MP_ROM_QSTR(MP_QSTR_send_blobs),      MP_ROM_PTR(&py_proto_send_blobs_obj) },
    { MP_ROM_QSTR(MP_QSTR_pack_line),       MP_ROM_PTR(&py_proto_pack_line_obj) },
    { MP_ROM_QSTR(MP_QSTR_send_line),       MP_ROM_PTR(&py_proto_send_line_obj) },
    { MP_ROM_QSTR(MP_QSTR_send_image),      MP_ROM_PTR(&py_proto_send_image_obj) },
    { MP_ROM_QSTR(MP_QSTR_encode_jpeg),     MP_ROM_PTR(&py_proto_encode_jpeg_obj) },
    { MP_ROM_QSTR(MP_QSTR_send_jpeg),       MP_ROM_PTR(&py_proto_send_jpeg_obj) },
    { MP_ROM_QSTR(MP_QSTR_poll_rx),         MP_ROM_PTR(&py_proto_poll_rx_obj) },
    { MP_ROM_QSTR(MP_QSTR_crc16),           MP_ROM_PTR(&py_proto_crc16_obj) },
    { MP_ROM_QSTR(MP_QSTR_CMD_HEARTBEAT),   MP_ROM_INT(PROTO_CMD_HEARTBEAT) },
    { MP_ROM_QSTR(MP_QSTR_CMD_BLOB_REPORT), MP_ROM_INT(PROTO_CMD_BLOB_REPORT) },
    { MP_ROM_QSTR(MP_QSTR_CMD_LINE_REPORT), MP_ROM_INT(PROTO_CMD_LINE_REPORT) },
    { MP_ROM_QSTR(MP_QSTR_CMD_IMAGE_FRAME), MP_ROM_INT(PY_PROTO_CMD_IMAGE_FRAME) },
    { MP_ROM_QSTR(MP_QSTR_CMD_JPEG_FRAME),  MP_ROM_INT(PY_PROTO_CMD_JPEG_FRAME) },
};
static MP_DEFINE_CONST_DICT(proto_module_globals, proto_module_globals_table);

const mp_obj_module_t proto_user_cmodule = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&proto_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_proto, proto_user_cmodule);
