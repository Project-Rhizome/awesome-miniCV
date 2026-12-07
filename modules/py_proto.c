#include "minorcv_proto.h"
#include "py_image.h"

#include "py/obj.h"
#include "py/runtime.h"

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

#define PY_PROTO_MAX_BLOBS  (12U)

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

static const mp_rom_map_elem_t proto_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),        MP_ROM_QSTR(MP_QSTR_proto) },
    { MP_ROM_QSTR(MP_QSTR_pack_blobs),      MP_ROM_PTR(&py_proto_pack_blobs_obj) },
    { MP_ROM_QSTR(MP_QSTR_send_blobs),      MP_ROM_PTR(&py_proto_send_blobs_obj) },
    { MP_ROM_QSTR(MP_QSTR_pack_line),       MP_ROM_PTR(&py_proto_pack_line_obj) },
    { MP_ROM_QSTR(MP_QSTR_send_line),       MP_ROM_PTR(&py_proto_send_line_obj) },
    { MP_ROM_QSTR(MP_QSTR_crc16),           MP_ROM_PTR(&py_proto_crc16_obj) },
    { MP_ROM_QSTR(MP_QSTR_CMD_HEARTBEAT),   MP_ROM_INT(PROTO_CMD_HEARTBEAT) },
    { MP_ROM_QSTR(MP_QSTR_CMD_BLOB_REPORT), MP_ROM_INT(PROTO_CMD_BLOB_REPORT) },
    { MP_ROM_QSTR(MP_QSTR_CMD_LINE_REPORT), MP_ROM_INT(PROTO_CMD_LINE_REPORT) },
};
static MP_DEFINE_CONST_DICT(proto_module_globals, proto_module_globals_table);

const mp_obj_module_t proto_user_cmodule = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&proto_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_proto, proto_user_cmodule);
