#include "py_image.h"
#include "board.h"
#include "omv_csi.h"

#include "py/mperrno.h"
#include "py/obj.h"
#include "py/runtime.h"

#include <string.h>

static csi_stream_stats_t s_last_stream_stats;

/* ============================================================================
 * Built-in `csi` Python Module
 *
 * Exposes minimal hardware-independent camera capture API to MicroPython:
 *   - csi.init()
 *   - csi.deinit()
 *   - csi.set_pixformat(fmt)
 *   - csi.set_framesize(fs)
 *   - csi.snapshot([timeout_ms=500]) -> zero-copy Image object
 *   - csi.frame_seq() -> int
 * ============================================================================ */

static mp_obj_t py_csi_init(void) {
    int rc = csi_init();
    if (rc != CSI_OK) {
        mp_raise_OSError(MP_EIO);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_csi_init_obj, py_csi_init);

static mp_obj_t py_csi_deinit(void) {
    csi_deinit();
    memset(&s_last_stream_stats, 0, sizeof(s_last_stream_stats));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_csi_deinit_obj, py_csi_deinit);

static mp_obj_t py_csi_set_pixformat(mp_obj_t fmt_obj) {
    mp_int_t fmt = mp_obj_get_int(fmt_obj);
    int rc = csi_set_pixformat((pixformat_t)fmt);
    if (rc == CSI_ERR_NOMEM) {
        mp_raise_msg(&mp_type_MemoryError, MP_ERROR_TEXT("insufficient AXI SRAM for pixformat+framesize"));
    } else if (rc == CSI_ERR_NOT_READY) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("CSI not initialized"));
    } else if (rc != CSI_OK) {
        mp_raise_ValueError(MP_ERROR_TEXT("unsupported pixformat"));
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_csi_set_pixformat_obj, py_csi_set_pixformat);

static mp_obj_t py_csi_set_framesize(mp_obj_t fs_obj) {
    mp_int_t fs = mp_obj_get_int(fs_obj);
    int rc = csi_set_framesize((framesize_t)fs);
    if (rc == CSI_ERR_NOMEM) {
        mp_raise_msg(&mp_type_MemoryError, MP_ERROR_TEXT("insufficient AXI SRAM for framesize"));
    } else if (rc == CSI_ERR_NOT_READY) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("CSI not initialized"));
    } else if (rc != CSI_OK) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid framesize"));
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_csi_set_framesize_obj, py_csi_set_framesize);

static mp_obj_t py_csi_snapshot(size_t n_args, const mp_obj_t *args) {
    uint32_t timeout_ms = 500U;
    if (n_args >= 1) {
        mp_int_t t = mp_obj_get_int(args[0]);
        if (t < 0) {
            mp_raise_ValueError(MP_ERROR_TEXT("timeout must be >= 0"));
        }
        timeout_ms = (uint32_t)t;
    }

    image_t img;
    int rc = csi_snapshot(&img, timeout_ms);
    if (rc == CSI_ERR_TIMEOUT) {
        mp_raise_OSError(MP_ETIMEDOUT);
    } else if (rc != CSI_OK) {
        mp_raise_OSError(MP_EIO);
    }

    /* Zero-copy: Image wraps img.data pointer straight inside AXI SRAM,
     * tagged with current CSI framebuffer generation to guard against stale use. */
    return py_image_new_csi(&img, csi_get_fb_generation());
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(py_csi_snapshot_obj, 0, 1, py_csi_snapshot);

static mp_obj_t py_csi_frame_seq(void) {
    return mp_obj_new_int_from_uint(csi_get_frame_seq());
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_csi_frame_seq_obj, py_csi_frame_seq);

/* csi.dfu() -> reboot into STM32H743 factory ROM USB DFU bootloader */
static mp_obj_t py_csi_dfu(void) {
    board_enter_dfu();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_csi_dfu_obj, py_csi_dfu);

/* csi.reg_read(reg) -> 16-bit int */
static mp_obj_t py_csi_reg_read(mp_obj_t reg_obj) {
    uint16_t val = 0U;
    int rc = csi_reg_read16((uint16_t)mp_obj_get_int(reg_obj), &val);
    if (rc != CSI_OK) {
        mp_raise_OSError(MP_EIO);
    }
    return mp_obj_new_int_from_uint(val);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_csi_reg_read_obj, py_csi_reg_read);

/* csi.reg_write(reg, val, bits=16) */
static mp_obj_t py_csi_reg_write(size_t n_args, const mp_obj_t *args) {
    uint16_t reg = (uint16_t)mp_obj_get_int(args[0]);
    uint16_t val = (uint16_t)mp_obj_get_int(args[1]);
    mp_int_t bits_i = (n_args >= 3) ? mp_obj_get_int(args[2]) : 16;
    if (bits_i != 8 && bits_i != 16) {
        mp_raise_ValueError(MP_ERROR_TEXT("bits must be 8 or 16"));
    }
    if (csi_reg_write(reg, val, (uint8_t)bits_i) != CSI_OK) {
        mp_raise_OSError(MP_EIO);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(py_csi_reg_write_obj, 2, 3, py_csi_reg_write);

/* csi.apply_config() -> trigger MT9M114 config-change */
static mp_obj_t py_csi_apply_config(void) {
    if (csi_apply_config() != CSI_OK) {
        mp_raise_OSError(MP_ETIMEDOUT);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_csi_apply_config_obj, py_csi_apply_config);

/* csi.set_auto_exposure(enable, exposure_us=-1) */
static mp_obj_t py_csi_set_auto_exposure(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_enable, ARG_exposure_us };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_enable,      MP_ARG_REQUIRED | MP_ARG_BOOL, { .u_bool = true } },
        { MP_QSTR_exposure_us, MP_ARG_INT,                    { .u_int = -1 } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    if (csi_set_auto_exposure(args[ARG_enable].u_bool ? 1 : 0, (int32_t)args[ARG_exposure_us].u_int) != CSI_OK) {
        mp_raise_OSError(MP_EIO);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_csi_set_auto_exposure_obj, 1, py_csi_set_auto_exposure);

/* csi.set_auto_gain(enable, gain_db=-1) */
static mp_obj_t py_csi_set_auto_gain(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_enable, ARG_gain_db };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_enable,  MP_ARG_REQUIRED | MP_ARG_BOOL, { .u_bool = true } },
        { MP_QSTR_gain_db, MP_ARG_INT,                    { .u_int = -1 } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    if (csi_set_auto_gain(args[ARG_enable].u_bool ? 1 : 0, (int32_t)args[ARG_gain_db].u_int) != CSI_OK) {
        mp_raise_OSError(MP_EIO);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_csi_set_auto_gain_obj, 1, py_csi_set_auto_gain);

/* csi.set_auto_whitebal(enable) */
static mp_obj_t py_csi_set_auto_whitebal(mp_obj_t enable_obj) {
    if (csi_set_auto_whitebal(mp_obj_is_true(enable_obj) ? 1 : 0) != CSI_OK) {
        mp_raise_OSError(MP_EIO);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_csi_set_auto_whitebal_obj, py_csi_set_auto_whitebal);

/* csi.stream_find_blobs(thresholds, pixformat=csi.RGB565, framesize=csi.QVGA,
 *                       morph=0, lab=False, pixels_threshold=16, area_threshold=16,
 *                       timeout=1000) -> list[Blob] */
static mp_obj_t py_csi_stream_find_blobs(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum {
        ARG_thresholds,
        ARG_pixformat,
        ARG_framesize,
        ARG_morph,
        ARG_lab,
        ARG_pixels_threshold,
        ARG_area_threshold,
        ARG_timeout,
    };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_thresholds,       MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = mp_const_none } },
        { MP_QSTR_pixformat,        MP_ARG_INT,                   { .u_int = PIXFORMAT_RGB565 } },
        { MP_QSTR_framesize,        MP_ARG_INT,                   { .u_int = FRAMESIZE_QVGA } },
        { MP_QSTR_morph,            MP_ARG_INT,                   { .u_int = IMLIB_MORPH_NONE } },
        { MP_QSTR_lab,              MP_ARG_BOOL,                  { .u_bool = false } },
        { MP_QSTR_pixels_threshold, MP_ARG_INT,                   { .u_int = 16 } },
        { MP_QSTR_area_threshold,   MP_ARG_INT,                   { .u_int = 16 } },
        { MP_QSTR_timeout,          MP_ARG_INT,                   { .u_int = 1000 } },
    };

    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    pixformat_t pixfmt    = (pixformat_t)args[ARG_pixformat].u_int;
    framesize_t framesize = (framesize_t)args[ARG_framesize].u_int;
    imlib_color_space_t cs = args[ARG_lab].u_bool ? IMLIB_CS_LAB : IMLIB_CS_RGB;

    imlib_threshold_t c_thresholds[IMLIB_MAX_THRESHOLDS];
    size_t num_thresh = py_parse_thresholds(pixfmt, cs, args[ARG_thresholds].u_obj, c_thresholds);

    uint32_t min_pixels = (args[ARG_pixels_threshold].u_int > 0)
        ? (uint32_t)args[ARG_pixels_threshold].u_int : 1U;
    uint32_t min_area   = (args[ARG_area_threshold].u_int > 0)
        ? (uint32_t)args[ARG_area_threshold].u_int : 1U;
    uint32_t timeout_ms = (args[ARG_timeout].u_int > 0)
        ? (uint32_t)args[ARG_timeout].u_int : 1000U;

    imlib_blob_t blobs[16];
    size_t count = 0U;
    int rc = csi_stream_find_blobs(
        pixfmt, framesize, c_thresholds, num_thresh, cs,
        (imlib_morph_op_t)args[ARG_morph].u_int,
        min_pixels, min_area,
        blobs, 16U, &count, &s_last_stream_stats, timeout_ms
    );
    if (rc == CSI_ERR_TIMEOUT) {
        mp_raise_OSError(MP_ETIMEDOUT);
    } else if (rc == CSI_ERR_NOMEM) {
        mp_raise_msg(&mp_type_MemoryError, MP_ERROR_TEXT("stream alloc failed"));
    } else if (rc == CSI_ERR_UNSUPPORTED) {
        mp_raise_ValueError(MP_ERROR_TEXT("unsupported stream mode option (MORPH_OPEN unsupported)"));
    } else if (rc == CSI_ERR_INVALID) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid stream_find_blobs argument"));
    } else if (rc != CSI_OK) {
        mp_raise_OSError(MP_EIO);
    }

    mp_obj_t list = mp_obj_new_list(count, NULL);
    for (size_t i = 0U; i < count; ++i) {
        mp_obj_list_store(list, MP_OBJ_NEW_SMALL_INT(i), py_blob_new_from_c(&blobs[i]));
    }
    return list;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_csi_stream_find_blobs_obj, 1, py_csi_stream_find_blobs);

/* csi.stream_find_peak(min_luma=180, framesize=csi.HD, pixformat=csi.GRAYSCALE, timeout=1000)
 * -> dict {'x', 'y', 'peak_x', 'peak_y', 'peak', 'pixels'} or None */
static mp_obj_t py_csi_stream_find_peak(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_min_luma, ARG_framesize, ARG_pixformat, ARG_timeout };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_min_luma,  MP_ARG_INT, { .u_int = 180 } },
        { MP_QSTR_framesize, MP_ARG_INT, { .u_int = FRAMESIZE_HD } },
        { MP_QSTR_pixformat, MP_ARG_INT, { .u_int = PIXFORMAT_GRAYSCALE } },
        { MP_QSTR_timeout,   MP_ARG_INT, { .u_int = 1000 } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    mp_int_t luma = args[ARG_min_luma].u_int;
    if (luma < 0) { luma = 0; }
    if (luma > 255) { luma = 255; }
    uint32_t timeout_ms = (args[ARG_timeout].u_int > 0) ? (uint32_t)args[ARG_timeout].u_int : 1000U;

    csi_peak_t pk;
    int rc = csi_stream_find_peak(
        (pixformat_t)args[ARG_pixformat].u_int,
        (framesize_t)args[ARG_framesize].u_int,
        (uint8_t)luma,
        &pk,
        &s_last_stream_stats,
        timeout_ms
    );
    if (rc == CSI_ERR_TIMEOUT) {
        mp_raise_OSError(MP_ETIMEDOUT);
    } else if (rc == CSI_ERR_NOMEM) {
        mp_raise_msg(&mp_type_MemoryError, MP_ERROR_TEXT("stream peak alloc failed"));
    } else if (rc == CSI_ERR_INVALID || rc == CSI_ERR_UNSUPPORTED) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid stream_find_peak argument"));
    } else if (rc != CSI_OK) {
        mp_raise_OSError(MP_EIO);
    }

    if (!pk.found) {
        return mp_const_none;
    }

    mp_obj_t d = mp_obj_new_dict(6);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_x),      mp_obj_new_float(pk.cx));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_y),      mp_obj_new_float(pk.cy));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_peak_x), mp_obj_new_int_from_uint(pk.peak_x));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_peak_y), mp_obj_new_int_from_uint(pk.peak_y));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_peak),   mp_obj_new_int_from_uint(pk.peak_val));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_pixels), mp_obj_new_int_from_uint(pk.pixels));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_csi_stream_find_peak_obj, 0, py_csi_stream_find_peak);

static mp_obj_t py_csi_stream_stats(void) {
    mp_obj_t d = mp_obj_new_dict(8);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_w),              mp_obj_new_int_from_uint(s_last_stream_stats.w));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_h),              mp_obj_new_int_from_uint(s_last_stream_stats.h));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_strip_lines),    mp_obj_new_int_from_uint(s_last_stream_stats.strip_lines));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_strip_ram_bytes),mp_obj_new_int_from_uint(s_last_stream_stats.strip_ram_bytes));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_total_us),       mp_obj_new_int_from_uint(s_last_stream_stats.total_us));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_post_frame_us),  mp_obj_new_int_from_uint(s_last_stream_stats.post_frame_us));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_overruns),       mp_obj_new_int_from_uint(s_last_stream_stats.overruns));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_labels_overflow),mp_obj_new_int_from_uint(s_last_stream_stats.labels_overflow));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_csi_stream_stats_obj, py_csi_stream_stats);

static const mp_rom_map_elem_t csi_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),           MP_ROM_QSTR(MP_QSTR_csi) },
    { MP_ROM_QSTR(MP_QSTR_init),               MP_ROM_PTR(&py_csi_init_obj) },
    { MP_ROM_QSTR(MP_QSTR_deinit),             MP_ROM_PTR(&py_csi_deinit_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_pixformat),      MP_ROM_PTR(&py_csi_set_pixformat_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_framesize),      MP_ROM_PTR(&py_csi_set_framesize_obj) },
    { MP_ROM_QSTR(MP_QSTR_snapshot),           MP_ROM_PTR(&py_csi_snapshot_obj) },
    { MP_ROM_QSTR(MP_QSTR_stream_find_blobs),  MP_ROM_PTR(&py_csi_stream_find_blobs_obj) },
    { MP_ROM_QSTR(MP_QSTR_stream_find_peak),   MP_ROM_PTR(&py_csi_stream_find_peak_obj) },
    { MP_ROM_QSTR(MP_QSTR_stream_stats),       MP_ROM_PTR(&py_csi_stream_stats_obj) },
    { MP_ROM_QSTR(MP_QSTR_frame_seq),          MP_ROM_PTR(&py_csi_frame_seq_obj) },
    { MP_ROM_QSTR(MP_QSTR_dfu),                MP_ROM_PTR(&py_csi_dfu_obj) },
    { MP_ROM_QSTR(MP_QSTR_reg_read),           MP_ROM_PTR(&py_csi_reg_read_obj) },
    { MP_ROM_QSTR(MP_QSTR_reg_write),          MP_ROM_PTR(&py_csi_reg_write_obj) },
    { MP_ROM_QSTR(MP_QSTR_apply_config),       MP_ROM_PTR(&py_csi_apply_config_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_auto_exposure),  MP_ROM_PTR(&py_csi_set_auto_exposure_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_auto_gain),      MP_ROM_PTR(&py_csi_set_auto_gain_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_auto_whitebal),  MP_ROM_PTR(&py_csi_set_auto_whitebal_obj) },

    /* Pixel format & framesize constants */
    { MP_ROM_QSTR(MP_QSTR_GRAYSCALE),          MP_ROM_INT(PIXFORMAT_GRAYSCALE) },
    { MP_ROM_QSTR(MP_QSTR_RGB565),             MP_ROM_INT(PIXFORMAT_RGB565) },
    { MP_ROM_QSTR(MP_QSTR_QQQVGA),             MP_ROM_INT(FRAMESIZE_QQQVGA) },
    { MP_ROM_QSTR(MP_QSTR_QQVGA),              MP_ROM_INT(FRAMESIZE_QQVGA) },
    { MP_ROM_QSTR(MP_QSTR_QVGA),               MP_ROM_INT(FRAMESIZE_QVGA) },
    { MP_ROM_QSTR(MP_QSTR_VGA),                MP_ROM_INT(FRAMESIZE_VGA) },
    { MP_ROM_QSTR(MP_QSTR_HD),                 MP_ROM_INT(FRAMESIZE_HD) },
    { MP_ROM_QSTR(MP_QSTR_HD960),              MP_ROM_INT(FRAMESIZE_960P) },
};
static MP_DEFINE_CONST_DICT(csi_module_globals, csi_module_globals_table);

const mp_obj_module_t csi_user_cmodule = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&csi_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_csi, csi_user_cmodule);
