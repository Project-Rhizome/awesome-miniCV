#include "py_image.h"
#include "board.h"
#include "omv_csi.h"

#include "py/mperrno.h"
#include "py/obj.h"
#include "py/runtime.h"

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
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_csi_deinit_obj, py_csi_deinit);

static mp_obj_t py_csi_set_pixformat(mp_obj_t fmt_obj) {
    mp_int_t fmt = mp_obj_get_int(fmt_obj);
    int rc = csi_set_pixformat((pixformat_t)fmt);
    if (rc != CSI_OK) {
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
        timeout_ms = (t > 0) ? (uint32_t)t : 0U;
    }

    image_t img;
    int rc = csi_snapshot(&img, timeout_ms);
    if (rc == CSI_ERR_TIMEOUT) {
        mp_raise_OSError(MP_ETIMEDOUT);
    } else if (rc != CSI_OK) {
        mp_raise_OSError(MP_EIO);
    }

    /* Zero-copy: Image wraps img.data pointer straight inside AXI SRAM */
    return py_image_new(&img);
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

static const mp_rom_map_elem_t csi_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),      MP_ROM_QSTR(MP_QSTR_csi) },
    { MP_ROM_QSTR(MP_QSTR_init),          MP_ROM_PTR(&py_csi_init_obj) },
    { MP_ROM_QSTR(MP_QSTR_deinit),        MP_ROM_PTR(&py_csi_deinit_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_pixformat), MP_ROM_PTR(&py_csi_set_pixformat_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_framesize), MP_ROM_PTR(&py_csi_set_framesize_obj) },
    { MP_ROM_QSTR(MP_QSTR_snapshot),      MP_ROM_PTR(&py_csi_snapshot_obj) },
    { MP_ROM_QSTR(MP_QSTR_frame_seq),     MP_ROM_PTR(&py_csi_frame_seq_obj) },
    { MP_ROM_QSTR(MP_QSTR_dfu),           MP_ROM_PTR(&py_csi_dfu_obj) },

    /* Pixel format & framesize constants */
    { MP_ROM_QSTR(MP_QSTR_GRAYSCALE),     MP_ROM_INT(PIXFORMAT_GRAYSCALE) },
    { MP_ROM_QSTR(MP_QSTR_RGB565),        MP_ROM_INT(PIXFORMAT_RGB565) },
    { MP_ROM_QSTR(MP_QSTR_QQQVGA),        MP_ROM_INT(FRAMESIZE_QQQVGA) },
    { MP_ROM_QSTR(MP_QSTR_QQVGA),         MP_ROM_INT(FRAMESIZE_QQVGA) },
    { MP_ROM_QSTR(MP_QSTR_QVGA),          MP_ROM_INT(FRAMESIZE_QVGA) },
    { MP_ROM_QSTR(MP_QSTR_VGA),           MP_ROM_INT(FRAMESIZE_VGA) },
};
static MP_DEFINE_CONST_DICT(csi_module_globals, csi_module_globals_table);

const mp_obj_module_t csi_user_cmodule = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&csi_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_csi, csi_user_cmodule);
