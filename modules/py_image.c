#include "py_image.h"
#include "imlib.h"
#include "omv_csi.h"

#include "py/obj.h"
#include "py/runtime.h"

/* ============================================================================
 * Python Blob Object (Lightweight wrapper over imlib_blob_t)
 * ============================================================================ */

typedef struct {
    mp_obj_base_t base;
    imlib_blob_t  blob;
} py_blob_obj_t;

static void py_blob_print(const mp_print_t *print, mp_obj_t self_in, mp_print_kind_t kind) {
    (void)kind;
    const py_blob_obj_t *self = MP_OBJ_TO_PTR(self_in);
    mp_printf(print,
              "Blob(x=%u, y=%u, w=%u, h=%u, cx=%u, cy=%u, pixels=%u, code=0x%02x)",
              (unsigned)self->blob.x,
              (unsigned)self->blob.y,
              (unsigned)self->blob.w,
              (unsigned)self->blob.h,
              (unsigned)self->blob.cx,
              (unsigned)self->blob.cy,
              (unsigned)self->blob.pixels,
              (unsigned)self->blob.code);
}

static mp_obj_t py_blob_x(mp_obj_t self_in) {
    return mp_obj_new_int(((const py_blob_obj_t *)MP_OBJ_TO_PTR(self_in))->blob.x);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_blob_x_obj, py_blob_x);

static mp_obj_t py_blob_y(mp_obj_t self_in) {
    return mp_obj_new_int(((const py_blob_obj_t *)MP_OBJ_TO_PTR(self_in))->blob.y);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_blob_y_obj, py_blob_y);

static mp_obj_t py_blob_w(mp_obj_t self_in) {
    return mp_obj_new_int(((const py_blob_obj_t *)MP_OBJ_TO_PTR(self_in))->blob.w);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_blob_w_obj, py_blob_w);

static mp_obj_t py_blob_h(mp_obj_t self_in) {
    return mp_obj_new_int(((const py_blob_obj_t *)MP_OBJ_TO_PTR(self_in))->blob.h);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_blob_h_obj, py_blob_h);

static mp_obj_t py_blob_cx(mp_obj_t self_in) {
    return mp_obj_new_int(((const py_blob_obj_t *)MP_OBJ_TO_PTR(self_in))->blob.cx);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_blob_cx_obj, py_blob_cx);

static mp_obj_t py_blob_cy(mp_obj_t self_in) {
    return mp_obj_new_int(((const py_blob_obj_t *)MP_OBJ_TO_PTR(self_in))->blob.cy);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_blob_cy_obj, py_blob_cy);

static mp_obj_t py_blob_pixels(mp_obj_t self_in) {
    return mp_obj_new_int_from_uint(((const py_blob_obj_t *)MP_OBJ_TO_PTR(self_in))->blob.pixels);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_blob_pixels_obj, py_blob_pixels);

static mp_obj_t py_blob_code(mp_obj_t self_in) {
    return mp_obj_new_int(((const py_blob_obj_t *)MP_OBJ_TO_PTR(self_in))->blob.code);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_blob_code_obj, py_blob_code);

static mp_obj_t py_blob_rect(mp_obj_t self_in) {
    const py_blob_obj_t *self = MP_OBJ_TO_PTR(self_in);
    mp_obj_t items[4] = {
        mp_obj_new_int(self->blob.x),
        mp_obj_new_int(self->blob.y),
        mp_obj_new_int(self->blob.w),
        mp_obj_new_int(self->blob.h),
    };
    return mp_obj_new_tuple(4, items);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_blob_rect_obj, py_blob_rect);

static const mp_rom_map_elem_t py_blob_locals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR_x),      MP_ROM_PTR(&py_blob_x_obj) },
    { MP_ROM_QSTR(MP_QSTR_y),      MP_ROM_PTR(&py_blob_y_obj) },
    { MP_ROM_QSTR(MP_QSTR_w),      MP_ROM_PTR(&py_blob_w_obj) },
    { MP_ROM_QSTR(MP_QSTR_h),      MP_ROM_PTR(&py_blob_h_obj) },
    { MP_ROM_QSTR(MP_QSTR_cx),     MP_ROM_PTR(&py_blob_cx_obj) },
    { MP_ROM_QSTR(MP_QSTR_cy),     MP_ROM_PTR(&py_blob_cy_obj) },
    { MP_ROM_QSTR(MP_QSTR_pixels), MP_ROM_PTR(&py_blob_pixels_obj) },
    { MP_ROM_QSTR(MP_QSTR_code),   MP_ROM_PTR(&py_blob_code_obj) },
    { MP_ROM_QSTR(MP_QSTR_rect),   MP_ROM_PTR(&py_blob_rect_obj) },
};
static MP_DEFINE_CONST_DICT(py_blob_locals_dict, py_blob_locals_dict_table);

MP_DEFINE_CONST_OBJ_TYPE(
    py_blob_type,
    MP_QSTR_Blob,
    MP_TYPE_FLAG_NONE,
    print, py_blob_print,
    locals_dict, &py_blob_locals_dict
);

mp_obj_t py_blob_new_from_c(const imlib_blob_t *b) {
    py_blob_obj_t *obj = mp_obj_malloc(py_blob_obj_t, &py_blob_type);
    obj->blob = *b;
    return MP_OBJ_FROM_PTR(obj);
}

static mp_obj_t py_blob_new(const imlib_blob_t *b) {
    return py_blob_new_from_c(b);
}

int py_blob_extract(mp_obj_t obj, imlib_blob_t *out_blob) {
    if (out_blob == NULL || !mp_obj_is_type(obj, &py_blob_type)) {
        return -1;
    }
    const py_blob_obj_t *b = MP_OBJ_TO_PTR(obj);
    *out_blob = b->blob;
    return 0;
}

/* ============================================================================
 * Helpers for Parsing Threshold Lists & Optional ROI Tuples
 * ============================================================================ */

static uint8_t clamp_u8(mp_int_t v) {
    if (v < 0)   { return 0U; }
    if (v > 255) { return 255U; }
    return (uint8_t)v;
}

static int8_t clamp_i8(mp_int_t v, int8_t lo, int8_t hi) {
    if (v < (mp_int_t)lo) { return lo; }
    if (v > (mp_int_t)hi) { return hi; }
    return (int8_t)v;
}

static uint16_t clamp_u16(mp_int_t v) {
    if (v < 0)     { return 0U; }
    if (v > 65535) { return 65535U; }
    return (uint16_t)v;
}

static const imlib_roi_t *parse_optional_roi(mp_obj_t roi_obj, imlib_roi_t *storage) {
    if (roi_obj == mp_const_none) {
        return NULL;
    }
    size_t len = 0;
    mp_obj_t *items = NULL;
    mp_obj_get_array(roi_obj, &len, &items);
    if (len != 4) {
        mp_raise_ValueError(MP_ERROR_TEXT("roi must be (x, y, w, h)"));
    }
    storage->x = clamp_u16(mp_obj_get_int(items[0]));
    storage->y = clamp_u16(mp_obj_get_int(items[1]));
    storage->w = clamp_u16(mp_obj_get_int(items[2]));
    storage->h = clamp_u16(mp_obj_get_int(items[3]));
    return storage;
}

size_t py_parse_thresholds(
    pixformat_t         pixfmt,
    imlib_color_space_t color_space,
    mp_obj_t            thresh_obj,
    imlib_threshold_t  *out_thresholds
) {
    size_t num_thresh = 0;
    mp_obj_t *thresh_items = NULL;
    mp_obj_get_array(thresh_obj, &num_thresh, &thresh_items);

    if (num_thresh == 0 || num_thresh > IMLIB_MAX_THRESHOLDS) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid number of thresholds"));
    }

    for (size_t i = 0; i < num_thresh; ++i) {
        size_t tlen = 0;
        mp_obj_t *tvals = NULL;
        mp_obj_get_array(thresh_items[i], &tlen, &tvals);

        if (pixfmt == PIXFORMAT_GRAYSCALE && tlen == 2) {
            out_thresholds[i] = IMLIB_THRESH_GRAY(
                clamp_u8(mp_obj_get_int(tvals[0])),
                clamp_u8(mp_obj_get_int(tvals[1]))
            );
        } else if (pixfmt == PIXFORMAT_RGB565 && tlen == 6) {
            if (color_space == IMLIB_CS_LAB) {
                out_thresholds[i] = IMLIB_THRESH_LAB(
                    clamp_i8(mp_obj_get_int(tvals[0]), 0, 100),
                    clamp_i8(mp_obj_get_int(tvals[1]), 0, 100),
                    clamp_i8(mp_obj_get_int(tvals[2]), -128, 127),
                    clamp_i8(mp_obj_get_int(tvals[3]), -128, 127),
                    clamp_i8(mp_obj_get_int(tvals[4]), -128, 127),
                    clamp_i8(mp_obj_get_int(tvals[5]), -128, 127)
                );
            } else {
                out_thresholds[i] = IMLIB_THRESH_RGB(
                    clamp_u8(mp_obj_get_int(tvals[0])),
                    clamp_u8(mp_obj_get_int(tvals[1])),
                    clamp_u8(mp_obj_get_int(tvals[2])),
                    clamp_u8(mp_obj_get_int(tvals[3])),
                    clamp_u8(mp_obj_get_int(tvals[4])),
                    clamp_u8(mp_obj_get_int(tvals[5]))
                );
            }
        } else {
            mp_raise_ValueError(MP_ERROR_TEXT("threshold tuple length does not match pixformat"));
        }
    }
    return num_thresh;
}

static size_t parse_thresholds(
    pixformat_t pixfmt,
    mp_obj_t thresh_obj,
    imlib_threshold_t *out_thresholds
) {
    return py_parse_thresholds(pixfmt, IMLIB_CS_RGB, thresh_obj, out_thresholds);
}

static void raise_on_imlib_err(int rc) {
    if (rc == IMLIB_ERR_NOMEM) {
        mp_raise_msg(&mp_type_MemoryError, MP_ERROR_TEXT("fb_alloc out of memory"));
    } else if (rc != IMLIB_OK) {
        mp_raise_ValueError(MP_ERROR_TEXT("imlib operation failed"));
    }
}

/* ============================================================================
 * Python Image Object (Zero-copy wrapper over AXI SRAM image_t)
 * ============================================================================ */

typedef struct {
    mp_obj_base_t base;
    image_t       img;
    uint32_t      fb_gen;
    uint8_t       is_csi_fb;
} py_image_obj_t;

static inline int py_image_is_alive(const py_image_obj_t *self) {
    if (self->img.data == NULL) {
        return 0;
    }
    if (self->is_csi_fb && self->fb_gen != csi_get_fb_generation()) {
        return 0;
    }
    return 1;
}

static inline void py_image_require_valid(const py_image_obj_t *self) {
    if (!py_image_is_alive(self)) {
        mp_raise_msg(&mp_type_RuntimeError,
                     MP_ERROR_TEXT("stale Image buffer (invalidated by newer snapshot or csi reconfig)"));
    }
}

static void py_image_print(const mp_print_t *print, mp_obj_t self_in, mp_print_kind_t kind) {
    (void)kind;
    const py_image_obj_t *self = MP_OBJ_TO_PTR(self_in);
    mp_printf(print,
              "Image(w=%u, h=%u, pixfmt=%u, size=%u, ptr=0x%08x%s)",
              (unsigned)self->img.w,
              (unsigned)self->img.h,
              (unsigned)self->img.pixfmt,
              (unsigned)self->img.size,
              (unsigned)(uintptr_t)self->img.data,
              py_image_is_alive(self) ? "" : ", STALE");
}

static mp_obj_t py_image_is_valid(mp_obj_t self_in) {
    const py_image_obj_t *self = MP_OBJ_TO_PTR(self_in);
    return mp_obj_new_bool(py_image_is_alive(self));
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_image_is_valid_obj, py_image_is_valid);

static mp_obj_t py_image_width(mp_obj_t self_in) {
    return mp_obj_new_int_from_uint(((const py_image_obj_t *)MP_OBJ_TO_PTR(self_in))->img.w);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_image_width_obj, py_image_width);

static mp_obj_t py_image_height(mp_obj_t self_in) {
    return mp_obj_new_int_from_uint(((const py_image_obj_t *)MP_OBJ_TO_PTR(self_in))->img.h);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_image_height_obj, py_image_height);

static mp_obj_t py_image_size(mp_obj_t self_in) {
    return mp_obj_new_int_from_uint(((const py_image_obj_t *)MP_OBJ_TO_PTR(self_in))->img.size);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_image_size_obj, py_image_size);

static mp_obj_t py_image_format(mp_obj_t self_in) {
    return mp_obj_new_int((mp_int_t)((const py_image_obj_t *)MP_OBJ_TO_PTR(self_in))->img.pixfmt);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_image_format_obj, py_image_format);

static mp_obj_t py_image_data_addr(mp_obj_t self_in) {
    const py_image_obj_t *self = MP_OBJ_TO_PTR(self_in);
    return mp_obj_new_int_from_uint((uintptr_t)self->img.data);
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_image_data_addr_obj, py_image_data_addr);

/* img.find_blobs(thresholds, pixels_threshold=16, area_threshold=16, roi=None, lab=False) */
static mp_obj_t py_image_find_blobs(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_thresholds, ARG_pixels_threshold, ARG_area_threshold, ARG_roi, ARG_lab };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_thresholds,       MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = mp_const_none } },
        { MP_QSTR_pixels_threshold, MP_ARG_INT,                   { .u_int = 16 } },
        { MP_QSTR_area_threshold,   MP_ARG_INT,                   { .u_int = 16 } },
        { MP_QSTR_roi,              MP_ARG_OBJ,                   { .u_obj = mp_const_none } },
        { MP_QSTR_lab,              MP_ARG_BOOL,                  { .u_bool = false } },
    };

    const py_image_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    py_image_require_valid(self);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    imlib_color_space_t cs = args[ARG_lab].u_bool ? IMLIB_CS_LAB : IMLIB_CS_RGB;
    imlib_threshold_t c_thresholds[IMLIB_MAX_THRESHOLDS];
    size_t num_thresh = py_parse_thresholds(self->img.pixfmt, cs, args[ARG_thresholds].u_obj, c_thresholds);

    imlib_roi_t roi_storage;
    const imlib_roi_t *roi = parse_optional_roi(args[ARG_roi].u_obj, &roi_storage);

    uint32_t min_pixels = (args[ARG_pixels_threshold].u_int > 0)
        ? (uint32_t)args[ARG_pixels_threshold].u_int : 1U;
    uint32_t min_area   = (args[ARG_area_threshold].u_int > 0)
        ? (uint32_t)args[ARG_area_threshold].u_int : 1U;

    imlib_blob_t blobs[16];
    size_t count = 0;
    imlib_blob_stats_t stats;

    int rc = imlib_find_blobs_roi_ex(
        &self->img, c_thresholds, num_thresh, cs,
        min_pixels, min_area, roi,
        blobs, 16U, &count, &stats
    );
    raise_on_imlib_err(rc);

    mp_obj_t list = mp_obj_new_list(count, NULL);
    for (size_t i = 0; i < count; ++i) {
        mp_obj_list_store(list, MP_OBJ_NEW_SMALL_INT(i), py_blob_new(&blobs[i]));
    }
    return list;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_image_find_blobs_obj, 2, py_image_find_blobs);

/* img.get_statistics(roi=None) -> dict */
static mp_obj_t py_image_get_statistics(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_roi };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_roi, MP_ARG_OBJ, { .u_obj = mp_const_none } },
    };

    const py_image_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    py_image_require_valid(self);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    imlib_roi_t roi_storage;
    const imlib_roi_t *roi = parse_optional_roi(args[ARG_roi].u_obj, &roi_storage);

    imlib_statistics_t st;
    int rc = imlib_get_statistics(&self->img, roi, &st);
    raise_on_imlib_err(rc);

    mp_obj_t d = mp_obj_new_dict(8);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_pixels), mp_obj_new_int_from_uint(st.pixels));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_min),    mp_obj_new_int(st.min_val));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_max),    mp_obj_new_int(st.max_val));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_mean),   mp_obj_new_int(st.mean));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_median), mp_obj_new_int(st.median));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_lq),     mp_obj_new_int(st.lq));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_uq),     mp_obj_new_int(st.uq));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_otsu),   mp_obj_new_int(st.otsu_threshold));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_image_get_statistics_obj, 1, py_image_get_statistics);

/* img.binary(thresholds, invert=False, roi=None) -> self */
static mp_obj_t py_image_binary(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_thresholds, ARG_invert, ARG_roi };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_thresholds, MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = mp_const_none } },
        { MP_QSTR_invert,     MP_ARG_BOOL,                  { .u_bool = false } },
        { MP_QSTR_roi,        MP_ARG_OBJ,                   { .u_obj = mp_const_none } },
    };

    py_image_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    py_image_require_valid(self);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    imlib_threshold_t c_thresholds[IMLIB_MAX_THRESHOLDS];
    size_t num_thresh = parse_thresholds(self->img.pixfmt, args[ARG_thresholds].u_obj, c_thresholds);

    imlib_roi_t roi_storage;
    const imlib_roi_t *roi = parse_optional_roi(args[ARG_roi].u_obj, &roi_storage);

    int rc = imlib_binary(&self->img, c_thresholds, num_thresh, roi, args[ARG_invert].u_bool ? 1 : 0);
    raise_on_imlib_err(rc);
    return pos_args[0];
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_image_binary_obj, 2, py_image_binary);

/* img.erode(roi=None) / img.dilate(roi=None) -> self */
static mp_obj_t py_image_morph_common(
    size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args, int is_dilate
) {
    enum { ARG_roi };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_roi, MP_ARG_OBJ, { .u_obj = mp_const_none } },
    };

    py_image_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    py_image_require_valid(self);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    imlib_roi_t roi_storage;
    const imlib_roi_t *roi = parse_optional_roi(args[ARG_roi].u_obj, &roi_storage);

    int rc = imlib_morph_3x3(&self->img, is_dilate, roi);
    raise_on_imlib_err(rc);
    return pos_args[0];
}

static mp_obj_t py_image_erode(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    return py_image_morph_common(n_args, pos_args, kw_args, 0);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_image_erode_obj, 1, py_image_erode);

static mp_obj_t py_image_dilate(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    return py_image_morph_common(n_args, pos_args, kw_args, 1);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_image_dilate_obj, 1, py_image_dilate);

/* img.find_edges(threshold=80, roi=None) -> self */
static mp_obj_t py_image_find_edges(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_threshold, ARG_roi };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_threshold, MP_ARG_INT, { .u_int = 80 } },
        { MP_QSTR_roi,       MP_ARG_OBJ, { .u_obj = mp_const_none } },
    };

    py_image_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    py_image_require_valid(self);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    imlib_roi_t roi_storage;
    const imlib_roi_t *roi = parse_optional_roi(args[ARG_roi].u_obj, &roi_storage);

    int rc = imlib_sobel_edges(&self->img, clamp_u8(args[ARG_threshold].u_int), roi);
    raise_on_imlib_err(rc);
    return pos_args[0];
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_image_find_edges_obj, 1, py_image_find_edges);

/* img.draw_rectangle(x, y, w, h, color=0xFFFF) -> self */
static mp_obj_t py_image_draw_rectangle(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_x, ARG_y, ARG_w, ARG_h, ARG_color };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_x,     MP_ARG_REQUIRED | MP_ARG_INT, { .u_int = 0 } },
        { MP_QSTR_y,     MP_ARG_REQUIRED | MP_ARG_INT, { .u_int = 0 } },
        { MP_QSTR_w,     MP_ARG_REQUIRED | MP_ARG_INT, { .u_int = 0 } },
        { MP_QSTR_h,     MP_ARG_REQUIRED | MP_ARG_INT, { .u_int = 0 } },
        { MP_QSTR_color, MP_ARG_INT,                   { .u_int = 0xFFFF } },
    };

    py_image_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    py_image_require_valid(self);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    int rc = imlib_draw_rectangle(
        &self->img,
        clamp_u16(args[ARG_x].u_int),
        clamp_u16(args[ARG_y].u_int),
        clamp_u16(args[ARG_w].u_int),
        clamp_u16(args[ARG_h].u_int),
        clamp_u16(args[ARG_color].u_int)
    );
    raise_on_imlib_err(rc);
    return pos_args[0];
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_image_draw_rectangle_obj, 5, py_image_draw_rectangle);

/* img.draw_cross(cx, cy, size=5, color=0xFFFF) -> self */
static mp_obj_t py_image_draw_cross(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_cx, ARG_cy, ARG_size, ARG_color };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_cx,    MP_ARG_REQUIRED | MP_ARG_INT, { .u_int = 0 } },
        { MP_QSTR_cy,    MP_ARG_REQUIRED | MP_ARG_INT, { .u_int = 0 } },
        { MP_QSTR_size,  MP_ARG_INT,                   { .u_int = 5 } },
        { MP_QSTR_color, MP_ARG_INT,                   { .u_int = 0xFFFF } },
    };

    py_image_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    py_image_require_valid(self);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    int rc = imlib_draw_cross(
        &self->img,
        clamp_u16(args[ARG_cx].u_int),
        clamp_u16(args[ARG_cy].u_int),
        clamp_u16(args[ARG_size].u_int),
        clamp_u16(args[ARG_color].u_int)
    );
    raise_on_imlib_err(rc);
    return pos_args[0];
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_image_draw_cross_obj, 3, py_image_draw_cross);

/* img.median(roi=None) -> self */
static mp_obj_t py_image_median(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_roi };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_roi, MP_ARG_OBJ, { .u_obj = mp_const_none } },
    };

    py_image_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    py_image_require_valid(self);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    imlib_roi_t roi_storage;
    const imlib_roi_t *roi = parse_optional_roi(args[ARG_roi].u_obj, &roi_storage);

    int rc = imlib_median_3x3(&self->img, roi);
    raise_on_imlib_err(rc);
    return pos_args[0];
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_image_median_obj, 1, py_image_median);

/* img.get_regression(thresholds, roi=None) -> dict or None */
static mp_obj_t py_image_get_regression(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_thresholds, ARG_roi };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_thresholds, MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = mp_const_none } },
        { MP_QSTR_roi,        MP_ARG_OBJ,                   { .u_obj = mp_const_none } },
    };

    const py_image_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    py_image_require_valid(self);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    imlib_threshold_t c_thresholds[IMLIB_MAX_THRESHOLDS];
    size_t num_thresh = parse_thresholds(self->img.pixfmt, args[ARG_thresholds].u_obj, c_thresholds);

    imlib_roi_t roi_storage;
    const imlib_roi_t *roi = parse_optional_roi(args[ARG_roi].u_obj, &roi_storage);

    imlib_line_t line;
    int rc = imlib_get_regression(&self->img, c_thresholds, num_thresh, roi, &line);
    raise_on_imlib_err(rc);

    if (line.pixels == 0U) {
        return mp_const_none;
    }

    mp_obj_t d = mp_obj_new_dict(8);
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_x1),        mp_obj_new_int(line.x1));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_y1),        mp_obj_new_int(line.y1));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_x2),        mp_obj_new_int(line.x2));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_y2),        mp_obj_new_int(line.y2));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_theta),     mp_obj_new_int(line.theta));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_rho),       mp_obj_new_int(line.rho));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_magnitude), mp_obj_new_int(line.magnitude));
    mp_obj_dict_store(d, MP_ROM_QSTR(MP_QSTR_pixels),    mp_obj_new_int_from_uint(line.pixels));
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_image_get_regression_obj, 2, py_image_get_regression);

/* img.fused_find_blobs(thresholds, pixels_threshold=16, area_threshold=16,
 *                      roi=None, morph=0, denoise=False, lens_k1=0.0, lab=False) -> list[Blob] */
static mp_obj_t py_image_fused_find_blobs(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum {
        ARG_thresholds,
        ARG_pixels_threshold,
        ARG_area_threshold,
        ARG_roi,
        ARG_morph,
        ARG_denoise,
        ARG_lens_k1,
        ARG_lab,
    };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_thresholds,       MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = mp_const_none } },
        { MP_QSTR_pixels_threshold, MP_ARG_INT,                   { .u_int = 16 } },
        { MP_QSTR_area_threshold,   MP_ARG_INT,                   { .u_int = 16 } },
        { MP_QSTR_roi,              MP_ARG_OBJ,                   { .u_obj = mp_const_none } },
        { MP_QSTR_morph,            MP_ARG_INT,                   { .u_int = IMLIB_MORPH_NONE } },
        { MP_QSTR_denoise,          MP_ARG_BOOL,                  { .u_bool = false } },
        { MP_QSTR_lens_k1,          MP_ARG_OBJ,                   { .u_obj = mp_const_none } },
        { MP_QSTR_lab,              MP_ARG_BOOL,                  { .u_bool = false } },
    };

    const py_image_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    py_image_require_valid(self);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    imlib_color_space_t cs = args[ARG_lab].u_bool ? IMLIB_CS_LAB : IMLIB_CS_RGB;
    imlib_threshold_t c_thresholds[IMLIB_MAX_THRESHOLDS];
    size_t num_thresh = py_parse_thresholds(self->img.pixfmt, cs, args[ARG_thresholds].u_obj, c_thresholds);

    imlib_roi_t roi_storage;
    const imlib_roi_t *roi = parse_optional_roi(args[ARG_roi].u_obj, &roi_storage);

    imlib_pipeline_cfg_t cfg;
    cfg.lens_k1     = (args[ARG_lens_k1].u_obj == mp_const_none)
                        ? 0.0f : (float)mp_obj_get_float(args[ARG_lens_k1].u_obj);
    cfg.denoise_3x3 = args[ARG_denoise].u_bool ? 1U : 0U;
    cfg.morph_op    = (imlib_morph_op_t)args[ARG_morph].u_int;
    cfg.min_pixels  = (args[ARG_pixels_threshold].u_int > 0)
                        ? (uint32_t)args[ARG_pixels_threshold].u_int : 1U;
    cfg.min_area    = (args[ARG_area_threshold].u_int > 0)
                        ? (uint32_t)args[ARG_area_threshold].u_int : 1U;
    cfg.color_space = cs;

    imlib_blob_t blobs[16];
    size_t count = 0;
    imlib_blob_stats_t stats;

    int rc = imlib_fused_find_blobs(
        &self->img, c_thresholds, num_thresh,
        roi, &cfg, blobs, 16U, &count, &stats
    );
    raise_on_imlib_err(rc);

    mp_obj_t list = mp_obj_new_list(count, NULL);
    for (size_t i = 0; i < count; ++i) {
        mp_obj_list_store(list, MP_OBJ_NEW_SMALL_INT(i), py_blob_new(&blobs[i]));
    }
    return list;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_image_fused_find_blobs_obj, 2, py_image_fused_find_blobs);

static const mp_rom_map_elem_t py_image_locals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR_width),            MP_ROM_PTR(&py_image_width_obj) },
    { MP_ROM_QSTR(MP_QSTR_height),           MP_ROM_PTR(&py_image_height_obj) },
    { MP_ROM_QSTR(MP_QSTR_size),             MP_ROM_PTR(&py_image_size_obj) },
    { MP_ROM_QSTR(MP_QSTR_format),           MP_ROM_PTR(&py_image_format_obj) },
    { MP_ROM_QSTR(MP_QSTR_data_addr),        MP_ROM_PTR(&py_image_data_addr_obj) },
    { MP_ROM_QSTR(MP_QSTR_is_valid),         MP_ROM_PTR(&py_image_is_valid_obj) },
    { MP_ROM_QSTR(MP_QSTR_find_blobs),       MP_ROM_PTR(&py_image_find_blobs_obj) },
    { MP_ROM_QSTR(MP_QSTR_fused_find_blobs), MP_ROM_PTR(&py_image_fused_find_blobs_obj) },
    { MP_ROM_QSTR(MP_QSTR_get_statistics),   MP_ROM_PTR(&py_image_get_statistics_obj) },
    { MP_ROM_QSTR(MP_QSTR_get_regression),   MP_ROM_PTR(&py_image_get_regression_obj) },
    { MP_ROM_QSTR(MP_QSTR_binary),           MP_ROM_PTR(&py_image_binary_obj) },
    { MP_ROM_QSTR(MP_QSTR_median),           MP_ROM_PTR(&py_image_median_obj) },
    { MP_ROM_QSTR(MP_QSTR_erode),            MP_ROM_PTR(&py_image_erode_obj) },
    { MP_ROM_QSTR(MP_QSTR_dilate),           MP_ROM_PTR(&py_image_dilate_obj) },
    { MP_ROM_QSTR(MP_QSTR_find_edges),       MP_ROM_PTR(&py_image_find_edges_obj) },
    { MP_ROM_QSTR(MP_QSTR_draw_rectangle),   MP_ROM_PTR(&py_image_draw_rectangle_obj) },
    { MP_ROM_QSTR(MP_QSTR_draw_cross),       MP_ROM_PTR(&py_image_draw_cross_obj) },
};
static MP_DEFINE_CONST_DICT(py_image_locals_dict, py_image_locals_dict_table);

MP_DEFINE_CONST_OBJ_TYPE(
    py_image_type,
    MP_QSTR_Image,
    MP_TYPE_FLAG_NONE,
    print, py_image_print,
    locals_dict, &py_image_locals_dict
);

mp_obj_t py_image_new(const image_t *img) {
    /* Only the tiny Image wrapper lives in D2 GC heap; pixel data stays
     * zero-copy in AXI SRAM (_fb_base .. _fb_end). */
    py_image_obj_t *obj = mp_obj_malloc(py_image_obj_t, &py_image_type);
    obj->img       = *img;
    obj->fb_gen    = 0U;
    obj->is_csi_fb = 0U;
    return MP_OBJ_FROM_PTR(obj);
}

mp_obj_t py_image_new_csi(const image_t *img, uint32_t fb_gen) {
    py_image_obj_t *obj = mp_obj_malloc(py_image_obj_t, &py_image_type);
    obj->img       = *img;
    obj->fb_gen    = fb_gen;
    obj->is_csi_fb = 1U;
    return MP_OBJ_FROM_PTR(obj);
}

const image_t *py_image_get_c(mp_obj_t obj) {
    if (!mp_obj_is_type(obj, &py_image_type)) {
        return NULL;
    }
    const py_image_obj_t *self = MP_OBJ_TO_PTR(obj);
    py_image_require_valid(self);
    return &self->img;
}

/* ============================================================================
 * Built-in `image` Module Registration
 * ============================================================================ */

static const mp_rom_map_elem_t image_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),    MP_ROM_QSTR(MP_QSTR_image) },
    { MP_ROM_QSTR(MP_QSTR_Image),       MP_ROM_PTR(&py_image_type) },
    { MP_ROM_QSTR(MP_QSTR_Blob),        MP_ROM_PTR(&py_blob_type) },
    { MP_ROM_QSTR(MP_QSTR_GRAYSCALE),   MP_ROM_INT(PIXFORMAT_GRAYSCALE) },
    { MP_ROM_QSTR(MP_QSTR_RGB565),      MP_ROM_INT(PIXFORMAT_RGB565) },
    { MP_ROM_QSTR(MP_QSTR_MORPH_NONE),  MP_ROM_INT(IMLIB_MORPH_NONE) },
    { MP_ROM_QSTR(MP_QSTR_MORPH_ERODE), MP_ROM_INT(IMLIB_MORPH_ERODE) },
    { MP_ROM_QSTR(MP_QSTR_MORPH_DILATE),MP_ROM_INT(IMLIB_MORPH_DILATE) },
    { MP_ROM_QSTR(MP_QSTR_MORPH_OPEN),  MP_ROM_INT(IMLIB_MORPH_OPEN) },
};
static MP_DEFINE_CONST_DICT(image_module_globals, image_module_globals_table);

const mp_obj_module_t image_user_cmodule = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&image_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_image, image_user_cmodule);
