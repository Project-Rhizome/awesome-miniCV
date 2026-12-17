#include "lcd.h"
#include "py_image.h"

#include "py/obj.h"
#include "py/runtime.h"

/* ============================================================================
 * Built-in `lcd` Python Module (OpenMV4 H7 R2 1.8" SPI2 ST7735 LCD Shield)
 *
 *   - lcd.init(rotation=1, bgr=False)
 *   - lcd.deinit()
 *   - lcd.backlight(on)
 *   - lcd.fill(color=0)
 *   - lcd.display(img)
 *   - lcd.width() / lcd.height()
 * ============================================================================ */

static mp_obj_t py_lcd_init(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    enum { ARG_rotation, ARG_bgr };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_rotation, MP_ARG_INT,  { .u_int = 1 } },
        { MP_QSTR_bgr,      MP_ARG_BOOL, { .u_bool = false } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args, pos_args, kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    if (lcd_init((uint8_t)(args[ARG_rotation].u_int & 3), args[ARG_bgr].u_bool ? 1 : 0) != LCD_OK) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("LCD SPI2 init failed"));
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(py_lcd_init_obj, 0, py_lcd_init);

static mp_obj_t py_lcd_deinit(void) {
    lcd_deinit();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_lcd_deinit_obj, py_lcd_deinit);

static mp_obj_t py_lcd_backlight(mp_obj_t on_obj) {
    lcd_set_backlight(mp_obj_is_true(on_obj) ? 1 : 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_lcd_backlight_obj, py_lcd_backlight);

static mp_obj_t py_lcd_fill(size_t n_args, const mp_obj_t *args) {
    uint16_t color = (n_args >= 1) ? (uint16_t)(mp_obj_get_int(args[0]) & 0xFFFF) : 0U;
    lcd_fill(color);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(py_lcd_fill_obj, 0, 1, py_lcd_fill);

static mp_obj_t py_lcd_display(mp_obj_t img_obj) {
    const image_t *img = py_image_get_c(img_obj);
    if (img == NULL) {
        mp_raise_TypeError(MP_ERROR_TEXT("expected Image object"));
    }
    if (lcd_display_image(img) != LCD_OK) {
        mp_raise_ValueError(MP_ERROR_TEXT("lcd not initialized or invalid image"));
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_lcd_display_obj, py_lcd_display);

static mp_obj_t py_lcd_width(void) {
    return mp_obj_new_int_from_uint(lcd_width());
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_lcd_width_obj, py_lcd_width);

static mp_obj_t py_lcd_height(void) {
    return mp_obj_new_int_from_uint(lcd_height());
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_lcd_height_obj, py_lcd_height);

static const mp_rom_map_elem_t lcd_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),  MP_ROM_QSTR(MP_QSTR_lcd) },
    { MP_ROM_QSTR(MP_QSTR_init),      MP_ROM_PTR(&py_lcd_init_obj) },
    { MP_ROM_QSTR(MP_QSTR_deinit),    MP_ROM_PTR(&py_lcd_deinit_obj) },
    { MP_ROM_QSTR(MP_QSTR_backlight), MP_ROM_PTR(&py_lcd_backlight_obj) },
    { MP_ROM_QSTR(MP_QSTR_fill),      MP_ROM_PTR(&py_lcd_fill_obj) },
    { MP_ROM_QSTR(MP_QSTR_display),   MP_ROM_PTR(&py_lcd_display_obj) },
    { MP_ROM_QSTR(MP_QSTR_width),     MP_ROM_PTR(&py_lcd_width_obj) },
    { MP_ROM_QSTR(MP_QSTR_height),    MP_ROM_PTR(&py_lcd_height_obj) },
};
static MP_DEFINE_CONST_DICT(lcd_module_globals, lcd_module_globals_table);

const mp_obj_module_t lcd_user_cmodule = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&lcd_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_lcd, lcd_user_cmodule);
