#include "board.h"
#include "hw_io.h"
#include "usb_cdc.h"

#include "py/obj.h"
#include "py/runtime.h"

#include <string.h>

/* ============================================================================
 * Built-in `machine` Python Module (Pin, PWM, LED, WDT, Reset, Sysclk)
 *
 *   - machine.Pin(id, mode=Pin.OUT, pull=Pin.PULL_NONE, value=None)
 *       id: "P0".."P9", "LED_R", "LED_G", "LED_B", or Pin.P0..Pin.LED_B
 *       methods: .value([v]), .on(), .off(), .toggle()
 *   - machine.PWM(pin, freq=50, duty_us=1500)
 *       supported hardware PWM pins: P0, P1 (free w/ LCD), P6, P7, P8, P9 (free w/ LCD)
 *       methods: .duty_us(us), .duty_pct(pct), .deinit()
 *   - machine.LED(id)  (1=Red, 2=Green, 3=Blue)
 *       methods: .on(), .off(), .toggle(), .value([v])
 *   - machine.WDT(timeout=4000)
 *       methods: .feed()
 *   - machine.reset() / machine.dfu() / machine.freq() / machine.reset_cause()
 * ============================================================================ */

static hw_pin_id_t parse_pin_id(mp_obj_t obj) {
    if (mp_obj_is_int(obj)) {
        mp_int_t v = mp_obj_get_int(obj);
        if (v < 0 || v >= (mp_int_t)HW_PIN_COUNT) {
            mp_raise_ValueError(MP_ERROR_TEXT("invalid pin id"));
        }
        return (hw_pin_id_t)v;
    }
    if (mp_obj_is_str(obj)) {
        const char *s = mp_obj_str_get_str(obj);
        if (s[0] == 'P' && s[1] >= '0' && s[1] <= '9' && s[2] == '\0') {
            return (hw_pin_id_t)(s[1] - '0');
        }
        if (strcmp(s, "LED_R") == 0) { return HW_PIN_LED_R; }
        if (strcmp(s, "LED_G") == 0) { return HW_PIN_LED_G; }
        if (strcmp(s, "LED_B") == 0) { return HW_PIN_LED_B; }
    }
    mp_raise_ValueError(MP_ERROR_TEXT("expected pin name ('P0'..'P9','LED_R'..) or Pin constant"));
}

/* ----------------------------------------------------------------------------
 * machine.Pin
 * ---------------------------------------------------------------------------- */
typedef struct {
    mp_obj_base_t base;
    hw_pin_id_t   pin;
} py_pin_obj_t;

static const mp_obj_type_t py_pin_type;

static mp_obj_t py_pin_make_new(const mp_obj_type_t *type, size_t n_args,
                                size_t n_kw, const mp_obj_t *all_args) {
    enum { ARG_id, ARG_mode, ARG_pull, ARG_value };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_id,    MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = MP_OBJ_NULL } },
        { MP_QSTR_mode,  MP_ARG_INT,                   { .u_int = HW_PIN_MODE_OUT } },
        { MP_QSTR_pull,  MP_ARG_INT,                   { .u_int = HW_PIN_PULL_NONE } },
        { MP_QSTR_value, MP_ARG_KW_ONLY | MP_ARG_OBJ,  { .u_obj = mp_const_none } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all_kw_array(n_args, n_kw, all_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    hw_pin_id_t pin = parse_pin_id(args[ARG_id].u_obj);
    hw_pin_mode_t mode = (hw_pin_mode_t)args[ARG_mode].u_int;
    hw_pin_pull_t pull = (hw_pin_pull_t)args[ARG_pull].u_int;
    /* Pre-load BSRR before switching MODER to output to avoid startup LOW glitch */
    if (args[ARG_value].u_obj != mp_const_none && mode != HW_PIN_MODE_IN) {
        (void)hw_pin_write(pin, mp_obj_is_true(args[ARG_value].u_obj) ? 1 : 0);
    }
    if (hw_pin_config(pin, mode, pull) != HW_IO_OK) {
        mp_raise_ValueError(MP_ERROR_TEXT("pin configuration failed"));
    }
    if (args[ARG_value].u_obj != mp_const_none) {
        (void)hw_pin_write(pin, mp_obj_is_true(args[ARG_value].u_obj) ? 1 : 0);
    }

    py_pin_obj_t *self = mp_obj_malloc(py_pin_obj_t, type);
    self->pin = pin;
    return MP_OBJ_FROM_PTR(self);
}

static mp_obj_t py_pin_value(size_t n_args, const mp_obj_t *args) {
    py_pin_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    if (n_args == 1U) {
        return mp_obj_new_int(hw_pin_read(self->pin));
    }
    (void)hw_pin_write(self->pin, mp_obj_is_true(args[1]) ? 1 : 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(py_pin_value_obj, 1, 2, py_pin_value);

static mp_obj_t py_pin_on(mp_obj_t self_in) {
    py_pin_obj_t *self = MP_OBJ_TO_PTR(self_in);
    (void)hw_pin_write(self->pin, 1);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_pin_on_obj, py_pin_on);

static mp_obj_t py_pin_off(mp_obj_t self_in) {
    py_pin_obj_t *self = MP_OBJ_TO_PTR(self_in);
    (void)hw_pin_write(self->pin, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_pin_off_obj, py_pin_off);

static mp_obj_t py_pin_toggle(mp_obj_t self_in) {
    py_pin_obj_t *self = MP_OBJ_TO_PTR(self_in);
    int cur = hw_pin_read(self->pin);
    (void)hw_pin_write(self->pin, cur ? 0 : 1);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_pin_toggle_obj, py_pin_toggle);

static const mp_rom_map_elem_t py_pin_locals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR_value),      MP_ROM_PTR(&py_pin_value_obj) },
    { MP_ROM_QSTR(MP_QSTR_on),         MP_ROM_PTR(&py_pin_on_obj) },
    { MP_ROM_QSTR(MP_QSTR_off),        MP_ROM_PTR(&py_pin_off_obj) },
    { MP_ROM_QSTR(MP_QSTR_toggle),     MP_ROM_PTR(&py_pin_toggle_obj) },
    { MP_ROM_QSTR(MP_QSTR_IN),         MP_ROM_INT(HW_PIN_MODE_IN) },
    { MP_ROM_QSTR(MP_QSTR_OUT),        MP_ROM_INT(HW_PIN_MODE_OUT) },
    { MP_ROM_QSTR(MP_QSTR_OPEN_DRAIN), MP_ROM_INT(HW_PIN_MODE_OD) },
    { MP_ROM_QSTR(MP_QSTR_PULL_NONE),  MP_ROM_INT(HW_PIN_PULL_NONE) },
    { MP_ROM_QSTR(MP_QSTR_PULL_UP),    MP_ROM_INT(HW_PIN_PULL_UP) },
    { MP_ROM_QSTR(MP_QSTR_PULL_DOWN),  MP_ROM_INT(HW_PIN_PULL_DOWN) },
    { MP_ROM_QSTR(MP_QSTR_P0),         MP_ROM_INT(HW_PIN_P0) },
    { MP_ROM_QSTR(MP_QSTR_P1),         MP_ROM_INT(HW_PIN_P1) },
    { MP_ROM_QSTR(MP_QSTR_P2),         MP_ROM_INT(HW_PIN_P2) },
    { MP_ROM_QSTR(MP_QSTR_P3),         MP_ROM_INT(HW_PIN_P3) },
    { MP_ROM_QSTR(MP_QSTR_P4),         MP_ROM_INT(HW_PIN_P4) },
    { MP_ROM_QSTR(MP_QSTR_P5),         MP_ROM_INT(HW_PIN_P5) },
    { MP_ROM_QSTR(MP_QSTR_P6),         MP_ROM_INT(HW_PIN_P6) },
    { MP_ROM_QSTR(MP_QSTR_P7),         MP_ROM_INT(HW_PIN_P7) },
    { MP_ROM_QSTR(MP_QSTR_P8),         MP_ROM_INT(HW_PIN_P8) },
    { MP_ROM_QSTR(MP_QSTR_P9),         MP_ROM_INT(HW_PIN_P9) },
    { MP_ROM_QSTR(MP_QSTR_LED_R),      MP_ROM_INT(HW_PIN_LED_R) },
    { MP_ROM_QSTR(MP_QSTR_LED_G),      MP_ROM_INT(HW_PIN_LED_G) },
    { MP_ROM_QSTR(MP_QSTR_LED_B),      MP_ROM_INT(HW_PIN_LED_B) },
};
static MP_DEFINE_CONST_DICT(py_pin_locals_dict, py_pin_locals_dict_table);

static MP_DEFINE_CONST_OBJ_TYPE(
    py_pin_type,
    MP_QSTR_Pin,
    MP_TYPE_FLAG_NONE,
    make_new, py_pin_make_new,
    locals_dict, &py_pin_locals_dict
);

/* ----------------------------------------------------------------------------
 * machine.PWM
 * ---------------------------------------------------------------------------- */
typedef struct {
    mp_obj_base_t base;
    hw_pin_id_t   pin;
    uint32_t      freq_hz;
    uint32_t      gen;
    uint8_t       active;
} py_pwm_obj_t;

static uint32_t s_pwm_gen[HW_PIN_COUNT];

static const mp_obj_type_t py_pwm_type;

static mp_obj_t py_pwm_make_new(const mp_obj_type_t *type, size_t n_args,
                                size_t n_kw, const mp_obj_t *all_args) {
    enum { ARG_pin, ARG_freq, ARG_duty_us };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_pin,     MP_ARG_REQUIRED | MP_ARG_OBJ, { .u_obj = MP_OBJ_NULL } },
        { MP_QSTR_freq,    MP_ARG_INT,                   { .u_int = 50 } },
        { MP_QSTR_duty_us, MP_ARG_INT,                   { .u_int = 0 } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all_kw_array(n_args, n_kw, all_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    hw_pin_id_t pin = parse_pin_id(args[ARG_pin].u_obj);
    uint32_t freq = (args[ARG_freq].u_int > 0) ? (uint32_t)args[ARG_freq].u_int : 0U;
    if (args[ARG_duty_us].u_int < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("duty_us must be >= 0"));
    }
    uint32_t duty = (uint32_t)args[ARG_duty_us].u_int;

    int rc = hw_pwm_init(pin, freq, duty);
    if (rc == HW_IO_ERR_UNSUP) {
        mp_raise_ValueError(MP_ERROR_TEXT("pin does not support hardware PWM (use P0/P1/P6/P7/P8/P9)"));
    } else if (rc == HW_IO_ERR_CONFLICT) {
        mp_raise_ValueError(MP_ERROR_TEXT("PWM timer shared by another active channel at different freq"));
    } else if (rc != HW_IO_OK) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid PWM frequency or pin"));
    }

    py_pwm_obj_t *self = mp_obj_malloc(py_pwm_obj_t, type);
    self->pin     = pin;
    self->freq_hz = freq;
    self->gen     = ++s_pwm_gen[pin];
    self->active  = 1U;
    return MP_OBJ_FROM_PTR(self);
}

static mp_obj_t py_pwm_duty_us(mp_obj_t self_in, mp_obj_t us_obj) {
    py_pwm_obj_t *self = MP_OBJ_TO_PTR(self_in);
    if (!self->active || self->gen != s_pwm_gen[self->pin]) {
        mp_raise_ValueError(MP_ERROR_TEXT("PWM not active"));
    }
    mp_int_t us = mp_obj_get_int(us_obj);
    if (us < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("duty_us must be >= 0"));
    }
    if (hw_pwm_set_duty_us(self->pin, (uint32_t)us) != HW_IO_OK) {
        mp_raise_ValueError(MP_ERROR_TEXT("PWM not active"));
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(py_pwm_duty_us_obj, py_pwm_duty_us);

static mp_obj_t py_pwm_duty_pct(mp_obj_t self_in, mp_obj_t pct_obj) {
    py_pwm_obj_t *self = MP_OBJ_TO_PTR(self_in);
    if (!self->active || self->gen != s_pwm_gen[self->pin]) {
        mp_raise_ValueError(MP_ERROR_TEXT("PWM not active"));
    }
    float pct = (float)mp_obj_get_float(pct_obj);
    if (hw_pwm_set_duty_pct(self->pin, pct) != HW_IO_OK) {
        mp_raise_ValueError(MP_ERROR_TEXT("PWM not active"));
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(py_pwm_duty_pct_obj, py_pwm_duty_pct);

static mp_obj_t py_pwm_deinit(mp_obj_t self_in) {
    py_pwm_obj_t *self = MP_OBJ_TO_PTR(self_in);
    if (self->active && self->gen == s_pwm_gen[self->pin]) {
        (void)hw_pwm_deinit(self->pin);
        s_pwm_gen[self->pin]++;
    }
    self->active = 0U;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_pwm_deinit_obj, py_pwm_deinit);

static const mp_rom_map_elem_t py_pwm_locals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR_duty_us),  MP_ROM_PTR(&py_pwm_duty_us_obj) },
    { MP_ROM_QSTR(MP_QSTR_duty_pct), MP_ROM_PTR(&py_pwm_duty_pct_obj) },
    { MP_ROM_QSTR(MP_QSTR_deinit),   MP_ROM_PTR(&py_pwm_deinit_obj) },
};
static MP_DEFINE_CONST_DICT(py_pwm_locals_dict, py_pwm_locals_dict_table);

static MP_DEFINE_CONST_OBJ_TYPE(
    py_pwm_type,
    MP_QSTR_PWM,
    MP_TYPE_FLAG_NONE,
    make_new, py_pwm_make_new,
    locals_dict, &py_pwm_locals_dict
);

/* ----------------------------------------------------------------------------
 * machine.LED (OpenMV-compatible active-low RGB LED wrapper: 1=R, 2=G, 3=B)
 * ---------------------------------------------------------------------------- */
typedef struct {
    mp_obj_base_t base;
    int           id;
} py_led_obj_t;

static const mp_obj_type_t py_led_type;

static mp_obj_t py_led_make_new(const mp_obj_type_t *type, size_t n_args,
                                size_t n_kw, const mp_obj_t *args) {
    mp_arg_check_num(n_args, n_kw, 1, 1, false);
    mp_int_t id = mp_obj_get_int(args[0]);
    if (id < 1 || id > 3) {
        mp_raise_ValueError(MP_ERROR_TEXT("LED id must be 1 (Red), 2 (Green), or 3 (Blue)"));
    }
    py_led_obj_t *self = mp_obj_malloc(py_led_obj_t, type);
    self->id = (int)id;
    return MP_OBJ_FROM_PTR(self);
}

static mp_obj_t py_led_on(mp_obj_t self_in) {
    py_led_obj_t *self = MP_OBJ_TO_PTR(self_in);
    (void)hw_led_set(self->id, 1);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_led_on_obj, py_led_on);

static mp_obj_t py_led_off(mp_obj_t self_in) {
    py_led_obj_t *self = MP_OBJ_TO_PTR(self_in);
    (void)hw_led_set(self->id, 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_led_off_obj, py_led_off);

static mp_obj_t py_led_toggle(mp_obj_t self_in) {
    py_led_obj_t *self = MP_OBJ_TO_PTR(self_in);
    int cur = hw_led_get(self->id);
    (void)hw_led_set(self->id, cur ? 0 : 1);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_led_toggle_obj, py_led_toggle);

static mp_obj_t py_led_value(size_t n_args, const mp_obj_t *args) {
    py_led_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    if (n_args == 1U) {
        return mp_obj_new_int(hw_led_get(self->id));
    }
    (void)hw_led_set(self->id, mp_obj_is_true(args[1]) ? 1 : 0);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(py_led_value_obj, 1, 2, py_led_value);

static const mp_rom_map_elem_t py_led_locals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR_on),     MP_ROM_PTR(&py_led_on_obj) },
    { MP_ROM_QSTR(MP_QSTR_off),    MP_ROM_PTR(&py_led_off_obj) },
    { MP_ROM_QSTR(MP_QSTR_toggle), MP_ROM_PTR(&py_led_toggle_obj) },
    { MP_ROM_QSTR(MP_QSTR_value),  MP_ROM_PTR(&py_led_value_obj) },
};
static MP_DEFINE_CONST_DICT(py_led_locals_dict, py_led_locals_dict_table);

static MP_DEFINE_CONST_OBJ_TYPE(
    py_led_type,
    MP_QSTR_LED,
    MP_TYPE_FLAG_NONE,
    make_new, py_led_make_new,
    locals_dict, &py_led_locals_dict
);

/* ----------------------------------------------------------------------------
 * machine.WDT (Hardware Independent Watchdog IWDG1)
 * ---------------------------------------------------------------------------- */
typedef struct {
    mp_obj_base_t base;
    uint32_t      timeout_ms;
} py_wdt_obj_t;

static const mp_obj_type_t py_wdt_type;

static mp_obj_t py_wdt_make_new(const mp_obj_type_t *type, size_t n_args,
                                size_t n_kw, const mp_obj_t *all_args) {
    enum { ARG_timeout };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_timeout, MP_ARG_INT, { .u_int = 4000 } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all_kw_array(n_args, n_kw, all_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    uint32_t ms = (args[ARG_timeout].u_int > 0) ? (uint32_t)args[ARG_timeout].u_int : 0U;
    if (board_wdt_init(ms) != 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("WDT timeout must be 10..32000 ms"));
    }

    py_wdt_obj_t *self = mp_obj_malloc(py_wdt_obj_t, type);
    self->timeout_ms = ms;
    return MP_OBJ_FROM_PTR(self);
}

static mp_obj_t py_wdt_feed(mp_obj_t self_in) {
    (void)self_in;
    board_wdt_feed();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_wdt_feed_obj, py_wdt_feed);

static const mp_rom_map_elem_t py_wdt_locals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR_feed), MP_ROM_PTR(&py_wdt_feed_obj) },
};
static MP_DEFINE_CONST_DICT(py_wdt_locals_dict, py_wdt_locals_dict_table);

static MP_DEFINE_CONST_OBJ_TYPE(
    py_wdt_type,
    MP_QSTR_WDT,
    MP_TYPE_FLAG_NONE,
    make_new, py_wdt_make_new,
    locals_dict, &py_wdt_locals_dict
);

/* ----------------------------------------------------------------------------
 * machine.UART (Dedicated Hardware USART3 on P4/P5 for chassis/FC comms)
 * ---------------------------------------------------------------------------- */
typedef struct {
    mp_obj_base_t base;
    uint32_t      baud;
    uint32_t      gen;
    uint8_t       active;
} py_uart_obj_t;

static uint32_t s_uart_gen = 0U;

static const mp_obj_type_t py_uart_type;

static mp_obj_t py_uart_make_new(const mp_obj_type_t *type, size_t n_args,
                                 size_t n_kw, const mp_obj_t *all_args) {
    enum { ARG_id, ARG_baud };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_id,   MP_ARG_INT, { .u_int = 3 } },
        { MP_QSTR_baud, MP_ARG_INT, { .u_int = 115200 } },
    };
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all_kw_array(n_args, n_kw, all_args, MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    if (args[ARG_id].u_int != 3) {
        mp_raise_ValueError(MP_ERROR_TEXT("only UART(3) on P4/P5 is supported"));
    }
    uint32_t baud = (args[ARG_baud].u_int > 0) ? (uint32_t)args[ARG_baud].u_int : 0U;
    if (board_user_uart_claim(baud) != 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid UART baud rate"));
    }
    py_uart_obj_t *self = mp_obj_malloc(py_uart_obj_t, type);
    self->baud   = baud;
    self->gen    = ++s_uart_gen;
    self->active = 1U;
    return MP_OBJ_FROM_PTR(self);
}

static mp_obj_t py_uart_write(mp_obj_t self_in, mp_obj_t data_obj) {
    py_uart_obj_t *self = MP_OBJ_TO_PTR(self_in);
    if (!self->active || self->gen != s_uart_gen) {
        mp_raise_ValueError(MP_ERROR_TEXT("UART not active"));
    }
    mp_buffer_info_t info;
    mp_get_buffer_raise(data_obj, &info, MP_BUFFER_READ);
    int n = board_user_uart_write((const uint8_t *)info.buf, info.len);
    if (n < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("UART not active"));
    }
    return mp_obj_new_int(n);
}
static MP_DEFINE_CONST_FUN_OBJ_2(py_uart_write_obj, py_uart_write);

static mp_obj_t py_uart_read(size_t n_args, const mp_obj_t *args) {
    py_uart_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    if (!self->active || self->gen != s_uart_gen) {
        mp_raise_ValueError(MP_ERROR_TEXT("UART not active"));
    }
    mp_int_t req = (n_args >= 2) ? mp_obj_get_int(args[1]) : 64;
    if (req <= 0) {
        return mp_const_none;
    }
    size_t max_n = (req > 256) ? 256U : (size_t)req;
    uint8_t tmp[256];
    size_t got = 0U;
    while (got < max_n) {
        int ch = board_user_uart_try_getc();
        if (ch < 0) { break; }
        tmp[got++] = (uint8_t)ch;
    }
    if (got == 0U) {
        return mp_const_none;
    }
    return mp_obj_new_bytes(tmp, got);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(py_uart_read_obj, 1, 2, py_uart_read);

static mp_obj_t py_uart_deinit(mp_obj_t self_in) {
    py_uart_obj_t *self = MP_OBJ_TO_PTR(self_in);
    if (self->active && self->gen == s_uart_gen) {
        board_user_uart_release();
        s_uart_gen++;
    }
    self->active = 0U;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_uart_deinit_obj, py_uart_deinit);

static const mp_rom_map_elem_t py_uart_locals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR_write),  MP_ROM_PTR(&py_uart_write_obj) },
    { MP_ROM_QSTR(MP_QSTR_read),   MP_ROM_PTR(&py_uart_read_obj) },
    { MP_ROM_QSTR(MP_QSTR_deinit), MP_ROM_PTR(&py_uart_deinit_obj) },
};
static MP_DEFINE_CONST_DICT(py_uart_locals_dict, py_uart_locals_dict_table);

static MP_DEFINE_CONST_OBJ_TYPE(
    py_uart_type,
    MP_QSTR_UART,
    MP_TYPE_FLAG_NONE,
    make_new, py_uart_make_new,
    locals_dict, &py_uart_locals_dict
);

/* ----------------------------------------------------------------------------
 * Module-level System Functions
 * ---------------------------------------------------------------------------- */
static mp_obj_t py_machine_usb_connected(void) {
    return mp_obj_new_bool(board_usb_connected() != 0);
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_machine_usb_connected_obj, py_machine_usb_connected);

static mp_obj_t py_machine_usb_status(void) {
    uint32_t dbg[6];
    usb_cdc_get_debug(dbg);
    mp_obj_t items[6];
    for (int i = 0; i < 6; ++i) {
        items[i] = mp_obj_new_int_from_uint(dbg[i]);
    }
    return mp_obj_new_tuple(6, items);
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_machine_usb_status_obj, py_machine_usb_status);

static mp_obj_t py_machine_reset(void) {
    board_reset();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_machine_reset_obj, py_machine_reset);

static mp_obj_t py_machine_dfu(void) {
    board_enter_dfu();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_machine_dfu_obj, py_machine_dfu);

static mp_obj_t py_machine_freq(void) {
    return mp_obj_new_int_from_uint(board_sysclk_hz());
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_machine_freq_obj, py_machine_freq);

static mp_obj_t py_machine_reset_cause(void) {
    return mp_obj_new_int((mp_int_t)board_reset_cause());
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_machine_reset_cause_obj, py_machine_reset_cause);

static const mp_rom_map_elem_t machine_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),    MP_ROM_QSTR(MP_QSTR_machine) },
    { MP_ROM_QSTR(MP_QSTR_Pin),         MP_ROM_PTR(&py_pin_type) },
    { MP_ROM_QSTR(MP_QSTR_PWM),         MP_ROM_PTR(&py_pwm_type) },
    { MP_ROM_QSTR(MP_QSTR_LED),         MP_ROM_PTR(&py_led_type) },
    { MP_ROM_QSTR(MP_QSTR_WDT),           MP_ROM_PTR(&py_wdt_type) },
    { MP_ROM_QSTR(MP_QSTR_UART),          MP_ROM_PTR(&py_uart_type) },
    { MP_ROM_QSTR(MP_QSTR_usb_connected), MP_ROM_PTR(&py_machine_usb_connected_obj) },
    { MP_ROM_QSTR(MP_QSTR_usb_status),    MP_ROM_PTR(&py_machine_usb_status_obj) },
    { MP_ROM_QSTR(MP_QSTR_reset),         MP_ROM_PTR(&py_machine_reset_obj) },
    { MP_ROM_QSTR(MP_QSTR_dfu),         MP_ROM_PTR(&py_machine_dfu_obj) },
    { MP_ROM_QSTR(MP_QSTR_freq),        MP_ROM_PTR(&py_machine_freq_obj) },
    { MP_ROM_QSTR(MP_QSTR_reset_cause), MP_ROM_PTR(&py_machine_reset_cause_obj) },
    { MP_ROM_QSTR(MP_QSTR_PWRON_RESET), MP_ROM_INT(BOARD_RESET_POWER) },
    { MP_ROM_QSTR(MP_QSTR_HARD_RESET),  MP_ROM_INT(BOARD_RESET_PIN) },
    { MP_ROM_QSTR(MP_QSTR_SOFT_RESET),  MP_ROM_INT(BOARD_RESET_SOFT) },
    { MP_ROM_QSTR(MP_QSTR_WDT_RESET),   MP_ROM_INT(BOARD_RESET_WATCHDOG) },
};
static MP_DEFINE_CONST_DICT(machine_module_globals, machine_module_globals_table);

const mp_obj_module_t machine_user_cmodule = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&machine_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_machine, machine_user_cmodule);
