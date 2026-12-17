#include "board.h"
#include "dwt_perf.h"
#include "stm32h743_regs.h"

#include "py/mphal.h"
#include "py/obj.h"
#include "py/runtime.h"

/* ============================================================================
 * Built-in `time` Python Module (Monotonic SysTick ms/us + DWT sub-us delay)
 *
 *   - time.ticks_ms()          -> monotonic millisecond counter (30-bit wrap)
 *   - time.ticks_us()          -> monotonic microsecond counter (SysTick ms + VAL,
 *                                 glitch-free across WFI sleep and dwt_init()!)
 *   - time.ticks_diff(a, b)    -> signed wrap-safe difference (a - b)
 *   - time.ticks_add(t, delta) -> wrap-safe addition
 *   - time.sleep_ms(ms)        -> WFI low-power millisecond delay
 *   - time.sleep_us(us)        -> precise microsecond busy-wait
 * ============================================================================ */

#define TICKS_MASK      (0x3FFFFFFFUL) /* MicroPython small-int safe 30-bit period */
#define TICKS_HALF      (0x20000000UL)

static uint32_t current_ticks_us(void) {
    uint32_t load = SYSTICK->LOAD;
    if (load == 0U) {
        return (uint32_t)(((uint64_t)board_millis() * 1000ULL) & TICKS_MASK);
    }
    uint32_t m1, m2, val;
    do {
        m1  = board_millis();
        val = SYSTICK->VAL;
        m2  = board_millis();
    } while (m1 != m2);

    uint32_t elapsed = (val <= load) ? (load - val) : 0U;
    uint32_t sub_us  = (uint32_t)(((uint64_t)elapsed * 1000ULL) / (uint64_t)(load + 1UL));
    uint64_t total_us = ((uint64_t)m1 * 1000ULL) + (uint64_t)sub_us;
    return (uint32_t)(total_us & (uint64_t)TICKS_MASK);
}

static mp_obj_t py_time_ticks_ms(void) {
    return mp_obj_new_int_from_uint(board_millis() & TICKS_MASK);
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_time_ticks_ms_obj, py_time_ticks_ms);

static mp_obj_t py_time_ticks_us(void) {
    return mp_obj_new_int_from_uint(current_ticks_us());
}
static MP_DEFINE_CONST_FUN_OBJ_0(py_time_ticks_us_obj, py_time_ticks_us);

static mp_obj_t py_time_ticks_diff(mp_obj_t a_obj, mp_obj_t b_obj) {
    uint32_t a = (uint32_t)mp_obj_get_int(a_obj) & TICKS_MASK;
    uint32_t b = (uint32_t)mp_obj_get_int(b_obj) & TICKS_MASK;
    int32_t diff = (int32_t)(((a - b + TICKS_HALF) & TICKS_MASK) - TICKS_HALF);
    return mp_obj_new_int(diff);
}
static MP_DEFINE_CONST_FUN_OBJ_2(py_time_ticks_diff_obj, py_time_ticks_diff);

static mp_obj_t py_time_ticks_add(mp_obj_t t_obj, mp_obj_t d_obj) {
    uint32_t t = (uint32_t)mp_obj_get_int(t_obj);
    uint32_t d = (uint32_t)mp_obj_get_int(d_obj);
    return mp_obj_new_int_from_uint((t + d) & TICKS_MASK);
}
static MP_DEFINE_CONST_FUN_OBJ_2(py_time_ticks_add_obj, py_time_ticks_add);

static mp_obj_t py_time_sleep_ms(mp_obj_t ms_obj) {
    mp_int_t ms = mp_obj_get_int(ms_obj);
    if (ms > 0) {
        mp_hal_delay_ms((mp_uint_t)ms);
        mp_handle_pending(MP_HANDLE_PENDING_CALLBACKS_AND_EXCEPTIONS);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_time_sleep_ms_obj, py_time_sleep_ms);

static mp_obj_t py_time_sleep_us(mp_obj_t us_obj) {
    mp_int_t us = mp_obj_get_int(us_obj);
    if (us <= 0) {
        return mp_const_none;
    }
    /* For long sleeps (>= 2 ms), sleep (ms - 1) via low-power SysTick WFI so
     * SysTick phase truncation can NEVER shorten the total delay, then finish
     * the exact remaining microseconds using DWT CYCCNT. */
    if (us >= 2000) {
        uint32_t t0_us = current_ticks_us();
        mp_hal_delay_ms((mp_uint_t)((us / 1000) - 1));
        mp_handle_pending(MP_HANDLE_PENDING_CALLBACKS_AND_EXCEPTIONS);
        uint32_t elapsed_us = (current_ticks_us() - t0_us) & TICKS_MASK;
        if (elapsed_us >= (uint32_t)us) {
            return mp_const_none;
        }
        us -= (mp_int_t)elapsed_us;
    }
    if ((DWT_CTRL & DWT_CTRL_CYCCNTENA) == 0U) {
        dwt_init();
    }
    uint32_t mhz = board_sysclk_hz() / 1000000UL;
    while (us > 0) {
        uint32_t chunk  = (us > 1000) ? 1000U : (uint32_t)us;
        uint32_t start  = dwt_cycles();
        uint32_t target = chunk * mhz;
        uint32_t guard  = target + 1000U;
        while ((uint32_t)(dwt_cycles() - start) < target) {
            if (--guard == 0U) {
                break;
            }
            __asm__ volatile("nop");
        }
        us -= (mp_int_t)chunk;
        if (us > 0) {
            mpy_poll_kbd_interrupt();
            mp_handle_pending(MP_HANDLE_PENDING_CALLBACKS_AND_EXCEPTIONS);
        }
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(py_time_sleep_us_obj, py_time_sleep_us);

static const mp_rom_map_elem_t time_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),   MP_ROM_QSTR(MP_QSTR_time) },
    { MP_ROM_QSTR(MP_QSTR_ticks_ms),   MP_ROM_PTR(&py_time_ticks_ms_obj) },
    { MP_ROM_QSTR(MP_QSTR_ticks_us),   MP_ROM_PTR(&py_time_ticks_us_obj) },
    { MP_ROM_QSTR(MP_QSTR_ticks_diff), MP_ROM_PTR(&py_time_ticks_diff_obj) },
    { MP_ROM_QSTR(MP_QSTR_ticks_add),  MP_ROM_PTR(&py_time_ticks_add_obj) },
    { MP_ROM_QSTR(MP_QSTR_sleep_ms),   MP_ROM_PTR(&py_time_sleep_ms_obj) },
    { MP_ROM_QSTR(MP_QSTR_sleep_us),   MP_ROM_PTR(&py_time_sleep_us_obj) },
};
static MP_DEFINE_CONST_DICT(time_module_globals, time_module_globals_table);

const mp_obj_module_t time_user_cmodule = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&time_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_time, time_user_cmodule);
