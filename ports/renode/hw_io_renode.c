#if !defined(TARGET_RENODE)
#error "hw_io_renode.c must only be compiled when TARGET_RENODE is defined"
#endif

#include "hw_io.h"

/* ============================================================================
 * Renode Simulation Stub for GPIO / LED / Hardware PWM
 * Tracks pin levels and PWM parameters in memory for CI self-test validation.
 * ============================================================================ */

static uint8_t  s_pin_state[HW_PIN_COUNT];
static uint8_t  s_led_state[3];
static uint32_t s_pwm_freq[HW_PIN_COUNT];
static uint32_t s_pwm_duty_us[HW_PIN_COUNT];

static int pin_tim_group(hw_pin_id_t pin) {
    if (pin == HW_PIN_P6) { return 0; } /* TIM2 */
    if (pin == HW_PIN_P7 || pin == HW_PIN_P8 || pin == HW_PIN_P9) { return 1; } /* TIM4 */
    if (pin == HW_PIN_P0 || pin == HW_PIN_P1) { return 2; } /* TIM12 */
    return -1;
}

int hw_pin_config(hw_pin_id_t pin, hw_pin_mode_t mode, hw_pin_pull_t pull) {
    if ((unsigned)pin >= (unsigned)HW_PIN_COUNT) {
        return HW_IO_ERR_INVALID;
    }
    if (mode != HW_PIN_MODE_IN && mode != HW_PIN_MODE_OUT && mode != HW_PIN_MODE_OD) {
        return HW_IO_ERR_INVALID;
    }
    if (pull != HW_PIN_PULL_NONE && pull != HW_PIN_PULL_UP && pull != HW_PIN_PULL_DOWN) {
        return HW_IO_ERR_INVALID;
    }
    s_pwm_freq[pin]    = 0U;
    s_pwm_duty_us[pin] = 0U;
    return HW_IO_OK;
}

int hw_pin_write(hw_pin_id_t pin, int value) {
    if ((unsigned)pin >= (unsigned)HW_PIN_COUNT) {
        return HW_IO_ERR_INVALID;
    }
    s_pin_state[pin] = (value != 0) ? 1U : 0U;
    return HW_IO_OK;
}

int hw_pin_read(hw_pin_id_t pin) {
    if ((unsigned)pin >= (unsigned)HW_PIN_COUNT) {
        return HW_IO_ERR_INVALID;
    }
    return (int)s_pin_state[pin];
}

int hw_led_set(int led_id, int on) {
    if (led_id < 1 || led_id > 3) {
        return HW_IO_ERR_INVALID;
    }
    s_led_state[led_id - 1] = on ? 1U : 0U;
    return HW_IO_OK;
}

int hw_led_get(int led_id) {
    if (led_id < 1 || led_id > 3) {
        return HW_IO_ERR_INVALID;
    }
    return (int)s_led_state[led_id - 1];
}

int hw_pwm_init(hw_pin_id_t pin, uint32_t freq_hz, uint32_t duty_us) {
    if ((unsigned)pin >= (unsigned)HW_PIN_COUNT || freq_hz == 0U || freq_hz > 1000000UL) {
        return HW_IO_ERR_INVALID;
    }
    int grp = pin_tim_group(pin);
    if (grp < 0) {
        return HW_IO_ERR_UNSUP;
    }
    for (int i = 0; i < (int)HW_PIN_COUNT; ++i) {
        if ((hw_pin_id_t)i != pin && pin_tim_group((hw_pin_id_t)i) == grp &&
            s_pwm_freq[i] != 0U && s_pwm_freq[i] != freq_hz) {
            return HW_IO_ERR_CONFLICT;
        }
    }
    s_pwm_freq[pin]    = freq_hz;
    s_pwm_duty_us[pin] = duty_us;
    return HW_IO_OK;
}

int hw_pwm_set_duty_us(hw_pin_id_t pin, uint32_t duty_us) {
    if ((unsigned)pin >= (unsigned)HW_PIN_COUNT || s_pwm_freq[pin] == 0U) {
        return HW_IO_ERR_INVALID;
    }
    s_pwm_duty_us[pin] = duty_us;
    return HW_IO_OK;
}

int hw_pwm_set_duty_pct(hw_pin_id_t pin, float pct) {
    if ((unsigned)pin >= (unsigned)HW_PIN_COUNT || s_pwm_freq[pin] == 0U) {
        return HW_IO_ERR_INVALID;
    }
    if (!(pct >= 0.0f)) { pct = 0.0f; }
    if (pct > 100.0f) { pct = 100.0f; }
    s_pwm_duty_us[pin] = (uint32_t)((1000000.0f / (float)s_pwm_freq[pin]) * (pct * 0.01f));
    return HW_IO_OK;
}

int hw_pwm_deinit(hw_pin_id_t pin) {
    if ((unsigned)pin >= (unsigned)HW_PIN_COUNT) {
        return HW_IO_ERR_INVALID;
    }
    s_pwm_freq[pin]    = 0U;
    s_pwm_duty_us[pin] = 0U;
    return HW_IO_OK;
}

void hw_pwm_deinit_all(void) {
    for (int i = 0; i < (int)HW_PIN_COUNT; ++i) {
        s_pwm_freq[i]    = 0U;
        s_pwm_duty_us[i] = 0U;
    }
}
