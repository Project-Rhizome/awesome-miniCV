#if !defined(TARGET_STM32H7_HW)
#error "hw_io_stm32h7.c must only be compiled when TARGET_STM32H7_HW is defined"
#endif

#include "hw_io.h"
#include "board.h"
#include "stm32h743_regs.h"

#include <stddef.h>

typedef struct {
    GPIO_TypeDef *port;
    uint8_t       pin;
    uint32_t      rcc_gpio_bit;
    TIM_TypeDef  *tim;
    uint8_t       tim_ch;       /* 1..4, 0 if no hardware PWM */
    uint8_t       tim_af;       /* GPIO AF number */
    uint32_t      rcc_tim_bit;  /* APB1LENR bit */
} hw_pin_desc_t;

static const hw_pin_desc_t k_pin_map[HW_PIN_COUNT] = {
    [HW_PIN_P0]    = { GPIOB, 15U, RCC_AHB4ENR_GPIOBEN, TIM12, 2U, 2U, RCC_APB1LENR_TIM12EN },
    [HW_PIN_P1]    = { GPIOB, 14U, RCC_AHB4ENR_GPIOBEN, TIM12, 1U, 2U, RCC_APB1LENR_TIM12EN },
    [HW_PIN_P2]    = { GPIOB, 13U, RCC_AHB4ENR_GPIOBEN, NULL,  0U, 0U, 0U                   },
    [HW_PIN_P3]    = { GPIOB, 12U, RCC_AHB4ENR_GPIOBEN, NULL,  0U, 0U, 0U                   },
    [HW_PIN_P4]    = { GPIOB, 10U, RCC_AHB4ENR_GPIOBEN, NULL,  0U, 0U, 0U                   },
    [HW_PIN_P5]    = { GPIOB, 11U, RCC_AHB4ENR_GPIOBEN, NULL,  0U, 0U, 0U                   },
    [HW_PIN_P6]    = { GPIOA,  5U, RCC_AHB4ENR_GPIOAEN, TIM2,  1U, 1U, RCC_APB1LENR_TIM2EN  },
    [HW_PIN_P7]    = { GPIOD, 12U, RCC_AHB4ENR_GPIODEN, TIM4,  1U, 2U, RCC_APB1LENR_TIM4EN  },
    [HW_PIN_P8]    = { GPIOD, 13U, RCC_AHB4ENR_GPIODEN, TIM4,  2U, 2U, RCC_APB1LENR_TIM4EN  },
    [HW_PIN_P9]    = { GPIOD, 14U, RCC_AHB4ENR_GPIODEN, TIM4,  3U, 2U, RCC_APB1LENR_TIM4EN  },
    [HW_PIN_LED_R] = { GPIOC,  0U, RCC_AHB4ENR_GPIOCEN, NULL,  0U, 0U, 0U                   },
    [HW_PIN_LED_G] = { GPIOC,  1U, RCC_AHB4ENR_GPIOCEN, NULL,  0U, 0U, 0U                   },
    [HW_PIN_LED_B] = { GPIOC,  2U, RCC_AHB4ENR_GPIOCEN, NULL,  0U, 0U, 0U                   },
};

/* Track active channels & shared frequency per hardware timer (0=TIM2, 1=TIM4, 2=TIM12) */
#define HW_PWM_TIM_COUNT    (3U)
static uint8_t  s_tim_active_mask[HW_PWM_TIM_COUNT];
static uint32_t s_tim_freq_hz[HW_PWM_TIM_COUNT];
static uint32_t s_tim_tick_hz[HW_PWM_TIM_COUNT];
static uint32_t s_tim_arr[HW_PWM_TIM_COUNT];

/* Remember configured timer tick rate (Hz) & ARR per pin for duty_us / duty_pct updates */
static uint32_t s_pwm_tick_hz[HW_PIN_COUNT];
static uint32_t s_pwm_arr[HW_PIN_COUNT];

static int tim_slot_index(const TIM_TypeDef *tim) {
    if (tim == TIM2)  { return 0; }
    if (tim == TIM4)  { return 1; }
    if (tim == TIM12) { return 2; }
    return -1;
}

static int valid_pin(hw_pin_id_t pin) {
    return ((unsigned)pin < (unsigned)HW_PIN_COUNT);
}

static void gpio_set_af(GPIO_TypeDef *port, uint8_t pin, uint8_t af) {
    if (pin < 8U) {
        uint32_t shift = (uint32_t)pin * 4U;
        port->AFRL = (port->AFRL & ~(0xFUL << shift)) | ((uint32_t)(af & 0xFU) << shift);
    } else {
        uint32_t shift = (uint32_t)(pin - 8U) * 4U;
        port->AFRH = (port->AFRH & ~(0xFUL << shift)) | ((uint32_t)(af & 0xFU) << shift);
    }
}

static void pwm_detach_channel(hw_pin_id_t pin) {
    const hw_pin_desc_t *d = &k_pin_map[pin];
    if (d->tim == NULL || d->tim_ch == 0U || s_pwm_tick_hz[pin] == 0U) {
        return;
    }
    if (d->tim_ch == 1U) {
        d->tim->CCER &= ~TIM_CCER_CC1E;
    } else if (d->tim_ch == 2U) {
        d->tim->CCER &= ~TIM_CCER_CC2E;
    } else if (d->tim_ch == 3U) {
        d->tim->CCER &= ~TIM_CCER_CC3E;
    } else if (d->tim_ch == 4U) {
        d->tim->CCER &= ~TIM_CCER_CC4E;
    }
    s_pwm_tick_hz[pin] = 0U;
    s_pwm_arr[pin]     = 0U;
    int tid = tim_slot_index(d->tim);
    if (tid >= 0) {
        s_tim_active_mask[tid] &= (uint8_t)(~(1U << (d->tim_ch - 1U)));
        if (s_tim_active_mask[tid] == 0U) {
            d->tim->CR1 &= ~TIM_CR1_CEN;
            s_tim_freq_hz[tid] = 0U;
            s_tim_tick_hz[tid] = 0U;
            s_tim_arr[tid]     = 0U;
        }
    }
}

int hw_pin_config(hw_pin_id_t pin, hw_pin_mode_t mode, hw_pin_pull_t pull) {
    if (!valid_pin(pin)) {
        return HW_IO_ERR_INVALID;
    }
    if (mode != HW_PIN_MODE_IN && mode != HW_PIN_MODE_OUT && mode != HW_PIN_MODE_OD) {
        return HW_IO_ERR_INVALID;
    }
    if (pull != HW_PIN_PULL_NONE && pull != HW_PIN_PULL_UP && pull != HW_PIN_PULL_DOWN) {
        return HW_IO_ERR_INVALID;
    }
    pwm_detach_channel(pin);
    const hw_pin_desc_t *d = &k_pin_map[pin];
    RCC->AHB4ENR |= d->rcc_gpio_bit;
    (void)RCC->AHB4ENR;

    uint32_t shift2 = (uint32_t)d->pin * 2U;
    uint32_t moder = (mode == HW_PIN_MODE_IN) ? 0UL : 1UL;
    d->port->MODER = (d->port->MODER & ~(3UL << shift2)) | (moder << shift2);

    if (mode == HW_PIN_MODE_OD) {
        d->port->OTYPER |= (1UL << d->pin);
    } else {
        d->port->OTYPER &= ~(1UL << d->pin);
    }

    d->port->OSPEEDR = (d->port->OSPEEDR & ~(3UL << shift2)) | (2UL << shift2);

    uint32_t pupd = 0UL;
    if (pull == HW_PIN_PULL_UP) {
        pupd = 1UL;
    } else if (pull == HW_PIN_PULL_DOWN) {
        pupd = 2UL;
    }
    d->port->PUPDR = (d->port->PUPDR & ~(3UL << shift2)) | (pupd << shift2);
    return HW_IO_OK;
}

int hw_pin_write(hw_pin_id_t pin, int value) {
    if (!valid_pin(pin)) {
        return HW_IO_ERR_INVALID;
    }
    const hw_pin_desc_t *d = &k_pin_map[pin];
    RCC->AHB4ENR |= d->rcc_gpio_bit;
    (void)RCC->AHB4ENR;
    if (value != 0) {
        d->port->BSRR = (1UL << d->pin);
    } else {
        d->port->BSRR = (1UL << (d->pin + 16U));
    }
    return HW_IO_OK;
}

int hw_pin_read(hw_pin_id_t pin) {
    if (!valid_pin(pin)) {
        return HW_IO_ERR_INVALID;
    }
    const hw_pin_desc_t *d = &k_pin_map[pin];
    RCC->AHB4ENR |= d->rcc_gpio_bit;
    (void)RCC->AHB4ENR;
    return ((d->port->IDR & (1UL << d->pin)) != 0U) ? 1 : 0;
}

int hw_led_set(int led_id, int on) {
    hw_pin_id_t pin;
    if (led_id == 1) {
        pin = HW_PIN_LED_R;
    } else if (led_id == 2) {
        pin = HW_PIN_LED_G;
    } else if (led_id == 3) {
        pin = HW_PIN_LED_B;
    } else {
        return HW_IO_ERR_INVALID;
    }
    /* OpenMV4 H7 R2 RGB LEDs are active-low (0 = ON, 1 = OFF) */
    (void)hw_pin_config(pin, HW_PIN_MODE_OUT, HW_PIN_PULL_NONE);
    return hw_pin_write(pin, on ? 0 : 1);
}

int hw_led_get(int led_id) {
    hw_pin_id_t pin;
    if (led_id == 1) {
        pin = HW_PIN_LED_R;
    } else if (led_id == 2) {
        pin = HW_PIN_LED_G;
    } else if (led_id == 3) {
        pin = HW_PIN_LED_B;
    } else {
        return HW_IO_ERR_INVALID;
    }
    int raw = hw_pin_read(pin);
    return (raw >= 0) ? (raw == 0 ? 1 : 0) : raw;
}

static void tim_write_ccr(TIM_TypeDef *tim, uint8_t ch, uint32_t ccr) {
    if (ch == 1U) {
        tim->CCR1 = ccr;
    } else if (ch == 2U) {
        tim->CCR2 = ccr;
    } else if (ch == 3U) {
        tim->CCR3 = ccr;
    } else if (ch == 4U) {
        tim->CCR4 = ccr;
    }
}

int hw_pwm_init(hw_pin_id_t pin, uint32_t freq_hz, uint32_t duty_us) {
    if (!valid_pin(pin) || freq_hz == 0U || freq_hz > 1000000UL) {
        return HW_IO_ERR_INVALID;
    }
    const hw_pin_desc_t *d = &k_pin_map[pin];
    if (d->tim == NULL || d->tim_ch == 0U) {
        return HW_IO_ERR_UNSUP;
    }
    int tid = tim_slot_index(d->tim);
    if (tid < 0) {
        return HW_IO_ERR_UNSUP;
    }

    /* Prevent silently corrupting sibling channels sharing TIM4 (P7/P8/P9) or TIM12 (P0/P1) */
    uint8_t ch_bit     = (uint8_t)(1U << (d->tim_ch - 1U));
    uint8_t other_mask = (uint8_t)(s_tim_active_mask[tid] & (uint8_t)(~ch_bit));
    if (other_mask != 0U && s_tim_freq_hz[tid] != freq_hz) {
        return HW_IO_ERR_CONFLICT;
    }

    RCC->AHB4ENR  |= d->rcc_gpio_bit;
    RCC->APB1LENR |= d->rcc_tim_bit;
    (void)RCC->APB1LENR;

    /* Configure pin to Timer AF Push-Pull */
    uint32_t shift2 = (uint32_t)d->pin * 2U;
    d->port->MODER   = (d->port->MODER & ~(3UL << shift2)) | (2UL << shift2);
    d->port->OTYPER &= ~(1UL << d->pin);
    d->port->OSPEEDR = (d->port->OSPEEDR & ~(3UL << shift2)) | (2UL << shift2);
    d->port->PUPDR  &= ~(3UL << shift2);
    gpio_set_af(d->port, d->pin, d->tim_af);

    uint32_t tick_hz;
    uint32_t arr;
    int reprogram_tim = (other_mask == 0U || s_tim_freq_hz[tid] == 0U);
    if (reprogram_tim) {
        /* APB1 timer kernel clock = 2 * PCLK1 = SYSCLK / 2 (240 MHz @ 480 MHz SYSCLK) */
        uint32_t tim_clk = board_sysclk_hz() / 2UL;
        if (freq_hz > 20000UL) {
            tick_hz = tim_clk;
        } else if (freq_hz >= 20UL) {
            tick_hz = 1000000UL; /* 1 us exact resolution (ideal for 50 Hz servos!) */
        } else {
            tick_hz = 10000UL;   /* 100 us resolution for slow 1..19 Hz PWM */
        }

        uint32_t psc = (tim_clk / tick_hz) - 1UL;
        if (psc > 65535UL) {
            psc = 65535UL;
            tick_hz = tim_clk / (psc + 1UL);
        }
        arr = (tick_hz / freq_hz);
        if (arr > 0U) {
            arr -= 1UL;
        }
        if (arr > 65535UL && d->tim != TIM2) {
            arr = 65535UL;
        }

        d->tim->PSC = psc;
        d->tim->ARR = arr;
        s_tim_freq_hz[tid] = freq_hz;
        s_tim_tick_hz[tid] = tick_hz;
        s_tim_arr[tid]     = arr;
    } else {
        /* Sibling channel already runs this timer at the same freq: reuse without EGR_UG glitch */
        tick_hz = s_tim_tick_hz[tid];
        arr     = s_tim_arr[tid];
    }

    s_pwm_tick_hz[pin] = tick_hz;
    s_pwm_arr[pin]     = arr;
    (void)hw_pwm_set_duty_us(pin, duty_us);

    /* Configure PWM Mode 1 + preload for requested channel */
    if (d->tim_ch == 1U) {
        d->tim->CCMR1 = (d->tim->CCMR1 & ~0x00FFUL) | TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_PWM1;
        d->tim->CCER |= TIM_CCER_CC1E;
    } else if (d->tim_ch == 2U) {
        d->tim->CCMR1 = (d->tim->CCMR1 & ~0xFF00UL) | TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_PWM1;
        d->tim->CCER |= TIM_CCER_CC2E;
    } else if (d->tim_ch == 3U) {
        d->tim->CCMR2 = (d->tim->CCMR2 & ~0x00FFUL) | TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_PWM1;
        d->tim->CCER |= TIM_CCER_CC3E;
    } else if (d->tim_ch == 4U) {
        d->tim->CCMR2 = (d->tim->CCMR2 & ~0xFF00UL) | TIM_CCMR2_OC4PE | TIM_CCMR2_OC4M_PWM1;
        d->tim->CCER |= TIM_CCER_CC4E;
    }

    s_tim_active_mask[tid] |= ch_bit;

    if (reprogram_tim) {
        d->tim->CR1 |= TIM_CR1_ARPE;
        d->tim->EGR  = TIM_EGR_UG;
        d->tim->CR1 |= TIM_CR1_CEN;
    }
    return HW_IO_OK;
}

int hw_pwm_set_duty_us(hw_pin_id_t pin, uint32_t duty_us) {
    if (!valid_pin(pin) || s_pwm_tick_hz[pin] == 0U) {
        return HW_IO_ERR_INVALID;
    }
    const hw_pin_desc_t *d = &k_pin_map[pin];
    if (d->tim == NULL || d->tim_ch == 0U) {
        return HW_IO_ERR_UNSUP;
    }
    uint64_t ticks = ((uint64_t)duty_us * (uint64_t)s_pwm_tick_hz[pin]) / 1000000ULL;
    if (ticks > (uint64_t)s_pwm_arr[pin] + 1ULL) {
        ticks = (uint64_t)s_pwm_arr[pin] + 1ULL;
    }
    tim_write_ccr(d->tim, d->tim_ch, (uint32_t)ticks);
    return HW_IO_OK;
}

int hw_pwm_set_duty_pct(hw_pin_id_t pin, float pct) {
    if (!valid_pin(pin) || s_pwm_tick_hz[pin] == 0U) {
        return HW_IO_ERR_INVALID;
    }
    const hw_pin_desc_t *d = &k_pin_map[pin];
    if (d->tim == NULL || d->tim_ch == 0U) {
        return HW_IO_ERR_UNSUP;
    }
    if (!(pct >= 0.0f)) { pct = 0.0f; }
    if (pct > 100.0f) { pct = 100.0f; }
    uint32_t ccr = (uint32_t)(((float)(s_pwm_arr[pin] + 1UL) * pct) * 0.01f);
    tim_write_ccr(d->tim, d->tim_ch, ccr);
    return HW_IO_OK;
}

int hw_pwm_deinit(hw_pin_id_t pin) {
    if (!valid_pin(pin)) {
        return HW_IO_ERR_INVALID;
    }
    const hw_pin_desc_t *d = &k_pin_map[pin];
    if (d->tim == NULL || d->tim_ch == 0U) {
        return HW_IO_ERR_UNSUP;
    }
    pwm_detach_channel(pin);
    return hw_pin_config(pin, HW_PIN_MODE_IN, HW_PIN_PULL_NONE);
}

void hw_pwm_deinit_all(void) {
    for (int i = 0; i < (int)HW_PIN_COUNT; ++i) {
        if (s_pwm_tick_hz[i] != 0U) {
            (void)hw_pwm_deinit((hw_pin_id_t)i);
        }
    }
}
