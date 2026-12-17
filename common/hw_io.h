#ifndef MINORCV_HW_IO_H
#define MINORCV_HW_IO_H

#include <stdint.h>

/* ============================================================================
 * Minimal Board GPIO / LED / Hardware PWM Abstraction (OpenMV4 H7 R2 Pinout)
 *
 * Conflict-free pins even with 1.8" SPI2 LCD + CH343P USART3 plugged in:
 *   - P1 (PB14, TIM12_CH1 PWM)
 *   - P9 (PD14, TIM4_CH3  PWM)
 *   - LED_R (PC0), LED_G (PC1), LED_B (PC2)
 * When LCD is unplugged, P0 (PB15 TIM12_CH2), P2 (PB13), P3 (PB12),
 * P6 (PA5 TIM2_CH1), P7 (PD12 TIM4_CH1), P8 (PD13 TIM4_CH2) are also free.
 * ============================================================================ */

typedef enum {
    HW_PIN_P0    = 0,  /* PB15 / TIM12_CH2 */
    HW_PIN_P1    = 1,  /* PB14 / TIM12_CH1 (Free with LCD!) */
    HW_PIN_P2    = 2,  /* PB13 */
    HW_PIN_P3    = 3,  /* PB12 */
    HW_PIN_P4    = 4,  /* PB10 (USART3_TX console) */
    HW_PIN_P5    = 5,  /* PB11 (USART3_RX console) */
    HW_PIN_P6    = 6,  /* PA5  / TIM2_CH1 */
    HW_PIN_P7    = 7,  /* PD12 / TIM4_CH1 */
    HW_PIN_P8    = 8,  /* PD13 / TIM4_CH2 */
    HW_PIN_P9    = 9,  /* PD14 / TIM4_CH3 (Free with LCD!) */
    HW_PIN_LED_R = 10, /* PC0  (Active-Low) */
    HW_PIN_LED_G = 11, /* PC1  (Active-Low) */
    HW_PIN_LED_B = 12, /* PC2  (Active-Low) */
    HW_PIN_COUNT = 13
} hw_pin_id_t;

typedef enum {
    HW_PIN_MODE_IN  = 0,
    HW_PIN_MODE_OUT = 1,
    HW_PIN_MODE_OD  = 2,
} hw_pin_mode_t;

typedef enum {
    HW_PIN_PULL_NONE = 0,
    HW_PIN_PULL_UP   = 1,
    HW_PIN_PULL_DOWN = 2,
} hw_pin_pull_t;

#define HW_IO_OK            (0)
#define HW_IO_ERR_INVALID   (-1)
#define HW_IO_ERR_UNSUP     (-2)
#define HW_IO_ERR_CONFLICT  (-3)

int hw_pin_config(hw_pin_id_t pin, hw_pin_mode_t mode, hw_pin_pull_t pull);
int hw_pin_write(hw_pin_id_t pin, int value);
int hw_pin_read(hw_pin_id_t pin);

/* Onboard RGB LED helper: led_id = 1 (Red), 2 (Green), 3 (Blue) */
int hw_led_set(int led_id, int on);
int hw_led_get(int led_id);

/* Hardware Timer PWM (50 Hz servos to 25 kHz LED dimming) */
int hw_pwm_init(hw_pin_id_t pin, uint32_t freq_hz, uint32_t duty_us);
int hw_pwm_set_duty_us(hw_pin_id_t pin, uint32_t duty_us);
int  hw_pwm_set_duty_pct(hw_pin_id_t pin, float pct);
int  hw_pwm_deinit(hw_pin_id_t pin);
void hw_pwm_deinit_all(void);

#endif /* MINORCV_HW_IO_H */
