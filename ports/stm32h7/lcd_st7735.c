#if !defined(TARGET_STM32H7_HW)
#error "lcd_st7735.c must only be compiled when TARGET_STM32H7_HW is defined"
#endif

#include "lcd.h"
#include "board.h"
#include "stm32h743_regs.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

/* ============================================================================
 * Bare-Metal STM32H743 SPI2v2 Driver for OpenMV 1.8" ST7735/ST7789 LCD Shield
 *
 * Pinout (exact OpenMV4 omv_boardconfig.h):
 *   - P0 = PB15 : SPI2_MOSI (AF5)
 *   - P2 = PB13 : SPI2_SCK  (AF5)
 *   - P3 = PB12 : CS        (GPIO PP, active-LOW)
 *   - P6 = PA5  : BL        (GPIO PP, HIGH = ON)
 *   - P7 = PD12 : RST       (GPIO PP, active-LOW)
 *   - P8 = PD13 : RS / DC   (GPIO PP, 0 = Cmd, 1 = Data)
 *
 * Robustness improvements for stacked headers:
 *   1. SPI2 @ 15.0 MHz (PLL1_Q 120 MHz / 8): high refresh rate while keeping
 *      clean signal integrity through OpenMV4 shield headers.
 *   2. Separate CS pulses for CMD vs DATA (exact OpenMV SPIDisplay timing).
 *   3. Single contiguous TSIZE SPI transfer for entire frame (ZERO mid-frame
 *      SPE=0/1 toggles that can glitch ST7735 bit alignment!).
 *   4. Universal MIPI DCS init (0x01, 0x11, 0x3A=0x05, 0x36, 0x29).
 * ============================================================================ */

static uint8_t  s_lcd_inited = 0U;
static uint8_t  s_spi_fault  = 0U;
static uint32_t s_lcd_w      = 160U;
static uint32_t s_lcd_h      = 128U;

static void lcd_delay_ms(uint32_t ms) {
    uint32_t t0 = board_millis();
    while ((uint32_t)(board_millis() - t0) < ms) {
        __asm__ volatile("nop");
    }
}

static void lcd_short_delay(void) {
    for (volatile uint32_t i = 0U; i < 64U; ++i) {
        __asm__ volatile("nop");
    }
}

static void lcd_gpio_out(GPIO_TypeDef *port, uint32_t pin, int level) {
    port->MODER    = (port->MODER & ~(3UL << (pin * 2U))) | (1UL << (pin * 2U));
    port->OTYPER  &= ~(1UL << pin);
    port->OSPEEDR  = (port->OSPEEDR & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    port->BSRR     = level ? (1UL << pin) : (1UL << (pin + 16U));
}

static void lcd_gpio_af5(GPIO_TypeDef *port, uint32_t pin) {
    port->MODER    = (port->MODER & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    port->OTYPER  &= ~(1UL << pin);
    port->OSPEEDR  = (port->OSPEEDR & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    port->PUPDR   &= ~(3UL << (pin * 2U));
    if (pin < 8U) {
        port->AFRL = (port->AFRL & ~(0xFUL << (pin * 4U))) | (5UL << (pin * 4U));
    } else {
        port->AFRH = (port->AFRH & ~(0xFUL << ((pin - 8U) * 4U))) | (5UL << ((pin - 8U) * 4U));
    }
}

static inline void lcd_cs_low(void)   { GPIOB->BSRR = (1UL << (12U + 16U)); lcd_short_delay(); }
static inline void lcd_cs_high(void)  { lcd_short_delay(); GPIOB->BSRR = (1UL << 12U); lcd_short_delay(); }
static inline void lcd_rs_cmd(void)   { GPIOD->BSRR = (1UL << (13U + 16U)); lcd_short_delay(); }
static inline void lcd_rs_data(void)  { GPIOD->BSRR = (1UL << 13U);         lcd_short_delay(); }
static inline void lcd_rst_low(void)  { GPIOD->BSRR = (1UL << (12U + 16U)); }
static inline void lcd_rst_high(void) { GPIOD->BSRR = (1UL << 12U); }

/* Begin a single contiguous finite-TSIZE (<= 65535 B) SPI2 TX transaction */
static int spi2_begin_tx(uint32_t total_len) {
    if (total_len == 0U || total_len > 65535U || s_spi_fault) {
        return -1;
    }
    SPI2->CR1  = SPI_CR1_SSI;
    SPI2->CR2  = total_len;
    SPI2->IFCR = SPI_IFCR_ALL;
    SPI2->CR1  = SPI_CR1_SSI | SPI_CR1_SPE;
    SPI2->CR1  = SPI_CR1_SSI | SPI_CR1_SPE | SPI_CR1_CSTART;
    return 0;
}

static int spi2_stream_bytes(const uint8_t *buf, uint32_t len) {
    if (s_spi_fault) {
        return -1;
    }
    uint32_t t0 = board_millis();
    volatile uint8_t *txdr8 = (volatile uint8_t *)&SPI2->TXDR;
    for (uint32_t i = 0U; i < len; ++i) {
        while ((SPI2->SR & SPI_SR_TXP) == 0U) {
            if ((uint32_t)(board_millis() - t0) > 100U) {
                s_spi_fault = 1U;
                SPI2->CR1 = SPI_CR1_SSI;
                return -1;
            }
        }
        *txdr8 = buf[i];
    }
    return 0;
}

static int spi2_end_tx(void) {
    if (s_spi_fault) {
        return -1;
    }
    uint32_t t0 = board_millis();
    while ((SPI2->SR & SPI_SR_EOT) == 0U) {
        if ((uint32_t)(board_millis() - t0) > 100U) {
            s_spi_fault = 1U;
            SPI2->CR1 = SPI_CR1_SSI;
            return -1;
        }
    }
    SPI2->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC;
    SPI2->CR1  = SPI_CR1_SSI;
    return 0;
}

static void spi2_tx_block(const uint8_t *buf, uint32_t len) {
    if (spi2_begin_tx(len) == 0) {
        if (spi2_stream_bytes(buf, len) == 0) {
            (void)spi2_end_tx();
        }
    }
}

/* OpenMV-compatible separate CS pulses for command byte vs parameter bytes */
static void lcd_write_cmd(uint8_t cmd) {
    lcd_rs_cmd();
    lcd_cs_low();
    spi2_tx_block(&cmd, 1U);
    lcd_cs_high();
}

static void lcd_write_data(const uint8_t *data, uint32_t len) {
    if (len == 0U) {
        return;
    }
    lcd_rs_data();
    lcd_cs_low();
    spi2_tx_block(data, len);
    lcd_cs_high();
}

static void lcd_write_cmd_data(uint8_t cmd, const uint8_t *data, uint32_t len) {
    lcd_write_cmd(cmd);
    if (len > 0U) {
        lcd_write_data(data, len);
    }
}

static void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    uint8_t caset[4] = {
        (uint8_t)(x0 >> 8), (uint8_t)(x0 & 0xFFU),
        (uint8_t)(x1 >> 8), (uint8_t)(x1 & 0xFFU)
    };
    uint8_t raset[4] = {
        (uint8_t)(y0 >> 8), (uint8_t)(y0 & 0xFFU),
        (uint8_t)(y1 >> 8), (uint8_t)(y1 & 0xFFU)
    };
    lcd_write_cmd_data(0x2AU, caset, 4U); /* CASET */
    lcd_write_cmd_data(0x2BU, raset, 4U); /* RASET */
}

static void lcd_draw_rgb_test_bars(void) {
    if (!s_lcd_inited) {
        return;
    }
    static const uint16_t k_bar_colors[3] = { 0xF800U, 0x07E0U, 0x001FU }; /* R, G, B */
    uint8_t row_buf[160U * 2U];

    lcd_set_window(0U, 0U, (uint16_t)(s_lcd_w - 1U), (uint16_t)(s_lcd_h - 1U));
    lcd_write_cmd(0x2CU); /* RAMWR */

    uint32_t total_bytes = s_lcd_w * s_lcd_h * 2U;
    lcd_rs_data();
    lcd_cs_low();
    if (spi2_begin_tx(total_bytes) == 0) {
        for (uint32_t y = 0U; y < s_lcd_h; ++y) {
            uint16_t c = k_bar_colors[(y * 3U) / s_lcd_h];
            uint8_t hi = (uint8_t)(c >> 8);
            uint8_t lo = (uint8_t)(c & 0xFFU);
            for (uint32_t x = 0U; x < s_lcd_w; ++x) {
                row_buf[x * 2U + 0U] = hi;
                row_buf[x * 2U + 1U] = lo;
            }
            if (spi2_stream_bytes(row_buf, s_lcd_w * 2U) != 0) {
                break;
            }
        }
        (void)spi2_end_tx();
    }
    lcd_cs_high();
}

int lcd_init(uint8_t rotation, int bgr) {
    /* 1. Enable GPIOA/B/D and SPI2 clocks; force SPI123SEL = PLL1_Q (120 MHz)
     *    and pulse SPI2 reset so DFU :leave never leaves stale SPI2/clock state! */
    RCC->AHB4ENR  |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIODEN;
    RCC->D2CCIP1R  = (RCC->D2CCIP1R & ~(7UL << 12)); /* SPI123SEL = 000 (PLL1_Q = 120 MHz) */
    RCC->APB1LENR |= RCC_APB1LENR_SPI2EN;
    (void)RCC->APB1LENR;
    RCC->APB1LRSTR |= RCC_APB1LENR_SPI2EN;
    (void)RCC->APB1LRSTR;
    RCC->APB1LRSTR &= ~RCC_APB1LENR_SPI2EN;
    (void)RCC->APB1LRSTR;

    /* 2. Configure exact OpenMV4 H7 R2 LCD Shield pins */
    lcd_gpio_af5(GPIOB, 13U);       /* P2 = PB13: SPI2_SCK  */
    lcd_gpio_af5(GPIOB, 15U);       /* P0 = PB15: SPI2_MOSI */
    lcd_gpio_out(GPIOB, 12U, 1);    /* P3 = PB12: CS (HIGH) */
    lcd_gpio_out(GPIOA, 5U,  0);    /* P6 = PA5 : BL (OFF during init) */
    lcd_gpio_out(GPIOD, 12U, 1);    /* P7 = PD12: RST       */
    lcd_gpio_out(GPIOD, 13U, 1);    /* P8 = PD13: RS/DC     */

    /* 3. Configure SPI2: Master, Simplex TX, 8-bit, PLL1_Q(120 MHz) / 8 = 15.0 MHz.
     *    Set SSI=1 in CR1 BEFORE writing SSM|MASTER in CFG2 to prevent MODF! */
    s_spi_fault = 0U;
    SPI2->CR1  = SPI_CR1_SSI;
    SPI2->CFG1 = SPI_CFG1_MBR_DIV8 | SPI_CFG1_DSIZE_8BIT;
    SPI2->CFG2 = SPI_CFG2_AFCNTR | SPI_CFG2_SSM | SPI_CFG2_MASTER | SPI_CFG2_COMM_SIMPLEXTX;
    SPI2->IER  = 0U;
    SPI2->IFCR = SPI_IFCR_ALL;

    /* 4. Hardware Reset */
    lcd_rst_low();
    lcd_delay_ms(20U);
    lcd_rst_high();
    lcd_delay_ms(120U);

    /* 5. Universal MIPI DCS Init (exact OpenMV SPIDisplay sequence: ST7735 + ST7789!) */
    lcd_write_cmd(0x01U); /* SWRESET */
    lcd_delay_ms(120U);

    lcd_write_cmd(0x11U); /* SLPOUT */
    lcd_delay_ms(120U);

    uint8_t colmod = 0x05U; /* 16-bit RGB565 */
    lcd_write_cmd_data(0x3AU, &colmod, 1U);

    /* Rotation: 0=Portrait 128x160 (0x00), 1=Landscape 160x128 (0x60),
     *           2=Portrait 180 (0xC0),     3=Landscape 270 (0xA0) */
    uint8_t madctl = 0x60U;
    switch (rotation & 3U) {
        case 0U: madctl = 0x00U; s_lcd_w = 128U; s_lcd_h = 160U; break;
        case 1U: madctl = 0x60U; s_lcd_w = 160U; s_lcd_h = 128U; break;
        case 2U: madctl = 0xC0U; s_lcd_w = 128U; s_lcd_h = 160U; break;
        default: madctl = 0xA0U; s_lcd_w = 160U; s_lcd_h = 128U; break;
    }
    if (bgr) {
        madctl |= 0x08U;
    }
    lcd_write_cmd_data(0x36U, &madctl, 1U);
    lcd_write_cmd(0x20U); /* INVOFF */
    lcd_write_cmd(0x29U); /* DISPON */
    lcd_delay_ms(20U);

    s_lcd_inited = 1U;
    lcd_draw_rgb_test_bars();
    lcd_set_backlight(1);
    lcd_delay_ms(350U);
    lcd_fill(0x0000U);

    printf("  [LCD] ST7735 %lux%lu SPI2@15MHz init %s (SR=0x%08lX CFG1=0x%08lX CFG2=0x%08lX)\n",
           (unsigned long)s_lcd_w, (unsigned long)s_lcd_h,
           s_spi_fault ? "FAULT" : "OK",
           (unsigned long)SPI2->SR, (unsigned long)SPI2->CFG1, (unsigned long)SPI2->CFG2);
    if (s_spi_fault) {
        s_lcd_inited = 0U;
        return LCD_ERR_INVALID;
    }
    return LCD_OK;
}

void lcd_deinit(void) {
    lcd_set_backlight(0);
    if (s_lcd_inited) {
        lcd_write_cmd(0x28U); /* DISPOFF */
        s_lcd_inited = 0U;
    }
}

void lcd_set_backlight(int on) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    (void)RCC->AHB4ENR;
    lcd_gpio_out(GPIOA, 5U, on ? 1 : 0);
}

void lcd_fill(uint16_t rgb565) {
    if (!s_lcd_inited) {
        return;
    }
    uint8_t row_buf[160U * 2U];
    uint8_t hi = (uint8_t)(rgb565 >> 8);
    uint8_t lo = (uint8_t)(rgb565 & 0xFFU);
    for (uint32_t x = 0U; x < s_lcd_w; ++x) {
        row_buf[x * 2U + 0U] = hi;
        row_buf[x * 2U + 1U] = lo;
    }

    lcd_set_window(0U, 0U, (uint16_t)(s_lcd_w - 1U), (uint16_t)(s_lcd_h - 1U));
    lcd_write_cmd(0x2CU); /* RAMWR */

    uint32_t total_bytes = s_lcd_w * s_lcd_h * 2U;
    lcd_rs_data();
    lcd_cs_low();
    if (spi2_begin_tx(total_bytes) == 0) {
        for (uint32_t y = 0U; y < s_lcd_h; ++y) {
            if (spi2_stream_bytes(row_buf, s_lcd_w * 2U) != 0) {
                break;
            }
        }
        (void)spi2_end_tx();
    }
    lcd_cs_high();
}

int lcd_display_image(const image_t *img) {
    if (!s_lcd_inited || img == NULL || img->data == NULL || img->w == 0U || img->h == 0U ||
        (img->pixfmt != PIXFORMAT_RGB565 && img->pixfmt != PIXFORMAT_GRAYSCALE)) {
        return LCD_ERR_INVALID;
    }

    /* Fit image cleanly onto LCD (e.g. QVGA 320x240 -> 160x120 centered on 160x128!) */
    uint32_t dst_w = s_lcd_w;
    uint32_t dst_h = (img->h * dst_w) / img->w;
    if (dst_h > s_lcd_h) {
        dst_h = s_lcd_h;
        dst_w = (img->w * dst_h) / img->h;
    }
    if (dst_w == 0U || dst_h == 0U) {
        return LCD_ERR_INVALID;
    }

    uint32_t x_off = (s_lcd_w - dst_w) / 2U;
    uint32_t y_off = (s_lcd_h - dst_h) / 2U;

    lcd_set_window((uint16_t)x_off, (uint16_t)y_off,
                   (uint16_t)(x_off + dst_w - 1U),
                   (uint16_t)(y_off + dst_h - 1U));
    lcd_write_cmd(0x2CU); /* RAMWR */

    uint8_t line_buf[160U * 2U];
    uint32_t total_bytes = dst_w * dst_h * 2U;

    lcd_rs_data();
    lcd_cs_low();
    if (spi2_begin_tx(total_bytes) != 0) {
        lcd_cs_high();
        return LCD_ERR_INVALID;
    }

    const uint32_t x_step_fp = (img->w << 16) / dst_w;
    const uint32_t y_step_fp = (img->h << 16) / dst_h;
    uint32_t sy_fp = 0U;

    for (uint32_t dy = 0U; dy < dst_h; ++dy) {
        uint32_t sy = sy_fp >> 16;
        sy_fp += y_step_fp;

        if (img->pixfmt == PIXFORMAT_RGB565) {
            const uint16_t *src = &((const uint16_t *)img->data)[sy * img->w];
            if (img->w == dst_w * 2U) {
                /* Fast 2x downscale path for QVGA 320x240 -> 160x120 */
                for (uint32_t dx = 0U; dx < dst_w; ++dx) {
                    uint16_t px = src[dx << 1];
                    line_buf[dx * 2U + 0U] = (uint8_t)(px >> 8);
                    line_buf[dx * 2U + 1U] = (uint8_t)(px & 0xFFU);
                }
            } else {
                uint32_t sx_fp = 0U;
                for (uint32_t dx = 0U; dx < dst_w; ++dx) {
                    uint16_t px = src[sx_fp >> 16];
                    sx_fp += x_step_fp;
                    line_buf[dx * 2U + 0U] = (uint8_t)(px >> 8);
                    line_buf[dx * 2U + 1U] = (uint8_t)(px & 0xFFU);
                }
            }
        } else {
            const uint8_t *src = &img->data[sy * img->w];
            uint32_t sx_fp = 0U;
            for (uint32_t dx = 0U; dx < dst_w; ++dx) {
                uint8_t g = src[sx_fp >> 16];
                sx_fp += x_step_fp;
                uint16_t px = (uint16_t)(((uint16_t)(g >> 3) << 11) |
                                         ((uint16_t)(g >> 2) << 5)  |
                                         ((uint16_t)(g >> 3)));
                line_buf[dx * 2U + 0U] = (uint8_t)(px >> 8);
                line_buf[dx * 2U + 1U] = (uint8_t)(px & 0xFFU);
            }
        }

        if (spi2_stream_bytes(line_buf, dst_w * 2U) != 0) {
            break;
        }
    }

    (void)spi2_end_tx();
    lcd_cs_high();
    return s_spi_fault ? LCD_ERR_INVALID : LCD_OK;
}

uint32_t lcd_width(void) {
    return s_lcd_w;
}

uint32_t lcd_height(void) {
    return s_lcd_h;
}
