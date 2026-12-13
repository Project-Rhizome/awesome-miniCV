#if !defined(TARGET_STM32H7_HW)
#error "stm32_csi.c must only be compiled when TARGET_STM32H7_HW is defined"
#endif

#include "omv_csi.h"
#include "board.h"
#include "cortex_m7_cache.h"
#include "fb_alloc.h"
#include "framebuffer.h"
#include "mem_layout.h"
#include "stm32h743_regs.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

/* ============================================================================
 * STM32H743 Real Hardware CSI Driver — OpenMV4 H7 R2 (MT9M114 + DCMI + DMA2)
 *
 * Pinout verified directly against live OpenMV4 H7 R2 hardware registers:
 *   - XCLK   : PA8 (TIM1_CH1 AF1, 24.0 MHz @ 240 MHz TIM1 clock)
 *   - SCCB   : PB8 (I2C1_SCL AF4 OD), PB9 (I2C1_SDA AF4 OD), TIMINGR=0x20D09DE7
 *   - RESET  : PA10 (active-low), PWDN: PD7 (active-high), FSYNC: PB4
 *   - DCMI   : PA4(HSYNC), PA6(PIXCLK), PB7(VSYNC),
 *              PC6(D0), PC7(D1), PE0(D2), PE1(D3), PE4(D4), PB6(D5), PE5(D6), PE6(D7)
 *              (all AF13; PCKPOL=0, HSPOL=0, VSPOL=0)
 *   - DMA    : DMA2 Stream1 (DMAMUX1 Ch9 = req 75 DCMI), auto-chains >256 KB
 *              frames (e.g. VGA 640x480 Grayscale = 300 KB) via DMA2 TC IRQ.
 *   - Cache  : Executes scb_invalidate_dcache_by_addr() on 32B-aligned AXI
 *              vbuffer after every completed frame!
 * ============================================================================ */

#define MT9M114_CHIP_ID_REG         (0x0000U)
#define MT9M114_CHIP_ID_VAL         (0x2481U)
#define MT9M114_I2C_ADDR_PRIMARY    (0x48U) /* 7-bit address (8-bit 0x90) */
#define MT9M114_I2C_ADDR_ALT        (0x5DU)
#define MT9M114_COMMAND_REG         (0x0080U)
#define MT9M114_CMD_SET_STATE_BIT   (0x0002U) /* HOST_COMMAND_1 = Set State */
#define MT9M114_CMD_OK_BIT          (0x8000U) /* Bit 15 = OK */
#define MT9M114_CMD_HOST_SET_STATE  (MT9M114_CMD_OK_BIT | MT9M114_CMD_SET_STATE_BIT) /* 0x8002 */
#define MT9M114_SYSMGR_NEXT_STATE   (0xDC00U)
#define MT9M114_STATE_CONFIG_CHANGE (0x28U)

/* Minimum fb_alloc headroom preserved inside 400 KB AXI pool */
#define HW_CSI_MIN_FB_ALLOC_BYTES   (65536U)
#define DMA_MAX_WORDS_PER_BURST     (65535U)

static framebuffer_t s_fb;
static vbuffer_t    *s_active_vbuf = NULL;
static uint8_t       s_csi_inited  = 0U;
static uint8_t     s_i2c_addr     = MT9M114_I2C_ADDR_PRIMARY;
static uint16_t    s_chip_id      = 0U;
static pixformat_t s_pixfmt       = PIXFORMAT_INVALID;
static framesize_t s_framesize    = FRAMESIZE_INVALID;
static uint32_t    s_width        = 0U;
static uint32_t    s_height       = 0U;
static uint32_t    s_frame_bytes  = 0U;
static uint32_t    s_buf_count    = 0U;

static volatile uint32_t s_frame_seq     = 0U;
static volatile uint32_t s_vsync_count   = 0U;
static volatile uint32_t s_dropped_count = 0U;
static volatile uint8_t  s_frame_done    = 0U;
static volatile uint8_t  s_frame_ovr     = 0U;

/* Multi-burst DMA2 state for frames > 262,140 B (e.g. VGA 640x480 Gray = 307,200 B) */
static volatile uint32_t s_dma_rem_words = 0U;
static volatile uint32_t s_dma_next_addr = 0U;

static void hw_delay_ms(uint32_t ms) {
    uint32_t start = board_millis();
    while ((uint32_t)(board_millis() - start) < ms) {
        __asm__ volatile("nop");
    }
}

static void gpio_set_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af, int open_drain) {
    port->MODER   = (port->MODER & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    port->OSPEEDR |= (3UL << (pin * 2U));
    if (open_drain) {
        port->OTYPER |= (1UL << pin);
        port->PUPDR   = (port->PUPDR & ~(3UL << (pin * 2U))) | (1UL << (pin * 2U));
    } else {
        port->OTYPER &= ~(1UL << pin);
        port->PUPDR  &= ~(3UL << (pin * 2U));
    }
    if (pin < 8U) {
        port->AFRL = (port->AFRL & ~(0xFUL << (pin * 4U))) | (af << (pin * 4U));
    } else {
        port->AFRH = (port->AFRH & ~(0xFUL << ((pin - 8U) * 4U))) | (af << ((pin - 8U) * 4U));
    }
}

static void gpio_set_output(GPIO_TypeDef *port, uint32_t pin, int level) {
    port->MODER  = (port->MODER & ~(3UL << (pin * 2U))) | (1UL << (pin * 2U));
    port->OTYPER &= ~(1UL << pin);
    if (level) {
        port->BSRR = (1UL << pin);
    } else {
        port->BSRR = (1UL << (pin + 16U));
    }
}

/* ----------------------------------------------------------------------------
 * I2C1 Bare-Metal Master (16-bit register addressing for MT9M114)
 * ---------------------------------------------------------------------------- */

static void i2c1_init(void) {
    RCC->AHB4ENR  |= RCC_AHB4ENR_GPIOBEN;
    RCC->APB1LENR |= RCC_APB1LENR_I2C1EN;
    (void)RCC->APB1LENR;

    gpio_set_af(GPIOB, 8U, 4U, 1); /* PB8: I2C1_SCL (AF4 OD) */
    gpio_set_af(GPIOB, 9U, 4U, 1); /* PB9: I2C1_SDA (AF4 OD) */

    I2C1->CR1     = 0U;
    I2C1->TIMINGR = 0x20D09DE7UL;  /* 100 kHz @ 120 MHz APB1 (verified on H7 R2) */
    I2C1->CR1     = I2C_CR1_PE;
}

static int i2c1_wait_flag(uint32_t flag, uint32_t timeout_ms) {
    uint32_t t0 = board_millis();
    while ((I2C1->ISR & flag) == 0U) {
        if ((I2C1->ISR & I2C_ISR_NACKF) != 0U) {
            I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
            return -1;
        }
        if ((uint32_t)(board_millis() - t0) > timeout_ms) {
            return -2;
        }
    }
    return 0;
}

static int i2c1_write_bytes(uint8_t addr7, const uint8_t *buf, uint32_t len) {
    uint32_t t0 = board_millis();
    while ((I2C1->ISR & I2C_ISR_BUSY) != 0U) {
        if ((uint32_t)(board_millis() - t0) > 20U) { return -2; }
    }

    I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
    I2C1->CR2 = ((uint32_t)addr7 << 1) |
                (len << I2C_CR2_NBYTES_Pos) |
                I2C_CR2_AUTOEND |
                I2C_CR2_START;

    for (uint32_t i = 0U; i < len; ++i) {
        if (i2c1_wait_flag(I2C_ISR_TXIS, 20U) != 0) {
            return -1;
        }
        I2C1->TXDR = buf[i];
    }
    if (i2c1_wait_flag(I2C_ISR_STOPF, 20U) != 0) {
        return -1;
    }
    I2C1->ICR = I2C_ICR_STOPCF;
    return 0;
}

static int mt9m114_write8(uint16_t reg, uint8_t val) {
    uint8_t pkt[3] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFFU), val };
    return i2c1_write_bytes(s_i2c_addr, pkt, 3U);
}

static int mt9m114_write16(uint16_t reg, uint16_t val) {
    uint8_t pkt[4] = {
        (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFFU),
        (uint8_t)(val >> 8), (uint8_t)(val & 0xFFU)
    };
    return i2c1_write_bytes(s_i2c_addr, pkt, 4U);
}

static int mt9m114_read16(uint8_t addr7, uint16_t reg, uint16_t *out_val) {
    uint32_t t0 = board_millis();
    while ((I2C1->ISR & I2C_ISR_BUSY) != 0U) {
        if ((uint32_t)(board_millis() - t0) > 20U) { return -2; }
    }

    I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;

    /* Phase 1: Write 16-bit big-endian register address (no STOP -> repeated START) */
    I2C1->CR2 = ((uint32_t)addr7 << 1) | (2UL << I2C_CR2_NBYTES_Pos) | I2C_CR2_START;
    if (i2c1_wait_flag(I2C_ISR_TXIS, 20U) != 0) { return -1; }
    I2C1->TXDR = (uint8_t)(reg >> 8);
    if (i2c1_wait_flag(I2C_ISR_TXIS, 20U) != 0) { return -1; }
    I2C1->TXDR = (uint8_t)(reg & 0xFFU);
    if (i2c1_wait_flag(I2C_ISR_TC, 20U) != 0) { return -1; }

    /* Phase 2: Repeated START read 2 bytes + AUTOEND */
    I2C1->CR2 = ((uint32_t)addr7 << 1) |
                I2C_CR2_RD_WRN |
                (2UL << I2C_CR2_NBYTES_Pos) |
                I2C_CR2_AUTOEND |
                I2C_CR2_START;

    if (i2c1_wait_flag(I2C_ISR_RXNE, 20U) != 0) { return -1; }
    uint8_t hi = (uint8_t)I2C1->RXDR;
    if (i2c1_wait_flag(I2C_ISR_RXNE, 20U) != 0) { return -1; }
    uint8_t lo = (uint8_t)I2C1->RXDR;
    if (i2c1_wait_flag(I2C_ISR_STOPF, 20U) != 0) { return -1; }
    I2C1->ICR = I2C_ICR_STOPCF;

    *out_val = (uint16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
    return 0;
}

static int mt9m114_apply_config_change(void) {
    /* Ensure XDMA direct logical address access is active */
    (void)mt9m114_write16(0x098EU, 0x0000U);

    if (mt9m114_write8(MT9M114_SYSMGR_NEXT_STATE, MT9M114_STATE_CONFIG_CHANGE) != 0) {
        printf("  [MT9M114] write8(0xDC00) NACK\n");
        return -1;
    }
    if (mt9m114_write16(MT9M114_COMMAND_REG, MT9M114_CMD_HOST_SET_STATE) != 0) {
        printf("  [MT9M114] write16(0x0080) NACK\n");
        return -1;
    }

    /* Poll COMMAND_REGISTER until bit 1 (HOST_COMMAND_1) clears to 0 */
    uint16_t cmd = 0xFFFFU;
    uint32_t t0 = board_millis();
    while ((uint32_t)(board_millis() - t0) < 500U) {
        if (mt9m114_read16(s_i2c_addr, MT9M114_COMMAND_REG, &cmd) == 0) {
            if ((cmd & MT9M114_CMD_SET_STATE_BIT) == 0U) {
                uint16_t st = 0U;
                (void)mt9m114_read16(s_i2c_addr, 0xDC00U, &st);
                printf("  [MT9M114] config-change done: cmd=0x%04X sysmgr=0x%04X\n",
                       (unsigned)cmd, (unsigned)st);
                return 0;
            }
        }
        hw_delay_ms(5U);
    }
    uint16_t st = 0U;
    (void)mt9m114_read16(s_i2c_addr, 0xDC00U, &st);
    printf("  [MT9M114] config-change timeout: cmd=0x%04X sysmgr=0x%04X\n",
           (unsigned)cmd, (unsigned)st);
    return -1;
}

/* ----------------------------------------------------------------------------
 * XCLK (TIM1_CH1 PA8 @ 24 MHz) & DCMI / DMA2 Setup
 * ---------------------------------------------------------------------------- */

static void xclk_24mhz_init(void) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;

    gpio_set_af(GPIOA, 8U, 1U, 0); /* PA8: TIM1_CH1 (AF1) */

    TIM1->CR1   = 0U;
    TIM1->PSC   = 0U;
    TIM1->ARR   = 9U;   /* 240 MHz / (9 + 1) = 24.0 MHz */
    TIM1->CCR1  = 5U;   /* 50% duty cycle */
    TIM1->CCMR1 = TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE;
    TIM1->CCER  = TIM_CCER_CC1E;
    TIM1->BDTR  = TIM_BDTR_MOE;
    TIM1->EGR   = TIM_EGR_UG;
    TIM1->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void dcmi_gpio_and_periph_init(void) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN |
                    RCC_AHB4ENR_GPIOCEN | RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOEEN;
    RCC->AHB2ENR |= RCC_AHB2ENR_DCMIEN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    (void)RCC->AHB2ENR;

    /* DCMI AF13 pins verified on live OpenMV4 H7 R2 */
    gpio_set_af(GPIOA, 4U, 13U, 0); /* PA4: DCMI_HSYNC  */
    gpio_set_af(GPIOA, 6U, 13U, 0); /* PA6: DCMI_PIXCLK */
    gpio_set_af(GPIOB, 7U, 13U, 0); /* PB7: DCMI_VSYNC  */
    gpio_set_af(GPIOC, 6U, 13U, 0); /* PC6: DCMI_D0     */
    gpio_set_af(GPIOC, 7U, 13U, 0); /* PC7: DCMI_D1     */
    gpio_set_af(GPIOE, 0U, 13U, 0); /* PE0: DCMI_D2     */
    gpio_set_af(GPIOE, 1U, 13U, 0); /* PE1: DCMI_D3     */
    gpio_set_af(GPIOE, 4U, 13U, 0); /* PE4: DCMI_D4     */
    gpio_set_af(GPIOB, 6U, 13U, 0); /* PB6: DCMI_D5     */
    gpio_set_af(GPIOE, 5U, 13U, 0); /* PE5: DCMI_D6     */
    gpio_set_af(GPIOE, 6U, 13U, 0); /* PE6: DCMI_D7     */

    /* Route DMAMUX1 Channel 9 (DMA2 Stream1) -> DCMI (Request 75) */
    DMAMUX1->CCR[9] = DMAMUX1_REQ_DCMI;

    /* Enable DMA2_Stream1 and DCMI interrupts in NVIC */
    NVIC_ISER[NVIC_IRQ_DMA2_STREAM1 >> 5] = (1UL << (NVIC_IRQ_DMA2_STREAM1 & 31U));
    NVIC_ISER[NVIC_IRQ_DCMI >> 5]         = (1UL << (NVIC_IRQ_DCMI & 31U));
}

static void dma2_start_chunk(uint32_t dst_addr, uint32_t words) {
    DMA_Stream_TypeDef *st = &DMA2->STREAM[1];
    st->CR &= ~DMA_SxCR_EN;
    while ((st->CR & DMA_SxCR_EN) != 0U) {
    }
    DMA2->LIFCR = (0x3DUL << 6); /* Clear Stream1 flags */

    st->PAR  = (uint32_t)(uintptr_t)&DCMI->DR;
    st->M0AR = dst_addr;
    st->NDTR = words;
    st->FCR  = DMA_SxFCR_DMDIS | DMA_SxFCR_FTH_FULL;
    st->CR   = DMA_SxCR_DIR_P2M | DMA_SxCR_MINC |
               DMA_SxCR_PSIZE_32 | DMA_SxCR_MSIZE_32 |
               DMA_SxCR_PL_HIGH | DMA_SxCR_TCIE | DMA_SxCR_EN;
}

void DMA2_Stream1_IRQHandler(void) {
    DMA2->LIFCR = (0x3DUL << 6);

    if (s_dma_rem_words > 0U) {
        uint32_t chunk = (s_dma_rem_words > DMA_MAX_WORDS_PER_BURST)
                       ? DMA_MAX_WORDS_PER_BURST
                       : s_dma_rem_words;
        uint32_t addr = s_dma_next_addr;
        s_dma_rem_words -= chunk;
        s_dma_next_addr += chunk * 4U;
        dma2_start_chunk(addr, chunk);
    } else {
        s_vsync_count++;
        s_frame_done = 1U;
    }
}

void DCMI_IRQHandler(void) {
    uint32_t mis = DCMI->MIS;
    DCMI->ICR = DCMI_ICR_ALL;

    if ((mis & DCMI_MIS_OVR_MIS) != 0U) {
        s_frame_ovr = 1U;
        s_dropped_count++;
    }
    if ((mis & DCMI_MIS_FRAME_MIS) != 0U) {
        s_vsync_count++;
        s_frame_done = 1U;
    }
}

static int hw_reconfigure_sensor_and_fb(void) {
    if (s_pixfmt == PIXFORMAT_INVALID || s_framesize == FRAMESIZE_INVALID) {
        return CSI_OK;
    }

    uint32_t w = 0U, h = 0U;
    if (csi_framesize_dims(s_framesize, &w, &h) != CSI_OK) {
        return CSI_ERR_INVALID;
    }

    uint32_t bpp = (s_pixfmt == PIXFORMAT_RGB565) ? 2U : 1U;
    uint32_t frame_bytes = w * h * bpp;

    /* Adaptive OpenMV-style buffering inside 400 KB AXI pool (always >= 64 KB fb_alloc) */
    uint32_t pool_bytes = (uint32_t)mem_span(_fb_base, _fb_end);
    uint32_t max_fb_bytes = (pool_bytes > HW_CSI_MIN_FB_ALLOC_BYTES)
                          ? (pool_bytes - HW_CSI_MIN_FB_ALLOC_BYTES)
                          : 0U;
    uint32_t buf_count = 1U;
    if (frame_bytes * 3U <= max_fb_bytes) {
        buf_count = 3U;
    } else if (frame_bytes * 2U <= max_fb_bytes) {
        buf_count = 2U;
    } else if (frame_bytes <= max_fb_bytes) {
        buf_count = 1U;
    } else {
        return CSI_ERR_NOMEM;
    }

    s_active_vbuf = NULL;
    if (framebuffer_init(&s_fb, buf_count, frame_bytes) != 0) {
        return CSI_ERR_NOMEM;
    }

    /* Program MT9M114 output dimensions & pixel format */
    if (mt9m114_write16(0xC868U, (uint16_t)w) != 0 ||
        mt9m114_write16(0xC86AU, (uint16_t)h) != 0) {
        return CSI_ERR_NOT_READY;
    }

    /* 0x0102 = RGB565 LE; 0x0002 = YUV422 (DCMI BSM_1_OF_2 drops U/V in hardware!) */
    uint16_t fmt_val = (s_pixfmt == PIXFORMAT_RGB565) ? 0x0102U : 0x0002U;
    if (mt9m114_write16(0xC86CU, fmt_val) != 0 ||
        mt9m114_apply_config_change() != 0) {
        return CSI_ERR_NOT_READY;
    }

    s_width       = w;
    s_height      = h;
    s_frame_bytes = frame_bytes;
    s_buf_count   = buf_count;
    return CSI_OK;
}

/* ----------------------------------------------------------------------------
 * Public omv_csi API Implementation
 * ---------------------------------------------------------------------------- */

int csi_init(void) {
    s_pixfmt        = PIXFORMAT_INVALID;
    s_framesize     = FRAMESIZE_INVALID;
    s_width         = 0U;
    s_height        = 0U;
    s_frame_bytes   = 0U;
    s_buf_count     = 0U;
    s_frame_seq     = 0U;
    s_vsync_count   = 0U;
    s_dropped_count = 0U;

    /* 1. Power & GPIO setup (OpenMV4 H7 R2 verified pins) */
    dcmi_gpio_and_periph_init();
    gpio_set_output(GPIOD, 7U, 0);  /* PD7: PWDN = 0 (powered ON) */
    gpio_set_output(GPIOB, 4U, 0);  /* PB4: FSYNC = 0 */
    gpio_set_output(GPIOA, 10U, 0); /* PA10: RESET = 0 (assert reset) */

    /* 2. Start 24 MHz XCLK on PA8 (TIM1_CH1) */
    xclk_24mhz_init();
    hw_delay_ms(10U);

    /* 3. Release MT9M114 reset and wait for internal microcontroller boot */
    gpio_set_output(GPIOA, 10U, 1);
    hw_delay_ms(60U);

    /* 4. Initialize I2C1 and probe MT9M114 CHIP_ID (0x2481) */
    i2c1_init();

    uint16_t cid = 0U;
    if (mt9m114_read16(MT9M114_I2C_ADDR_PRIMARY, MT9M114_CHIP_ID_REG, &cid) == 0 &&
        cid == MT9M114_CHIP_ID_VAL) {
        s_i2c_addr = MT9M114_I2C_ADDR_PRIMARY;
        s_chip_id  = cid;
    } else if (mt9m114_read16(MT9M114_I2C_ADDR_ALT, MT9M114_CHIP_ID_REG, &cid) == 0 &&
               cid == MT9M114_CHIP_ID_VAL) {
        s_i2c_addr = MT9M114_I2C_ADDR_ALT;
        s_chip_id  = cid;
    } else {
        return CSI_ERR_NOT_READY;
    }

    /* 5. Enable XDMA direct logical variable access & parallel output port (0x001A) */
    uint16_t reg1a = 0U;
    (void)mt9m114_read16(s_i2c_addr, 0x001AU, &reg1a);
    /* Ensure PARALLEL_ENABLE (bit 9) = 1, MIPI_TX_EN (bit 8) = 0, OE_N (bit 3) = 0, RESET (bit 0) = 0 */
    uint16_t new1a = (uint16_t)((reg1a & ~(0x0109U)) | 0x0200U);
    (void)mt9m114_write16(0x001AU, new1a);
    printf("  [MT9M114] reg 0x001A: 0x%04X -> 0x%04X\n", (unsigned)reg1a, (unsigned)new1a);
    (void)mt9m114_write16(0x098EU, 0x0000U);
    hw_delay_ms(5U);

    static const struct { uint16_t reg; uint16_t val; } k_mt9m114_init[] = {
        { 0x0016U, 0x006FU }, /* PAD_SLEW */
        { 0x001EU, 0x0777U }, /* PAD_SLEW2 */
        { 0x0982U, 0x000BU }, /* PLL_DIV */
        { 0x098AU, 0x480CU }, /* PLL_P3 */
        { 0xC800U, 0x0000U }, /* Y_ADDR_START = 0 */
        { 0xC802U, 0x0000U }, /* X_ADDR_START = 0 */
        { 0xC804U, 0x03CDU }, /* Y_ADDR_END   = 973 */
        { 0xC806U, 0x050DU }, /* X_ADDR_END   = 1293 */
        { 0xC808U, 0x02DCU }, /* PIXCLK_H (48 MHz) */
        { 0xC80AU, 0x6C00U }, /* PIXCLK_L */
        { 0xC80CU, 0x0001U }, /* ROW_SPEED */
        { 0xC812U, 0x0210U }, /* FRAME_LEN_LINES = 528 */
        { 0xC814U, 0x049EU }, /* LINE_LEN_PCK    = 1182 */
        { 0xC834U, 0x0333U }, /* READ_MODE (binning/mirror) */
        { 0xC858U, 0x0280U }, /* CROP_WINDOW_WIDTH  = 640 */
        { 0xC85AU, 0x01E0U }, /* CROP_WINDOW_HEIGHT = 480 */
        { 0xC85CU, 0x0342U }, /* CROP_MODE = auto */
        { 0xC86EU, 0x0018U }, /* OUTPUT_FORMAT_YUV */
        { 0xC870U, 0x00FAU }, /* OUTPUT_FORMAT_RGB */
    };

    for (size_t i = 0U; i < (sizeof(k_mt9m114_init) / sizeof(k_mt9m114_init[0])); ++i) {
        if (mt9m114_write16(k_mt9m114_init[i].reg, k_mt9m114_init[i].val) != 0) {
            printf("  [MT9M114] init write fail at reg=0x%04X\n", (unsigned)k_mt9m114_init[i].reg);
            return CSI_ERR_NOT_READY;
        }
    }

    /* Trigger initial config change so MT9M114 transitions to STREAMING (0x31) */
    (void)mt9m114_apply_config_change();

    s_csi_inited = 1U;
    return CSI_OK;
}

void csi_deinit(void) {
    DCMI->CR  = 0U;
    DCMI->IER = 0U;
    DMA2->STREAM[1].CR &= ~DMA_SxCR_EN;
    s_csi_inited  = 0U;
    s_buf_count   = 0U;
    s_active_vbuf = NULL;
    framebuffer_deinit(&s_fb);
}

int csi_set_pixformat(pixformat_t pixfmt) {
    if (!s_csi_inited) {
        return CSI_ERR_NOT_READY;
    }
    if (pixfmt != PIXFORMAT_RGB565 && pixfmt != PIXFORMAT_GRAYSCALE) {
        return CSI_ERR_INVALID;
    }
    s_pixfmt = pixfmt;
    return hw_reconfigure_sensor_and_fb();
}

int csi_set_framesize(framesize_t framesize) {
    if (!s_csi_inited) {
        return CSI_ERR_NOT_READY;
    }
    uint32_t w = 0U, h = 0U;
    if (csi_framesize_dims(framesize, &w, &h) != CSI_OK) {
        return CSI_ERR_INVALID;
    }
    s_framesize = framesize;
    return hw_reconfigure_sensor_and_fb();
}

int csi_snapshot(image_t *img, uint32_t timeout_ms) {
    if (!s_csi_inited || s_frame_bytes == 0U) {
        return CSI_ERR_NOT_READY;
    }
    if (img == NULL) {
        return CSI_ERR_INVALID;
    }

    if (s_active_vbuf != NULL) {
        (void)framebuffer_release(&s_fb, s_active_vbuf);
        s_active_vbuf = NULL;
    }

    vbuffer_t *vb = framebuffer_get_free(&s_fb);
    if (vb == NULL) {
        return CSI_ERR_NOMEM;
    }

    /* Prepare single-shot DCMI + DMA2 transfer into 32B-aligned AXI vbuffer */
    uint32_t total_words = s_frame_bytes >> 2;
    uint32_t first_chunk = (total_words > DMA_MAX_WORDS_PER_BURST)
                         ? DMA_MAX_WORDS_PER_BURST
                         : total_words;

    s_frame_done    = 0U;
    s_frame_ovr     = 0U;
    s_dma_rem_words = total_words - first_chunk;
    s_dma_next_addr = (uint32_t)(uintptr_t)vb->data + (first_chunk * 4U);

    DCMI->CR  = 0U;
    DCMI->ICR = DCMI_ICR_ALL;
    DCMI->IER = DCMI_IER_FRAME_IE | DCMI_IER_OVR_IE;

    dma2_start_chunk((uint32_t)(uintptr_t)vb->data, first_chunk);

    /* Enable DCMI in snapshot mode; hardware BSM_1_OF_2 extracts Y8 for Grayscale! */
    uint32_t cr = DCMI_CR_ENABLE | DCMI_CR_CM_SNAPSHOT;
    if (s_pixfmt == PIXFORMAT_GRAYSCALE) {
        cr |= DCMI_CR_BSM_1_OF_2;
    }
    DCMI->CR = cr;
    DCMI->CR = cr | DCMI_CR_CAPTURE;

    uint32_t t0 = board_millis();
    while (!s_frame_done) {
        if ((uint32_t)(board_millis() - t0) > timeout_ms) {
            printf("  [DCMI TIMEOUT] CR=0x%08lX SR=0x%08lX RIS=0x%08lX NDTR=%lu LISR=0x%08lX\n",
                   (unsigned long)DCMI->CR, (unsigned long)DCMI->SR,
                   (unsigned long)DCMI->RIS, (unsigned long)DMA2->STREAM[1].NDTR,
                   (unsigned long)DMA2->LISR);
            DCMI->CR = 0U;
            DMA2->STREAM[1].CR &= ~DMA_SxCR_EN;
            vb->w = s_width; vb->h = s_height; vb->pixfmt = s_pixfmt; vb->size = 0U;
            (void)framebuffer_push(&s_fb, vb);
            vbuffer_t *drop = framebuffer_pop(&s_fb);
            if (drop != NULL) { (void)framebuffer_release(&s_fb, drop); }
            return CSI_ERR_TIMEOUT;
        }
        __asm__ volatile("wfi");
    }

    DCMI->CR = 0U;
    DMA2->STREAM[1].CR &= ~DMA_SxCR_EN;

    /* Mandatory Cortex-M7 D-Cache Invalidate on 32B-aligned AXI SRAM framebuffer! */
    scb_invalidate_dcache_by_addr(vb->data, s_frame_bytes);

    vb->w      = s_width;
    vb->h      = s_height;
    vb->pixfmt = s_pixfmt;
    vb->size   = s_frame_bytes;
    vb->seq    = ++s_frame_seq;
    (void)framebuffer_push(&s_fb, vb);

    vbuffer_t *ready = framebuffer_pop(&s_fb);
    if (ready == NULL) {
        return CSI_ERR_TIMEOUT;
    }
    s_active_vbuf = ready;
    framebuffer_vbuf_to_image(ready, img);
    return CSI_OK;
}

const char *csi_get_backend_name(void) {
    return (s_chip_id == MT9M114_CHIP_ID_VAL)
         ? "openmv4-h7-r2-mt9m114 (DCMI + DMA2 + D-Cache)"
         : "openmv4-h7-r2-dcmi (unprobed)";
}

uint32_t csi_get_frame_seq(void) {
    return s_frame_seq;
}

uint32_t csi_get_dropped_frames(void) {
    return s_dropped_count;
}

uint32_t csi_get_vsync_count(void) {
    return s_vsync_count;
}

uint32_t csi_get_buffer_count(void) {
    return s_buf_count;
}
