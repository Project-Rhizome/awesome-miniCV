#if !defined(TARGET_STM32H7_HW)
#error "stm32_csi.c must only be compiled when TARGET_STM32H7_HW is defined"
#endif

#include "omv_csi.h"
#include "board.h"
#include "cortex_m7_cache.h"
#include "csi_stream_ring.h"
#include "dwt_perf.h"
#include "fb_alloc.h"
#include "framebuffer.h"
#include "mem_layout.h"
#include "stm32h743_regs.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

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

/* Cached MT9M114 hardware output state (avoids redundant I2C config-changes) */
static uint32_t    s_sensor_w        = 0U;
static uint32_t    s_sensor_h        = 0U;
static pixformat_t s_sensor_pixfmt   = PIXFORMAT_INVALID;
static uint32_t    s_consec_timeouts = 0U;

static volatile uint32_t s_frame_seq     = 0U;
static volatile uint32_t s_vsync_count   = 0U;
static volatile uint32_t s_dropped_count = 0U;
static volatile uint32_t s_fb_generation = 0U;
static volatile uint8_t  s_frame_done    = 0U;
static volatile uint8_t  s_frame_ovr     = 0U;

/* Multi-burst DMA2 state for Mode A single-shot frames > 262,140 B */
static volatile uint32_t s_dma_rem_words = 0U;
static volatile uint32_t s_dma_next_addr = 0U;

/* Mode A background continuous multi-buffer capture state (s_buf_count >= 2) */
static volatile uint8_t     s_cont_mode  = 0U;
static vbuffer_t *volatile  s_dma_vbuf   = NULL;
static volatile uint32_t    s_vbuf_ts_ms[FB_MAX_BUFFERS];

/* Mode B: Zero-Framebuffer DCMI + DMA2 Double-Buffer (DBM) line-streaming state */
static volatile uint8_t  s_stream_mode          = 0U;
static volatile uint32_t s_stream_last_done_cyc = 0U;
static csi_stream_ring_t s_stream_ring;

static inline uint32_t csi_irq_lock(void) {
    uint32_t primask;
    __asm__ volatile("mrs %0, primask\ncpsid i\n" : "=r"(primask) :: "memory");
    return primask;
}

static inline void csi_irq_unlock(uint32_t primask) {
    __asm__ volatile("msr primask, %0\n" :: "r"(primask) : "memory");
}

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

static void dcmi_dma2_stop(void) {
    DCMI->CR  = 0U;
    DCMI->IER = 0U;
    DCMI->ICR = DCMI_ICR_ALL;

    DMA_Stream_TypeDef *st = &DMA2->STREAM[1];
    st->CR &= ~(DMA_SxCR_TCIE | DMA_SxCR_EN);
    while ((st->CR & DMA_SxCR_EN) != 0U) {
    }
    DMA2->LIFCR = (0x3DUL << 6);
}

static void dma2_start_chunk_ex(uint32_t dst_addr, uint32_t words, int enable_tcie) {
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
               DMA_SxCR_PL_HIGH | (enable_tcie ? DMA_SxCR_TCIE : 0UL) | DMA_SxCR_EN;
}

static void dma2_start_chunk(uint32_t dst_addr, uint32_t words) {
    dma2_start_chunk_ex(dst_addr, words, 1);
}

static void mode_a_cont_arm_vbuf_locked(vbuffer_t *vb, int reset_dcmi) {
    s_dma_vbuf  = vb;
    s_frame_ovr = 0U;
    dma2_start_chunk_ex((uint32_t)(uintptr_t)vb->data, s_frame_bytes >> 2, 0);

    uint32_t cr = DCMI_CR_ENABLE | DCMI_CR_CM_SNAPSHOT;
    if (s_pixfmt == PIXFORMAT_GRAYSCALE) {
        cr |= DCMI_CR_BSM_1_OF_2;
    }
    if (reset_dcmi) {
        DCMI->CR  = 0U;
        DCMI->ICR = DCMI_ICR_ALL;
        DCMI->IER = DCMI_IER_FRAME_IE | DCMI_IER_OVR_IE;
        DCMI->CR  = cr;
    }
    DCMI->CR = cr | DCMI_CR_CAPTURE;
}

static void mode_a_cont_kick_locked(int reset_dcmi) {
    if (!s_cont_mode || s_dma_vbuf != NULL) {
        return;
    }
    vbuffer_t *next = framebuffer_get_free(&s_fb);
    /* In 3-buffer mode, if 2 frames are already queued in READY, recycle the oldest
     * so DMA keeps capturing fresh frames while leaving 1 READY frame for instant pop. */
    if (next == NULL && s_buf_count >= 3U && framebuffer_ready_count(&s_fb) >= 2U) {
        vbuffer_t *drop = framebuffer_pop(&s_fb);
        if (drop != NULL) {
            (void)framebuffer_release(&s_fb, drop);
            s_dropped_count++;
            next = framebuffer_get_free(&s_fb);
        }
    }
    if (next != NULL) {
        mode_a_cont_arm_vbuf_locked(next, reset_dcmi);
    }
}

static void mode_a_cont_stop(void) {
    uint32_t key = csi_irq_lock();
    s_cont_mode = 0U;
    dcmi_dma2_stop();
    if (s_dma_vbuf != NULL) {
        (void)framebuffer_release(&s_fb, s_dma_vbuf);
        s_dma_vbuf = NULL;
    }
    vbuffer_t *vb;
    while ((vb = framebuffer_pop(&s_fb)) != NULL) {
        (void)framebuffer_release(&s_fb, vb);
    }
    s_frame_done = 0U;
    s_frame_ovr  = 0U;
    csi_irq_unlock(key);
}

void DMA2_Stream1_IRQHandler(void) {
    DMA2->LIFCR = (0x3DUL << 6);

    if (s_stream_mode) {
        /* Double-Buffer Mode (DBM): if CT==1 hardware switched to M1AR so M0AR (0) finished! */
        uint8_t finished_idx = ((DMA2->STREAM[1].CR & DMA_SxCR_CT) != 0U) ? 0U : 1U;
        if (csi_stream_ring_isr_push(&s_stream_ring, finished_idx)) {
            s_stream_last_done_cyc = dwt_cycles();
            DCMI->CR = 0U;
            DMA2->STREAM[1].CR &= ~(DMA_SxCR_TCIE | DMA_SxCR_EN);
            s_vsync_count++;
            s_frame_done = 1U;
        }
        return;
    }

    if (s_cont_mode) {
        return;
    }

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
        if (s_stream_mode) {
            s_stream_ring.overruns++;
        }
    }

    if (s_cont_mode) {
        if ((mis & DCMI_MIS_FRAME_MIS) != 0U) {
            s_vsync_count++;
            vbuffer_t *vb = s_dma_vbuf;
            int need_reset = 0;
            if (vb != NULL) {
                /* Wait briefly for final DMA2 burst to drain from DCMI FIFO if FRAME_MIS beat it */
                DMA_Stream_TypeDef *st = &DMA2->STREAM[1];
                uint32_t spin = 128U;
                while (st->NDTR != 0U && (st->CR & DMA_SxCR_EN) != 0U && --spin > 0U) {
                    __asm__ volatile("nop");
                }
                if (!s_frame_ovr && st->NDTR == 0U) {
                    vb->w      = s_width;
                    vb->h      = s_height;
                    vb->pixfmt = s_pixfmt;
                    vb->size   = s_frame_bytes;
                    s_vbuf_ts_ms[vb->index] = board_millis();
                    s_dma_vbuf = NULL;
                    if (framebuffer_push(&s_fb, vb) != 0) {
                        (void)framebuffer_release(&s_fb, vb);
                        s_dropped_count++;
                    }
                } else {
                    s_dropped_count++;
                    need_reset = 1;
                }
            }
            if (s_dma_vbuf != NULL) {
                mode_a_cont_arm_vbuf_locked(s_dma_vbuf, need_reset);
            } else {
                mode_a_cont_kick_locked(need_reset);
            }
        }
        return;
    }

    if ((mis & DCMI_MIS_FRAME_MIS) != 0U) {
        s_vsync_count++;
        s_frame_done = 1U;
    }
}

/* ============================================================================
 * MT9M114 Sensor Optimization, Errata, AWB CCM & Color-Pipeline Tables
 * (Stored in Flash .rodata — zero ITCM/DTCM/AXI RAM cost!)
 * ============================================================================ */

static const uint16_t k_mt9m114_opt_regs[][2] = {
    /* Sensor Optimization (onsemi MT9M114 recommended init) */
    { 0x316AU, 0x8270U },
    { 0x316CU, 0x8270U },
    { 0x3ED0U, 0x2305U },
    { 0x3ED2U, 0x77CFU },
    { 0x316EU, 0x8202U },
    { 0x3180U, 0x87FFU },
    { 0x30D4U, 0x6080U },
    { 0xA802U, 0x0008U },
    /* Errata 1 (Column Bands mitigation) */
    { 0x3E14U, 0xFF39U },
};

/* Burst write starting at 0xC892 (CAM_AWB_CCM_L/M/R 3x3 color matrices) */
static const uint8_t k_mt9m114_awb_ccm[] = {
    0xC8U, 0x92U,
    0x02U, 0x67U, 0xFFU, 0x1AU, 0xFFU, 0xB3U, 0xFFU, 0x80U, 0x01U, 0x66U, 0x00U, 0x03U,
    0xFFU, 0x9AU, 0xFEU, 0xB4U, 0x02U, 0x4DU, 0x01U, 0xBFU, 0xFFU, 0x01U, 0xFFU, 0xF3U,
    0xFFU, 0x75U, 0x01U, 0x98U, 0xFFU, 0xFDU, 0xFFU, 0x9AU, 0xFEU, 0xE7U, 0x02U, 0xA8U,
    0x01U, 0xD9U, 0xFFU, 0x26U, 0xFFU, 0xF3U, 0xFFU, 0xB3U, 0x01U, 0x32U, 0xFFU, 0xE8U,
    0xFFU, 0xDAU, 0xFEU, 0xCDU, 0x02U, 0xC2U,
};

/* Burst write starting at 0xC8F4 (CAM_AWB_AWB_WEIGHTS[0..7]) */
static const uint8_t k_mt9m114_awb_weights[] = {
    0xC8U, 0xF4U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xE7U, 0x24U,
    0x15U, 0x83U, 0x20U, 0x45U, 0x03U, 0xFFU, 0x00U, 0x7CU,
};

static const struct { uint16_t reg; uint8_t val; } k_mt9m114_cpipe_8[] = {
    { 0xC92AU, 0x80U }, /* CAM_LL_START_SATURATION */
    { 0xC92BU, 0x4BU }, /* CAM_LL_END_SATURATION */
    { 0xC92CU, 0x00U }, /* CAM_LL_START_DESATURATION */
    { 0xC92DU, 0xFFU }, /* CAM_LL_END_DESATURATION */
    { 0xC92EU, 0x3CU }, /* CAM_LL_START_DEMOSAIC */
    { 0xC92FU, 0x02U }, /* CAM_LL_START_AP_GAIN */
    { 0xC930U, 0x06U }, /* CAM_LL_START_AP_THRESH */
    { 0xC931U, 0x64U }, /* CAM_LL_STOP_DEMOSAIC */
    { 0xC932U, 0x01U }, /* CAM_LL_STOP_AP_GAIN */
    { 0xC933U, 0x0CU }, /* CAM_LL_STOP_AP_THRESH */
    { 0xC934U, 0x3CU }, /* CAM_LL_START_NR_RED */
    { 0xC935U, 0x3CU }, /* CAM_LL_START_NR_GREEN */
    { 0xC936U, 0x3CU }, /* CAM_LL_START_NR_BLUE */
    { 0xC937U, 0x0FU }, /* CAM_LL_START_NR_THRESH */
    { 0xC938U, 0x64U }, /* CAM_LL_STOP_NR_RED */
    { 0xC939U, 0x64U }, /* CAM_LL_STOP_NR_GREEN */
    { 0xC93AU, 0x64U }, /* CAM_LL_STOP_NR_BLUE */
    { 0xC93BU, 0x32U }, /* CAM_LL_STOP_NR_THRESH */
    { 0xC942U, 0x38U }, /* CAM_LL_START_CONTRAST_GRADIENT */
    { 0xC943U, 0x30U }, /* CAM_LL_STOP_CONTRAST_GRADIENT */
    { 0xC944U, 0x50U }, /* CAM_LL_START_CONTRAST_LUMA_PERCENTAGE */
    { 0xC945U, 0x19U }, /* CAM_LL_STOP_CONTRAST_LUMA_PERCENTAGE */
    { 0xC950U, 0x05U }, /* CAM_LL_CLUSTER_DC_GATE_PERCENTAGE */
    { 0xC951U, 0x40U }, /* CAM_LL_SUMMING_SENSITIVITY_FACTOR */
    { 0xC87AU, 0x37U }, /* CAM_AET_TARGET_AVERAGE_LUMA (55 = natural exposure) */
    { 0xC87BU, 0x1BU }, /* CAM_AET_TARGET_AVERAGE_LUMA_DARK */
    { 0xC878U, 0x00U }, /* CAM_AET_AEMODE */
    { 0xB42AU, 0x05U }, /* CCM_DELTA_GAIN */
    { 0xA80AU, 0x20U }, /* AE_TRACK_AE_TRACKING_DAMPENING_SPEED */
};

static const uint16_t k_mt9m114_cpipe_16[][2] = {
    { 0xC926U, 0x0020U }, /* CAM_LL_START_BRIGHTNESS */
    { 0xC928U, 0x009AU }, /* CAM_LL_STOP_BRIGHTNESS */
    { 0xC946U, 0x0070U }, /* CAM_LL_START_GAIN_METRIC */
    { 0xC948U, 0x00F3U }, /* CAM_LL_STOP_GAIN_METRIC */
    { 0xC952U, 0x0020U }, /* CAM_LL_START_TARGET_LUMA_BM */
    { 0xC954U, 0x009AU }, /* CAM_LL_STOP_TARGET_LUMA_BM */
    { 0xC93CU, 0x0020U }, /* CAM_LL_START_CONTRAST_BM */
    { 0xC93EU, 0x009AU }, /* CAM_LL_STOP_CONTRAST_BM */
    { 0xC940U, 0x00DCU }, /* CAM_LL_GAMMA */
    { 0xC94AU, 0x0230U }, /* CAM_LL_START_FADE_TO_BLACK_LUMA */
    { 0xC94CU, 0x0010U }, /* CAM_LL_STOP_FADE_TO_BLACK_LUMA */
    { 0xC94EU, 0x01CDU }, /* CAM_LL_CLUSTER_DC_TH_BM */
    { 0xC890U, 0x0080U }, /* CAM_AET_TARGET_GAIN */
    { 0xC886U, 0x0100U }, /* CAM_AET_AE_MAX_VIRT_AGAIN */
    { 0xC87CU, 0x005AU }, /* CAM_AET_BLACK_CLIPPING_TARGET */
};

/* Program MT9M114 output dimensions, pixel format, AWB clip window, and 5x5 AE
 * statistics grid window cleanly via its internal ISP MCU. */
static int hw_configure_mt9m114_output(uint32_t w, uint32_t h, pixformat_t pixfmt) {
    if (s_sensor_w == w && s_sensor_h == h && s_sensor_pixfmt == pixfmt) {
        return CSI_OK;
    }

    uint16_t ae_tile_w = (uint16_t)((w >= 5U) ? ((w / 5U) - 1U) : (w - 1U));
    uint16_t ae_tile_h = (uint16_t)((h >= 5U) ? ((h / 5U) - 1U) : (h - 1U));

    /* For full-width 1280px Mode B (720p/960p), open the entire 1296x976 readout
     * window (1280x960 active after 8px ISP demosaic border) so zero columns are clipped.
     * For <=640px modes (QQQVGA..VGA), use MT9M114's 30 FPS factory window (4..971 / 720p
     * crop) which preserves full vertical blanking and locks Mode A at 30.0 FPS! */
    uint16_t y_start = (w > 640U) ? 0U    : 4U;
    uint16_t x_start = (w > 640U) ? 0U    : 4U;
    uint16_t y_end   = (w > 640U) ? 975U  : 971U;
    uint16_t x_end   = (w > 640U) ? 1295U : 1291U;
    uint16_t crop_y  = (h > 720U) ? 0U    : 120U;
    uint16_t crop_h  = (h > 720U) ? 960U  : 720U;

    /* 0x0102 = RGB565 LE (SWAP_BYTES=1); 0x0002 = YUV422 (DCMI BSM_1_OF_2 -> Y8) */
    uint16_t fmt_val = (pixfmt == PIXFORMAT_RGB565) ? 0x0102U : 0x0002U;
    if (mt9m114_write16(0xC800U, y_start) != 0 ||          /* cam_sensor_cfg_y_addr_start */
        mt9m114_write16(0xC802U, x_start) != 0 ||          /* cam_sensor_cfg_x_addr_start */
        mt9m114_write16(0xC804U, y_end) != 0 ||            /* cam_sensor_cfg_y_addr_end   */
        mt9m114_write16(0xC806U, x_end) != 0 ||            /* cam_sensor_cfg_x_addr_end   */
        mt9m114_write16(0xC854U, 0U) != 0 ||               /* cam_crop_window_xoffset     */
        mt9m114_write16(0xC856U, crop_y) != 0 ||           /* cam_crop_window_yoffset     */
        mt9m114_write16(0xC858U, 1280U) != 0 ||            /* cam_crop_window_width       */
        mt9m114_write16(0xC85AU, crop_h) != 0 ||           /* cam_crop_window_height      */
        mt9m114_write8(0xC85CU, 0x03U) != 0 ||             /* 8-bit cam_crop_cropmode = AUTO */
        mt9m114_write16(0xC868U, (uint16_t)w) != 0 ||      /* cam_output_width */
        mt9m114_write16(0xC86AU, (uint16_t)h) != 0 ||      /* cam_output_height */
        mt9m114_write16(0xC86CU, fmt_val) != 0 ||          /* cam_output_format */
        /* AWB clip window MUST match output dimensions */
        mt9m114_write16(0xC914U, 0U) != 0 ||
        mt9m114_write16(0xC916U, 0U) != 0 ||
        mt9m114_write16(0xC918U, (uint16_t)(w - 1U)) != 0 ||
        mt9m114_write16(0xC91AU, (uint16_t)(h - 1U)) != 0 ||
        /* AE 5x5 tile initial window MUST be (w/5)-1 x (h/5)-1 (fixes whiteout!) */
        mt9m114_write16(0xC91CU, 0U) != 0 ||
        mt9m114_write16(0xC91EU, 0U) != 0 ||
        mt9m114_write16(0xC920U, ae_tile_w) != 0 ||
        mt9m114_write16(0xC922U, ae_tile_h) != 0 ||
        mt9m114_write8(0xE801U, 0x00U) != 0 ||             /* AUTO_BINNING_MODE = 0 */
        mt9m114_write16(0xBC04U, 0x0000U) != 0 ||          /* LL_ALGO = 0 */
        mt9m114_write16(0xC984U, 0x8008U) != 0 ||          /* cam_port_output_control */
        mt9m114_apply_config_change() != 0) {
        return CSI_ERR_NOT_READY;
    }

    s_sensor_w      = w;
    s_sensor_h      = h;
    s_sensor_pixfmt = pixfmt;
    return CSI_OK;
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

    mode_a_cont_stop();
    s_active_vbuf = NULL;
    s_fb_generation++;
    if (framebuffer_init(&s_fb, buf_count, frame_bytes) != 0) {
        return CSI_ERR_NOMEM;
    }

    /* Pre-invalidate all vbuffers so every FREE slot starts free of dirty D-Cache lines */
    for (uint32_t i = 0U; i < buf_count; ++i) {
        scb_invalidate_dcache_by_addr(s_fb.buffers[i].data, frame_bytes);
        s_vbuf_ts_ms[i] = 0U;
    }

    int rc = hw_configure_mt9m114_output(w, h, s_pixfmt);
    if (rc != CSI_OK) {
        return rc;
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
    s_sensor_w      = 0U;
    s_sensor_h      = 0U;
    s_sensor_pixfmt = PIXFORMAT_INVALID;
    s_frame_seq     = 0U;
    s_vsync_count   = 0U;
    s_dropped_count = 0U;
    s_stream_mode   = 0U;
    s_cont_mode     = 0U;
    s_dma_vbuf      = NULL;
    memset((void *)s_vbuf_ts_ms, 0, sizeof(s_vbuf_ts_ms));
    s_fb_generation++;

    framebuffer_deinit(&s_fb);
    fb_alloc_init();

    /* 1. Power & GPIO setup (OpenMV4 H7 R2 verified pins) */
    dcmi_gpio_and_periph_init();
    dcmi_dma2_stop();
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

    /* 5. Clean MT9M114 soft reset & wait for internal ISP MCU to leave STANDBY */
    (void)mt9m114_write16(0x001AU, 0x0001U); /* SYSCTL_SOFT_RESET */
    hw_delay_ms(2U);
    (void)mt9m114_write16(0x001AU, 0x0000U);
    hw_delay_ms(50U);

    uint32_t boot_t0 = board_millis();
    while ((uint32_t)(board_millis() - boot_t0) < 250U) {
        uint16_t st = 0U;
        if (mt9m114_read16(s_i2c_addr, 0xDC00U, &st) == 0 && ((st & 0xFFU) != 0x52U)) {
            break;
        }
        hw_delay_ms(5U);
    }

    /* Enable XDMA direct logical variable access */
    (void)mt9m114_write16(0x098EU, 0x0000U);

    /* 6. Apply Errata 2 (Black Frame Output) + PLL 24->48 MHz + Sensor Opt + Errata 1 */
    uint16_t r301a = 0U;
    if (mt9m114_read16(s_i2c_addr, 0x301AU, &r301a) == 0) {
        (void)mt9m114_write16(0x301AU, (uint16_t)(r301a | (1U << 9)));
    }
    (void)mt9m114_write16(0xC980U, 0x0120U); /* PLL: XCLK=24MHz, M=32, N=1 -> PIXCLK=48MHz */

    for (size_t i = 0U; i < (sizeof(k_mt9m114_opt_regs) / sizeof(k_mt9m114_opt_regs[0])); ++i) {
        (void)mt9m114_write16(k_mt9m114_opt_regs[i][0], k_mt9m114_opt_regs[i][1]);
    }

    /* 7. Load AWB Color Correction Matrices, AWB Weights & Color Pipeline (CPIPE) */
    (void)i2c1_write_bytes(s_i2c_addr, k_mt9m114_awb_ccm, (uint32_t)sizeof(k_mt9m114_awb_ccm));
    (void)mt9m114_write8(0xC8F2U, 0x03U);    /* CAM_AWB_XSCALE */
    (void)mt9m114_write8(0xC8F3U, 0x02U);    /* CAM_AWB_YSCALE */
    (void)mt9m114_write16(0xC904U, 0x0033U); /* CAM_AWB_X_SHIFT_PRE_ADJ */
    (void)mt9m114_write16(0xC906U, 0x003CU); /* CAM_AWB_Y_SHIFT_PRE_ADJ */
    (void)i2c1_write_bytes(s_i2c_addr, k_mt9m114_awb_weights, (uint32_t)sizeof(k_mt9m114_awb_weights));
    for (uint16_t reg = 0xC90CU; reg <= 0xC911U; ++reg) {
        uint8_t k = 0x80U;
        if (reg == 0xC90FU) {
            k = 0x88U; /* CAM_AWB_K_R_R: warm red gain under cool indoor/LED lighting */
        } else if (reg == 0xC911U) {
            k = 0x78U; /* CAM_AWB_K_B_R: trim excess blue tint on cool white scenes */
        }
        (void)mt9m114_write8(reg, k);
    }

    for (size_t i = 0U; i < (sizeof(k_mt9m114_cpipe_8) / sizeof(k_mt9m114_cpipe_8[0])); ++i) {
        (void)mt9m114_write8(k_mt9m114_cpipe_8[i].reg, k_mt9m114_cpipe_8[i].val);
    }
    for (size_t i = 0U; i < (sizeof(k_mt9m114_cpipe_16) / sizeof(k_mt9m114_cpipe_16[0])); ++i) {
        (void)mt9m114_write16(k_mt9m114_cpipe_16[i][0], k_mt9m114_cpipe_16[i][1]);
    }

    /* 8. Parallel port control, pad slew & upright PCB orientation (HMIRROR | VFLIP) */
    (void)mt9m114_write16(0xC984U, 0x8008U); /* cam_port_output_control: parallel + clock slowdown */
    (void)mt9m114_write16(0x001EU, 0x0777U); /* PAD_SLEW */
    (void)mt9m114_write16(0xC834U, 0x0003U); /* SENSOR_CONTROL_READ_MODE: HMIRROR | VFLIP */
    (void)mt9m114_write8(0xC85CU, 0x03U);    /* 8-bit cam_crop_cropmode = AUTO */

    /* Trigger initial config change so MT9M114 transitions to STREAMING (0x31) */
    (void)mt9m114_apply_config_change();

    s_csi_inited = 1U;
    return CSI_OK;
}

void csi_deinit(void) {
    mode_a_cont_stop();
    s_stream_mode = 0U;
    s_csi_inited  = 0U;
    s_buf_count   = 0U;
    s_active_vbuf = NULL;
    s_fb_generation++;
    framebuffer_deinit(&s_fb);
}

int csi_set_pixformat(pixformat_t pixfmt) {
    if (!s_csi_inited) {
        return CSI_ERR_NOT_READY;
    }
    if (pixfmt != PIXFORMAT_RGB565 && pixfmt != PIXFORMAT_GRAYSCALE) {
        return CSI_ERR_INVALID;
    }
    pixformat_t prev = s_pixfmt;
    s_pixfmt = pixfmt;
    int rc = hw_reconfigure_sensor_and_fb();
    if (rc != CSI_OK) {
        s_pixfmt = prev;
    }
    return rc;
}

int csi_set_framesize(framesize_t framesize) {
    if (!s_csi_inited) {
        return CSI_ERR_NOT_READY;
    }
    uint32_t w = 0U, h = 0U;
    if (csi_framesize_dims(framesize, &w, &h) != CSI_OK) {
        return CSI_ERR_INVALID;
    }
    framesize_t prev = s_framesize;
    s_framesize = framesize;
    int rc = hw_reconfigure_sensor_and_fb();
    if (rc != CSI_OK) {
        s_framesize = prev;
    }
    return rc;
}

int csi_snapshot(image_t *img, uint32_t timeout_ms) {
    if (!s_csi_inited || s_frame_bytes == 0U) {
        return CSI_ERR_NOT_READY;
    }
    if (img == NULL) {
        return CSI_ERR_INVALID;
    }

    /* If Mode B changed MT9M114 output resolution, stop background DMA and restore Mode A config */
    if (s_sensor_w != s_width || s_sensor_h != s_height || s_sensor_pixfmt != s_pixfmt) {
        mode_a_cont_stop();
        int rc = hw_configure_mt9m114_output(s_width, s_height, s_pixfmt);
        if (rc != CSI_OK) {
            return rc;
        }
    }

    if (s_active_vbuf != NULL) {
        /* Pre-DMA D-Cache invalidate in thread context BEFORE returning buffer to free_q
         * so dirty CPU lines (draw/binary/sobel) can NEVER be evicted over background DMA2! */
        scb_invalidate_dcache_by_addr(s_active_vbuf->data, s_frame_bytes);
        (void)framebuffer_release(&s_fb, s_active_vbuf);
        s_active_vbuf = NULL;
    }
    s_fb_generation++;

    /* Mode A background continuous multi-buffering when s_buf_count >= 2 (e.g. QVGA RGB565
     * double-buffered, QVGA/QQVGA Gray triple-buffered). Single-buffered modes (e.g. VGA Gray
     * 300 KB) strictly remain in single-shot snapshot mode so DMA never overwrites the live frame! */
    if (s_buf_count >= 2U && (s_frame_bytes >> 2) <= DMA_MAX_WORDS_PER_BURST) {
        uint32_t key = csi_irq_lock();
        if (!s_cont_mode) {
            s_stream_mode = 0U;
            s_cont_mode   = 1U;
            mode_a_cont_kick_locked(1);
        } else {
            mode_a_cont_kick_locked(0);
        }
        csi_irq_unlock(key);

        uint32_t t0 = board_millis();
        vbuffer_t *ready = NULL;
        for (;;) {
            vbuffer_t *vb = framebuffer_pop(&s_fb);
            if (vb != NULL) {
                /* Drain to freshest queued frame in triple-buffer mode */
                while (framebuffer_ready_count(&s_fb) > 0U) {
                    vbuffer_t *newer = framebuffer_pop(&s_fb);
                    if (newer == NULL) {
                        break;
                    }
                    (void)framebuffer_release(&s_fb, vb);
                    vb = newer;
                }
                /* Discard stale frame (>150 ms old after an idle REPL pause) */
                if ((uint32_t)(board_millis() - s_vbuf_ts_ms[vb->index]) >= 150U) {
                    (void)framebuffer_release(&s_fb, vb);
                    uint32_t k2 = csi_irq_lock();
                    mode_a_cont_kick_locked(0);
                    csi_irq_unlock(k2);
                    continue;
                }
                ready = vb;
                break;
            }
            if ((uint32_t)(board_millis() - t0) > timeout_ms) {
                printf("  [DCMI CONT TIMEOUT] CR=0x%08lX SR=0x%08lX RIS=0x%08lX NDTR=%lu LISR=0x%08lX\n",
                       (unsigned long)DCMI->CR, (unsigned long)DCMI->SR,
                       (unsigned long)DCMI->RIS, (unsigned long)DMA2->STREAM[1].NDTR,
                       (unsigned long)DMA2->LISR);
                mode_a_cont_stop();
                if (++s_consec_timeouts >= 2U) {
                    s_consec_timeouts = 0U;
                    s_sensor_w = 0U;
                    (void)hw_configure_mt9m114_output(s_width, s_height, s_pixfmt);
                }
                return CSI_ERR_TIMEOUT;
            }
            __asm__ volatile("wfi");
        }

        /* Kick background DMA into any newly-freed buffer immediately */
        key = csi_irq_lock();
        mode_a_cont_kick_locked(0);
        csi_irq_unlock(key);

        s_consec_timeouts = 0U;
        /* Post-DMA Cortex-M7 D-Cache invalidate before CPU reads pixels */
        scb_invalidate_dcache_by_addr(ready->data, s_frame_bytes);
        s_active_vbuf = ready;
        s_frame_seq   = ready->seq;
        framebuffer_vbuf_to_image(ready, img);
        return CSI_OK;
    }

    /* Single-buffered Mode A (e.g. VGA 640x480 Grayscale 300 KB): strictly single-shot */
    vbuffer_t *vb = framebuffer_get_free(&s_fb);
    if (vb == NULL) {
        return CSI_ERR_NOMEM;
    }

    /* Prepare single-shot DCMI + DMA2 transfer into 32B-aligned AXI vbuffer */
    uint32_t total_words = s_frame_bytes >> 2;
    uint32_t first_chunk = (total_words > DMA_MAX_WORDS_PER_BURST)
                         ? DMA_MAX_WORDS_PER_BURST
                         : total_words;

    s_stream_mode   = 0U;
    s_frame_done    = 0U;
    s_frame_ovr     = 0U;
    s_dma_rem_words = total_words - first_chunk;
    s_dma_next_addr = (uint32_t)(uintptr_t)vb->data + (first_chunk * 4U);

    DCMI->CR  = 0U;
    DCMI->ICR = DCMI_ICR_ALL;
    DCMI->IER = DCMI_IER_FRAME_IE | DCMI_IER_OVR_IE;

    /* Discard any dirty L1 D-Cache lines (e.g. from prior draw/binary/morph ops)
     * BEFORE DMA2 writes to AXI SRAM, preventing dirty write-back evictions from
     * corrupting incoming pixels! */
    scb_invalidate_dcache_by_addr(vb->data, s_frame_bytes);

    dma2_start_chunk((uint32_t)(uintptr_t)vb->data, first_chunk);

    /* Enable DCMI in snapshot mode (PCKPOL=0, HSPOL=0, VSPOL=0 — verified on factory OpenMV4 H7 R2!) */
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
            dcmi_dma2_stop();
            vb->w = s_width; vb->h = s_height; vb->pixfmt = s_pixfmt; vb->size = 0U;
            (void)framebuffer_push(&s_fb, vb);
            vbuffer_t *drop = framebuffer_pop(&s_fb);
            if (drop != NULL) { (void)framebuffer_release(&s_fb, drop); }
            /* Auto-recover MT9M114 streaming pipeline after 2 consecutive timeouts */
            if (++s_consec_timeouts >= 2U) {
                s_consec_timeouts = 0U;
                s_sensor_w = 0U;
                (void)hw_configure_mt9m114_output(s_width, s_height, s_pixfmt);
            }
            return CSI_ERR_TIMEOUT;
        }
        __asm__ volatile("wfi");
    }

    s_consec_timeouts = 0U;
    dcmi_dma2_stop();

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

/* ============================================================================
 * Mode B: Zero-Framebuffer DCMI + DMA2 Double-Buffer (DBM) Line-Streaming
 *
 * Uses ONLY 2 x 8-line ping-pong DMA strips in AXI SRAM (10 KB for QVGA RGB565,
 * 20 KB for VGA RGB565 or HD 1280x720 Grayscale!) and processes strip N on the
 * 480 MHz CPU in parallel while DCMI DMA2 fills strip N+1!
 * ============================================================================ */
int csi_stream_find_blobs(
    pixformat_t              pixfmt,
    framesize_t              framesize,
    const imlib_threshold_t *thresholds,
    size_t                   num_thresholds,
    imlib_color_space_t      color_space,
    imlib_morph_op_t         morph_op,
    uint32_t                 min_pixels,
    uint32_t                 min_area,
    imlib_blob_t            *out_blobs,
    size_t                   max_blobs,
    size_t                  *out_count,
    csi_stream_stats_t      *out_stats,
    uint32_t                 timeout_ms
) {
    if (out_count != NULL) { *out_count = 0U; }
    if (out_stats != NULL) { memset(out_stats, 0, sizeof(*out_stats)); }
    if (!s_csi_inited) { return CSI_ERR_NOT_READY; }
    if (out_blobs == NULL || max_blobs == 0U || out_count == NULL) {
        return CSI_ERR_INVALID;
    }

    uint32_t w = 0U, h = 0U;
    if (csi_framesize_dims(framesize, &w, &h) != CSI_OK) {
        return CSI_ERR_INVALID;
    }
    uint32_t bpp = image_bpp(pixfmt);
    if (bpp == 0U) {
        return CSI_ERR_UNSUPPORTED;
    }

    /* Stop Mode A background continuous capture cleanly before taking over DCMI/DMA2 */
    mode_a_cont_stop();

    /* Configure MT9M114 output if needed (cached -> 0 ms on repeated calls!) */
    int rc = hw_configure_mt9m114_output(w, h, pixfmt);
    if (rc != CSI_OK) {
        return rc;
    }

    const uint32_t strip_lines = ((h % 8U) == 0U) ? 8U : 4U;
    const uint32_t row_bytes   = w * bpp;
    const uint32_t strip_bytes = row_bytes * strip_lines;
    const uint32_t total_strips = h / strip_lines;

    if (fb_alloc_mark() != 0) {
        return CSI_ERR_NOMEM;
    }

    /* Allocate 2 x 32-byte aligned ping-pong strips ONLY (never a full framebuffer!) */
    uint8_t *strip0 = (uint8_t *)fb_alloc(strip_bytes);
    uint8_t *strip1 = (uint8_t *)fb_alloc(strip_bytes);
    if (strip0 == NULL || strip1 == NULL) {
        fb_alloc_free_till_mark();
        return CSI_ERR_NOMEM;
    }

    imlib_stream_ctx_t sctx;
    rc = imlib_stream_begin(&sctx, w, h, pixfmt, thresholds, num_thresholds,
                            color_space, morph_op, min_pixels, min_area);
    if (rc != IMLIB_OK) {
        fb_alloc_free_till_mark();
        if (rc == IMLIB_ERR_NOMEM) {
            return CSI_ERR_NOMEM;
        }
        return (rc == IMLIB_ERR_UNSUPPORTED) ? CSI_ERR_UNSUPPORTED : CSI_ERR_INVALID;
    }

    dwt_init();
    uint32_t cyc_start = dwt_cycles();

    /* Arm DMA2 Stream1 in hardware Double-Buffer Mode (DBM) */
    s_stream_mode          = 1U;
    s_stream_last_done_cyc = 0U;
    csi_stream_ring_init(&s_stream_ring, total_strips);
    s_frame_done           = 0U;
    s_frame_ovr            = 0U;

    DCMI->CR  = 0U;
    DCMI->ICR = DCMI_ICR_ALL;
    DCMI->IER = DCMI_IER_FRAME_IE | DCMI_IER_OVR_IE;

    DMA_Stream_TypeDef *st = &DMA2->STREAM[1];
    st->CR &= ~DMA_SxCR_EN;
    while ((st->CR & DMA_SxCR_EN) != 0U) {
    }
    DMA2->LIFCR = (0x3DUL << 6);

    /* Drop any dirty D-Cache lines in reused fb_alloc strips before DMA2 starts */
    scb_invalidate_dcache_by_addr(strip0, strip_bytes);
    scb_invalidate_dcache_by_addr(strip1, strip_bytes);

    st->PAR  = (uint32_t)(uintptr_t)&DCMI->DR;
    st->M0AR = (uint32_t)(uintptr_t)strip0;
    st->M1AR = (uint32_t)(uintptr_t)strip1;
    st->NDTR = strip_bytes >> 2;
    st->FCR  = DMA_SxFCR_DMDIS | DMA_SxFCR_FTH_FULL;
    st->CR   = DMA_SxCR_DIR_P2M | DMA_SxCR_MINC |
               DMA_SxCR_PSIZE_32 | DMA_SxCR_MSIZE_32 |
               (3UL << 16) | DMA_SxCR_DBM | DMA_SxCR_CIRC |
               DMA_SxCR_TCIE | DMA_SxCR_EN;

    uint32_t cr = DCMI_CR_ENABLE | DCMI_CR_CM_SNAPSHOT;
    if (pixfmt == PIXFORMAT_GRAYSCALE) {
        cr |= DCMI_CR_BSM_1_OF_2;
    }
    DCMI->CR = cr;
    DCMI->CR = cr | DCMI_CR_CAPTURE;

    uint32_t consumed_strips = 0U;
    uint32_t cur_y           = 0U;
    uint32_t t0              = board_millis();

    while (consumed_strips < total_strips) {
        uint8_t idx = 0U;
        if (csi_stream_ring_peek(&s_stream_ring, &idx)) {
            uint8_t *buf = (idx == 0U) ? strip0 : strip1;
            /* Invalidate ONLY this tiny 5-10 KB strip in L1 D-Cache! */
            scb_invalidate_dcache_by_addr(buf, strip_bytes);

            for (uint32_t r = 0U; r < strip_lines; ++r) {
                imlib_stream_feed_row(&sctx, buf + (r * row_bytes), cur_y++);
            }
            /* Commit ONLY after all reads from `buf` finish so DBM overrun check sees
             * the buffer as occupied throughout CPU processing! */
            csi_stream_ring_commit(&s_stream_ring);
            consumed_strips++;
        } else {
            if (s_frame_done && csi_stream_ring_pending(&s_stream_ring) == 0U) {
                /* Wait briefly for DMA2 FIFO drain in case DCMI FRAME_MIS beat final DMA2 TC */
                if (s_stream_ring.strips_done < total_strips) {
                    uint32_t drain_t0 = board_millis();
                    while (csi_stream_ring_pending(&s_stream_ring) == 0U &&
                           s_stream_ring.strips_done < total_strips &&
                           (st->CR & DMA_SxCR_EN) != 0U &&
                           (uint32_t)(board_millis() - drain_t0) < 2U) {
                        __asm__ volatile("nop");
                    }
                    if (csi_stream_ring_pending(&s_stream_ring) > 0U) {
                        continue;
                    }
                }
                /* Halt DCMI + DMA2 cleanly BEFORE inspecting NDTR or freeing strips */
                dcmi_dma2_stop();
                if (csi_stream_ring_pending(&s_stream_ring) > 0U) {
                    continue;
                }
                if (s_stream_ring.strips_done < total_strips) {
                    uint32_t words_per_strip = strip_bytes >> 2;
                    uint32_t rem_words = st->NDTR;
                    uint32_t got_bytes = (rem_words < words_per_strip)
                                       ? ((words_per_strip - rem_words) * 4U) : 0U;
                    uint32_t got_rows  = got_bytes / row_bytes;
                    if (got_rows > 0U && cur_y < h) {
                        uint8_t cur_idx = ((st->CR & DMA_SxCR_CT) != 0U) ? 1U : 0U;
                        uint8_t *buf = (cur_idx == 0U) ? strip0 : strip1;
                        scb_invalidate_dcache_by_addr(buf, strip_bytes);
                        for (uint32_t r = 0U; r < got_rows && cur_y < h; ++r) {
                            imlib_stream_feed_row(&sctx, buf + (r * row_bytes), cur_y++);
                        }
                    }
                    s_stream_last_done_cyc = dwt_cycles();
                }
                break;
            }
            if ((uint32_t)(board_millis() - t0) > timeout_ms) {
                printf("  [STREAM TIMEOUT] %lux%lu done=%lu/%lu consumed=%lu ovr=%lu NDTR=%lu SR=0x%02lX RIS=0x%02lX\n",
                       (unsigned long)w, (unsigned long)h,
                       (unsigned long)s_stream_ring.strips_done, (unsigned long)total_strips,
                       (unsigned long)consumed_strips, (unsigned long)s_stream_ring.overruns,
                       (unsigned long)st->NDTR, (unsigned long)DCMI->SR, (unsigned long)DCMI->RIS);
                dcmi_dma2_stop();
                s_stream_mode = 0U;
                imlib_stream_abort(&sctx);
                fb_alloc_free_till_mark();
                return CSI_ERR_TIMEOUT;
            }
            uint32_t wk = csi_irq_lock();
            if (csi_stream_ring_pending(&s_stream_ring) == 0U && !s_frame_done) {
                __asm__ volatile("wfi");
            }
            csi_irq_unlock(wk);
        }
    }

    dcmi_dma2_stop();
    s_stream_mode = 0U;

    imlib_blob_stats_t bstats;
    rc = imlib_stream_finish(&sctx, out_blobs, max_blobs, out_count, &bstats);
    uint32_t cyc_end = dwt_cycles();

    /* Free strip0 & strip1 cleanly */
    fb_alloc_free_till_mark();
    s_frame_seq++;

    if (out_stats != NULL) {
        out_stats->w               = w;
        out_stats->h               = h;
        out_stats->strip_lines     = strip_lines;
        out_stats->strip_ram_bytes = strip_bytes * 2U;
        out_stats->total_us        = dwt_cycles_to_us(cyc_end - cyc_start, board_sysclk_hz());
        out_stats->post_frame_us   = (s_stream_last_done_cyc != 0U)
                                   ? dwt_cycles_to_us(cyc_end - s_stream_last_done_cyc, board_sysclk_hz())
                                   : 0U;
        out_stats->overruns        = s_stream_ring.overruns;
        out_stats->labels_overflow = bstats.labels_overflow;
    }

    return (rc == IMLIB_OK) ? CSI_OK : CSI_ERR_INVALID;
}

typedef struct {
    uint32_t w;
    uint32_t h;
    uint8_t  min_luma;
    uint8_t  peak_val;
    uint16_t peak_x;
    uint16_t peak_y;
    uint32_t pixels;
    uint8_t  win3x3[9];
    uint8_t  need_bottom_row;
    uint8_t *prev_row;
    uint8_t *curr_row;
} peak_stream_state_t;

static inline uint8_t peak_px_luma(const uint8_t *row, pixformat_t pixfmt, uint32_t x) {
    if (pixfmt == PIXFORMAT_GRAYSCALE) {
        return row[x];
    }
    uint16_t px = ((const uint16_t *)(const void *)row)[x];
    uint32_t r = ((uint32_t)(px >> 11) & 0x1FU) << 3;
    uint32_t g = ((uint32_t)(px >> 5)  & 0x3FU) << 2;
    uint32_t b = ((uint32_t)(px >> 0)  & 0x1FU) << 3;
    r |= (r >> 5);
    g |= (g >> 6);
    b |= (b >> 5);
    return (uint8_t)((r * 77U + g * 150U + b * 29U) >> 8);
}

static void peak_feed_row(peak_stream_state_t *ps, const uint8_t *raw_row, pixformat_t pixfmt, uint32_t y) {
    const uint32_t w = ps->w;
    /* Convert row into contiguous 8-bit grayscale buffer `curr_row` */
    if (pixfmt == PIXFORMAT_GRAYSCALE) {
        memcpy(ps->curr_row, raw_row, w);
    } else {
        for (uint32_t x = 0U; x < w; ++x) {
            ps->curr_row[x] = peak_px_luma(raw_row, pixfmt, x);
        }
    }

    /* If previous row held the current global peak, capture its 3 bottom neighbors now */
    if (ps->need_bottom_row && y == (uint32_t)ps->peak_y + 1U) {
        uint32_t px = ps->peak_x;
        ps->win3x3[6] = (px > 0U) ? ps->curr_row[px - 1U] : ps->curr_row[px];
        ps->win3x3[7] = ps->curr_row[px];
        ps->win3x3[8] = (px + 1U < w) ? ps->curr_row[px + 1U] : ps->curr_row[px];
        ps->need_bottom_row = 0U;
    }

    uint8_t  best_val = ps->peak_val;
    int32_t  best_x   = -1;
    uint32_t hits     = 0U;
    const uint8_t thr = ps->min_luma;
    const uint8_t *row = ps->curr_row;

    for (uint32_t x = 0U; x < w; ++x) {
        uint8_t v = row[x];
        if (v >= thr) {
            hits++;
            if (v > best_val) {
                best_val = v;
                best_x   = (int32_t)x;
            }
        }
    }
    ps->pixels += hits;

    if (best_x >= 0) {
        uint32_t px = (uint32_t)best_x;
        ps->peak_val = best_val;
        ps->peak_x   = (uint16_t)px;
        ps->peak_y   = (uint16_t)y;
        /* Capture top row (from prev_row if y > 0) and middle row immediately */
        const uint8_t *top = (y > 0U) ? ps->prev_row : row;
        ps->win3x3[0] = (px > 0U) ? top[px - 1U] : top[px];
        ps->win3x3[1] = top[px];
        ps->win3x3[2] = (px + 1U < w) ? top[px + 1U] : top[px];
        ps->win3x3[3] = (px > 0U) ? row[px - 1U] : row[px];
        ps->win3x3[4] = row[px];
        ps->win3x3[5] = (px + 1U < w) ? row[px + 1U] : row[px];
        ps->win3x3[6] = ps->win3x3[3];
        ps->win3x3[7] = ps->win3x3[4];
        ps->win3x3[8] = ps->win3x3[5];
        ps->need_bottom_row = (y + 1U < ps->h) ? 1U : 0U;
    }

    /* Swap prev_row and curr_row pointers (zero copy!) */
    uint8_t *tmp = ps->prev_row;
    ps->prev_row = ps->curr_row;
    ps->curr_row = tmp;
}

static void peak_finalize(const peak_stream_state_t *ps, csi_peak_t *out) {
    memset(out, 0, sizeof(*out));
    out->pixels = ps->pixels;
    if (ps->pixels == 0U || ps->peak_val < ps->min_luma) {
        out->found = 0U;
        return;
    }
    out->found    = 1U;
    out->peak_x   = ps->peak_x;
    out->peak_y   = ps->peak_y;
    out->peak_val = ps->peak_val;

    /* Subtract local floor so background doesn't bias sub-pixel centroid */
    uint8_t floor_v = ps->win3x3[0];
    for (uint32_t i = 1U; i < 9U; ++i) {
        if (ps->win3x3[i] < floor_v) { floor_v = ps->win3x3[i]; }
    }
    float sum_w = 0.0f, sum_dx = 0.0f, sum_dy = 0.0f;
    static const int8_t k_dx[9] = { -1, 0, 1, -1, 0, 1, -1, 0, 1 };
    static const int8_t k_dy[9] = { -1,-1,-1,  0, 0, 0,  1, 1, 1 };
    for (uint32_t i = 0U; i < 9U; ++i) {
        int32_t nx = (int32_t)ps->peak_x + (int32_t)k_dx[i];
        int32_t ny = (int32_t)ps->peak_y + (int32_t)k_dy[i];
        if (nx < 0 || ny < 0 || (uint32_t)nx >= ps->w || (uint32_t)ny >= ps->h) {
            continue;
        }
        float wgt = (float)(ps->win3x3[i] - floor_v);
        sum_w  += wgt;
        sum_dx += wgt * (float)k_dx[i];
        sum_dy += wgt * (float)k_dy[i];
    }
    float cx = (float)ps->peak_x + ((sum_w > 0.0f) ? (sum_dx / sum_w) : 0.0f);
    float cy = (float)ps->peak_y + ((sum_w > 0.0f) ? (sum_dy / sum_w) : 0.0f);
    if (cx < 0.0f) { cx = 0.0f; }
    if (cy < 0.0f) { cy = 0.0f; }
    if (ps->w > 0U && cx > (float)(ps->w - 1U)) { cx = (float)(ps->w - 1U); }
    if (ps->h > 0U && cy > (float)(ps->h - 1U)) { cy = (float)(ps->h - 1U); }
    out->cx = cx;
    out->cy = cy;
}

int csi_stream_find_peak(
    pixformat_t         pixfmt,
    framesize_t         framesize,
    uint8_t             min_luma,
    csi_peak_t         *out_peak,
    csi_stream_stats_t *out_stats,
    uint32_t            timeout_ms
) {
    if (out_peak != NULL) { memset(out_peak, 0, sizeof(*out_peak)); }
    if (out_stats != NULL) { memset(out_stats, 0, sizeof(*out_stats)); }
    if (!s_csi_inited) { return CSI_ERR_NOT_READY; }
    if (out_peak == NULL) { return CSI_ERR_INVALID; }

    uint32_t w = 0U, h = 0U;
    if (csi_framesize_dims(framesize, &w, &h) != CSI_OK) {
        return CSI_ERR_INVALID;
    }
    uint32_t bpp = image_bpp(pixfmt);
    if (bpp == 0U) {
        return CSI_ERR_UNSUPPORTED;
    }

    /* Stop Mode A background continuous capture cleanly before taking over DCMI/DMA2 */
    mode_a_cont_stop();

    int rc = hw_configure_mt9m114_output(w, h, pixfmt);
    if (rc != CSI_OK) {
        return rc;
    }

    const uint32_t strip_lines  = ((h % 8U) == 0U) ? 8U : 4U;
    const uint32_t row_bytes    = w * bpp;
    const uint32_t strip_bytes  = row_bytes * strip_lines;
    const uint32_t total_strips = h / strip_lines;

    if (fb_alloc_mark() != 0) {
        return CSI_ERR_NOMEM;
    }

    uint8_t *strip0 = (uint8_t *)fb_alloc(strip_bytes);
    uint8_t *strip1 = (uint8_t *)fb_alloc(strip_bytes);
    uint8_t *row_a  = (uint8_t *)fb_alloc(w);
    uint8_t *row_b  = (uint8_t *)fb_alloc(w);
    if (strip0 == NULL || strip1 == NULL || row_a == NULL || row_b == NULL) {
        fb_alloc_free_till_mark();
        return CSI_ERR_NOMEM;
    }

    peak_stream_state_t ps;
    memset(&ps, 0, sizeof(ps));
    ps.w        = w;
    ps.h        = h;
    ps.min_luma = min_luma;
    ps.prev_row = row_a;
    ps.curr_row = row_b;

    dwt_init();
    uint32_t cyc_start = dwt_cycles();

    s_stream_mode          = 1U;
    s_stream_last_done_cyc = 0U;
    csi_stream_ring_init(&s_stream_ring, total_strips);
    s_frame_done           = 0U;
    s_frame_ovr            = 0U;

    DCMI->CR  = 0U;
    DCMI->ICR = DCMI_ICR_ALL;
    DCMI->IER = DCMI_IER_FRAME_IE | DCMI_IER_OVR_IE;

    DMA_Stream_TypeDef *st = &DMA2->STREAM[1];
    st->CR &= ~DMA_SxCR_EN;
    while ((st->CR & DMA_SxCR_EN) != 0U) {
    }
    DMA2->LIFCR = (0x3DUL << 6);

    /* Drop any dirty D-Cache lines in reused fb_alloc strips before DMA2 starts */
    scb_invalidate_dcache_by_addr(strip0, strip_bytes);
    scb_invalidate_dcache_by_addr(strip1, strip_bytes);

    st->PAR  = (uint32_t)(uintptr_t)&DCMI->DR;
    st->M0AR = (uint32_t)(uintptr_t)strip0;
    st->M1AR = (uint32_t)(uintptr_t)strip1;
    st->NDTR = strip_bytes >> 2;
    st->FCR  = DMA_SxFCR_DMDIS | DMA_SxFCR_FTH_FULL;
    st->CR   = DMA_SxCR_DIR_P2M | DMA_SxCR_MINC |
               DMA_SxCR_PSIZE_32 | DMA_SxCR_MSIZE_32 |
               (3UL << 16) | DMA_SxCR_DBM | DMA_SxCR_CIRC |
               DMA_SxCR_TCIE | DMA_SxCR_EN;

    uint32_t cr = DCMI_CR_ENABLE | DCMI_CR_CM_SNAPSHOT;
    if (pixfmt == PIXFORMAT_GRAYSCALE) {
        cr |= DCMI_CR_BSM_1_OF_2;
    }
    DCMI->CR = cr;
    DCMI->CR = cr | DCMI_CR_CAPTURE;

    uint32_t t0 = board_millis();
    uint32_t processed = 0U;
    uint32_t cur_y     = 0U;
    while (processed < total_strips) {
        uint8_t buf_idx = 0U;
        if (csi_stream_ring_peek(&s_stream_ring, &buf_idx)) {
            uint8_t *strip_ptr = (buf_idx == 0U) ? strip0 : strip1;
            scb_invalidate_dcache_by_addr(strip_ptr, strip_bytes);
            for (uint32_t r = 0U; r < strip_lines && cur_y < h; ++r) {
                peak_feed_row(&ps, strip_ptr + (r * row_bytes), pixfmt, cur_y++);
            }
            csi_stream_ring_commit(&s_stream_ring);
            processed++;
        } else {
            if (s_frame_done && csi_stream_ring_pending(&s_stream_ring) == 0U) {
                /* Wait briefly for DMA2 FIFO drain in case DCMI FRAME_MIS beat final DMA2 TC */
                if (s_stream_ring.strips_done < total_strips) {
                    uint32_t drain_t0 = board_millis();
                    while (csi_stream_ring_pending(&s_stream_ring) == 0U &&
                           s_stream_ring.strips_done < total_strips &&
                           (st->CR & DMA_SxCR_EN) != 0U &&
                           (uint32_t)(board_millis() - drain_t0) < 2U) {
                        __asm__ volatile("nop");
                    }
                    if (csi_stream_ring_pending(&s_stream_ring) > 0U) {
                        continue;
                    }
                }
                dcmi_dma2_stop();
                if (csi_stream_ring_pending(&s_stream_ring) > 0U) {
                    continue;
                }
                if (s_stream_ring.strips_done < total_strips) {
                    uint32_t words_per_strip = strip_bytes >> 2;
                    uint32_t rem_words = st->NDTR;
                    uint32_t got_bytes = (rem_words < words_per_strip)
                                       ? ((words_per_strip - rem_words) * 4U) : 0U;
                    uint32_t got_rows  = got_bytes / row_bytes;
                    if (got_rows > 0U && cur_y < h) {
                        uint8_t cur_idx = ((st->CR & DMA_SxCR_CT) != 0U) ? 1U : 0U;
                        uint8_t *buf = (cur_idx == 0U) ? strip0 : strip1;
                        scb_invalidate_dcache_by_addr(buf, strip_bytes);
                        for (uint32_t r = 0U; r < got_rows && cur_y < h; ++r) {
                            peak_feed_row(&ps, buf + (r * row_bytes), pixfmt, cur_y++);
                        }
                    }
                    s_stream_last_done_cyc = dwt_cycles();
                }
                break;
            }
            if ((uint32_t)(board_millis() - t0) > timeout_ms) {
                dcmi_dma2_stop();
                s_stream_mode = 0U;
                fb_alloc_free_till_mark();
                return CSI_ERR_TIMEOUT;
            }
            uint32_t wk = csi_irq_lock();
            if (csi_stream_ring_pending(&s_stream_ring) == 0U && !s_frame_done) {
                __asm__ volatile("wfi");
            }
            csi_irq_unlock(wk);
        }
    }

    dcmi_dma2_stop();
    s_stream_mode = 0U;

    peak_finalize(&ps, out_peak);
    uint32_t cyc_end = dwt_cycles();

    fb_alloc_free_till_mark();
    s_frame_seq++;

    if (out_stats != NULL) {
        out_stats->w               = w;
        out_stats->h               = h;
        out_stats->strip_lines     = strip_lines;
        out_stats->strip_ram_bytes = strip_bytes * 2U;
        out_stats->total_us        = dwt_cycles_to_us(cyc_end - cyc_start, board_sysclk_hz());
        out_stats->post_frame_us   = (s_stream_last_done_cyc != 0U)
                                   ? dwt_cycles_to_us(cyc_end - s_stream_last_done_cyc, board_sysclk_hz())
                                   : 0U;
        out_stats->overruns        = s_stream_ring.overruns;
        out_stats->labels_overflow = 0U;
    }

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

uint32_t csi_get_fb_generation(void) {
    return s_fb_generation;
}

int csi_reg_read16(uint16_t reg, uint16_t *out_val) {
    if (!s_csi_inited || out_val == NULL) {
        return CSI_ERR_NOT_READY;
    }
    return (mt9m114_read16(s_i2c_addr, reg, out_val) == 0) ? CSI_OK : CSI_ERR_INVALID;
}

int csi_reg_write(uint16_t reg, uint16_t val, uint8_t bits) {
    if (!s_csi_inited) {
        return CSI_ERR_NOT_READY;
    }
    int rc = (bits == 8U) ? mt9m114_write8(reg, (uint8_t)(val & 0xFFU))
                          : mt9m114_write16(reg, val);
    return (rc == 0) ? CSI_OK : CSI_ERR_INVALID;
}

int csi_apply_config(void) {
    if (!s_csi_inited) {
        return CSI_ERR_NOT_READY;
    }
    return (mt9m114_apply_config_change() == 0) ? CSI_OK : CSI_ERR_TIMEOUT;
}

int csi_set_auto_exposure(int enable, int32_t exposure_us) {
    if (!s_csi_inited) {
        return CSI_ERR_NOT_READY;
    }
    /* Ensure XDMA logical variable access is active */
    (void)mt9m114_write16(0x098EU, 0x0000U);

    if (enable) {
        /* Re-enable MT9M114 AE_TRACK_ALGO (0xA804) */
        if (mt9m114_write16(0xA804U, 0x001FU) != 0) {
            return CSI_ERR_INVALID;
        }
        return CSI_OK;
    }

    /* Freeze auto-exposure tracking so manual integration time sticks */
    if (mt9m114_write16(0xA804U, 0x0000U) != 0) {
        return CSI_ERR_INVALID;
    }
    if (exposure_us > 0) {
        /* At PIXCLK=48 MHz & LINE_LEN=1589 (0x0635), 1 line = 33.104 us */
        uint32_t lines = (uint32_t)(((uint64_t)exposure_us * 48ULL) / 1589ULL);
        if (lines < 1U) { lines = 1U; }
        if (lines > 1000U) { lines = 1000U; }
        if (mt9m114_write16(0x3012U, (uint16_t)lines) != 0) {
            return CSI_ERR_INVALID;
        }
    }
    return CSI_OK;
}

int csi_set_auto_gain(int enable, int32_t gain_db) {
    if (!s_csi_inited) {
        return CSI_ERR_NOT_READY;
    }
    (void)mt9m114_write16(0x098EU, 0x0000U);

    if (enable) {
        if (mt9m114_write16(0xC886U, 0x0100U) != 0 ||
            mt9m114_write16(0xA804U, 0x001FU) != 0) {
            return CSI_ERR_INVALID;
        }
        return CSI_OK;
    }

    if (mt9m114_write16(0xA804U, 0x0000U) != 0) {
        return CSI_ERR_INVALID;
    }
    if (gain_db >= 0) {
        /* Map 0..24 dB to MT9M114 GLOBAL_GAIN (0x305E): 0x20 = 1x (0dB) .. 0xFF = ~8x (18dB+) */
        static const uint16_t k_db_to_gain[25] = {
            0x20, 0x24, 0x28, 0x2D, 0x33, 0x39, 0x40, 0x48,
            0x51, 0x5B, 0x65, 0x72, 0x80, 0x90, 0xA1, 0xB5,
            0xCB, 0xE3, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
        };
        uint32_t idx = (gain_db > 24) ? 24U : (uint32_t)gain_db;
        if (mt9m114_write16(0x305EU, k_db_to_gain[idx]) != 0) {
            return CSI_ERR_INVALID;
        }
    }
    return CSI_OK;
}

int csi_set_auto_whitebal(int enable) {
    if (!s_csi_inited) {
        return CSI_ERR_NOT_READY;
    }
    (void)mt9m114_write16(0x098EU, 0x0000U);
    /* AWB_ALGO (0xAC04): 0x0003 enables AWB tracking, 0x0000 locks current WB gains */
    if (mt9m114_write16(0xAC04U, enable ? 0x0003U : 0x0000U) != 0) {
        return CSI_ERR_INVALID;
    }
    return CSI_OK;
}
