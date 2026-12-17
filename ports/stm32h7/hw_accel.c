#if !defined(TARGET_STM32H7_HW)
#error "hw_accel.c must only be compiled when TARGET_STM32H7_HW is defined"
#endif

#include "hw_accel.h"
#include "cortex_m7_cache.h"
#include "stm32h743_regs.h"

void hw_dma2d_init(void) {
    RCC->AHB3ENR |= RCC_AHB3ENR_DMA2DEN;
    (void)RCC->AHB3ENR;
}

int hw_dma2d_fill_rgb565(
    image_t *img,
    uint16_t x, uint16_t y, uint16_t w, uint16_t h,
    uint16_t color
) {
    if (img == NULL || img->data == NULL || img->pixfmt != PIXFORMAT_RGB565 ||
        w == 0U || h == 0U || (uint32_t)x + w > img->w || (uint32_t)y + h > img->h) {
        return -1;
    }

    uint16_t *dst_ptr = &((uint16_t *)img->data)[(uint32_t)y * img->w + x];
    size_t region_bytes = image_roi_span_bytes(img->w, w, h, sizeof(uint16_t));

    /* Ensure dirty CPU writes reach AXI SRAM before DMA2D overwrites region */
    scb_clean_dcache_by_addr(dst_ptr, region_bytes);

    DMA2D->IFCR   = DMA2D_IFCR_CTCIF;
    DMA2D->CR     = DMA2D_CR_MODE_R2M;
    DMA2D->OPFCCR = DMA2D_PFCCR_RGB565;
    DMA2D->OCOLR  = (uint32_t)color;
    DMA2D->OMAR   = (uint32_t)(uintptr_t)dst_ptr;
    DMA2D->OOR    = (uint32_t)(img->w - w);
    DMA2D->NLR    = ((uint32_t)w << 16) | (uint32_t)h;
    DMA2D->CR    |= DMA2D_CR_START;

    uint32_t guard = 20000000UL;
    while ((DMA2D->ISR & (DMA2D_ISR_TCIF | 0x09UL)) == 0U && --guard > 0U) {
    }
    uint32_t isr = DMA2D->ISR;
    DMA2D->IFCR = DMA2D_IFCR_CTCIF | 0x3FUL;
    if ((isr & DMA2D_ISR_TCIF) == 0U || (isr & 0x09UL) != 0U) {
        return -1;
    }

    /* Invalidate D-Cache so subsequent CPU reads see DMA2D-filled pixels */
    scb_invalidate_dcache_by_addr(dst_ptr, region_bytes);
    return 0;
}

int hw_dma2d_copy_rgb565(
    const image_t *src,
    image_t       *dst,
    uint16_t       sx, uint16_t sy,
    uint16_t       dx, uint16_t dy,
    uint16_t       w,  uint16_t h
) {
    if (src == NULL || dst == NULL || src->data == NULL || dst->data == NULL ||
        src->pixfmt != PIXFORMAT_RGB565 || dst->pixfmt != PIXFORMAT_RGB565 ||
        w == 0U || h == 0U ||
        (uint32_t)sx + w > src->w || (uint32_t)sy + h > src->h ||
        (uint32_t)dx + w > dst->w || (uint32_t)dy + h > dst->h) {
        return -1;
    }

    const uint16_t *src_ptr = &((const uint16_t *)src->data)[(uint32_t)sy * src->w + sx];
    uint16_t       *dst_ptr = &((uint16_t *)dst->data)[(uint32_t)dy * dst->w + dx];
    size_t src_span = image_roi_span_bytes(src->w, w, h, sizeof(uint16_t));
    size_t dst_span = image_roi_span_bytes(dst->w, w, h, sizeof(uint16_t));

    scb_clean_dcache_by_addr(src_ptr, src_span);
    scb_clean_dcache_by_addr(dst_ptr, dst_span);

    DMA2D->IFCR    = DMA2D_IFCR_CTCIF;
    DMA2D->CR      = DMA2D_CR_MODE_M2M;
    DMA2D->FGPFCCR = DMA2D_PFCCR_RGB565;
    DMA2D->OPFCCR  = DMA2D_PFCCR_RGB565;
    DMA2D->FGMAR   = (uint32_t)(uintptr_t)src_ptr;
    DMA2D->FGOR    = (uint32_t)(src->w - w);
    DMA2D->OMAR    = (uint32_t)(uintptr_t)dst_ptr;
    DMA2D->OOR     = (uint32_t)(dst->w - w);
    DMA2D->NLR     = ((uint32_t)w << 16) | (uint32_t)h;
    DMA2D->CR     |= DMA2D_CR_START;

    uint32_t guard = 20000000UL;
    while ((DMA2D->ISR & (DMA2D_ISR_TCIF | 0x09UL)) == 0U && --guard > 0U) {
    }
    uint32_t isr = DMA2D->ISR;
    DMA2D->IFCR = DMA2D_IFCR_CTCIF | 0x3FUL;
    if ((isr & DMA2D_ISR_TCIF) == 0U || (isr & 0x09UL) != 0U) {
        return -1;
    }

    scb_invalidate_dcache_by_addr(dst_ptr, dst_span);
    return 0;
}

void hw_jpeg_init(void) {
    RCC->AHB3ENR |= RCC_AHB3ENR_JPGDECEN;
    (void)RCC->AHB3ENR;

    /* Enable JPEG core and flush input/output FIFOs */
    JPEG->CR = JPEG_CR_JCEN | JPEG_CR_IFF | JPEG_CR_OFF;
}

void hw_jpeg_encode_start(uint16_t width, uint16_t height, uint8_t color_ycbcr) {
    if (width == 0U || height == 0U) {
        return;
    }
    /* Number of MCUs: 8x8 for grayscale (Y only) or 16x16 for 4:2:0 YCbCr */
    uint32_t mcu_sz = color_ycbcr ? 16U : 8U;
    uint32_t mcu_x  = ((uint32_t)width  + mcu_sz - 1U) / mcu_sz;
    uint32_t mcu_y  = ((uint32_t)height + mcu_sz - 1U) / mcu_sz;
    uint32_t nmcu   = (mcu_x * mcu_y) - 1U;

    JPEG->CONFR0 = 0U;
    /* Encode mode (DE=0), auto header generation (HDR=1), YSIZE in bits [31:16];
     * NS=2 (3 components) & NF=2 (3 components) for 4:2:0 YCbCr (RM0433 §32.6.2) */
    uint32_t cs_nf = color_ycbcr ? ((2UL << 6) | (2UL << 0) | (2UL << 4)) : 0UL;
    JPEG->CONFR1 = cs_nf | (1UL << 8) | ((uint32_t)height << 16);
    JPEG->CONFR2 = nmcu;
    JPEG->CONFR3 = ((uint32_t)width << 16);
    JPEG->CFR    = 0x60UL; /* Clear EOCF & HPDF */
    JPEG->CONFR0 = JPEG_CONFR0_START;
}

uint32_t hw_jpeg_status(void) {
    return JPEG->SR;
}
