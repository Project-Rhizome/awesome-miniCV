#ifndef MINORCV_STM32H7_HW_ACCEL_H
#define MINORCV_STM32H7_HW_ACCEL_H

#include "framebuffer.h"

#include <stdint.h>

/* ============================================================================
 * STM32H743 Dedicated Vision Hardware Accelerators (DMA2D + Hardware JPEG)
 * ============================================================================ */

/* DMA2D (Chrom-ART): zero-CPU-overhead RGB565 fill & 2D ROI crop/copy */
void hw_dma2d_init(void);
int  hw_dma2d_fill_rgb565(
    image_t *img,
    uint16_t x, uint16_t y, uint16_t w, uint16_t h,
    uint16_t color
);
int  hw_dma2d_copy_rgb565(
    const image_t *src,
    image_t       *dst,
    uint16_t       sx, uint16_t sy,
    uint16_t       dx, uint16_t dy,
    uint16_t       w,  uint16_t h
);

/* Hardware JPEG Codec: high-FPS compressed streaming to host */
void     hw_jpeg_init(void);
void     hw_jpeg_encode_start(uint16_t width, uint16_t height, uint8_t color_ycbcr);
uint32_t hw_jpeg_status(void);

#endif /* MINORCV_STM32H7_HW_ACCEL_H */
