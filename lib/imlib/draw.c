#include "imlib.h"

/* ============================================================================
 * Pure C Drawing Primitives (lib/imlib/draw.c)
 * ============================================================================ */

static inline void put_pixel_clipped(image_t *img, int32_t x, int32_t y, uint16_t color) {
    if (x < 0 || y < 0 || (uint32_t)x >= img->w || (uint32_t)y >= img->h) {
        return;
    }
    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        img->data[(uint32_t)y * img->w + (uint32_t)x] = (uint8_t)(color & 0xFFU);
    } else if (img->pixfmt == PIXFORMAT_RGB565) {
        ((uint16_t *)img->data)[(uint32_t)y * img->w + (uint32_t)x] = color;
    }
}

int imlib_draw_rectangle(
    image_t *img,
    uint16_t x, uint16_t y, uint16_t w, uint16_t h,
    uint16_t color
) {
    if (img == NULL || img->data == NULL || w == 0U || h == 0U) {
        return IMLIB_ERR_INVALID;
    }
    if (img->pixfmt != PIXFORMAT_GRAYSCALE && img->pixfmt != PIXFORMAT_RGB565) {
        return IMLIB_ERR_UNSUPPORTED;
    }

    int32_t x0 = (int32_t)x;
    int32_t y0 = (int32_t)y;
    int32_t x1 = x0 + (int32_t)w - 1;
    int32_t y1 = y0 + (int32_t)h - 1;

    for (int32_t px = x0; px <= x1; ++px) {
        put_pixel_clipped(img, px, y0, color);
        put_pixel_clipped(img, px, y1, color);
    }
    for (int32_t py = y0; py <= y1; ++py) {
        put_pixel_clipped(img, x0, py, color);
        put_pixel_clipped(img, x1, py, color);
    }
    return IMLIB_OK;
}

int imlib_draw_cross(
    image_t *img,
    uint16_t cx, uint16_t cy, uint16_t size,
    uint16_t color
) {
    if (img == NULL || img->data == NULL) {
        return IMLIB_ERR_INVALID;
    }
    if (img->pixfmt != PIXFORMAT_GRAYSCALE && img->pixfmt != PIXFORMAT_RGB565) {
        return IMLIB_ERR_UNSUPPORTED;
    }

    int32_t x = (int32_t)cx;
    int32_t y = (int32_t)cy;
    int32_t s = (int32_t)size;

    for (int32_t d = -s; d <= s; ++d) {
        put_pixel_clipped(img, x + d, y, color);
        put_pixel_clipped(img, x, y + d, color);
    }
    return IMLIB_OK;
}
