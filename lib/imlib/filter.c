#include "imlib.h"
#include "fb_alloc.h"

#include <string.h>

/* ============================================================================
 * Pure C Binarization, 3x3 Morphology & Sobel Edge Detection (lib/imlib/filter.c)
 *
 * All scratch frame/ROI copies are strictly allocated via fb_alloc_mark() /
 * fb_alloc() and rolled back via fb_alloc_free_till_mark().
 * ============================================================================ */

static int pixel_matches_rgb565(
    uint16_t px,
    const imlib_threshold_t *thresholds,
    size_t num_thresholds
) {
    uint8_t r5 = (uint8_t)((px >> 11) & 0x1FU);
    uint8_t g6 = (uint8_t)((px >> 5)  & 0x3FU);
    uint8_t b5 = (uint8_t)(px & 0x1FU);

    uint8_t r = (uint8_t)((r5 << 3) | (r5 >> 2));
    uint8_t g = (uint8_t)((g6 << 2) | (g6 >> 4));
    uint8_t b = (uint8_t)((b5 << 3) | (b5 >> 2));

    for (size_t t = 0U; t < num_thresholds; ++t) {
        const imlib_threshold_t *th = &thresholds[t];
        if (r >= th->min0 && r <= th->max0 &&
            g >= th->min1 && g <= th->max1 &&
            b >= th->min2 && b <= th->max2) {
            return 1;
        }
    }
    return 0;
}

static int pixel_matches_gray(
    uint8_t gray,
    const imlib_threshold_t *thresholds,
    size_t num_thresholds
) {
    for (size_t t = 0U; t < num_thresholds; ++t) {
        if (gray >= thresholds[t].min0 && gray <= thresholds[t].max0) {
            return 1;
        }
    }
    return 0;
}

int imlib_binary(
    image_t                 *img,
    const imlib_threshold_t *thresholds,
    size_t                   num_thresholds,
    const imlib_roi_t       *roi,
    int                      invert
) {
    if (img == NULL || img->data == NULL ||
        thresholds == NULL || num_thresholds == 0U || num_thresholds > IMLIB_MAX_THRESHOLDS) {
        return IMLIB_ERR_INVALID;
    }
    if (img->pixfmt != PIXFORMAT_GRAYSCALE && img->pixfmt != PIXFORMAT_RGB565) {
        return IMLIB_ERR_UNSUPPORTED;
    }

    imlib_roi_t r;
    if (imlib_clamp_roi(img, roi, &r) != IMLIB_OK) {
        return IMLIB_ERR_INVALID;
    }

    const uint32_t stride = img->w;
    const uint32_t x_end  = (uint32_t)r.x + (uint32_t)r.w;
    const uint32_t y_end  = (uint32_t)r.y + (uint32_t)r.h;

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        for (uint32_t y = r.y; y < y_end; ++y) {
            uint8_t *row = &img->data[y * stride];
            for (uint32_t x = r.x; x < x_end; ++x) {
                int hit = pixel_matches_gray(row[x], thresholds, num_thresholds);
                if (invert) { hit = !hit; }
                row[x] = hit ? 0xFFU : 0x00U;
            }
        }
    } else {
        for (uint32_t y = r.y; y < y_end; ++y) {
            uint16_t *row = &((uint16_t *)img->data)[y * stride];
            for (uint32_t x = r.x; x < x_end; ++x) {
                int hit = pixel_matches_rgb565(row[x], thresholds, num_thresholds);
                if (invert) { hit = !hit; }
                row[x] = hit ? 0xFFFFU : 0x0000U;
            }
        }
    }
    return IMLIB_OK;
}

int imlib_morph_3x3(
    image_t           *img,
    int                is_dilate,
    const imlib_roi_t *roi
) {
    if (img == NULL || img->data == NULL) {
        return IMLIB_ERR_INVALID;
    }
    if (img->pixfmt != PIXFORMAT_GRAYSCALE && img->pixfmt != PIXFORMAT_RGB565) {
        return IMLIB_ERR_UNSUPPORTED;
    }

    imlib_roi_t r;
    if (imlib_clamp_roi(img, roi, &r) != IMLIB_OK) {
        return IMLIB_ERR_INVALID;
    }
    if (r.w < 3U || r.h < 3U) {
        return IMLIB_OK;
    }

    if (fb_alloc_mark() != 0) {
        return IMLIB_ERR_NOMEM;
    }

    const uint32_t stride = img->w;
    const uint32_t rw     = r.w;
    const uint32_t rh     = r.h;

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        uint8_t *scratch = (uint8_t *)fb_alloc((size_t)rw * (size_t)rh);
        if (scratch == NULL) {
            fb_alloc_free_till_mark();
            return IMLIB_ERR_NOMEM;
        }
        for (uint32_t ry = 0U; ry < rh; ++ry) {
            memcpy(&scratch[ry * rw], &img->data[(r.y + ry) * stride + r.x], rw);
        }

        for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
            uint8_t *dst = &img->data[(r.y + ry) * stride + r.x];
            for (uint32_t rx = 1U; rx < (rw - 1U); ++rx) {
                uint8_t acc = is_dilate ? 0U : 255U;
                for (int32_t dy = -1; dy <= 1; ++dy) {
                    const uint8_t *srow = &scratch[(uint32_t)((int32_t)ry + dy) * rw];
                    for (int32_t dx = -1; dx <= 1; ++dx) {
                        uint8_t v = srow[(uint32_t)((int32_t)rx + dx)];
                        if (is_dilate) {
                            if (v > acc) { acc = v; }
                        } else {
                            if (v < acc) { acc = v; }
                        }
                    }
                }
                dst[rx] = acc;
            }
        }
    } else {
        uint16_t *scratch = (uint16_t *)fb_alloc((size_t)rw * (size_t)rh * sizeof(uint16_t));
        if (scratch == NULL) {
            fb_alloc_free_till_mark();
            return IMLIB_ERR_NOMEM;
        }
        uint16_t *px_base = (uint16_t *)img->data;
        for (uint32_t ry = 0U; ry < rh; ++ry) {
            memcpy(&scratch[ry * rw], &px_base[(r.y + ry) * stride + r.x], rw * sizeof(uint16_t));
        }

        for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
            uint16_t *dst = &px_base[(r.y + ry) * stride + r.x];
            for (uint32_t rx = 1U; rx < (rw - 1U); ++rx) {
                uint8_t best_luma = is_dilate ? 0U : 255U;
                uint16_t best_px  = scratch[ry * rw + rx];
                for (int32_t dy = -1; dy <= 1; ++dy) {
                    const uint16_t *srow = &scratch[(uint32_t)((int32_t)ry + dy) * rw];
                    for (int32_t dx = -1; dx <= 1; ++dx) {
                        uint16_t p = srow[(uint32_t)((int32_t)rx + dx)];
                        uint8_t  l = imlib_rgb565_to_luma(p);
                        if (is_dilate) {
                            if (l > best_luma) { best_luma = l; best_px = p; }
                        } else {
                            if (l < best_luma) { best_luma = l; best_px = p; }
                        }
                    }
                }
                dst[rx] = best_px;
            }
        }
    }

    fb_alloc_free_till_mark();
    return IMLIB_OK;
}

int imlib_sobel_edges(
    image_t           *img,
    uint8_t            edge_threshold,
    const imlib_roi_t *roi
) {
    if (img == NULL || img->data == NULL) {
        return IMLIB_ERR_INVALID;
    }
    if (img->pixfmt != PIXFORMAT_GRAYSCALE && img->pixfmt != PIXFORMAT_RGB565) {
        return IMLIB_ERR_UNSUPPORTED;
    }

    imlib_roi_t r;
    if (imlib_clamp_roi(img, roi, &r) != IMLIB_OK) {
        return IMLIB_ERR_INVALID;
    }
    if (r.w < 3U || r.h < 3U) {
        return IMLIB_OK;
    }

    if (fb_alloc_mark() != 0) {
        return IMLIB_ERR_NOMEM;
    }

    const uint32_t stride = img->w;
    const uint32_t rw     = r.w;
    const uint32_t rh     = r.h;

    /* Scratch luminance copy of ROI in fb_alloc */
    uint8_t *luma = (uint8_t *)fb_alloc((size_t)rw * (size_t)rh);
    if (luma == NULL) {
        fb_alloc_free_till_mark();
        return IMLIB_ERR_NOMEM;
    }

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        for (uint32_t ry = 0U; ry < rh; ++ry) {
            memcpy(&luma[ry * rw], &img->data[(r.y + ry) * stride + r.x], rw);
        }
    } else {
        const uint16_t *px_base = (const uint16_t *)img->data;
        for (uint32_t ry = 0U; ry < rh; ++ry) {
            const uint16_t *srow = &px_base[(r.y + ry) * stride + r.x];
            uint8_t *drow = &luma[ry * rw];
            for (uint32_t rx = 0U; rx < rw; ++rx) {
                drow[rx] = imlib_rgb565_to_luma(srow[rx]);
            }
        }
    }

    /* Compute Sobel |Gx| + |Gy| and threshold into output image */
    for (uint32_t ry = 0U; ry < rh; ++ry) {
        for (uint32_t rx = 0U; rx < rw; ++rx) {
            uint8_t edge = 0U;
            if (ry > 0U && ry < (rh - 1U) && rx > 0U && rx < (rw - 1U)) {
                const uint8_t *r0 = &luma[(ry - 1U) * rw];
                const uint8_t *r1 = &luma[ry * rw];
                const uint8_t *r2 = &luma[(ry + 1U) * rw];

                int32_t gx = -(int32_t)r0[rx - 1U] + (int32_t)r0[rx + 1U]
                             - 2 * (int32_t)r1[rx - 1U] + 2 * (int32_t)r1[rx + 1U]
                             - (int32_t)r2[rx - 1U] + (int32_t)r2[rx + 1U];

                int32_t gy = -(int32_t)r0[rx - 1U] - 2 * (int32_t)r0[rx] - (int32_t)r0[rx + 1U]
                             + (int32_t)r2[rx - 1U] + 2 * (int32_t)r2[rx] + (int32_t)r2[rx + 1U];

                uint32_t mag = (uint32_t)((gx < 0 ? -gx : gx) + (gy < 0 ? -gy : gy));
                if (mag >= (uint32_t)edge_threshold) {
                    edge = 0xFFU;
                }
            }

            if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
                img->data[(r.y + ry) * stride + (r.x + rx)] = edge;
            } else {
                ((uint16_t *)img->data)[(r.y + ry) * stride + (r.x + rx)] =
                    edge ? 0xFFFFU : 0x0000U;
            }
        }
    }

    fb_alloc_free_till_mark();
    return IMLIB_OK;
}
