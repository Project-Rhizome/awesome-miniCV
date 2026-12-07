#include "imlib.h"
#include "arm_dsp.h"
#include "fb_alloc.h"
#include "mem_layout.h"

#include <string.h>

/* ============================================================================
 * High-Speed Pure C Filters: Binary, 3x3 Morphology, Sobel Edges, Frame Diff
 *
 * Optimizations:
 *   1. 3-row circular sliding window in fb_alloc() instead of full-frame copy
 *      (>94%–98.7% memory reduction, L1 D-Cache resident!).
 *   2. ARMv7E-M SIMD instructions (USUB8 + SEL for 4-pixel parallel min/max in
 *      morph_3x3; USAD8 + USUB8/SEL in frame_diff).
 *   3. DTCM LUTs (128B RGB565->Luma + 256B RGB565 threshold bitmasks).
 *   4. 32-bit wide AXI bus reads & writes (4 grayscale / 2 RGB565 pixels/op).
 *   5. Placed in zero-wait-state 480 MHz ITCM (.itcm_code).
 * ============================================================================ */

MEM_SECTION_DTCM_HOT static uint16_t s_bin_r_lut[32];
MEM_SECTION_DTCM_HOT static uint16_t s_bin_g_lut[64];
MEM_SECTION_DTCM_HOT static uint16_t s_bin_b_lut[32];
MEM_SECTION_DTCM_HOT static uint8_t  s_bin_gray_lut[256];

static void build_binary_rgb_luts(const imlib_threshold_t *thresholds, size_t num_thresholds) {
    memset(s_bin_r_lut, 0, sizeof(s_bin_r_lut));
    memset(s_bin_g_lut, 0, sizeof(s_bin_g_lut));
    memset(s_bin_b_lut, 0, sizeof(s_bin_b_lut));

    for (size_t t = 0U; t < num_thresholds; ++t) {
        const imlib_threshold_t *th = &thresholds[t];
        const uint16_t bit = (uint16_t)(1U << t);

        for (uint32_t r5 = 0U; r5 < 32U; ++r5) {
            uint8_t r8 = (uint8_t)((r5 << 3) | (r5 >> 2));
            if (r8 >= th->min0 && r8 <= th->max0) { s_bin_r_lut[r5] |= bit; }
        }
        for (uint32_t g6 = 0U; g6 < 64U; ++g6) {
            uint8_t g8 = (uint8_t)((g6 << 2) | (g6 >> 4));
            if (g8 >= th->min1 && g8 <= th->max1) { s_bin_g_lut[g6] |= bit; }
        }
        for (uint32_t b5 = 0U; b5 < 32U; ++b5) {
            uint8_t b8 = (uint8_t)((b5 << 3) | (b5 >> 2));
            if (b8 >= th->min2 && b8 <= th->max2) { s_bin_b_lut[b5] |= bit; }
        }
    }
}

static void build_binary_gray_lut(const imlib_threshold_t *thresholds, size_t num_thresholds, int invert) {
    uint8_t bg = invert ? 0xFFU : 0x00U;
    uint8_t fg = invert ? 0x00U : 0xFFU;
    memset(s_bin_gray_lut, bg, sizeof(s_bin_gray_lut));
    for (size_t t = 0U; t < num_thresholds; ++t) {
        for (uint32_t v = thresholds[t].min0; v <= thresholds[t].max0; ++v) {
            s_bin_gray_lut[v] = fg;
        }
    }
}

static inline void rgb565_row_to_luma(const uint16_t *src, uint8_t *dst, uint32_t len) {
    uint32_t x = 0U;
    for (; (x + 2U) <= len; x += 2U) {
        uint32_t pair = load_u32_unaligned(&src[x]);
        dst[x + 0U] = imlib_rgb565_to_luma((uint16_t)(pair & 0xFFFFU));
        dst[x + 1U] = imlib_rgb565_to_luma((uint16_t)(pair >> 16));
    }
    if (x < len) {
        dst[x] = imlib_rgb565_to_luma(src[x]);
    }
}

MEM_SECTION_ITCM int imlib_binary(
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
        build_binary_gray_lut(thresholds, num_thresholds, invert);
        for (uint32_t y = r.y; y < y_end; ++y) {
            uint8_t *row = &img->data[y * stride];
            uint32_t x = r.x;
            for (; (x + 4U) <= x_end; x += 4U) {
                uint32_t q = load_u32_unaligned(&row[x]);
                uint32_t out = ((uint32_t)s_bin_gray_lut[q & 0xFFU]) |
                               ((uint32_t)s_bin_gray_lut[(q >> 8) & 0xFFU] << 8) |
                               ((uint32_t)s_bin_gray_lut[(q >> 16) & 0xFFU] << 16) |
                               ((uint32_t)s_bin_gray_lut[q >> 24] << 24);
                store_u32_unaligned(&row[x], out);
            }
            for (; x < x_end; ++x) {
                row[x] = s_bin_gray_lut[row[x]];
            }
        }
    } else {
        build_binary_rgb_luts(thresholds, num_thresholds);
        for (uint32_t y = r.y; y < y_end; ++y) {
            uint16_t *row = &((uint16_t *)img->data)[y * stride];
            uint32_t x = r.x;
            for (; (x + 2U) <= x_end; x += 2U) {
                uint32_t pair = load_u32_unaligned(&row[x]);
                uint16_t p0 = (uint16_t)(pair & 0xFFFFU);
                uint16_t p1 = (uint16_t)(pair >> 16);
                int h0 = (s_bin_r_lut[p0 >> 11] & s_bin_g_lut[(p0 >> 5) & 0x3FU] & s_bin_b_lut[p0 & 0x1FU]) != 0U;
                int h1 = (s_bin_r_lut[p1 >> 11] & s_bin_g_lut[(p1 >> 5) & 0x3FU] & s_bin_b_lut[p1 & 0x1FU]) != 0U;
                if (invert) { h0 = !h0; h1 = !h1; }
                uint32_t out = (h0 ? 0x0000FFFFUL : 0UL) | (h1 ? 0xFFFF0000UL : 0UL);
                store_u32_unaligned(&row[x], out);
            }
            if (x < x_end) {
                uint16_t p0 = row[x];
                int h0 = (s_bin_r_lut[p0 >> 11] & s_bin_g_lut[(p0 >> 5) & 0x3FU] & s_bin_b_lut[p0 & 0x1FU]) != 0U;
                if (invert) { h0 = !h0; }
                row[x] = h0 ? 0xFFFFU : 0x0000U;
            }
        }
    }
    return IMLIB_OK;
}

MEM_SECTION_ITCM int imlib_morph_3x3(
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
        /* 3-row circular sliding window: ONLY 3 * rw bytes! */
        uint8_t *ring = (uint8_t *)fb_alloc(3U * (size_t)rw);
        if (ring == NULL) {
            fb_alloc_free_till_mark();
            return IMLIB_ERR_NOMEM;
        }

        uint8_t *rows[3] = { &ring[0], &ring[rw], &ring[2U * rw] };
        memcpy(rows[0], &img->data[(r.y + 0U) * stride + r.x], rw);
        memcpy(rows[1], &img->data[(r.y + 1U) * stride + r.x], rw);
        memcpy(rows[2], &img->data[(r.y + 2U) * stride + r.x], rw);

        uint32_t i0 = 0U, i1 = 1U, i2 = 2U;

        for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
            const uint8_t *r0 = rows[i0];
            const uint8_t *r1 = rows[i1];
            const uint8_t *r2 = rows[i2];
            uint8_t *dst      = &img->data[(r.y + ry) * stride + r.x];

            uint32_t rx = 1U;
            if (is_dilate) {
                /* 4-pixel parallel SIMD dilation via ARMv7E-M USUB8 + SEL */
                for (; (rx + 4U) <= (rw - 1U); rx += 4U) {
                    uint32_t m0 = arm_max4_u8(load_u32_unaligned(&r0[rx - 1U]),
                                  arm_max4_u8(load_u32_unaligned(&r0[rx]),
                                              load_u32_unaligned(&r0[rx + 1U])));
                    uint32_t m1 = arm_max4_u8(load_u32_unaligned(&r1[rx - 1U]),
                                  arm_max4_u8(load_u32_unaligned(&r1[rx]),
                                              load_u32_unaligned(&r1[rx + 1U])));
                    uint32_t m2 = arm_max4_u8(load_u32_unaligned(&r2[rx - 1U]),
                                  arm_max4_u8(load_u32_unaligned(&r2[rx]),
                                              load_u32_unaligned(&r2[rx + 1U])));
                    store_u32_unaligned(&dst[rx], arm_max4_u8(m0, arm_max4_u8(m1, m2)));
                }
                for (; rx < (rw - 1U); ++rx) {
                    uint8_t a = r0[rx - 1U];
                    if (r0[rx] > a) { a = r0[rx]; }
                    if (r0[rx + 1U] > a) { a = r0[rx + 1U]; }
                    if (r1[rx - 1U] > a) { a = r1[rx - 1U]; }
                    if (r1[rx] > a) { a = r1[rx]; }
                    if (r1[rx + 1U] > a) { a = r1[rx + 1U]; }
                    if (r2[rx - 1U] > a) { a = r2[rx - 1U]; }
                    if (r2[rx] > a) { a = r2[rx]; }
                    if (r2[rx + 1U] > a) { a = r2[rx + 1U]; }
                    dst[rx] = a;
                }
            } else {
                /* 4-pixel parallel SIMD erosion via ARMv7E-M USUB8 + SEL */
                for (; (rx + 4U) <= (rw - 1U); rx += 4U) {
                    uint32_t m0 = arm_min4_u8(load_u32_unaligned(&r0[rx - 1U]),
                                  arm_min4_u8(load_u32_unaligned(&r0[rx]),
                                              load_u32_unaligned(&r0[rx + 1U])));
                    uint32_t m1 = arm_min4_u8(load_u32_unaligned(&r1[rx - 1U]),
                                  arm_min4_u8(load_u32_unaligned(&r1[rx]),
                                              load_u32_unaligned(&r1[rx + 1U])));
                    uint32_t m2 = arm_min4_u8(load_u32_unaligned(&r2[rx - 1U]),
                                  arm_min4_u8(load_u32_unaligned(&r2[rx]),
                                              load_u32_unaligned(&r2[rx + 1U])));
                    store_u32_unaligned(&dst[rx], arm_min4_u8(m0, arm_min4_u8(m1, m2)));
                }
                for (; rx < (rw - 1U); ++rx) {
                    uint8_t a = r0[rx - 1U];
                    if (r0[rx] < a) { a = r0[rx]; }
                    if (r0[rx + 1U] < a) { a = r0[rx + 1U]; }
                    if (r1[rx - 1U] < a) { a = r1[rx - 1U]; }
                    if (r1[rx] < a) { a = r1[rx]; }
                    if (r1[rx + 1U] < a) { a = r1[rx + 1U]; }
                    if (r2[rx - 1U] < a) { a = r2[rx - 1U]; }
                    if (r2[rx] < a) { a = r2[rx]; }
                    if (r2[rx + 1U] < a) { a = r2[rx + 1U]; }
                    dst[rx] = a;
                }
            }

            /* Slide window down 1 row: reuse retiring row slot i0 */
            if ((ry + 2U) < rh) {
                memcpy(rows[i0], &img->data[(r.y + ry + 2U) * stride + r.x], rw);
            }
            uint32_t old0 = i0;
            i0 = i1;
            i1 = i2;
            i2 = old0;
        }
    } else {
        /* 3-row RGB565 + 3-row precomputed luma ring buffer (9x fewer luma lookups!) */
        uint16_t *px_ring = (uint16_t *)fb_alloc(3U * (size_t)rw * sizeof(uint16_t));
        uint8_t  *lu_ring = (uint8_t  *)fb_alloc(3U * (size_t)rw);
        if (px_ring == NULL || lu_ring == NULL) {
            fb_alloc_free_till_mark();
            return IMLIB_ERR_NOMEM;
        }

        uint16_t *px_base = (uint16_t *)img->data;
        uint16_t *prows[3] = { &px_ring[0], &px_ring[rw], &px_ring[2U * rw] };
        uint8_t  *lrows[3] = { &lu_ring[0], &lu_ring[rw], &lu_ring[2U * rw] };

        for (uint32_t k = 0U; k < 3U; ++k) {
            memcpy(prows[k], &px_base[(r.y + k) * stride + r.x], rw * sizeof(uint16_t));
            rgb565_row_to_luma(prows[k], lrows[k], rw);
        }

        uint32_t i0 = 0U, i1 = 1U, i2 = 2U;

        for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
            const uint16_t *p0 = prows[i0], *p1 = prows[i1], *p2 = prows[i2];
            const uint8_t  *l0 = lrows[i0], *l1 = lrows[i1], *l2 = lrows[i2];
            uint16_t *dst      = &px_base[(r.y + ry) * stride + r.x];

            for (uint32_t rx = 1U; rx < (rw - 1U); ++rx) {
                uint8_t  best_l = l1[rx];
                uint16_t best_p = p1[rx];

                if (is_dilate) {
                    if (l0[rx - 1U] > best_l) { best_l = l0[rx - 1U]; best_p = p0[rx - 1U]; }
                    if (l0[rx]      > best_l) { best_l = l0[rx];      best_p = p0[rx];      }
                    if (l0[rx + 1U] > best_l) { best_l = l0[rx + 1U]; best_p = p0[rx + 1U]; }
                    if (l1[rx - 1U] > best_l) { best_l = l1[rx - 1U]; best_p = p1[rx - 1U]; }
                    if (l1[rx + 1U] > best_l) { best_l = l1[rx + 1U]; best_p = p1[rx + 1U]; }
                    if (l2[rx - 1U] > best_l) { best_l = l2[rx - 1U]; best_p = p2[rx - 1U]; }
                    if (l2[rx]      > best_l) { best_l = l2[rx];      best_p = p2[rx];      }
                    if (l2[rx + 1U] > best_l) { best_l = l2[rx + 1U]; best_p = p2[rx + 1U]; }
                } else {
                    if (l0[rx - 1U] < best_l) { best_l = l0[rx - 1U]; best_p = p0[rx - 1U]; }
                    if (l0[rx]      < best_l) { best_l = l0[rx];      best_p = p0[rx];      }
                    if (l0[rx + 1U] < best_l) { best_l = l0[rx + 1U]; best_p = p0[rx + 1U]; }
                    if (l1[rx - 1U] < best_l) { best_l = l1[rx - 1U]; best_p = p1[rx - 1U]; }
                    if (l1[rx + 1U] < best_l) { best_l = l1[rx + 1U]; best_p = p1[rx + 1U]; }
                    if (l2[rx - 1U] < best_l) { best_l = l2[rx - 1U]; best_p = p2[rx - 1U]; }
                    if (l2[rx]      < best_l) { best_l = l2[rx];      best_p = p2[rx];      }
                    if (l2[rx + 1U] < best_l) { best_l = l2[rx + 1U]; best_p = p2[rx + 1U]; }
                }
                dst[rx] = best_p;
            }

            if ((ry + 2U) < rh) {
                memcpy(prows[i0], &px_base[(r.y + ry + 2U) * stride + r.x], rw * sizeof(uint16_t));
                rgb565_row_to_luma(prows[i0], lrows[i0], rw);
            }
            uint32_t old0 = i0;
            i0 = i1;
            i1 = i2;
            i2 = old0;
        }
    }

    fb_alloc_free_till_mark();
    return IMLIB_OK;
}

MEM_SECTION_ITCM int imlib_sobel_edges(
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
    const uint32_t thr    = (uint32_t)edge_threshold;

    /* 3-row circular luminance sliding buffer: ONLY 3 * rw bytes! */
    uint8_t *ring = (uint8_t *)fb_alloc(3U * (size_t)rw);
    if (ring == NULL) {
        fb_alloc_free_till_mark();
        return IMLIB_ERR_NOMEM;
    }

    uint8_t *lrows[3] = { &ring[0], &ring[rw], &ring[2U * rw] };

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        for (uint32_t k = 0U; k < 3U; ++k) {
            memcpy(lrows[k], &img->data[(r.y + k) * stride + r.x], rw);
        }
        /* Zero top ROI border row */
        memset(&img->data[r.y * stride + r.x], 0, rw);
    } else {
        uint16_t *px_base = (uint16_t *)img->data;
        for (uint32_t k = 0U; k < 3U; ++k) {
            rgb565_row_to_luma(&px_base[(r.y + k) * stride + r.x], lrows[k], rw);
        }
        memset(&px_base[r.y * stride + r.x], 0, rw * sizeof(uint16_t));
    }

    uint32_t i0 = 0U, i1 = 1U, i2 = 2U;

    for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
        const uint8_t *r0 = lrows[i0];
        const uint8_t *r1 = lrows[i1];
        const uint8_t *r2 = lrows[i2];

        if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
            uint8_t *dst = &img->data[(r.y + ry) * stride + r.x];
            dst[0]       = 0U;
            dst[rw - 1U] = 0U;

            for (uint32_t rx = 1U; rx < (rw - 1U); ++rx) {
                int32_t gx = -(int32_t)r0[rx - 1U] + (int32_t)r0[rx + 1U]
                             - ((int32_t)r1[rx - 1U] << 1) + ((int32_t)r1[rx + 1U] << 1)
                             - (int32_t)r2[rx - 1U] + (int32_t)r2[rx + 1U];

                int32_t gy = -(int32_t)r0[rx - 1U] - ((int32_t)r0[rx] << 1) - (int32_t)r0[rx + 1U]
                             + (int32_t)r2[rx - 1U] + ((int32_t)r2[rx] << 1) + (int32_t)r2[rx + 1U];

                uint32_t mag = (uint32_t)((gx < 0 ? -gx : gx) + (gy < 0 ? -gy : gy));
                dst[rx] = (mag >= thr) ? 0xFFU : 0x00U;
            }

            if ((ry + 2U) < rh) {
                memcpy(lrows[i0], &img->data[(r.y + ry + 2U) * stride + r.x], rw);
            }
        } else {
            uint16_t *px_base = (uint16_t *)img->data;
            uint16_t *dst     = &px_base[(r.y + ry) * stride + r.x];
            dst[0]            = 0U;
            dst[rw - 1U]      = 0U;

            for (uint32_t rx = 1U; rx < (rw - 1U); ++rx) {
                int32_t gx = -(int32_t)r0[rx - 1U] + (int32_t)r0[rx + 1U]
                             - ((int32_t)r1[rx - 1U] << 1) + ((int32_t)r1[rx + 1U] << 1)
                             - (int32_t)r2[rx - 1U] + (int32_t)r2[rx + 1U];

                int32_t gy = -(int32_t)r0[rx - 1U] - ((int32_t)r0[rx] << 1) - (int32_t)r0[rx + 1U]
                             + (int32_t)r2[rx - 1U] + ((int32_t)r2[rx] << 1) + (int32_t)r2[rx + 1U];

                uint32_t mag = (uint32_t)((gx < 0 ? -gx : gx) + (gy < 0 ? -gy : gy));
                dst[rx] = (mag >= thr) ? 0xFFFFU : 0x0000U;
            }

            if ((ry + 2U) < rh) {
                rgb565_row_to_luma(&px_base[(r.y + ry + 2U) * stride + r.x], lrows[i0], rw);
            }
        }

        uint32_t old0 = i0;
        i0 = i1;
        i1 = i2;
        i2 = old0;
    }

    /* Zero bottom ROI border row */
    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        memset(&img->data[(r.y + rh - 1U) * stride + r.x], 0, rw);
    } else {
        uint16_t *px_base = (uint16_t *)img->data;
        memset(&px_base[(r.y + rh - 1U) * stride + r.x], 0, rw * sizeof(uint16_t));
    }

    fb_alloc_free_till_mark();
    return IMLIB_OK;
}

/* SIMD-accelerated grayscale frame difference using USUB8/SEL & USAD8 (4 px/op) */
MEM_SECTION_ITCM int imlib_frame_diff_gray(
    image_t       *dst_and_a,
    const image_t *b,
    uint32_t      *out_sad
) {
    if (dst_and_a == NULL || b == NULL ||
        dst_and_a->data == NULL || b->data == NULL ||
        dst_and_a->pixfmt != PIXFORMAT_GRAYSCALE || b->pixfmt != PIXFORMAT_GRAYSCALE ||
        dst_and_a->w != b->w || dst_and_a->h != b->h) {
        return IMLIB_ERR_INVALID;
    }

    const uint32_t n = dst_and_a->w * dst_and_a->h;
    uint8_t       *pa = dst_and_a->data;
    const uint8_t *pb = b->data;
    uint32_t sad = 0U;
    uint32_t i = 0U;

    for (; (i + 4U) <= n; i += 4U) {
        uint32_t va = load_u32_unaligned(&pa[i]);
        uint32_t vb = load_u32_unaligned(&pb[i]);
        sad += arm_usad8(va, vb);
        store_u32_unaligned(&pa[i], arm_absdiff4_u8(va, vb));
    }
    for (; i < n; ++i) {
        int32_t d = (int32_t)pa[i] - (int32_t)pb[i];
        uint32_t ad = (uint32_t)(d < 0 ? -d : d);
        sad += ad;
        pa[i] = (uint8_t)ad;
    }

    if (out_sad != NULL) {
        *out_sad = sad;
    }
    return IMLIB_OK;
}
