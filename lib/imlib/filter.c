#include "imlib.h"
#include "imlib_dtcm.h"
#include "arm_dsp.h"
#include "fb_alloc.h"
#include "mem_layout.h"

#include <string.h>

/* ============================================================================
 * Physical-Limit Cortex-M7 Filters (lib/imlib/filter.c)
 *
 *   1. imlib_binary()         : 1-cycle 64 KB DTCM direct RGB565 LUT + 32-bit
 *                               AXI reads/writes.
 *   2. imlib_morph_3x3()      : Separable Horizontal-Cached 3-row ring in
 *                               zero-wait DTCM (0 B fb_alloc up to 640px),
 *                               sliding-register aligned loads (1 LDR / 4 px),
 *                               halved ARMv7E-M USUB8+SEL SIMD ops (4 vs 8).
 *   3. imlib_sobel_edges()    : Algebraic factorization S=r0+2r1+r2, D=r2-r0
 *                               computed 2x16-bit in parallel via ARMv7E-M
 *                               UXTB16 + SADD16 + SSUB16, 0-wait DTCM 3-row
 *                               ring, 3 LDR / 4 px, branchless L1 magnitude.
 *   4. imlib_frame_diff_gray(): 4-px parallel USAD8 + USUB8/SEL absdiff.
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

MEM_SECTION_ITCM __attribute__((noinline))
static void copy_row_u32(uint8_t *dst, const uint8_t *src, uint32_t len) {
    uint32_t x = 0U;
    for (; (x + 16U) <= len; x += 16U) {
        uint32_t v0 = load_u32_unaligned(&src[x]);
        uint32_t v1 = load_u32_unaligned(&src[x + 4U]);
        uint32_t v2 = load_u32_unaligned(&src[x + 8U]);
        uint32_t v3 = load_u32_unaligned(&src[x + 12U]);
        store_u32_unaligned(&dst[x],       v0);
        store_u32_unaligned(&dst[x + 4U],  v1);
        store_u32_unaligned(&dst[x + 8U],  v2);
        store_u32_unaligned(&dst[x + 12U], v3);
    }
    for (; (x + 4U) <= len; x += 4U) {
        store_u32_unaligned(&dst[x], load_u32_unaligned(&src[x]));
    }
    for (; x < len; ++x) {
        dst[x] = src[x];
    }
}

MEM_SECTION_ITCM __attribute__((noinline))
static void rgb565_row_to_luma(const uint16_t *src, uint8_t *dst, uint32_t len) {
    uint32_t x = 0U;
    for (; (x + 4U) <= len; x += 4U) {
        uint32_t p01 = load_u32_unaligned(&src[x]);
        uint32_t p23 = load_u32_unaligned(&src[x + 2U]);
        uint32_t l = ((uint32_t)imlib_rgb565_to_luma((uint16_t)(p01 & 0xFFFFU))) |
                     ((uint32_t)imlib_rgb565_to_luma((uint16_t)(p01 >> 16)) << 8) |
                     ((uint32_t)imlib_rgb565_to_luma((uint16_t)(p23 & 0xFFFFU)) << 16) |
                     ((uint32_t)imlib_rgb565_to_luma((uint16_t)(p23 >> 16)) << 24);
        store_u32_unaligned(&dst[x], l);
    }
    for (; x < len; ++x) {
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
    } else if (num_thresholds <= IMLIB_DIRECT_MAX_THRESH) {
        /* 1-cycle 64 KB DTCM direct RGB565 LUT + 4-pixel unrolled AXI R/W */
        const uint8_t *lut = imlib_prepare_rgb565_lut8(thresholds, num_thresholds);
        const uint32_t xor_mask = invert ? 0xFFFFFFFFUL : 0UL;
        for (uint32_t y = r.y; y < y_end; ++y) {
            uint16_t *row = &((uint16_t *)img->data)[y * stride];
            uint32_t x = r.x;
            for (; (x + 4U) <= x_end; x += 4U) {
                uint32_t p01 = load_u32_unaligned(&row[x]);
                uint32_t p23 = load_u32_unaligned(&row[x + 2U]);
                uint32_t out01 = ((lut[p01 & 0xFFFFU] != 0U) ? 0x0000FFFFUL : 0UL) |
                                 ((lut[p01 >> 16]     != 0U) ? 0xFFFF0000UL : 0UL);
                uint32_t out23 = ((lut[p23 & 0xFFFFU] != 0U) ? 0x0000FFFFUL : 0UL) |
                                 ((lut[p23 >> 16]     != 0U) ? 0xFFFF0000UL : 0UL);
                store_u32_unaligned(&row[x],      out01 ^ xor_mask);
                store_u32_unaligned(&row[x + 2U], out23 ^ xor_mask);
            }
            for (; x < x_end; ++x) {
                int h = (lut[row[x]] != 0U) ^ (invert != 0);
                row[x] = h ? 0xFFFFU : 0x0000U;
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

/* Separable 1x3 horizontal max/min directly from AXI SRAM into DTCM ring (1 LDR / 4 px!) */
static inline void morph_horiz_row_gray(
    const uint8_t *src,
    uint8_t       *dst,
    uint32_t       rw,
    int            is_dilate
) {
    dst[0]       = src[0];
    dst[rw - 1U] = src[rw - 1U];

    if (rw < 12U) {
        if (is_dilate) {
            for (uint32_t x = 1U; x < (rw - 1U); ++x) {
                uint8_t a = src[x - 1U];
                if (src[x] > a) { a = src[x]; }
                if (src[x + 1U] > a) { a = src[x + 1U]; }
                dst[x] = a;
            }
        } else {
            for (uint32_t x = 1U; x < (rw - 1U); ++x) {
                uint8_t a = src[x - 1U];
                if (src[x] < a) { a = src[x]; }
                if (src[x + 1U] < a) { a = src[x + 1U]; }
                dst[x] = a;
            }
        }
        return;
    }

    /* Scalar prologue for x = 1, 2, 3 */
    if (is_dilate) {
        for (uint32_t x = 1U; x < 4U; ++x) {
            uint8_t a = src[x - 1U];
            if (src[x] > a) { a = src[x]; }
            if (src[x + 1U] > a) { a = src[x + 1U]; }
            dst[x] = a;
        }
        uint32_t w_prev = load_u32_unaligned(&src[0]);
        uint32_t w_cur  = load_u32_unaligned(&src[4]);
        uint32_t x = 4U;
        for (; (x + 8U) <= rw; x += 4U) {
            uint32_t w_next  = load_u32_unaligned(&src[x + 4U]);
            uint32_t w_left  = (w_prev >> 24) | (w_cur << 8);
            uint32_t w_right = (w_cur >> 8)   | (w_next << 24);
            store_u32_unaligned(&dst[x], arm_max4_u8(w_left, arm_max4_u8(w_cur, w_right)));
            w_prev = w_cur;
            w_cur  = w_next;
        }
        for (; x < (rw - 1U); ++x) {
            uint8_t a = src[x - 1U];
            if (src[x] > a) { a = src[x]; }
            if (src[x + 1U] > a) { a = src[x + 1U]; }
            dst[x] = a;
        }
    } else {
        for (uint32_t x = 1U; x < 4U; ++x) {
            uint8_t a = src[x - 1U];
            if (src[x] < a) { a = src[x]; }
            if (src[x + 1U] < a) { a = src[x + 1U]; }
            dst[x] = a;
        }
        uint32_t w_prev = load_u32_unaligned(&src[0]);
        uint32_t w_cur  = load_u32_unaligned(&src[4]);
        uint32_t x = 4U;
        for (; (x + 8U) <= rw; x += 4U) {
            uint32_t w_next  = load_u32_unaligned(&src[x + 4U]);
            uint32_t w_left  = (w_prev >> 24) | (w_cur << 8);
            uint32_t w_right = (w_cur >> 8)   | (w_next << 24);
            store_u32_unaligned(&dst[x], arm_min4_u8(w_left, arm_min4_u8(w_cur, w_right)));
            w_prev = w_cur;
            w_cur  = w_next;
        }
        for (; x < (rw - 1U); ++x) {
            uint8_t a = src[x - 1U];
            if (src[x] < a) { a = src[x]; }
            if (src[x + 1U] < a) { a = src[x + 1U]; }
            dst[x] = a;
        }
    }
}

/* Separable 1x3 horizontal luma max/min for RGB565 (reads AXI once into DTCM!) */
static inline void morph_horiz_row_rgb565(
    const uint16_t *src,
    uint16_t       *dst_px,
    uint8_t        *dst_lu,
    uint32_t        rw,
    int             is_dilate
) {
    uint16_t p_m1 = src[0];
    uint16_t p_0  = src[1];
    uint8_t  l_m1 = imlib_rgb565_to_luma(p_m1);
    uint8_t  l_0  = imlib_rgb565_to_luma(p_0);

    dst_px[0] = p_m1;
    dst_lu[0] = l_m1;

    if (is_dilate) {
        for (uint32_t x = 1U; x < (rw - 1U); ++x) {
            uint16_t p_p1 = src[x + 1U];
            uint8_t  l_p1 = imlib_rgb565_to_luma(p_p1);

            uint8_t  bl = l_0;
            uint16_t bp = p_0;
            if (l_m1 > bl) { bl = l_m1; bp = p_m1; }
            if (l_p1 > bl) { bl = l_p1; bp = p_p1; }

            dst_lu[x] = bl;
            dst_px[x] = bp;

            p_m1 = p_0; l_m1 = l_0;
            p_0  = p_p1; l_0 = l_p1;
        }
    } else {
        for (uint32_t x = 1U; x < (rw - 1U); ++x) {
            uint16_t p_p1 = src[x + 1U];
            uint8_t  l_p1 = imlib_rgb565_to_luma(p_p1);

            uint8_t  bl = l_0;
            uint16_t bp = p_0;
            if (l_m1 < bl) { bl = l_m1; bp = p_m1; }
            if (l_p1 < bl) { bl = l_p1; bp = p_p1; }

            dst_lu[x] = bl;
            dst_px[x] = bp;

            p_m1 = p_0; l_m1 = l_0;
            p_0  = p_p1; l_0 = l_p1;
        }
    }

    dst_px[rw - 1U] = p_0;
    dst_lu[rw - 1U] = l_0;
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

    const uint32_t stride = img->w;
    const uint32_t rw     = r.w;
    const uint32_t rh     = r.h;
    int used_fb_alloc     = 0;

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        const size_t ring_bytes = 3U * (size_t)rw;
        uint8_t *ring;
        if (ring_bytes <= IMLIB_DTCM_SCRATCH_BYTES) {
            ring = g_imlib_dtcm_scratch;
        } else {
            if (fb_alloc_mark() != 0) {
                return IMLIB_ERR_NOMEM;
            }
            used_fb_alloc = 1;
            ring = (uint8_t *)fb_alloc(ring_bytes);
            if (ring == NULL) {
                fb_alloc_free_till_mark();
                return IMLIB_ERR_NOMEM;
            }
        }

        uint8_t *hrows[3] = { &ring[0], &ring[rw], &ring[2U * rw] };
        morph_horiz_row_gray(&img->data[(r.y + 0U) * stride + r.x], hrows[0], rw, is_dilate);
        morph_horiz_row_gray(&img->data[(r.y + 1U) * stride + r.x], hrows[1], rw, is_dilate);
        morph_horiz_row_gray(&img->data[(r.y + 2U) * stride + r.x], hrows[2], rw, is_dilate);

        uint32_t i0 = 0U, i1 = 1U, i2 = 2U;

        for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
            const uint8_t *r0 = hrows[i0];
            const uint8_t *r1 = hrows[i1];
            const uint8_t *r2 = hrows[i2];
            uint8_t *dst      = &img->data[(r.y + ry) * stride + r.x];

            uint32_t rx = 1U;
            if (is_dilate) {
                /* Vertical 3-row pass: ONLY 2 USUB8+SEL ops per 4 pixels! */
                for (; (rx + 4U) <= (rw - 1U); rx += 4U) {
                    uint32_t v0 = load_u32_unaligned(&r0[rx]);
                    uint32_t v1 = load_u32_unaligned(&r1[rx]);
                    uint32_t v2 = load_u32_unaligned(&r2[rx]);
                    store_u32_unaligned(&dst[rx], arm_max4_u8(v0, arm_max4_u8(v1, v2)));
                }
                for (; rx < (rw - 1U); ++rx) {
                    uint8_t a = r0[rx];
                    if (r1[rx] > a) { a = r1[rx]; }
                    if (r2[rx] > a) { a = r2[rx]; }
                    dst[rx] = a;
                }
            } else {
                for (; (rx + 4U) <= (rw - 1U); rx += 4U) {
                    uint32_t v0 = load_u32_unaligned(&r0[rx]);
                    uint32_t v1 = load_u32_unaligned(&r1[rx]);
                    uint32_t v2 = load_u32_unaligned(&r2[rx]);
                    store_u32_unaligned(&dst[rx], arm_min4_u8(v0, arm_min4_u8(v1, v2)));
                }
                for (; rx < (rw - 1U); ++rx) {
                    uint8_t a = r0[rx];
                    if (r1[rx] < a) { a = r1[rx]; }
                    if (r2[rx] < a) { a = r2[rx]; }
                    dst[rx] = a;
                }
            }

            if ((ry + 2U) < rh) {
                morph_horiz_row_gray(&img->data[(r.y + ry + 2U) * stride + r.x], hrows[i0], rw, is_dilate);
            }
            uint32_t old0 = i0;
            i0 = i1;
            i1 = i2;
            i2 = old0;
        }
    } else {
        /* Separable 3-row RGB565 horizontal-cached ring in DTCM (0 B fb_alloc <= 910 px!) */
        const size_t px_bytes = (3U * (size_t)rw * sizeof(uint16_t) + 31U) & ~(size_t)31U;
        const size_t lu_bytes = 3U * (size_t)rw;
        uint16_t *px_ring;
        uint8_t  *lu_ring;

        if ((px_bytes + lu_bytes) <= IMLIB_DTCM_SCRATCH_BYTES) {
            px_ring = (uint16_t *)(void *)g_imlib_dtcm_scratch;
            lu_ring = &g_imlib_dtcm_scratch[px_bytes];
        } else {
            if (fb_alloc_mark() != 0) {
                return IMLIB_ERR_NOMEM;
            }
            used_fb_alloc = 1;
            px_ring = (uint16_t *)fb_alloc(3U * (size_t)rw * sizeof(uint16_t));
            lu_ring = (uint8_t  *)fb_alloc(3U * (size_t)rw);
            if (px_ring == NULL || lu_ring == NULL) {
                fb_alloc_free_till_mark();
                return IMLIB_ERR_NOMEM;
            }
        }

        uint16_t *px_base  = (uint16_t *)img->data;
        uint16_t *prows[3] = { &px_ring[0], &px_ring[rw], &px_ring[2U * rw] };
        uint8_t  *lrows[3] = { &lu_ring[0], &lu_ring[rw], &lu_ring[2U * rw] };

        for (uint32_t k = 0U; k < 3U; ++k) {
            morph_horiz_row_rgb565(&px_base[(r.y + k) * stride + r.x], prows[k], lrows[k], rw, is_dilate);
        }

        uint32_t i0 = 0U, i1 = 1U, i2 = 2U;

        for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
            const uint16_t *p0 = prows[i0], *p1 = prows[i1], *p2 = prows[i2];
            const uint8_t  *l0 = lrows[i0], *l1 = lrows[i1], *l2 = lrows[i2];
            uint16_t *dst      = &px_base[(r.y + ry) * stride + r.x];

            if (is_dilate) {
                for (uint32_t rx = 1U; rx < (rw - 1U); ++rx) {
                    uint8_t  bl = l1[rx];
                    uint16_t bp = p1[rx];
                    if (l0[rx] > bl) { bl = l0[rx]; bp = p0[rx]; }
                    if (l2[rx] > bl) { bp = p2[rx]; }
                    dst[rx] = bp;
                }
            } else {
                for (uint32_t rx = 1U; rx < (rw - 1U); ++rx) {
                    uint8_t  bl = l1[rx];
                    uint16_t bp = p1[rx];
                    if (l0[rx] < bl) { bl = l0[rx]; bp = p0[rx]; }
                    if (l2[rx] < bl) { bp = p2[rx]; }
                    dst[rx] = bp;
                }
            }

            if ((ry + 2U) < rh) {
                morph_horiz_row_rgb565(&px_base[(r.y + ry + 2U) * stride + r.x],
                                       prows[i0], lrows[i0], rw, is_dilate);
            }
            uint32_t old0 = i0;
            i0 = i1;
            i1 = i2;
            i2 = old0;
        }
    }

    if (used_fb_alloc) {
        fb_alloc_free_till_mark();
    }
    return IMLIB_OK;
}

static inline uint32_t abs_i32_branchless(int32_t v) {
    int32_t m = v >> 31;
    return (uint32_t)((v ^ m) - m);
}

#if defined(__ARM_FEATURE_DSP) || defined(__ARM_ARCH_7EM__)
typedef struct {
    const uint8_t *r0;
    const uint8_t *r1;
    const uint8_t *r2;
    void          *dst;
    uint32_t       s_prev;
    uint32_t       d_prev;
    uint32_t       thr_pair;
    uint32_t       nblocks;
} sobel_loop_ctx_t;

/* Zero-spill Cortex-M7 dual-16-bit SIMD 4-px/iter Grayscale Sobel loop (AAPCS 8B-aligned) */
MEM_SECTION_ITCM __attribute__((naked, noinline))
static void sobel_4px_loop_gray_asm(sobel_loop_ctx_t *ctx) {
    (void)ctx;
    __asm__ volatile(
        "push   {r0, r4-r11, lr}\n"
        "ldmia  r0, {r0-r7}\n"
        "1:\n"
        "ldr    r8,  [r0], #4\n"
        "ldr    r10, [r2], #4\n"
        "uxtb16 r11, r8\n"
        "uxtb16 r12, r10\n"
        "sadd16 lr,  r11, r12\n"
        "ssub16 r11, r12, r11\n"
        "uxtb16 r8,  r8,  ror #8\n"
        "uxtb16 r10, r10, ror #8\n"
        "sadd16 r12, r8,  r10\n"
        "ssub16 r8,  r10, r8\n"
        "ldr    r10, [r1], #4\n"
        "uxtb16 r9,  r10\n"
        "uxtb16 r10, r10, ror #8\n"
        "sadd16 r9,  r9,  r9\n"
        "sadd16 r10, r10, r10\n"
        "sadd16 lr,  lr,  r9\n"
        "sadd16 r12, r12, r10\n"
        /* gx_e = se - {s_m1,s1}, gx_o = so - {s_0,s2}, update s_prev={s3,s4} */
        "pkhbt  r9,  r4,  lr,  lsl #16\n"
        "lsrs   r10, r4,  #16\n"
        "pkhbt  r10, r10, r12, lsl #16\n"
        "ssub16 r9,  lr,  r9\n"
        "ssub16 r10, r12, r10\n"
        "pkhtb  r4,  r12, lr,  asr #16\n"
        /* |gx_e|, |gx_o| */
        "movs   r12, #0\n"
        "ssub16 lr,  r12, r9\n"
        "sel    r9,  lr,  r9\n"
        "ssub16 lr,  r12, r10\n"
        "sel    r10, lr,  r10\n"
        /* gy_e, gy_o, update d_prev={d3,d4} */
        "lsrs   r12, r5,  #16\n"
        "pkhbt  r12, r12, r8,  lsl #16\n"
        "pkhbt  lr,  r5,  r11, lsl #16\n"
        "pkhtb  r5,  r8,  r11, asr #16\n"
        "sadd16 lr,  lr,  r11\n"
        "sadd16 r8,  r12, r8\n"
        "sadd16 r12, r12, r12\n"
        "sadd16 r11, r11, r11\n"
        "sadd16 lr,  lr,  r12\n"
        "sadd16 r8,  r8,  r11\n"
        /* |gy_e|, |gy_o|, L1 mag, threshold -> 4 packed bytes */
        "movs   r12, #0\n"
        "ssub16 r11, r12, lr\n"
        "sel    lr,  r11, lr\n"
        "ssub16 r11, r12, r8\n"
        "sel    r8,  r11, r8\n"
        "sadd16 r9,  r9,  lr\n"
        "sadd16 r10, r10, r8\n"
        "mov.w  r11, #0x00FF00FF\n"
        "ssub16 lr,  r9,  r6\n"
        "sel    r9,  r11, r12\n"
        "ssub16 lr,  r10, r6\n"
        "sel    r10, r11, r12\n"
        "orr    r9,  r9,  r10, lsl #8\n"
        "str    r9,  [r3], #4\n"
        "subs   r7,  #1\n"
        "bne    1b\n"
        "ldr    r8,  [sp, #0]\n"
        "str    r4,  [r8, #16]\n"
        "str    r5,  [r8, #20]\n"
        "pop    {r0, r4-r11, pc}\n"
    );
}

/* Zero-spill Cortex-M7 dual-16-bit SIMD 4-px/iter RGB565 Sobel loop (AAPCS 8B-aligned) */
MEM_SECTION_ITCM __attribute__((naked, noinline))
static void sobel_4px_loop_rgb565_asm(sobel_loop_ctx_t *ctx) {
    (void)ctx;
    __asm__ volatile(
        "push   {r0, r4-r11, lr}\n"
        "ldmia  r0, {r0-r7}\n"
        "1:\n"
        "ldr    r8,  [r0], #4\n"
        "ldr    r10, [r2], #4\n"
        "uxtb16 r11, r8\n"
        "uxtb16 r12, r10\n"
        "sadd16 lr,  r11, r12\n"
        "ssub16 r11, r12, r11\n"
        "uxtb16 r8,  r8,  ror #8\n"
        "uxtb16 r10, r10, ror #8\n"
        "sadd16 r12, r8,  r10\n"
        "ssub16 r8,  r10, r8\n"
        "ldr    r10, [r1], #4\n"
        "uxtb16 r9,  r10\n"
        "uxtb16 r10, r10, ror #8\n"
        "sadd16 r9,  r9,  r9\n"
        "sadd16 r10, r10, r10\n"
        "sadd16 lr,  lr,  r9\n"
        "sadd16 r12, r12, r10\n"
        "pkhbt  r9,  r4,  lr,  lsl #16\n"
        "lsrs   r10, r4,  #16\n"
        "pkhbt  r10, r10, r12, lsl #16\n"
        "ssub16 r9,  lr,  r9\n"
        "ssub16 r10, r12, r10\n"
        "pkhtb  r4,  r12, lr,  asr #16\n"
        "movs   r12, #0\n"
        "ssub16 lr,  r12, r9\n"
        "sel    r9,  lr,  r9\n"
        "ssub16 lr,  r12, r10\n"
        "sel    r10, lr,  r10\n"
        "lsrs   r12, r5,  #16\n"
        "pkhbt  r12, r12, r8,  lsl #16\n"
        "pkhbt  lr,  r5,  r11, lsl #16\n"
        "pkhtb  r5,  r8,  r11, asr #16\n"
        "sadd16 lr,  lr,  r11\n"
        "sadd16 r8,  r12, r8\n"
        "sadd16 r12, r12, r12\n"
        "sadd16 r11, r11, r11\n"
        "sadd16 lr,  lr,  r12\n"
        "sadd16 r8,  r8,  r11\n"
        "movs   r12, #0\n"
        "ssub16 r11, r12, lr\n"
        "sel    lr,  r11, lr\n"
        "ssub16 r11, r12, r8\n"
        "sel    r8,  r11, r8\n"
        "sadd16 r9,  r9,  lr\n"
        "sadd16 r10, r10, r8\n"
        "mvn    r11, #0\n"
        "ssub16 lr,  r9,  r6\n"
        "sel    r9,  r11, r12\n"
        "ssub16 lr,  r10, r6\n"
        "sel    r10, r11, r12\n"
        "pkhbt  r8,  r9,  r10, lsl #16\n"
        "pkhtb  r9,  r10, r9,  asr #16\n"
        "str    r8,  [r3], #4\n"
        "str    r9,  [r3], #4\n"
        "subs   r7,  #1\n"
        "bne    1b\n"
        "ldr    r8,  [sp, #0]\n"
        "str    r4,  [r8, #16]\n"
        "str    r5,  [r8, #20]\n"
        "pop    {r0, r4-r11, pc}\n"
    );
}
#endif

/* Fully-vectorized ARMv7E-M Dual-16-bit SIMD Sobel row kernel (zero scalar unpacking, 4 px/loop) */
MEM_SECTION_ITCM __attribute__((noinline))
static void sobel_row_simd_gray(
    const uint8_t *r0,
    const uint8_t *r1,
    const uint8_t *r2,
    uint8_t       *dst,
    uint32_t       rw,
    uint32_t       thr
) {
    dst[0]       = 0U;
    dst[rw - 1U] = 0U;

    int32_t s_m1 = (int32_t)r0[0] + ((int32_t)r1[0] << 1) + (int32_t)r2[0];
    int32_t s_0  = (int32_t)r0[1] + ((int32_t)r1[1] << 1) + (int32_t)r2[1];
    int32_t d_m1 = (int32_t)r2[0] - (int32_t)r0[0];
    int32_t d_0  = (int32_t)r2[1] - (int32_t)r0[1];

    uint32_t rx = 1U;

#if defined(__ARM_FEATURE_DSP) || defined(__ARM_ARCH_7EM__)
    if (rw >= 9U) {
        /* Scalar prologue for rx = 1, 2, 3 -> aligns SIMD loop to rx = 4, 8, 12...
         * Combined with +3 DTCM row offset, &r0[rx+1] and &dst[rx] are 4-byte aligned! */
        for (; rx < 4U; ++rx) {
            int32_t s1 = (int32_t)r0[rx + 1U] + ((int32_t)r1[rx + 1U] << 1) + (int32_t)r2[rx + 1U];
            int32_t d1 = (int32_t)r2[rx + 1U] - (int32_t)r0[rx + 1U];
            uint32_t mag = abs_i32_branchless(s1 - s_m1) + abs_i32_branchless(d_m1 + (d_0 << 1) + d1);
            dst[rx] = (mag >= thr) ? 0xFFU : 0x00U;
            s_m1 = s_0; s_0 = s1;
            d_m1 = d_0; d_0 = d1;
        }
        uint32_t nblocks = ((rw - 1U) - rx) >> 2;
        if (nblocks > 0U) {
            sobel_loop_ctx_t ctx = {
                .r0       = &r0[rx + 1U],
                .r1       = &r1[rx + 1U],
                .r2       = &r2[rx + 1U],
                .dst      = &dst[rx],
                .s_prev   = ((uint32_t)(uint16_t)s_m1) | ((uint32_t)(uint16_t)s_0 << 16),
                .d_prev   = ((uint32_t)(uint16_t)d_m1) | ((uint32_t)(uint16_t)d_0 << 16),
                .thr_pair = thr | (thr << 16),
                .nblocks  = nblocks,
            };
            sobel_4px_loop_gray_asm(&ctx);
            rx  += nblocks * 4U;
            s_m1 = (int16_t)(ctx.s_prev & 0xFFFFU);
            s_0  = (int16_t)(ctx.s_prev >> 16);
            d_m1 = (int16_t)(ctx.d_prev & 0xFFFFU);
            d_0  = (int16_t)(ctx.d_prev >> 16);
        }
    }
#else
    uint32_t s_prev = ((uint32_t)(uint16_t)s_m1) | ((uint32_t)(uint16_t)s_0 << 16);
    uint32_t d_prev = ((uint32_t)(uint16_t)d_m1) | ((uint32_t)(uint16_t)d_0 << 16);
    const uint32_t thr_pair = thr | (thr << 16);
    const uint32_t zero     = 0U;
    const uint32_t fg_mask  = 0x00FF00FFUL;

    for (; (rx + 4U) <= (rw - 1U); rx += 4U) {
        uint32_t w0 = load_u32_unaligned(&r0[rx + 1U]);
        uint32_t w1 = load_u32_unaligned(&r1[rx + 1U]);
        uint32_t w2 = load_u32_unaligned(&r2[rx + 1U]);

        uint32_t e0 = arm_uxtb16(w0);
        uint32_t e1 = arm_uxtb16(w1);
        uint32_t e2 = arm_uxtb16(w2);
        uint32_t se = arm_sadd16(arm_sadd16(e0, e2), arm_sadd16(e1, e1));
        uint32_t de = arm_ssub16(e2, e0);

        uint32_t o0 = arm_uxtb16_ror8(w0);
        uint32_t o1 = arm_uxtb16_ror8(w1);
        uint32_t o2 = arm_uxtb16_ror8(w2);
        uint32_t so = arm_sadd16(arm_sadd16(o0, o2), arm_sadd16(o1, o1));
        uint32_t do_ = arm_ssub16(o2, o0);

        uint32_t abs_gx_e = arm_abs2_s16(arm_ssub16(se, arm_pkhbt_lsl16(s_prev, se)), zero);
        uint32_t abs_gx_o = arm_abs2_s16(arm_ssub16(so, arm_pkhbt_lsl16(s_prev >> 16, so)), zero);
        s_prev = arm_pkhtb_asr16(so, se);

        uint32_t d_o_left = arm_pkhbt_lsl16(d_prev >> 16, do_);
        uint32_t gy_e     = arm_sadd16(arm_sadd16(arm_pkhbt_lsl16(d_prev, de), de),
                                       arm_sadd16(d_o_left, d_o_left));
        uint32_t gy_o     = arm_sadd16(arm_sadd16(d_o_left, do_), arm_sadd16(de, de));
        d_prev = arm_pkhtb_asr16(do_, de);

        uint32_t mag_e = arm_sadd16(abs_gx_e, arm_abs2_s16(gy_e, zero));
        uint32_t mag_o = arm_sadd16(abs_gx_o, arm_abs2_s16(gy_o, zero));
        uint32_t m_e   = arm_ge2_s16_sel(mag_e, thr_pair, fg_mask, zero);
        uint32_t m_o   = arm_ge2_s16_sel(mag_o, thr_pair, fg_mask, zero);

        store_u32_unaligned(&dst[rx], m_e | (m_o << 8));
    }

    s_m1 = (int16_t)(s_prev & 0xFFFFU);
    s_0  = (int16_t)(s_prev >> 16);
    d_m1 = (int16_t)(d_prev & 0xFFFFU);
    d_0  = (int16_t)(d_prev >> 16);
#endif

    for (; rx < (rw - 1U); ++rx) {
        int32_t s1 = (int32_t)r0[rx + 1U] + ((int32_t)r1[rx + 1U] << 1) + (int32_t)r2[rx + 1U];
        int32_t d1 = (int32_t)r2[rx + 1U] - (int32_t)r0[rx + 1U];
        uint32_t mag = abs_i32_branchless(s1 - s_m1) + abs_i32_branchless(d_m1 + (d_0 << 1) + d1);
        dst[rx] = (mag >= thr) ? 0xFFU : 0x00U;
        s_m1 = s_0; s_0 = s1;
        d_m1 = d_0; d_0 = d1;
    }
}

MEM_SECTION_ITCM __attribute__((noinline))
static void sobel_row_simd_rgb565(
    const uint8_t *r0,
    const uint8_t *r1,
    const uint8_t *r2,
    uint16_t      *dst,
    uint32_t       rw,
    uint32_t       thr
) {
    dst[0]       = 0U;
    dst[rw - 1U] = 0U;

    int32_t s_m1 = (int32_t)r0[0] + ((int32_t)r1[0] << 1) + (int32_t)r2[0];
    int32_t s_0  = (int32_t)r0[1] + ((int32_t)r1[1] << 1) + (int32_t)r2[1];
    int32_t d_m1 = (int32_t)r2[0] - (int32_t)r0[0];
    int32_t d_0  = (int32_t)r2[1] - (int32_t)r0[1];

    uint32_t rx = 1U;

#if defined(__ARM_FEATURE_DSP) || defined(__ARM_ARCH_7EM__)
    if (rw >= 9U) {
        for (; rx < 4U; ++rx) {
            int32_t s1 = (int32_t)r0[rx + 1U] + ((int32_t)r1[rx + 1U] << 1) + (int32_t)r2[rx + 1U];
            int32_t d1 = (int32_t)r2[rx + 1U] - (int32_t)r0[rx + 1U];
            uint32_t mag = abs_i32_branchless(s1 - s_m1) + abs_i32_branchless(d_m1 + (d_0 << 1) + d1);
            dst[rx] = (mag >= thr) ? 0xFFFFU : 0x0000U;
            s_m1 = s_0; s_0 = s1;
            d_m1 = d_0; d_0 = d1;
        }
        uint32_t nblocks = ((rw - 1U) - rx) >> 2;
        if (nblocks > 0U) {
            sobel_loop_ctx_t ctx = {
                .r0       = &r0[rx + 1U],
                .r1       = &r1[rx + 1U],
                .r2       = &r2[rx + 1U],
                .dst      = &dst[rx],
                .s_prev   = ((uint32_t)(uint16_t)s_m1) | ((uint32_t)(uint16_t)s_0 << 16),
                .d_prev   = ((uint32_t)(uint16_t)d_m1) | ((uint32_t)(uint16_t)d_0 << 16),
                .thr_pair = thr | (thr << 16),
                .nblocks  = nblocks,
            };
            sobel_4px_loop_rgb565_asm(&ctx);
            rx  += nblocks * 4U;
            s_m1 = (int16_t)(ctx.s_prev & 0xFFFFU);
            s_0  = (int16_t)(ctx.s_prev >> 16);
            d_m1 = (int16_t)(ctx.d_prev & 0xFFFFU);
            d_0  = (int16_t)(ctx.d_prev >> 16);
        }
    }
#else
    uint32_t s_prev = ((uint32_t)(uint16_t)s_m1) | ((uint32_t)(uint16_t)s_0 << 16);
    uint32_t d_prev = ((uint32_t)(uint16_t)d_m1) | ((uint32_t)(uint16_t)d_0 << 16);
    const uint32_t thr_pair = thr | (thr << 16);
    const uint32_t zero     = 0U;
    const uint32_t fg_mask  = 0xFFFFFFFFUL;

    for (; (rx + 4U) <= (rw - 1U); rx += 4U) {
        uint32_t w0 = load_u32_unaligned(&r0[rx + 1U]);
        uint32_t w1 = load_u32_unaligned(&r1[rx + 1U]);
        uint32_t w2 = load_u32_unaligned(&r2[rx + 1U]);

        uint32_t e0 = arm_uxtb16(w0);
        uint32_t e1 = arm_uxtb16(w1);
        uint32_t e2 = arm_uxtb16(w2);
        uint32_t se = arm_sadd16(arm_sadd16(e0, e2), arm_sadd16(e1, e1));
        uint32_t de = arm_ssub16(e2, e0);

        uint32_t o0 = arm_uxtb16_ror8(w0);
        uint32_t o1 = arm_uxtb16_ror8(w1);
        uint32_t o2 = arm_uxtb16_ror8(w2);
        uint32_t so = arm_sadd16(arm_sadd16(o0, o2), arm_sadd16(o1, o1));
        uint32_t do_ = arm_ssub16(o2, o0);

        uint32_t abs_gx_e = arm_abs2_s16(arm_ssub16(se, arm_pkhbt_lsl16(s_prev, se)), zero);
        uint32_t abs_gx_o = arm_abs2_s16(arm_ssub16(so, arm_pkhbt_lsl16(s_prev >> 16, so)), zero);
        s_prev = arm_pkhtb_asr16(so, se);

        uint32_t d_o_left = arm_pkhbt_lsl16(d_prev >> 16, do_);
        uint32_t gy_e     = arm_sadd16(arm_sadd16(arm_pkhbt_lsl16(d_prev, de), de),
                                       arm_sadd16(d_o_left, d_o_left));
        uint32_t gy_o     = arm_sadd16(arm_sadd16(d_o_left, do_), arm_sadd16(de, de));
        d_prev = arm_pkhtb_asr16(do_, de);

        uint32_t mag_e = arm_sadd16(abs_gx_e, arm_abs2_s16(gy_e, zero));
        uint32_t mag_o = arm_sadd16(abs_gx_o, arm_abs2_s16(gy_o, zero));
        uint32_t m_e   = arm_ge2_s16_sel(mag_e, thr_pair, fg_mask, zero);
        uint32_t m_o   = arm_ge2_s16_sel(mag_o, thr_pair, fg_mask, zero);

        store_u32_unaligned(&dst[rx],      arm_pkhbt_lsl16(m_e, m_o));
        store_u32_unaligned(&dst[rx + 2U], arm_pkhtb_asr16(m_o, m_e));
    }

    s_m1 = (int16_t)(s_prev & 0xFFFFU);
    s_0  = (int16_t)(s_prev >> 16);
    d_m1 = (int16_t)(d_prev & 0xFFFFU);
    d_0  = (int16_t)(d_prev >> 16);
#endif

    for (; rx < (rw - 1U); ++rx) {
        int32_t s1 = (int32_t)r0[rx + 1U] + ((int32_t)r1[rx + 1U] << 1) + (int32_t)r2[rx + 1U];
        int32_t d1 = (int32_t)r2[rx + 1U] - (int32_t)r0[rx + 1U];
        uint32_t mag = abs_i32_branchless(s1 - s_m1) + abs_i32_branchless(d_m1 + (d_0 << 1) + d1);
        dst[rx] = (mag >= thr) ? 0xFFFFU : 0x0000U;
        s_m1 = s_0; s_0 = s1;
        d_m1 = d_0; d_0 = d1;
    }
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

    const uint32_t stride     = img->w;
    const uint32_t rw         = r.w;
    const uint32_t rh         = r.h;
    const uint32_t thr        = (uint32_t)edge_threshold;
    /* Offset each row by +3 bytes inside a 4-byte-strided ring so &lrows[k][5]
     * (first 4-pixel SIMD load at rx=4) is guaranteed 4-byte aligned in DTCM! */
    const uint32_t row_stride = (rw + 7U) & ~3U;
    const size_t   ring_bytes = 3U * (size_t)row_stride;
    int            used_fb    = 0;

    uint8_t *ring;
    if (ring_bytes <= IMLIB_DTCM_SCRATCH_BYTES) {
        ring = g_imlib_dtcm_scratch;
    } else {
        if (fb_alloc_mark() != 0) {
            return IMLIB_ERR_NOMEM;
        }
        used_fb = 1;
        ring = (uint8_t *)fb_alloc(ring_bytes);
        if (ring == NULL) {
            fb_alloc_free_till_mark();
            return IMLIB_ERR_NOMEM;
        }
    }

    uint8_t *lrows[3] = { &ring[3U], &ring[row_stride + 3U], &ring[2U * row_stride + 3U] };

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        for (uint32_t k = 0U; k < 3U; ++k) {
            copy_row_u32(lrows[k], &img->data[(r.y + k) * stride + r.x], rw);
        }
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
            sobel_row_simd_gray(r0, r1, r2, &img->data[(r.y + ry) * stride + r.x], rw, thr);
            if ((ry + 2U) < rh) {
                copy_row_u32(lrows[i0], &img->data[(r.y + ry + 2U) * stride + r.x], rw);
            }
        } else {
            uint16_t *px_base = (uint16_t *)img->data;
            sobel_row_simd_rgb565(r0, r1, r2, &px_base[(r.y + ry) * stride + r.x], rw, thr);
            if ((ry + 2U) < rh) {
                rgb565_row_to_luma(&px_base[(r.y + ry + 2U) * stride + r.x], lrows[i0], rw);
            }
        }

        uint32_t old0 = i0;
        i0 = i1;
        i1 = i2;
        i2 = old0;
    }

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        memset(&img->data[(r.y + rh - 1U) * stride + r.x], 0, rw);
    } else {
        uint16_t *px_base = (uint16_t *)img->data;
        memset(&px_base[(r.y + rh - 1U) * stride + r.x], 0, rw * sizeof(uint16_t));
    }

    if (used_fb) {
        fb_alloc_free_till_mark();
    }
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
