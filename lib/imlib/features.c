#include "imlib.h"
#include "arm_dsp.h"
#include "fb_alloc.h"
#include "mem_layout.h"

#include <math.h>
#include <string.h>

/* ============================================================================
 * OpenMV-Style Feature & Noise-Reduction Primitives (lib/imlib/features.c)
 *
 *   1. imlib_median_3x3()     : Optimal 19-comparator sorting network over a
 *                               3-row L1 sliding buffer (kills salt-and-pepper
 *                               noise while preserving sharp blob edges).
 *   2. imlib_get_regression() : Single-pass OLS linear regression line tracker
 *                               with zero extra memory (classic OpenMV line
 *                               follower returning x1,y1,x2,y2,theta,rho,mag).
 * ============================================================================ */

#define SORT2(a, b) do { if ((a) > (b)) { uint8_t _t = (a); (a) = (b); (b) = _t; } } while (0)

static inline uint8_t median9_u8(
    uint8_t p0, uint8_t p1, uint8_t p2,
    uint8_t p3, uint8_t p4, uint8_t p5,
    uint8_t p6, uint8_t p7, uint8_t p8
) {
    SORT2(p1, p2); SORT2(p4, p5); SORT2(p7, p8);
    SORT2(p0, p1); SORT2(p3, p4); SORT2(p6, p7);
    SORT2(p1, p2); SORT2(p4, p5); SORT2(p7, p8);
    SORT2(p0, p3); SORT2(p5, p8); SORT2(p4, p7);
    SORT2(p3, p6); SORT2(p1, p4); SORT2(p2, p5);
    SORT2(p4, p7); SORT2(p4, p2); SORT2(p6, p4);
    SORT2(p4, p2);
    return p4;
}

MEM_SECTION_ITCM int imlib_median_3x3(
    image_t           *img,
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
        uint8_t *ring = (uint8_t *)fb_alloc(3U * (size_t)rw);
        if (ring == NULL) {
            fb_alloc_free_till_mark();
            return IMLIB_ERR_NOMEM;
        }
        uint8_t *rows[3] = { &ring[0], &ring[rw], &ring[2U * rw] };
        for (uint32_t k = 0U; k < 3U; ++k) {
            memcpy(rows[k], &img->data[(r.y + k) * stride + r.x], rw);
        }

        uint32_t i0 = 0U, i1 = 1U, i2 = 2U;
        for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
            const uint8_t *r0 = rows[i0];
            const uint8_t *r1 = rows[i1];
            const uint8_t *r2 = rows[i2];
            uint8_t *dst      = &img->data[(r.y + ry) * stride + r.x];

            for (uint32_t rx = 1U; rx < (rw - 1U); ++rx) {
                dst[rx] = median9_u8(
                    r0[rx - 1U], r0[rx], r0[rx + 1U],
                    r1[rx - 1U], r1[rx], r1[rx + 1U],
                    r2[rx - 1U], r2[rx], r2[rx + 1U]
                );
            }

            if ((ry + 2U) < rh) {
                memcpy(rows[i0], &img->data[(r.y + ry + 2U) * stride + r.x], rw);
            }
            uint32_t old0 = i0;
            i0 = i1; i1 = i2; i2 = old0;
        }
    } else {
        /* RGB565 channel-wise 3x3 median via 3-row sliding buffer */
        uint16_t *ring = (uint16_t *)fb_alloc(3U * (size_t)rw * sizeof(uint16_t));
        if (ring == NULL) {
            fb_alloc_free_till_mark();
            return IMLIB_ERR_NOMEM;
        }
        uint16_t *px_base = (uint16_t *)img->data;
        uint16_t *rows[3] = { &ring[0], &ring[rw], &ring[2U * rw] };
        for (uint32_t k = 0U; k < 3U; ++k) {
            memcpy(rows[k], &px_base[(r.y + k) * stride + r.x], rw * sizeof(uint16_t));
        }

        uint32_t i0 = 0U, i1 = 1U, i2 = 2U;
        for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
            const uint16_t *r0 = rows[i0];
            const uint16_t *r1 = rows[i1];
            const uint16_t *r2 = rows[i2];
            uint16_t *dst      = &px_base[(r.y + ry) * stride + r.x];

            for (uint32_t rx = 1U; rx < (rw - 1U); ++rx) {
                uint16_t w0 = r0[rx - 1U], w1 = r0[rx], w2 = r0[rx + 1U];
                uint16_t w3 = r1[rx - 1U], w4 = r1[rx], w5 = r1[rx + 1U];
                uint16_t w6 = r2[rx - 1U], w7 = r2[rx], w8 = r2[rx + 1U];

                uint8_t rm = median9_u8(
                    (uint8_t)(w0 >> 11), (uint8_t)(w1 >> 11), (uint8_t)(w2 >> 11),
                    (uint8_t)(w3 >> 11), (uint8_t)(w4 >> 11), (uint8_t)(w5 >> 11),
                    (uint8_t)(w6 >> 11), (uint8_t)(w7 >> 11), (uint8_t)(w8 >> 11)
                );
                uint8_t gm = median9_u8(
                    (uint8_t)((w0 >> 5) & 0x3FU), (uint8_t)((w1 >> 5) & 0x3FU), (uint8_t)((w2 >> 5) & 0x3FU),
                    (uint8_t)((w3 >> 5) & 0x3FU), (uint8_t)((w4 >> 5) & 0x3FU), (uint8_t)((w5 >> 5) & 0x3FU),
                    (uint8_t)((w6 >> 5) & 0x3FU), (uint8_t)((w7 >> 5) & 0x3FU), (uint8_t)((w8 >> 5) & 0x3FU)
                );
                uint8_t bm = median9_u8(
                    (uint8_t)(w0 & 0x1FU), (uint8_t)(w1 & 0x1FU), (uint8_t)(w2 & 0x1FU),
                    (uint8_t)(w3 & 0x1FU), (uint8_t)(w4 & 0x1FU), (uint8_t)(w5 & 0x1FU),
                    (uint8_t)(w6 & 0x1FU), (uint8_t)(w7 & 0x1FU), (uint8_t)(w8 & 0x1FU)
                );
                dst[rx] = (uint16_t)(((uint16_t)rm << 11) | ((uint16_t)gm << 5) | (uint16_t)bm);
            }

            if ((ry + 2U) < rh) {
                memcpy(rows[i0], &px_base[(r.y + ry + 2U) * stride + r.x], rw * sizeof(uint16_t));
            }
            uint32_t old0 = i0;
            i0 = i1; i1 = i2; i2 = old0;
        }
    }

    fb_alloc_free_till_mark();
    return IMLIB_OK;
}

/* DTCM lookup tables for fast single-pass linear regression */
MEM_SECTION_DTCM_HOT static uint8_t s_reg_r_lut[32];
MEM_SECTION_DTCM_HOT static uint8_t s_reg_g_lut[64];
MEM_SECTION_DTCM_HOT static uint8_t s_reg_b_lut[32];
MEM_SECTION_DTCM_HOT static uint8_t s_reg_gray_lut[256];

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

MEM_SECTION_ITCM int imlib_get_regression(
    const image_t           *img,
    const imlib_threshold_t *thresholds,
    size_t                   num_thresholds,
    const imlib_roi_t       *roi,
    imlib_line_t            *out_line
) {
    if (out_line != NULL) {
        memset(out_line, 0, sizeof(*out_line));
    }
    if (img == NULL || img->data == NULL || out_line == NULL ||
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

    /* Build compact 0/1 match LUT in DTCM */
    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        memset(s_reg_gray_lut, 0, sizeof(s_reg_gray_lut));
        for (size_t t = 0U; t < num_thresholds; ++t) {
            for (uint32_t v = thresholds[t].min0; v <= thresholds[t].max0; ++v) {
                s_reg_gray_lut[v] = 1U;
            }
        }
    } else {
        memset(s_reg_r_lut, 0, sizeof(s_reg_r_lut));
        memset(s_reg_g_lut, 0, sizeof(s_reg_g_lut));
        memset(s_reg_b_lut, 0, sizeof(s_reg_b_lut));
        size_t n = (num_thresholds > 8U) ? 8U : num_thresholds;
        for (size_t t = 0U; t < n; ++t) {
            uint8_t bit = (uint8_t)(1U << t);
            for (uint32_t r5 = 0U; r5 < 32U; ++r5) {
                uint8_t r8 = (uint8_t)((r5 << 3) | (r5 >> 2));
                if (r8 >= thresholds[t].min0 && r8 <= thresholds[t].max0) { s_reg_r_lut[r5] |= bit; }
            }
            for (uint32_t g6 = 0U; g6 < 64U; ++g6) {
                uint8_t g8 = (uint8_t)((g6 << 2) | (g6 >> 4));
                if (g8 >= thresholds[t].min1 && g8 <= thresholds[t].max1) { s_reg_g_lut[g6] |= bit; }
            }
            for (uint32_t b5 = 0U; b5 < 32U; ++b5) {
                uint8_t b8 = (uint8_t)((b5 << 3) | (b5 >> 2));
                if (b8 >= thresholds[t].min2 && b8 <= thresholds[t].max2) { s_reg_b_lut[b5] |= bit; }
            }
        }
    }

    const uint32_t stride = img->w;
    const uint32_t x_end  = (uint32_t)r.x + (uint32_t)r.w;
    const uint32_t y_end  = (uint32_t)r.y + (uint32_t)r.h;

    uint32_t count  = 0U;
    float    sum_x  = 0.0f;
    float    sum_y  = 0.0f;
    float    sum_xx = 0.0f;
    float    sum_yy = 0.0f;
    float    sum_xy = 0.0f;

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        for (uint32_t y = r.y; y < y_end; ++y) {
            const uint8_t *row = &img->data[y * stride];
            float fy = (float)y;
            for (uint32_t x = r.x; x < x_end; ++x) {
                if (s_reg_gray_lut[row[x]] != 0U) {
                    float fx = (float)x;
                    count++;
                    sum_x  += fx;
                    sum_y  += fy;
                    sum_xx += fx * fx;
                    sum_yy += fy * fy;
                    sum_xy += fx * fy;
                }
            }
        }
    } else {
        for (uint32_t y = r.y; y < y_end; ++y) {
            const uint16_t *row = &((const uint16_t *)img->data)[y * stride];
            float fy = (float)y;
            for (uint32_t x = r.x; x < x_end; ++x) {
                uint16_t px = row[x];
                if ((s_reg_r_lut[px >> 11] & s_reg_g_lut[(px >> 5) & 0x3FU] & s_reg_b_lut[px & 0x1FU]) != 0U) {
                    float fx = (float)x;
                    count++;
                    sum_x  += fx;
                    sum_y  += fy;
                    sum_xx += fx * fx;
                    sum_yy += fy * fy;
                    sum_xy += fx * fy;
                }
            }
        }
    }

    if (count < 2U) {
        return IMLIB_OK; /* pixels=0 indicates no line found */
    }

    float inv_n = 1.0f / (float)count;
    float mx    = sum_x * inv_n;
    float my    = sum_y * inv_n;
    float var_x = (sum_xx * inv_n) - (mx * mx);
    float var_y = (sum_yy * inv_n) - (my * my);
    float cov   = (sum_xy * inv_n) - (mx * my);

    int32_t x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    const int32_t x_lo = (int32_t)r.x;
    const int32_t x_hi = (int32_t)(x_end - 1U);
    const int32_t y_lo = (int32_t)r.y;
    const int32_t y_hi = (int32_t)(y_end - 1U);

    if (var_x >= var_y) {
        float slope = (var_x > 1e-6f) ? (cov / var_x) : 0.0f;
        x1 = x_lo;
        x2 = x_hi;
        y1 = clamp_i32((int32_t)(my + slope * ((float)x1 - mx)), y_lo, y_hi);
        y2 = clamp_i32((int32_t)(my + slope * ((float)x2 - mx)), y_lo, y_hi);
    } else {
        float inv_slope = (var_y > 1e-6f) ? (cov / var_y) : 0.0f;
        y1 = y_lo;
        y2 = y_hi;
        x1 = clamp_i32((int32_t)(mx + inv_slope * ((float)y1 - my)), x_lo, x_hi);
        x2 = clamp_i32((int32_t)(mx + inv_slope * ((float)y2 - my)), x_lo, x_hi);
    }

    /* Compute OpenMV-style theta [0..179], rho, and R^2 linearity magnitude [0..100] */
    float dx = (float)(x2 - x1);
    float dy = (float)(y2 - y1);
    float angle_deg = atan2f(dy, dx) * (180.0f / 3.14159265f);
    if (angle_deg < 0.0f) { angle_deg += 180.0f; }
    if (angle_deg >= 180.0f) { angle_deg -= 180.0f; }

    float rad = angle_deg * (3.14159265f / 180.0f);
    float rho = mx * cosf(rad) + my * sinf(rad);

    float denom = var_x * var_y;
    float r2    = (denom > 1e-6f) ? ((cov * cov) / denom) : 1.0f;
    if (r2 > 1.0f) { r2 = 1.0f; }
    if (r2 < 0.0f) { r2 = 0.0f; }

    out_line->x1        = (uint16_t)x1;
    out_line->y1        = (uint16_t)y1;
    out_line->x2        = (uint16_t)x2;
    out_line->y2        = (uint16_t)y2;
    out_line->theta     = (uint16_t)(angle_deg + 0.5f);
    out_line->rho       = (int16_t)rho;
    out_line->magnitude = (uint16_t)(r2 * 100.0f + 0.5f);
    out_line->pixels    = count;
    return IMLIB_OK;
}
