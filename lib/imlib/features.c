#include "imlib.h"
#include "imlib_dtcm.h"
#include "arm_dsp.h"
#include "fb_alloc.h"
#include "mem_layout.h"

#include <math.h>
#include <string.h>

/* ============================================================================
 * Physical-Limit Feature & Noise-Reduction Primitives (lib/imlib/features.c)
 *
 *   1. imlib_median_3x3()     : Branchless 4-pixel parallel SIMD 19-comparator
 *                               sorting network (USUB8 + SEL + SEL) over a
 *                               0-wait DTCM 3-row sliding buffer.
 *   2. imlib_get_regression() : Integer-moment single-pass OLS line tracker
 *                               with 64 KB DTCM direct RGB565 LUT + 4-pixel
 *                               zero-skip (zero FPU ops in inner pixel loop!).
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

/* 4-pixel parallel branchless 3x3 median via ARMv7E-M USUB8 + SEL + SEL */
static inline uint32_t median9_4x_u8(
    uint32_t p0, uint32_t p1, uint32_t p2,
    uint32_t p3, uint32_t p4, uint32_t p5,
    uint32_t p6, uint32_t p7, uint32_t p8
) {
    arm_sort2_4x_u8(&p1, &p2); arm_sort2_4x_u8(&p4, &p5); arm_sort2_4x_u8(&p7, &p8);
    arm_sort2_4x_u8(&p0, &p1); arm_sort2_4x_u8(&p3, &p4); arm_sort2_4x_u8(&p6, &p7);
    arm_sort2_4x_u8(&p1, &p2); arm_sort2_4x_u8(&p4, &p5); arm_sort2_4x_u8(&p7, &p8);
    arm_sort2_4x_u8(&p0, &p3); arm_sort2_4x_u8(&p5, &p8); arm_sort2_4x_u8(&p4, &p7);
    arm_sort2_4x_u8(&p3, &p6); arm_sort2_4x_u8(&p1, &p4); arm_sort2_4x_u8(&p2, &p5);
    arm_sort2_4x_u8(&p4, &p7); arm_sort2_4x_u8(&p4, &p2); arm_sort2_4x_u8(&p6, &p4);
    arm_sort2_4x_u8(&p4, &p2);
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

    const uint32_t stride = img->w;
    const uint32_t rw     = r.w;
    const uint32_t rh     = r.h;
    int used_fb           = 0;

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        const size_t ring_bytes = 3U * (size_t)rw;
        uint8_t *ring;
        if (ring_bytes <= IMLIB_DTCM_SCRATCH_BYTES) {
            ring = g_imlib_dtcm_scratch;
        } else {
            if (fb_alloc_mark() != 0) { return IMLIB_ERR_NOMEM; }
            used_fb = 1;
            ring = (uint8_t *)fb_alloc(ring_bytes);
            if (ring == NULL) { fb_alloc_free_till_mark(); return IMLIB_ERR_NOMEM; }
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

            uint32_t rx = 1U;
            for (; (rx + 4U) <= (rw - 1U); rx += 4U) {
                uint32_t med = median9_4x_u8(
                    load_u32_unaligned(&r0[rx - 1U]), load_u32_unaligned(&r0[rx]), load_u32_unaligned(&r0[rx + 1U]),
                    load_u32_unaligned(&r1[rx - 1U]), load_u32_unaligned(&r1[rx]), load_u32_unaligned(&r1[rx + 1U]),
                    load_u32_unaligned(&r2[rx - 1U]), load_u32_unaligned(&r2[rx]), load_u32_unaligned(&r2[rx + 1U])
                );
                store_u32_unaligned(&dst[rx], med);
            }
            for (; rx < (rw - 1U); ++rx) {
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
        /* RGB565 channel-wise 3x3 median via 0-wait DTCM 3-row ring */
        const size_t ring_bytes = 3U * (size_t)rw * sizeof(uint16_t);
        uint16_t *ring;
        if (ring_bytes <= IMLIB_DTCM_SCRATCH_BYTES) {
            ring = (uint16_t *)(void *)g_imlib_dtcm_scratch;
        } else {
            if (fb_alloc_mark() != 0) { return IMLIB_ERR_NOMEM; }
            used_fb = 1;
            ring = (uint16_t *)fb_alloc(ring_bytes);
            if (ring == NULL) { fb_alloc_free_till_mark(); return IMLIB_ERR_NOMEM; }
        }

        uint16_t *px_base  = (uint16_t *)img->data;
        uint16_t *rows[3]  = { &ring[0], &ring[rw], &ring[2U * rw] };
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

    if (used_fb) {
        fb_alloc_free_till_mark();
    }
    return IMLIB_OK;
}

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
        thresholds == NULL || num_thresholds == 0U || num_thresholds > IMLIB_DIRECT_MAX_THRESH) {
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

    uint32_t count  = 0U;
    uint64_t sum_x  = 0ULL;
    uint64_t sum_y  = 0ULL;
    uint64_t sum_xx = 0ULL;
    uint64_t sum_yy = 0ULL;
    uint64_t sum_xy = 0ULL;

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        const uint8_t *lut = imlib_prepare_gray_lut8(thresholds, num_thresholds);
        for (uint32_t y = r.y; y < y_end; ++y) {
            const uint8_t *row = &img->data[y * stride];
            uint32_t row_cnt = 0U;
            uint32_t row_sx  = 0U;
            uint32_t row_sxx = 0U;
            uint32_t x = r.x;

            for (; (x + 4U) <= x_end; x += 4U) {
                uint32_t q  = load_u32_unaligned(&row[x]);
                uint8_t  c0 = lut[q & 0xFFU];
                uint8_t  c1 = lut[(q >> 8) & 0xFFU];
                uint8_t  c2 = lut[(q >> 16) & 0xFFU];
                uint8_t  c3 = lut[q >> 24];
                if ((c0 | c1 | c2 | c3) == 0U) {
                    continue;
                }
                if (c0) { uint32_t xi = x + 0U; row_cnt++; row_sx += xi; row_sxx += xi * xi; }
                if (c1) { uint32_t xi = x + 1U; row_cnt++; row_sx += xi; row_sxx += xi * xi; }
                if (c2) { uint32_t xi = x + 2U; row_cnt++; row_sx += xi; row_sxx += xi * xi; }
                if (c3) { uint32_t xi = x + 3U; row_cnt++; row_sx += xi; row_sxx += xi * xi; }
            }
            for (; x < x_end; ++x) {
                if (lut[row[x]] != 0U) {
                    row_cnt++; row_sx += x; row_sxx += x * x;
                }
            }
            if (row_cnt != 0U) {
                count  += row_cnt;
                sum_x  += (uint64_t)row_sx;
                sum_xx += (uint64_t)row_sxx;
                sum_y  += (uint64_t)row_cnt * (uint64_t)y;
                sum_yy += (uint64_t)row_cnt * (uint64_t)y * (uint64_t)y;
                sum_xy += (uint64_t)row_sx  * (uint64_t)y;
            }
        }
    } else {
        const uint8_t *lut = imlib_prepare_rgb565_lut8(thresholds, num_thresholds);
        for (uint32_t y = r.y; y < y_end; ++y) {
            const uint16_t *row = &((const uint16_t *)img->data)[y * stride];
            uint32_t row_cnt = 0U;
            uint32_t row_sx  = 0U;
            uint32_t row_sxx = 0U;
            uint32_t x = r.x;

            for (; (x + 4U) <= x_end; x += 4U) {
                uint32_t p01 = load_u32_unaligned(&row[x]);
                uint32_t p23 = load_u32_unaligned(&row[x + 2U]);
                uint8_t  c0  = lut[p01 & 0xFFFFU];
                uint8_t  c1  = lut[p01 >> 16];
                uint8_t  c2  = lut[p23 & 0xFFFFU];
                uint8_t  c3  = lut[p23 >> 16];
                if ((c0 | c1 | c2 | c3) == 0U) {
                    continue;
                }
                if (c0) { uint32_t xi = x + 0U; row_cnt++; row_sx += xi; row_sxx += xi * xi; }
                if (c1) { uint32_t xi = x + 1U; row_cnt++; row_sx += xi; row_sxx += xi * xi; }
                if (c2) { uint32_t xi = x + 2U; row_cnt++; row_sx += xi; row_sxx += xi * xi; }
                if (c3) { uint32_t xi = x + 3U; row_cnt++; row_sx += xi; row_sxx += xi * xi; }
            }
            for (; x < x_end; ++x) {
                if (lut[row[x]] != 0U) {
                    row_cnt++; row_sx += x; row_sxx += x * x;
                }
            }
            if (row_cnt != 0U) {
                count  += row_cnt;
                sum_x  += (uint64_t)row_sx;
                sum_xx += (uint64_t)row_sxx;
                sum_y  += (uint64_t)row_cnt * (uint64_t)y;
                sum_yy += (uint64_t)row_cnt * (uint64_t)y * (uint64_t)y;
                sum_xy += (uint64_t)row_sx  * (uint64_t)y;
            }
        }
    }

    if (count < 2U) {
        return IMLIB_OK;
    }

    float inv_n = 1.0f / (float)count;
    float mx    = (float)sum_x * inv_n;
    float my    = (float)sum_y * inv_n;
    float var_x = ((float)sum_xx * inv_n) - (mx * mx);
    float var_y = ((float)sum_yy * inv_n) - (my * my);
    float cov   = ((float)sum_xy * inv_n) - (mx * my);

    int32_t x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    const int32_t x_lo = (int32_t)r.x;
    const int32_t x_hi = (int32_t)(x_end - 1U);
    const int32_t y_lo = (int32_t)r.y;
    const int32_t y_hi = (int32_t)(y_end - 1U);

    float dir_x = 1.0f;
    float dir_y = 0.0f;
    if (var_x >= var_y) {
        float slope = (var_x > 1e-6f) ? (cov / var_x) : 0.0f;
        dir_x = 1.0f;
        dir_y = slope;
        x1 = x_lo;
        x2 = x_hi;
        y1 = clamp_i32((int32_t)(my + slope * ((float)x1 - mx)), y_lo, y_hi);
        y2 = clamp_i32((int32_t)(my + slope * ((float)x2 - mx)), y_lo, y_hi);
    } else {
        float inv_slope = (var_y > 1e-6f) ? (cov / var_y) : 0.0f;
        dir_x = inv_slope;
        dir_y = 1.0f;
        y1 = y_lo;
        y2 = y_hi;
        x1 = clamp_i32((int32_t)(mx + inv_slope * ((float)y1 - my)), x_lo, x_hi);
        x2 = clamp_i32((int32_t)(mx + inv_slope * ((float)y2 - my)), x_lo, x_hi);
    }

    float angle_deg = atan2f(dir_y, dir_x) * (180.0f / 3.14159265f);
    if (angle_deg < 0.0f) { angle_deg += 180.0f; }
    if (angle_deg >= 180.0f) { angle_deg -= 180.0f; }
    /* Keep angle_deg in [-0.5, 179.5) so theta and signed rho share the exact same
     * orientation across the 0/180 degree wrap boundary (no sign flip on tiny negative slope!). */
    if (angle_deg >= 179.5f) { angle_deg -= 180.0f; }

    float rad = angle_deg * (3.14159265f / 180.0f);
    /* Signed perpendicular (normal) distance from origin to the fitted line:
     *   tangent = (cos(rad), sin(rad)), normal = (-sin(rad), cos(rad)) */
    float rho = my * cosf(rad) - mx * sinf(rad);

    /* Rotation-invariant PCA linearity (anisotropy):
     *   L = (lambda1 - lambda2) / (lambda1 + lambda2)
     *     = sqrt((var_x - var_y)^2 + 4 * cov^2) / (var_x + var_y)
     * Unlike Pearson r^2 = cov^2/(var_x*var_y), this remains ~1.0 on perfectly
     * vertical or horizontal straight tracks (cov == 0) while still yielding
     * 0.0 on isotropic squares/circles/noise. */
    float trace = var_x + var_y;
    float diff  = var_x - var_y;
    float lin   = (trace > 1e-6f) ? (sqrtf(diff * diff + 4.0f * cov * cov) / trace) : 1.0f;
    if (lin > 1.0f) { lin = 1.0f; }
    if (lin < 0.0f) { lin = 0.0f; }

    int32_t theta_i = (int32_t)(angle_deg >= 0.0f ? (angle_deg + 0.5f) : (angle_deg - 0.5f));
    if (theta_i < 0) { theta_i += 180; }
    if (theta_i >= 180) { theta_i -= 180; }

    out_line->x1        = (uint16_t)x1;
    out_line->y1        = (uint16_t)y1;
    out_line->x2        = (uint16_t)x2;
    out_line->y2        = (uint16_t)y2;
    out_line->theta     = (uint16_t)theta_i;
    out_line->rho       = (int16_t)(rho >= 0.0f ? (rho + 0.5f) : (rho - 0.5f));
    out_line->magnitude = (uint16_t)(lin * 100.0f + 0.5f);
    out_line->pixels    = count;
    return IMLIB_OK;
}
