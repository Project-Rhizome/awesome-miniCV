#include "imlib.h"
#include "imlib_dtcm.h"
#include "arm_dsp.h"
#include "fb_alloc.h"
#include "mem_layout.h"

#include <string.h>

/* ============================================================================
 * 128-Byte Zero-Wait-State DTCM RGB565-to-Luma LUT (.data lives in DTCM)
 *
 * Precomputed ITU-R BT.601 weights:
 *   R: round((r5 * 255 / 31) * 77 / 256)   -> [0..76]  (32 bytes)
 *   G: round((g6 * 255 / 63) * 150 / 256)  -> [0..149] (64 bytes)
 *   B: round((b5 * 255 / 31) * 29 / 256)   -> [0..29]  (32 bytes)
 *   Max sum = 76 + 149 + 29 = 254 (never overflows uint8_t!)
 * ============================================================================ */

__attribute__((aligned(32))) uint8_t g_imlib_r_luma_lut[32] = {
     0,  2,  5,  7, 10, 12, 15, 17, 20, 22, 25, 27, 30, 32, 35, 37,
    40, 42, 45, 47, 50, 52, 55, 57, 60, 62, 65, 67, 70, 72, 75, 76,
};

__attribute__((aligned(32))) uint8_t g_imlib_g_luma_lut[64] = {
      0,   2,   5,   7,   9,  12,  14,  17,  19,  21,  24,  26,  28,  31,  33,  36,
     38,  40,  43,  45,  47,  50,  52,  54,  57,  59,  62,  64,  66,  69,  71,  73,
     76,  78,  81,  83,  85,  88,  90,  92,  95,  97, 100, 102, 104, 107, 109, 111,
    114, 116, 118, 121, 123, 126, 128, 130, 133, 135, 137, 140, 142, 145, 147, 149,
};

__attribute__((aligned(32))) uint8_t g_imlib_b_luma_lut[32] = {
     0,  1,  2,  3,  4,  5,  6,  7,  7,  8,  9, 10, 11, 12, 13, 14,
    15, 16, 17, 18, 19, 20, 21, 21, 22, 23, 24, 25, 26, 27, 28, 29,
};

/* ============================================================================
 * Histogram Statistics & Otsu Auto-Threshold (ITCM + 32-bit Wide Reads + DTCM LUT)
 * ============================================================================ */

MEM_SECTION_ITCM int imlib_get_statistics(
    const image_t      *img,
    const imlib_roi_t  *roi,
    imlib_statistics_t *out_stats
) {
    if (img == NULL || img->data == NULL || out_stats == NULL) {
        return IMLIB_ERR_INVALID;
    }
    if (img->pixfmt != PIXFORMAT_GRAYSCALE && img->pixfmt != PIXFORMAT_RGB565) {
        return IMLIB_ERR_UNSUPPORTED;
    }

    imlib_roi_t r;
    if (imlib_clamp_roi(img, roi, &r) != IMLIB_OK) {
        return IMLIB_ERR_INVALID;
    }

    /* Place 1 KB histogram directly in zero-wait-state DTCM (0 B fb_alloc, 0 D-Cache eviction!) */
    uint32_t *hist = (uint32_t *)(void *)g_imlib_dtcm_scratch;
    memset(hist, 0, 256U * sizeof(uint32_t));

    const uint32_t stride = img->w;
    const uint32_t x_end  = (uint32_t)r.x + (uint32_t)r.w;
    const uint32_t y_end  = (uint32_t)r.y + (uint32_t)r.h;
    const uint32_t total  = (uint32_t)r.w * (uint32_t)r.h;

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        for (uint32_t y = r.y; y < y_end; ++y) {
            const uint8_t *row = &img->data[y * stride];
            uint32_t x = r.x;
            for (; (x + 8U) <= x_end; x += 8U) {
                uint32_t q0 = load_u32_unaligned(&row[x]);
                uint32_t q1 = load_u32_unaligned(&row[x + 4U]);
                hist[q0 & 0xFFU]++;
                hist[(q0 >> 8) & 0xFFU]++;
                hist[(q0 >> 16) & 0xFFU]++;
                hist[q0 >> 24]++;
                hist[q1 & 0xFFU]++;
                hist[(q1 >> 8) & 0xFFU]++;
                hist[(q1 >> 16) & 0xFFU]++;
                hist[q1 >> 24]++;
            }
            for (; x < x_end; ++x) {
                hist[row[x]]++;
            }
        }
    } else {
        for (uint32_t y = r.y; y < y_end; ++y) {
            const uint16_t *row = &((const uint16_t *)img->data)[y * stride];
            uint32_t x = r.x;
            for (; (x + 4U) <= x_end; x += 4U) {
                uint32_t p01 = load_u32_unaligned(&row[x]);
                uint32_t p23 = load_u32_unaligned(&row[x + 2U]);
                hist[imlib_rgb565_to_luma((uint16_t)(p01 & 0xFFFFU))]++;
                hist[imlib_rgb565_to_luma((uint16_t)(p01 >> 16))]++;
                hist[imlib_rgb565_to_luma((uint16_t)(p23 & 0xFFFFU))]++;
                hist[imlib_rgb565_to_luma((uint16_t)(p23 >> 16))]++;
            }
            for (; x < x_end; ++x) {
                hist[imlib_rgb565_to_luma(row[x])]++;
            }
        }
    }

    uint8_t  min_v  = 255U;
    uint8_t  max_v  = 0U;
    uint64_t sum_v  = 0U;
    uint32_t accum  = 0U;
    uint8_t  lq     = 0U;
    uint8_t  median = 0U;
    uint8_t  uq     = 0U;
    uint8_t  got_lq = 0U, got_med = 0U, got_uq = 0U;

    const uint32_t t25 = (total + 3U) / 4U;
    const uint32_t t50 = (total + 1U) / 2U;
    const uint32_t t75 = (total * 3U + 3U) / 4U;

    for (uint32_t b = 0U; b < 256U; ++b) {
        uint32_t cnt = hist[b];
        if (cnt > 0U) {
            if (b < min_v) { min_v = (uint8_t)b; }
            if (b > max_v) { max_v = (uint8_t)b; }
            sum_v += (uint64_t)b * (uint64_t)cnt;
            accum += cnt;
            if (!got_lq  && accum >= t25) { lq     = (uint8_t)b; got_lq  = 1U; }
            if (!got_med && accum >= t50) { median = (uint8_t)b; got_med = 1U; }
            if (!got_uq  && accum >= t75) { uq     = (uint8_t)b; got_uq  = 1U; }
        }
    }

    uint32_t wB        = 0U;
    uint64_t sumB      = 0U;
    float    best_var  = -1.0f;
    uint8_t  best_thr  = 0U;
    const float sum_f  = (float)sum_v;

    for (uint32_t t = 0U; t < 255U; ++t) {
        wB += hist[t];
        if (wB == 0U) {
            continue;
        }
        uint32_t wF = total - wB;
        if (wF == 0U) {
            break;
        }
        sumB += (uint64_t)t * (uint64_t)hist[t];

        float mB   = (float)sumB / (float)wB;
        float mF   = (sum_f - (float)sumB) / (float)wF;
        float diff = mB - mF;
        float var  = (float)wB * (float)wF * diff * diff;
        if (var > best_var) {
            best_var = var;
            best_thr = (uint8_t)(t + 1U);
        }
    }

    out_stats->pixels         = total;
    out_stats->min_val        = min_v;
    out_stats->max_val        = max_v;
    out_stats->mean           = (uint8_t)(sum_v / total);
    out_stats->median         = median;
    out_stats->lq             = lq;
    out_stats->uq             = uq;
    out_stats->otsu_threshold = best_thr;
    return IMLIB_OK;
}
