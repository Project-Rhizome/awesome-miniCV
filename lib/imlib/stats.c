#include "imlib.h"
#include "fb_alloc.h"

#include <string.h>

/* ============================================================================
 * Pure C Histogram Statistics & Otsu Optimal Auto-Threshold (lib/imlib/stats.c)
 *
 * Uses fb_alloc_mark() / fb_alloc0() for the 256-bin histogram (1024 B) and
 * frees it completely via fb_alloc_free_till_mark() before returning.
 * ============================================================================ */

int imlib_get_statistics(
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

    if (fb_alloc_mark() != 0) {
        return IMLIB_ERR_NOMEM;
    }

    uint32_t *hist = (uint32_t *)fb_alloc0(256U * sizeof(uint32_t));
    if (hist == NULL) {
        fb_alloc_free_till_mark();
        return IMLIB_ERR_NOMEM;
    }

    const uint32_t stride  = img->w;
    const uint32_t x_end   = (uint32_t)r.x + (uint32_t)r.w;
    const uint32_t y_end   = (uint32_t)r.y + (uint32_t)r.h;
    const uint32_t total   = (uint32_t)r.w * (uint32_t)r.h;

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        for (uint32_t y = r.y; y < y_end; ++y) {
            const uint8_t *row = &img->data[y * stride];
            for (uint32_t x = r.x; x < x_end; ++x) {
                hist[row[x]]++;
            }
        }
    } else {
        for (uint32_t y = r.y; y < y_end; ++y) {
            const uint16_t *row = &((const uint16_t *)img->data)[y * stride];
            for (uint32_t x = r.x; x < x_end; ++x) {
                hist[imlib_rgb565_to_luma(row[x])]++;
            }
        }
    }

    /* Basic summary: min, max, weighted sum, quartiles (25%, 50%, 75%) */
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

    /* Otsu inter-class variance maximization (exact 64-bit integer arithmetic:
     * maximize (wB * sum_total - sumB * total)^2 / (wB * wF) using float FPU) */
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

    fb_alloc_free_till_mark();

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
