#include "imlib.h"
#include "imlib_dtcm.h"
#include "arm_dsp.h"
#include "fb_alloc.h"
#include "mem_layout.h"

#include <string.h>

/* ============================================================================
 * High-Speed Pure C Connected-Component Blob Detector (ITCM + DTCM LUTs)
 *
 * Optimizations:
 *   1. Precompiles up to 16 RGB565/Grayscale thresholds into zero-wait-state
 *      DTCM bitmask LUTs (r_lut[32] 64B + g_lut[64] 128B + b_lut[32] 64B,
 *      gray_lut[256] 512B). Per-pixel classification is 3 loads + 2 ANDs.
 *   2. 32-bit wide AXI reads (2 RGB565 or 4 Grayscale pixels per LDR).
 *   3. Single-pass state machine classifies every pixel ONCE (zero re-classify).
 *   4. Placed in zero-wait-state 480 MHz ITCM (.itcm_code).
 *   5. All scratch RLE/Union-Find tables live exclusively in fb_alloc().
 * ============================================================================ */

#define IMLIB_MAX_LABELS    (512U)

/* Zero-wait-state DTCM threshold lookup tables */
MEM_SECTION_DTCM_HOT static uint16_t s_r_lut[32];      /*  64 B */
MEM_SECTION_DTCM_HOT static uint16_t s_g_lut[64];      /* 128 B */
MEM_SECTION_DTCM_HOT static uint16_t s_b_lut[32];      /*  64 B */
MEM_SECTION_DTCM_HOT static uint16_t s_gray_lut[256];  /* 512 B */

typedef struct {
    uint16_t x0;
    uint16_t x1;
    uint16_t code;
    uint16_t label;
} rle_run_t;

typedef struct {
    uint16_t min_x;
    uint16_t min_y;
    uint16_t max_x;
    uint16_t max_y;
    uint16_t code;
    uint16_t reserved;
    uint32_t pixels;
    uint32_t sum_x;
    uint32_t sum_y;
} blob_acc_t;

static void build_rgb565_luts(const imlib_threshold_t *thresholds, size_t num_thresholds) {
    memset(s_r_lut, 0, sizeof(s_r_lut));
    memset(s_g_lut, 0, sizeof(s_g_lut));
    memset(s_b_lut, 0, sizeof(s_b_lut));

    for (size_t t = 0U; t < num_thresholds; ++t) {
        const imlib_threshold_t *th = &thresholds[t];
        const uint16_t bit = (uint16_t)(1U << t);

        for (uint32_t r5 = 0U; r5 < 32U; ++r5) {
            uint8_t r8 = (uint8_t)((r5 << 3) | (r5 >> 2));
            if (r8 >= th->min0 && r8 <= th->max0) {
                s_r_lut[r5] |= bit;
            }
        }
        for (uint32_t g6 = 0U; g6 < 64U; ++g6) {
            uint8_t g8 = (uint8_t)((g6 << 2) | (g6 >> 4));
            if (g8 >= th->min1 && g8 <= th->max1) {
                s_g_lut[g6] |= bit;
            }
        }
        for (uint32_t b5 = 0U; b5 < 32U; ++b5) {
            uint8_t b8 = (uint8_t)((b5 << 3) | (b5 >> 2));
            if (b8 >= th->min2 && b8 <= th->max2) {
                s_b_lut[b5] |= bit;
            }
        }
    }
}

static void build_gray_lut(const imlib_threshold_t *thresholds, size_t num_thresholds) {
    memset(s_gray_lut, 0, sizeof(s_gray_lut));
    for (size_t t = 0U; t < num_thresholds; ++t) {
        const imlib_threshold_t *th = &thresholds[t];
        const uint16_t bit = (uint16_t)(1U << t);
        for (uint32_t v = th->min0; v <= th->max0; ++v) {
            s_gray_lut[v] |= bit;
        }
    }
}

static inline uint16_t classify_rgb565_lut(uint16_t px) {
    return (uint16_t)(s_r_lut[px >> 11] & s_g_lut[(px >> 5) & 0x3FU] & s_b_lut[px & 0x1FU]);
}

static inline void push_run_pixel(
    uint32_t x,
    uint16_t code,
    uint16_t *active_code,
    uint32_t *run_x0,
    rle_run_t *curr_runs,
    size_t *curr_count,
    size_t max_row_runs
) {
    uint16_t cur = *active_code;
    if (code == cur) {
        return;
    }
    if (cur != 0U && *curr_count < max_row_runs) {
        size_t idx = (*curr_count)++;
        curr_runs[idx].x0    = (uint16_t)(*run_x0);
        curr_runs[idx].x1    = (uint16_t)(x - 1U);
        curr_runs[idx].code  = cur;
        curr_runs[idx].label = 0U;
    }
    *active_code = code;
    *run_x0      = x;
}

static uint16_t uf_find(uint16_t *parent, uint16_t x) {
    uint16_t root = x;
    while (parent[root] != root) {
        root = parent[root];
    }
    while (parent[x] != root) {
        uint16_t next = parent[x];
        parent[x] = root;
        x = next;
    }
    return root;
}

static uint16_t uf_union(uint16_t *parent, uint16_t a, uint16_t b) {
    uint16_t ra = uf_find(parent, a);
    uint16_t rb = uf_find(parent, b);
    if (ra == rb) {
        return ra;
    }
    if (ra < rb) {
        parent[rb] = ra;
        return ra;
    } else {
        parent[ra] = rb;
        return rb;
    }
}

static void merge_acc(blob_acc_t *dst, const blob_acc_t *src) {
    if (src->min_x < dst->min_x) { dst->min_x = src->min_x; }
    if (src->min_y < dst->min_y) { dst->min_y = src->min_y; }
    if (src->max_x > dst->max_x) { dst->max_x = src->max_x; }
    if (src->max_y > dst->max_y) { dst->max_y = src->max_y; }
    dst->code   |= src->code;
    dst->pixels += src->pixels;
    dst->sum_x  += src->sum_x;
    dst->sum_y  += src->sum_y;
}

static void sort_blobs_by_yx(imlib_blob_t *blobs, size_t count) {
    for (size_t i = 1U; i < count; ++i) {
        imlib_blob_t key = blobs[i];
        size_t j = i;
        while (j > 0U) {
            const imlib_blob_t *prev = &blobs[j - 1U];
            if (prev->y < key.y || (prev->y == key.y && prev->x <= key.x)) {
                break;
            }
            blobs[j] = *prev;
            j--;
        }
        blobs[j] = key;
    }
}

MEM_SECTION_ITCM int imlib_find_blobs_roi_ex(
    const image_t           *img,
    const imlib_threshold_t *thresholds,
    size_t                   num_thresholds,
    imlib_color_space_t      color_space,
    uint32_t                 min_pixels,
    uint32_t                 min_area,
    const imlib_roi_t       *roi,
    imlib_blob_t            *out_blobs,
    size_t                   max_blobs,
    size_t                  *out_count,
    imlib_blob_stats_t      *out_stats
) {
    if (out_count != NULL) {
        *out_count = 0U;
    }
    if (out_stats != NULL) {
        memset(out_stats, 0, sizeof(*out_stats));
    }

    if (img == NULL || img->data == NULL || img->w == 0U || img->h == 0U ||
        thresholds == NULL || num_thresholds == 0U || num_thresholds > IMLIB_MAX_THRESHOLDS ||
        out_blobs == NULL || max_blobs == 0U || out_count == NULL) {
        return IMLIB_ERR_INVALID;
    }

    if (img->pixfmt != PIXFORMAT_GRAYSCALE && img->pixfmt != PIXFORMAT_RGB565) {
        return IMLIB_ERR_UNSUPPORTED;
    }

    if (color_space == IMLIB_CS_LAB &&
        (img->pixfmt != PIXFORMAT_RGB565 || num_thresholds > IMLIB_DIRECT_MAX_THRESH)) {
        return IMLIB_ERR_INVALID;
    }

    imlib_roi_t r;
    if (imlib_clamp_roi(img, roi, &r) != IMLIB_OK) {
        return IMLIB_ERR_INVALID;
    }

    /* Precompile threshold LUTs in zero-wait DTCM:
     *   - <= 8 thresholds: 1-cycle 64 KB direct-mapped RGB565 LUT (RGB or CIE Lab!)
     *                      or 256 B Gray LUT
     *   - 9..16 thresholds: 16-bit 3-table fallback (RGB/Gray) */
    const uint8_t *direct_lut = NULL;
    if (num_thresholds <= IMLIB_DIRECT_MAX_THRESH) {
        if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
            direct_lut = imlib_prepare_gray_lut8(thresholds, num_thresholds);
        } else if (color_space == IMLIB_CS_LAB) {
            direct_lut = imlib_prepare_rgb565_lab_lut8(thresholds, num_thresholds);
        } else {
            direct_lut = imlib_prepare_rgb565_lut8(thresholds, num_thresholds);
        }
    } else {
        if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
            build_gray_lut(thresholds, num_thresholds);
        } else {
            build_rgb565_luts(thresholds, num_thresholds);
        }
    }

    const uint32_t stride  = img->w;
    const uint32_t x_begin = r.x;
    const uint32_t x_end   = (uint32_t)r.x + (uint32_t)r.w;
    const uint32_t y_begin = r.y;
    const uint32_t y_end   = (uint32_t)r.y + (uint32_t)r.h;
    const size_t max_row_runs = (num_thresholds > 1U)
                              ? ((size_t)r.w + 2U)
                              : (((size_t)r.w / 2U) + 2U);

    size_t used_before = fb_alloc_get_used();
    fb_alloc_reset_peak();

    if (fb_alloc_mark() != 0) {
        return IMLIB_ERR_NOMEM;
    }

    rle_run_t  *prev_runs = (rle_run_t  *)fb_alloc(max_row_runs * sizeof(rle_run_t));
    rle_run_t  *curr_runs = (rle_run_t  *)fb_alloc(max_row_runs * sizeof(rle_run_t));
    uint16_t   *parent    = (uint16_t   *)fb_alloc(IMLIB_MAX_LABELS * sizeof(uint16_t));
    blob_acc_t *acc       = (blob_acc_t *)fb_alloc(IMLIB_MAX_LABELS * sizeof(blob_acc_t));

    if (prev_runs == NULL || curr_runs == NULL || parent == NULL || acc == NULL) {
        size_t peak = fb_alloc_get_peak_used();
        fb_alloc_free_till_mark();
        if (out_stats != NULL) {
            out_stats->fb_alloc_peak_bytes   = (peak > used_before) ? (peak - used_before) : 0U;
            out_stats->fb_alloc_leaked_bytes = fb_alloc_get_used() - used_before;
        }
        return IMLIB_ERR_NOMEM;
    }

    parent[0] = 0U;
    uint16_t next_label      = 1U;
    size_t   prev_count      = 0U;
    uint32_t runs_total      = 0U;
    uint32_t labels_overflow = 0U;

    for (uint32_t y = y_begin; y < y_end; ++y) {
        size_t   curr_count  = 0U;
        uint16_t active_code = 0U;
        uint32_t run_x0      = x_begin;

        if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
            const uint8_t *row = &img->data[y * stride];
            uint32_t x = x_begin;

            if (direct_lut != NULL) {
                /* 32-bit wide bus reads + 1-cycle DTCM LUT + 4-px uniform run/bg skip */
                for (; (x + 4U) <= x_end; x += 4U) {
                    uint32_t quad = load_u32_unaligned(&row[x]);
                    uint16_t c0 = direct_lut[quad & 0xFFU];
                    uint16_t c1 = direct_lut[(quad >> 8) & 0xFFU];
                    uint16_t c2 = direct_lut[(quad >> 16) & 0xFFU];
                    uint16_t c3 = direct_lut[quad >> 24];

                    /* Skip BOTH 4-px background AND 4-px uniform foreground interiors in 1 branch! */
                    if (((c0 ^ active_code) | (c1 ^ active_code) |
                         (c2 ^ active_code) | (c3 ^ active_code)) == 0U) {
                        continue;
                    }
                    push_run_pixel(x + 0U, c0, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                    push_run_pixel(x + 1U, c1, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                    push_run_pixel(x + 2U, c2, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                    push_run_pixel(x + 3U, c3, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                }
                for (; x < x_end; ++x) {
                    push_run_pixel(x, direct_lut[row[x]], &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                }
            } else {
                for (; (x + 4U) <= x_end; x += 4U) {
                    uint32_t quad = load_u32_unaligned(&row[x]);
                    uint16_t c0 = s_gray_lut[quad & 0xFFU];
                    uint16_t c1 = s_gray_lut[(quad >> 8) & 0xFFU];
                    uint16_t c2 = s_gray_lut[(quad >> 16) & 0xFFU];
                    uint16_t c3 = s_gray_lut[quad >> 24];

                    if (((c0 ^ active_code) | (c1 ^ active_code) |
                         (c2 ^ active_code) | (c3 ^ active_code)) == 0U) {
                        continue;
                    }
                    push_run_pixel(x + 0U, c0, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                    push_run_pixel(x + 1U, c1, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                    push_run_pixel(x + 2U, c2, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                    push_run_pixel(x + 3U, c3, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                }
                for (; x < x_end; ++x) {
                    push_run_pixel(x, s_gray_lut[row[x]], &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                }
            }
        } else {
            const uint16_t *row = &((const uint16_t *)img->data)[y * stride];
            uint32_t x = x_begin;

            if (direct_lut != NULL) {
                /* Physical-limit RGB565 path: 64-bit unrolled AXI reads + 1-cycle 64 KB DTCM LDRB */
                for (; (x + 4U) <= x_end; x += 4U) {
                    uint32_t p01 = load_u32_unaligned(&row[x]);
                    uint32_t p23 = load_u32_unaligned(&row[x + 2U]);
                    uint16_t c0 = direct_lut[p01 & 0xFFFFU];
                    uint16_t c1 = direct_lut[p01 >> 16];
                    uint16_t c2 = direct_lut[p23 & 0xFFFFU];
                    uint16_t c3 = direct_lut[p23 >> 16];

                    if (((c0 ^ active_code) | (c1 ^ active_code) |
                         (c2 ^ active_code) | (c3 ^ active_code)) == 0U) {
                        continue;
                    }
                    push_run_pixel(x + 0U, c0, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                    push_run_pixel(x + 1U, c1, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                    push_run_pixel(x + 2U, c2, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                    push_run_pixel(x + 3U, c3, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                }
                for (; x < x_end; ++x) {
                    push_run_pixel(x, direct_lut[row[x]], &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                }
            } else {
                for (; (x + 2U) <= x_end; x += 2U) {
                    uint32_t pair = load_u32_unaligned(&row[x]);
                    uint16_t c0 = classify_rgb565_lut((uint16_t)(pair & 0xFFFFU));
                    uint16_t c1 = classify_rgb565_lut((uint16_t)(pair >> 16));

                    if (((c0 ^ active_code) | (c1 ^ active_code)) == 0U) {
                        continue;
                    }
                    push_run_pixel(x + 0U, c0, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                    push_run_pixel(x + 1U, c1, &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                }
                if (x < x_end) {
                    push_run_pixel(x, classify_rgb565_lut(row[x]), &active_code, &run_x0, curr_runs, &curr_count, max_row_runs);
                }
            }
        }

        /* Close trailing active run at row end */
        if (active_code != 0U && curr_count < max_row_runs) {
            curr_runs[curr_count].x0    = (uint16_t)run_x0;
            curr_runs[curr_count].x1    = (uint16_t)(x_end - 1U);
            curr_runs[curr_count].code  = active_code;
            curr_runs[curr_count].label = 0U;
            curr_count++;
        }

        runs_total += (uint32_t)curr_count;

        /* Match current row runs against previous row runs (4-connected) */
        for (size_t i = 0U; i < curr_count; ++i) {
            rle_run_t *cr = &curr_runs[i];
            uint16_t root = 0U;

            for (size_t j = 0U; j < prev_count; ++j) {
                const rle_run_t *pr = &prev_runs[j];
                if (pr->x0 > cr->x1) {
                    break;
                }
                if (pr->x1 < cr->x0) {
                    continue;
                }
                if ((pr->code & cr->code) == 0U || pr->label == 0U) {
                    continue;
                }

                uint16_t pr_root = uf_find(parent, pr->label);
                if (root == 0U) {
                    root = pr_root;
                } else {
                    root = uf_union(parent, root, pr_root);
                }
            }

            uint32_t len   = (uint32_t)(cr->x1 - cr->x0 + 1U);
            uint32_t sum_x = ((uint32_t)(cr->x0 + cr->x1) * len) / 2U;
            uint32_t sum_y = y * len;

            if (root == 0U) {
                if (next_label < IMLIB_MAX_LABELS) {
                    uint16_t lbl = next_label++;
                    parent[lbl]        = lbl;
                    acc[lbl].min_x     = cr->x0;
                    acc[lbl].max_x     = cr->x1;
                    acc[lbl].min_y     = (uint16_t)y;
                    acc[lbl].max_y     = (uint16_t)y;
                    acc[lbl].code      = cr->code;
                    acc[lbl].reserved  = 0U;
                    acc[lbl].pixels    = len;
                    acc[lbl].sum_x     = sum_x;
                    acc[lbl].sum_y     = sum_y;
                    cr->label          = lbl;
                } else {
                    labels_overflow++;
                }
            } else {
                blob_acc_t *a = &acc[root];
                if (cr->x0 < a->min_x) { a->min_x = cr->x0; }
                if (cr->x1 > a->max_x) { a->max_x = cr->x1; }
                if ((uint16_t)y > a->max_y) { a->max_y = (uint16_t)y; }
                a->code   |= cr->code;
                a->pixels += len;
                a->sum_x  += sum_x;
                a->sum_y  += sum_y;
                cr->label  = root;
            }
        }

        rle_run_t *tmp = prev_runs;
        prev_runs      = curr_runs;
        curr_runs      = tmp;
        prev_count     = curr_count;
    }

    /* Collapse merged Union-Find equivalence classes */
    for (uint16_t lbl = 1U; lbl < next_label; ++lbl) {
        uint16_t root = uf_find(parent, lbl);
        if (root != lbl && acc[lbl].pixels > 0U) {
            merge_acc(&acc[root], &acc[lbl]);
            acc[lbl].pixels = 0U;
        }
    }

    size_t found = 0U;
    for (uint16_t lbl = 1U; lbl < next_label; ++lbl) {
        const blob_acc_t *a = &acc[lbl];
        if (a->pixels == 0U) {
            continue;
        }
        uint16_t bw   = (uint16_t)(a->max_x - a->min_x + 1U);
        uint16_t bh   = (uint16_t)(a->max_y - a->min_y + 1U);
        uint32_t area = (uint32_t)bw * (uint32_t)bh;

        if (a->pixels >= min_pixels && area >= min_area && found < max_blobs) {
            out_blobs[found].x      = a->min_x;
            out_blobs[found].y      = a->min_y;
            out_blobs[found].w      = bw;
            out_blobs[found].h      = bh;
            out_blobs[found].cx     = (uint16_t)(a->sum_x / a->pixels);
            out_blobs[found].cy     = (uint16_t)(a->sum_y / a->pixels);
            out_blobs[found].pixels = a->pixels;
            out_blobs[found].code   = a->code;
            found++;
        }
    }

    sort_blobs_by_yx(out_blobs, found);
    *out_count = found;

    size_t peak_used = fb_alloc_get_peak_used();
    fb_alloc_free_till_mark();
    size_t used_after = fb_alloc_get_used();

    if (out_stats != NULL) {
        out_stats->fb_alloc_peak_bytes   = (peak_used > used_before) ? (peak_used - used_before) : 0U;
        out_stats->fb_alloc_leaked_bytes = (used_after > used_before) ? (used_after - used_before) : 0U;
        out_stats->runs_processed        = runs_total;
        out_stats->labels_created        = (uint32_t)(next_label - 1U);
        out_stats->labels_overflow       = labels_overflow;
    }

    return IMLIB_OK;
}

int imlib_find_blobs_roi(
    const image_t           *img,
    const imlib_threshold_t *thresholds,
    size_t                   num_thresholds,
    uint32_t                 min_pixels,
    uint32_t                 min_area,
    const imlib_roi_t       *roi,
    imlib_blob_t            *out_blobs,
    size_t                   max_blobs,
    size_t                  *out_count,
    imlib_blob_stats_t      *out_stats
) {
    return imlib_find_blobs_roi_ex(
        img, thresholds, num_thresholds, IMLIB_CS_RGB,
        min_pixels, min_area, roi,
        out_blobs, max_blobs, out_count, out_stats
    );
}
