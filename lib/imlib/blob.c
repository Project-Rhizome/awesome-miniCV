#include "imlib.h"
#include "fb_alloc.h"

#include <string.h>

/* ============================================================================
 * Pure C Connected-Component Blob Detector (Row-by-Row RLE + Union-Find)
 *
 * All scratch buffers (prev_runs, curr_runs, Union-Find parent table, and
 * per-label accumulators) are allocated exclusively via fb_alloc() inside an
 * fb_alloc_mark() frame and guaranteed freed via fb_alloc_free_till_mark().
 * ============================================================================ */

#define IMLIB_MAX_LABELS    (512U)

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

static inline uint16_t classify_gray(
    uint8_t gray,
    const imlib_threshold_t *thresholds,
    size_t num_thresholds
) {
    uint16_t mask = 0U;
    for (size_t t = 0U; t < num_thresholds; ++t) {
        if (gray >= thresholds[t].min0 && gray <= thresholds[t].max0) {
            mask |= (uint16_t)(1U << t);
        }
    }
    return mask;
}

static inline uint16_t classify_rgb565(
    uint16_t px,
    const imlib_threshold_t *thresholds,
    size_t num_thresholds
) {
    /* Expand 5-6-5 bits to full 0..255 RGB channels */
    uint8_t r5 = (uint8_t)((px >> 11) & 0x1FU);
    uint8_t g6 = (uint8_t)((px >> 5)  & 0x3FU);
    uint8_t b5 = (uint8_t)(px & 0x1FU);

    uint8_t r = (uint8_t)((r5 << 3) | (r5 >> 2));
    uint8_t g = (uint8_t)((g6 << 2) | (g6 >> 4));
    uint8_t b = (uint8_t)((b5 << 3) | (b5 >> 2));

    uint16_t mask = 0U;
    for (size_t t = 0U; t < num_thresholds; ++t) {
        const imlib_threshold_t *th = &thresholds[t];
        if (r >= th->min0 && r <= th->max0 &&
            g >= th->min1 && g <= th->max1 &&
            b >= th->min2 && b <= th->max2) {
            mask |= (uint16_t)(1U << t);
        }
    }
    return mask;
}

static uint16_t uf_find(uint16_t *parent, uint16_t x) {
    uint16_t root = x;
    while (parent[root] != root) {
        root = parent[root];
    }
    /* Path compression */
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
    /* Always keep the smaller label as canonical root */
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

    imlib_roi_t r;
    if (imlib_clamp_roi(img, roi, &r) != IMLIB_OK) {
        return IMLIB_ERR_INVALID;
    }

    const uint32_t stride = img->w;
    const uint32_t x_begin = r.x;
    const uint32_t x_end   = (uint32_t)r.x + (uint32_t)r.w;
    const uint32_t y_begin = r.y;
    const uint32_t y_end   = (uint32_t)r.y + (uint32_t)r.h;
    const size_t max_row_runs = ((size_t)r.w / 2U) + 2U;

    size_t used_before = fb_alloc_get_used();
    fb_alloc_reset_peak();

    if (fb_alloc_mark() != 0) {
        return IMLIB_ERR_NOMEM;
    }

    /* Allocate ALL temporary tables exclusively from AXI SRAM fb_alloc stack */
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
    uint16_t next_label    = 1U;
    size_t   prev_count    = 0U;
    uint32_t runs_total    = 0U;

    /* Single-pass row-by-row RLE extraction + 4-connected Union-Find labeling */
    for (uint32_t y = y_begin; y < y_end; ++y) {
        size_t curr_count = 0U;

        if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
            const uint8_t *row = &img->data[y * stride];
            uint32_t x = x_begin;
            while (x < x_end) {
                uint16_t code = classify_gray(row[x], thresholds, num_thresholds);
                if (code == 0U) {
                    x++;
                    continue;
                }
                uint32_t x0 = x;
                while ((x + 1U) < x_end &&
                       classify_gray(row[x + 1U], thresholds, num_thresholds) == code) {
                    x++;
                }
                if (curr_count < max_row_runs) {
                    curr_runs[curr_count].x0    = (uint16_t)x0;
                    curr_runs[curr_count].x1    = (uint16_t)x;
                    curr_runs[curr_count].code  = code;
                    curr_runs[curr_count].label = 0U;
                    curr_count++;
                }
                x++;
            }
        } else {
            const uint16_t *row = &((const uint16_t *)img->data)[y * stride];
            uint32_t x = x_begin;
            while (x < x_end) {
                uint16_t code = classify_rgb565(row[x], thresholds, num_thresholds);
                if (code == 0U) {
                    x++;
                    continue;
                }
                uint32_t x0 = x;
                while ((x + 1U) < x_end &&
                       classify_rgb565(row[x + 1U], thresholds, num_thresholds) == code) {
                    x++;
                }
                if (curr_count < max_row_runs) {
                    curr_runs[curr_count].x0    = (uint16_t)x0;
                    curr_runs[curr_count].x1    = (uint16_t)x;
                    curr_runs[curr_count].code  = code;
                    curr_runs[curr_count].label = 0U;
                    curr_count++;
                }
                x++;
            }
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

        /* Swap row buffers */
        rle_run_t *tmp = prev_runs;
        prev_runs      = curr_runs;
        curr_runs      = tmp;
        prev_count     = curr_count;
    }

    /* Collapse merged Union-Find equivalence classes into their canonical roots */
    for (uint16_t lbl = 1U; lbl < next_label; ++lbl) {
        uint16_t root = uf_find(parent, lbl);
        if (root != lbl && acc[lbl].pixels > 0U) {
            merge_acc(&acc[root], &acc[lbl]);
            acc[lbl].pixels = 0U;
        }
    }

    /* Filter qualifying connected components into caller output buffer */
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

    /* Snapshot peak fb_alloc usage right before rolling back the mark */
    size_t peak_used = fb_alloc_get_peak_used();
    fb_alloc_free_till_mark();
    size_t used_after = fb_alloc_get_used();

    if (out_stats != NULL) {
        out_stats->fb_alloc_peak_bytes   = (peak_used > used_before) ? (peak_used - used_before) : 0U;
        out_stats->fb_alloc_leaked_bytes = (used_after > used_before) ? (used_after - used_before) : 0U;
        out_stats->runs_processed        = runs_total;
        out_stats->labels_created        = (uint32_t)(next_label - 1U);
    }

    return IMLIB_OK;
}
