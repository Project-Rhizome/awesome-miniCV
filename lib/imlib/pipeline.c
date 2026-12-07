#include "imlib.h"
#include "arm_dsp.h"
#include "fb_alloc.h"
#include "mem_layout.h"

#include <string.h>

/* ============================================================================
 * Single-Pass Fused Streaming Vision Pipeline (lib/imlib/pipeline.c)
 *
 * Solves STM32H743 AXI SRAM bandwidth & 16 KB L1 D-Cache thrashing:
 *   Traditional multi-pass:
 *     [Undistort] -> [Filter] -> [Binary] -> [Morph] -> [Find Blobs]
 *     = 4-5 full AXI SRAM read+write passes (~600-750 KB @ QVGA RGB565),
 *       flushing 16 KB D-Cache every pass and clobbering original frame.
 *
 *   Fused single-pass (this file):
 *     Reads each AXI SRAM row ONCE (ZERO write-back to original framebuffer!).
 *     Threshold classification (DTCM LUT) -> optional 3x3 binary denoise ->
 *     optional 3x3 bit-parallel erode/dilate/open (4 pixels x 8 color classes
 *     per single 32-bit AND/OR!) -> streaming RLE + Union-Find blob labeling,
 *     all inside tiny 3-row ring buffers resident in L1 D-Cache!
 * ============================================================================ */

#define PIPE_MAX_LABELS     (512U)
#define PIPE_MAX_THRESH     (8U)   /* 8 bitplanes fit in 1 byte/pixel for 4x8 bit-parallel morph */

MEM_SECTION_DTCM_HOT static uint8_t s_pipe_r_lut[32];
MEM_SECTION_DTCM_HOT static uint8_t s_pipe_g_lut[64];
MEM_SECTION_DTCM_HOT static uint8_t s_pipe_b_lut[32];
MEM_SECTION_DTCM_HOT static uint8_t s_pipe_gray_lut[256];

typedef struct {
    uint16_t x0;
    uint16_t x1;
    uint16_t code;
    uint16_t label;
} pipe_run_t;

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
} pipe_acc_t;

typedef struct {
    pipe_run_t *prev_runs;
    pipe_run_t *curr_runs;
    uint16_t   *parent;
    pipe_acc_t *acc;
    size_t      max_row_runs;
    size_t      prev_count;
    uint16_t    next_label;
    uint32_t    runs_total;
    uint32_t    x_offset;
} pipe_rle_ctx_t;

static void pipe_build_rgb_luts(const imlib_threshold_t *th, size_t n) {
    memset(s_pipe_r_lut, 0, sizeof(s_pipe_r_lut));
    memset(s_pipe_g_lut, 0, sizeof(s_pipe_g_lut));
    memset(s_pipe_b_lut, 0, sizeof(s_pipe_b_lut));

    if (n > PIPE_MAX_THRESH) {
        n = PIPE_MAX_THRESH;
    }
    for (size_t t = 0U; t < n; ++t) {
        const uint8_t bit = (uint8_t)(1U << t);
        for (uint32_t r5 = 0U; r5 < 32U; ++r5) {
            uint8_t r8 = (uint8_t)((r5 << 3) | (r5 >> 2));
            if (r8 >= th[t].min0 && r8 <= th[t].max0) { s_pipe_r_lut[r5] |= bit; }
        }
        for (uint32_t g6 = 0U; g6 < 64U; ++g6) {
            uint8_t g8 = (uint8_t)((g6 << 2) | (g6 >> 4));
            if (g8 >= th[t].min1 && g8 <= th[t].max1) { s_pipe_g_lut[g6] |= bit; }
        }
        for (uint32_t b5 = 0U; b5 < 32U; ++b5) {
            uint8_t b8 = (uint8_t)((b5 << 3) | (b5 >> 2));
            if (b8 >= th[t].min2 && b8 <= th[t].max2) { s_pipe_b_lut[b5] |= bit; }
        }
    }
}

static void pipe_build_gray_lut(const imlib_threshold_t *th, size_t n) {
    memset(s_pipe_gray_lut, 0, sizeof(s_pipe_gray_lut));
    if (n > PIPE_MAX_THRESH) {
        n = PIPE_MAX_THRESH;
    }
    for (size_t t = 0U; t < n; ++t) {
        const uint8_t bit = (uint8_t)(1U << t);
        for (uint32_t v = th[t].min0; v <= th[t].max0; ++v) {
            s_pipe_gray_lut[v] |= bit;
        }
    }
}

static inline uint8_t pipe_classify_rgb565(uint16_t px) {
    return (uint8_t)(s_pipe_r_lut[px >> 11] &
                     s_pipe_g_lut[(px >> 5) & 0x3FU] &
                     s_pipe_b_lut[px & 0x1FU]);
}

/* Stage 1: Single-pass AXI SRAM row ingress (+ optional radial undistort k1) -> L1 mask row */
static void pipe_ingest_row(
    const image_t *img,
    uint32_t       y,
    uint32_t       x_begin,
    uint32_t       rw,
    float          lens_k1,
    uint8_t       *dst_mask
) {
    const uint32_t stride = img->w;

    if (lens_k1 == 0.0f) {
        /* Fast linear scan: 32-bit wide AXI reads, 1 pass */
        if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
            const uint8_t *row = &img->data[y * stride + x_begin];
            uint32_t x = 0U;
            for (; (x + 4U) <= rw; x += 4U) {
                uint32_t q = load_u32_unaligned(&row[x]);
                uint32_t m = ((uint32_t)s_pipe_gray_lut[q & 0xFFU]) |
                             ((uint32_t)s_pipe_gray_lut[(q >> 8) & 0xFFU] << 8) |
                             ((uint32_t)s_pipe_gray_lut[(q >> 16) & 0xFFU] << 16) |
                             ((uint32_t)s_pipe_gray_lut[q >> 24] << 24);
                store_u32_unaligned(&dst_mask[x], m);
            }
            for (; x < rw; ++x) {
                dst_mask[x] = s_pipe_gray_lut[row[x]];
            }
        } else {
            const uint16_t *row = &((const uint16_t *)img->data)[y * stride + x_begin];
            uint32_t x = 0U;
            for (; (x + 4U) <= rw; x += 4U) {
                uint32_t p01 = load_u32_unaligned(&row[x]);
                uint32_t p23 = load_u32_unaligned(&row[x + 2U]);
                uint32_t m = ((uint32_t)pipe_classify_rgb565((uint16_t)(p01 & 0xFFFFU))) |
                             ((uint32_t)pipe_classify_rgb565((uint16_t)(p01 >> 16)) << 8) |
                             ((uint32_t)pipe_classify_rgb565((uint16_t)(p23 & 0xFFFFU)) << 16) |
                             ((uint32_t)pipe_classify_rgb565((uint16_t)(p23 >> 16)) << 24);
                store_u32_unaligned(&dst_mask[x], m);
            }
            for (; x < rw; ++x) {
                dst_mask[x] = pipe_classify_rgb565(row[x]);
            }
        }
        return;
    }

    /* Inline radial lens undistort sampling (zero intermediate full-frame buffer!) */
    const float cx = (float)img->w * 0.5f;
    const float cy = (float)img->h * 0.5f;
    const float inv_r2 = 1.0f / (cx * cx + cy * cy);
    const float dy = (float)y - cy;
    const float dy2 = dy * dy;

    for (uint32_t rx = 0U; rx < rw; ++rx) {
        float dx = (float)(x_begin + rx) - cx;
        float r2 = (dx * dx + dy2) * inv_r2;
        float scale = 1.0f + lens_k1 * r2;
        int32_t sx = (int32_t)(cx + dx * scale);
        int32_t sy = (int32_t)(cy + dy * scale);
        if (sx < 0 || sy < 0 || (uint32_t)sx >= img->w || (uint32_t)sy >= img->h) {
            dst_mask[rx] = 0U;
        } else if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
            dst_mask[rx] = s_pipe_gray_lut[img->data[(uint32_t)sy * stride + (uint32_t)sx]];
        } else {
            uint16_t px = ((const uint16_t *)img->data)[(uint32_t)sy * stride + (uint32_t)sx];
            dst_mask[rx] = pipe_classify_rgb565(px);
        }
    }
}

/* Stage 2a: 3x3 bit-parallel erode (is_dilate=0) or dilate (is_dilate=1) on L1 rows.
 * Processes 4 pixels x 8 color bitplanes simultaneously per 32-bit bitwise op! */
static void pipe_morph_mask_row(
    const uint8_t *r0,
    const uint8_t *r1,
    const uint8_t *r2,
    uint8_t       *dst,
    uint32_t       rw,
    int            is_dilate
) {
    dst[0]       = r1[0];
    dst[rw - 1U] = r1[rw - 1U];

    uint32_t rx = 1U;
    if (!is_dilate) {
        for (; (rx + 4U) <= (rw - 1U); rx += 4U) {
            uint32_t a0 = load_u32_unaligned(&r0[rx - 1U]) &
                          load_u32_unaligned(&r0[rx]) &
                          load_u32_unaligned(&r0[rx + 1U]);
            uint32_t a1 = load_u32_unaligned(&r1[rx - 1U]) &
                          load_u32_unaligned(&r1[rx]) &
                          load_u32_unaligned(&r1[rx + 1U]);
            uint32_t a2 = load_u32_unaligned(&r2[rx - 1U]) &
                          load_u32_unaligned(&r2[rx]) &
                          load_u32_unaligned(&r2[rx + 1U]);
            store_u32_unaligned(&dst[rx], a0 & a1 & a2);
        }
        for (; rx < (rw - 1U); ++rx) {
            dst[rx] = (uint8_t)(r0[rx - 1U] & r0[rx] & r0[rx + 1U] &
                                r1[rx - 1U] & r1[rx] & r1[rx + 1U] &
                                r2[rx - 1U] & r2[rx] & r2[rx + 1U]);
        }
    } else {
        for (; (rx + 4U) <= (rw - 1U); rx += 4U) {
            uint32_t o0 = load_u32_unaligned(&r0[rx - 1U]) |
                          load_u32_unaligned(&r0[rx]) |
                          load_u32_unaligned(&r0[rx + 1U]);
            uint32_t o1 = load_u32_unaligned(&r1[rx - 1U]) |
                          load_u32_unaligned(&r1[rx]) |
                          load_u32_unaligned(&r1[rx + 1U]);
            uint32_t o2 = load_u32_unaligned(&r2[rx - 1U]) |
                          load_u32_unaligned(&r2[rx]) |
                          load_u32_unaligned(&r2[rx + 1U]);
            store_u32_unaligned(&dst[rx], o0 | o1 | o2);
        }
        for (; rx < (rw - 1U); ++rx) {
            dst[rx] = (uint8_t)(r0[rx - 1U] | r0[rx] | r0[rx + 1U] |
                                r1[rx - 1U] | r1[rx] | r1[rx + 1U] |
                                r2[rx - 1U] | r2[rx] | r2[rx + 1U]);
        }
    }
}

/* Stage 2b: Optional 3x3 majority binary denoise (>=5 of 9 neighbors active) */
static void pipe_denoise_mask_row(
    const uint8_t *r0,
    const uint8_t *r1,
    const uint8_t *r2,
    uint8_t       *dst,
    uint32_t       rw
) {
    dst[0]       = r1[0];
    dst[rw - 1U] = r1[rw - 1U];
    for (uint32_t rx = 1U; rx < (rw - 1U); ++rx) {
        uint8_t c = r1[rx];
        uint32_t cnt = (r0[rx - 1U] != 0U) + (r0[rx] != 0U) + (r0[rx + 1U] != 0U) +
                       (r1[rx - 1U] != 0U) + (c != 0U)       + (r1[rx + 1U] != 0U) +
                       (r2[rx - 1U] != 0U) + (r2[rx] != 0U) + (r2[rx + 1U] != 0U);
        if (cnt >= 5U) {
            dst[rx] = (c != 0U) ? c : (uint8_t)(r1[rx - 1U] | r1[rx + 1U] | r0[rx] | r2[rx]);
        } else {
            dst[rx] = 0U;
        }
    }
}

static uint16_t pipe_uf_find(uint16_t *parent, uint16_t x) {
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

static uint16_t pipe_uf_union(uint16_t *parent, uint16_t a, uint16_t b) {
    uint16_t ra = pipe_uf_find(parent, a);
    uint16_t rb = pipe_uf_find(parent, b);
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

static inline void pipe_push_px(
    uint32_t    abs_x,
    uint8_t     code,
    uint8_t    *active_code,
    uint32_t   *run_x0,
    pipe_run_t *curr_runs,
    size_t     *curr_count,
    size_t      max_row_runs
) {
    uint8_t cur = *active_code;
    if (code == cur) {
        return;
    }
    if (cur != 0U && *curr_count < max_row_runs) {
        size_t idx = (*curr_count)++;
        curr_runs[idx].x0    = (uint16_t)(*run_x0);
        curr_runs[idx].x1    = (uint16_t)(abs_x - 1U);
        curr_runs[idx].code  = (uint16_t)cur;
        curr_runs[idx].label = 0U;
    }
    *active_code = code;
    *run_x0      = abs_x;
}

/* Stage 3: Consume 1 finalized L1 mask row directly into RLE + Union-Find */
static void pipe_consume_row(pipe_rle_ctx_t *ctx, const uint8_t *mask, uint32_t rw, uint32_t abs_y) {
    size_t   curr_count  = 0U;
    uint8_t  active_code = 0U;
    uint32_t run_x0      = ctx->x_offset;
    uint32_t rx          = 0U;

    for (; (rx + 4U) <= rw; rx += 4U) {
        uint32_t q = load_u32_unaligned(&mask[rx]);
        if ((q | (uint32_t)active_code) == 0U) {
            continue;
        }
        uint32_t ax = ctx->x_offset + rx;
        pipe_push_px(ax + 0U, (uint8_t)(q & 0xFFU),        &active_code, &run_x0, ctx->curr_runs, &curr_count, ctx->max_row_runs);
        pipe_push_px(ax + 1U, (uint8_t)((q >> 8) & 0xFFU), &active_code, &run_x0, ctx->curr_runs, &curr_count, ctx->max_row_runs);
        pipe_push_px(ax + 2U, (uint8_t)((q >> 16) & 0xFFU),&active_code, &run_x0, ctx->curr_runs, &curr_count, ctx->max_row_runs);
        pipe_push_px(ax + 3U, (uint8_t)(q >> 24),          &active_code, &run_x0, ctx->curr_runs, &curr_count, ctx->max_row_runs);
    }
    for (; rx < rw; ++rx) {
        pipe_push_px(ctx->x_offset + rx, mask[rx], &active_code, &run_x0, ctx->curr_runs, &curr_count, ctx->max_row_runs);
    }

    if (active_code != 0U && curr_count < ctx->max_row_runs) {
        ctx->curr_runs[curr_count].x0    = (uint16_t)run_x0;
        ctx->curr_runs[curr_count].x1    = (uint16_t)(ctx->x_offset + rw - 1U);
        ctx->curr_runs[curr_count].code  = (uint16_t)active_code;
        ctx->curr_runs[curr_count].label = 0U;
        curr_count++;
    }

    ctx->runs_total += (uint32_t)curr_count;

    for (size_t i = 0U; i < curr_count; ++i) {
        pipe_run_t *cr = &ctx->curr_runs[i];
        uint16_t root = 0U;

        for (size_t j = 0U; j < ctx->prev_count; ++j) {
            const pipe_run_t *pr = &ctx->prev_runs[j];
            if (pr->x0 > cr->x1) { break; }
            if (pr->x1 < cr->x0) { continue; }
            if ((pr->code & cr->code) == 0U || pr->label == 0U) { continue; }

            uint16_t pr_root = pipe_uf_find(ctx->parent, pr->label);
            root = (root == 0U) ? pr_root : pipe_uf_union(ctx->parent, root, pr_root);
        }

        uint32_t len   = (uint32_t)(cr->x1 - cr->x0 + 1U);
        uint32_t sum_x = ((uint32_t)(cr->x0 + cr->x1) * len) / 2U;
        uint32_t sum_y = abs_y * len;

        if (root == 0U) {
            if (ctx->next_label < PIPE_MAX_LABELS) {
                uint16_t lbl = ctx->next_label++;
                ctx->parent[lbl]     = lbl;
                pipe_acc_t *a        = &ctx->acc[lbl];
                a->min_x             = cr->x0;
                a->max_x             = cr->x1;
                a->min_y             = (uint16_t)abs_y;
                a->max_y             = (uint16_t)abs_y;
                a->code              = cr->code;
                a->reserved          = 0U;
                a->pixels            = len;
                a->sum_x             = sum_x;
                a->sum_y             = sum_y;
                cr->label            = lbl;
            }
        } else {
            pipe_acc_t *a = &ctx->acc[root];
            if (cr->x0 < a->min_x) { a->min_x = cr->x0; }
            if (cr->x1 > a->max_x) { a->max_x = cr->x1; }
            if ((uint16_t)abs_y > a->max_y) { a->max_y = (uint16_t)abs_y; }
            a->code   |= cr->code;
            a->pixels += len;
            a->sum_x  += sum_x;
            a->sum_y  += sum_y;
            cr->label  = root;
        }
    }

    pipe_run_t *tmp = ctx->prev_runs;
    ctx->prev_runs  = ctx->curr_runs;
    ctx->curr_runs  = tmp;
    ctx->prev_count = curr_count;
}

static void pipe_sort_blobs(imlib_blob_t *blobs, size_t count) {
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

MEM_SECTION_ITCM int imlib_fused_find_blobs(
    const image_t              *img,
    const imlib_threshold_t    *thresholds,
    size_t                      num_thresholds,
    const imlib_roi_t          *roi,
    const imlib_pipeline_cfg_t *cfg,
    imlib_blob_t               *out_blobs,
    size_t                      max_blobs,
    size_t                     *out_count,
    imlib_blob_stats_t         *out_stats
) {
    if (out_count != NULL) { *out_count = 0U; }
    if (out_stats != NULL) { memset(out_stats, 0, sizeof(*out_stats)); }

    if (img == NULL || img->data == NULL ||
        thresholds == NULL || num_thresholds == 0U || num_thresholds > PIPE_MAX_THRESH ||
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

    imlib_pipeline_cfg_t local_cfg = {
        .lens_k1     = 0.0f,
        .denoise_3x3 = 0U,
        .morph_op    = IMLIB_MORPH_NONE,
        .min_pixels  = 16U,
        .min_area    = 16U,
    };
    if (cfg != NULL) {
        local_cfg = *cfg;
    }

    if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
        pipe_build_gray_lut(thresholds, num_thresholds);
    } else {
        pipe_build_rgb_luts(thresholds, num_thresholds);
    }

    const uint32_t rw = r.w;
    const uint32_t rh = r.h;
    const size_t max_row_runs = ((size_t)rw / 2U) + 2U;

    size_t used_before = fb_alloc_get_used();
    fb_alloc_reset_peak();

    if (fb_alloc_mark() != 0) {
        return IMLIB_ERR_NOMEM;
    }

    pipe_rle_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.prev_runs    = (pipe_run_t *)fb_alloc(max_row_runs * sizeof(pipe_run_t));
    ctx.curr_runs    = (pipe_run_t *)fb_alloc(max_row_runs * sizeof(pipe_run_t));
    ctx.parent       = (uint16_t   *)fb_alloc(PIPE_MAX_LABELS * sizeof(uint16_t));
    ctx.acc          = (pipe_acc_t *)fb_alloc(PIPE_MAX_LABELS * sizeof(pipe_acc_t));
    ctx.max_row_runs = max_row_runs;
    ctx.next_label   = 1U;
    ctx.x_offset     = r.x;

    /* Tiny L1-resident row ring buffers (total <= 7 * rw bytes!) */
    uint8_t *ring_in  = (uint8_t *)fb_alloc(3U * (size_t)rw);
    uint8_t *ring_mid = (uint8_t *)fb_alloc(3U * (size_t)rw);
    uint8_t *row_out  = (uint8_t *)fb_alloc((size_t)rw);

    if (ctx.prev_runs == NULL || ctx.curr_runs == NULL ||
        ctx.parent == NULL || ctx.acc == NULL ||
        ring_in == NULL || ring_mid == NULL || row_out == NULL) {
        fb_alloc_free_till_mark();
        return IMLIB_ERR_NOMEM;
    }

    ctx.parent[0] = 0U;

    uint8_t *in_rows[3]  = { &ring_in[0],  &ring_in[rw],  &ring_in[2U * rw]  };
    uint8_t *mid_rows[3] = { &ring_mid[0], &ring_mid[rw], &ring_mid[2U * rw] };

    const int need_stage2 = (local_cfg.denoise_3x3 != 0U || local_cfg.morph_op != IMLIB_MORPH_NONE) &&
                            (rw >= 3U && rh >= 3U);

    if (!need_stage2) {
        /* Ultra-fast 1-pass streaming: ingest row -> RLE immediately */
        for (uint32_t ry = 0U; ry < rh; ++ry) {
            pipe_ingest_row(img, r.y + ry, r.x, rw, local_cfg.lens_k1, row_out);
            pipe_consume_row(&ctx, row_out, rw, r.y + ry);
        }
    } else if (local_cfg.morph_op == IMLIB_MORPH_OPEN) {
        /* Cascaded L1 streaming: ingest -> 3x3 erode (ring_mid) -> 3x3 dilate -> RLE */
        for (uint32_t k = 0U; k < 3U; ++k) {
            pipe_ingest_row(img, r.y + k, r.x, rw, local_cfg.lens_k1, in_rows[k]);
        }
        /* Erode row 0 = border copy, row 1 = eroded(0,1,2) */
        memcpy(mid_rows[0], in_rows[0], rw);
        pipe_morph_mask_row(in_rows[0], in_rows[1], in_rows[2], mid_rows[1], rw, 0);

        uint32_t in_i0 = 0U, in_i1 = 1U, in_i2 = 2U;
        uint32_t mid_i0 = 0U, mid_i1 = 1U, mid_i2 = 2U;

        /* Feed top border row 0 */
        pipe_consume_row(&ctx, mid_rows[0], rw, r.y);

        for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
            /* Compute eroded row (ry + 1) into mid_rows[mid_i2] */
            if ((ry + 1U) < (rh - 1U)) {
                pipe_ingest_row(img, r.y + ry + 2U, r.x, rw, local_cfg.lens_k1, in_rows[in_i0]);
                uint32_t old_in = in_i0;
                in_i0 = in_i1; in_i1 = in_i2; in_i2 = old_in;
                pipe_morph_mask_row(in_rows[in_i0], in_rows[in_i1], in_rows[in_i2],
                                    mid_rows[mid_i2], rw, 0);
            } else {
                memcpy(mid_rows[mid_i2], in_rows[in_i2], rw);
            }

            /* Dilate eroded rows (ry-1, ry, ry+1) -> stream into RLE */
            pipe_morph_mask_row(mid_rows[mid_i0], mid_rows[mid_i1], mid_rows[mid_i2],
                                row_out, rw, 1);
            pipe_consume_row(&ctx, row_out, rw, r.y + ry);

            uint32_t old_m = mid_i0;
            mid_i0 = mid_i1; mid_i1 = mid_i2; mid_i2 = old_m;
        }

        /* Bottom border row */
        pipe_consume_row(&ctx, mid_rows[mid_i1], rw, r.y + rh - 1U);
    } else {
        /* Single 3x3 L1 stage (denoise, erode, or dilate) -> RLE */
        for (uint32_t k = 0U; k < 3U; ++k) {
            pipe_ingest_row(img, r.y + k, r.x, rw, local_cfg.lens_k1, in_rows[k]);
        }

        uint32_t i0 = 0U, i1 = 1U, i2 = 2U;

        /* Top border row */
        pipe_consume_row(&ctx, in_rows[0], rw, r.y);

        for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
            if (local_cfg.morph_op == IMLIB_MORPH_ERODE) {
                pipe_morph_mask_row(in_rows[i0], in_rows[i1], in_rows[i2], row_out, rw, 0);
            } else if (local_cfg.morph_op == IMLIB_MORPH_DILATE) {
                pipe_morph_mask_row(in_rows[i0], in_rows[i1], in_rows[i2], row_out, rw, 1);
            } else {
                pipe_denoise_mask_row(in_rows[i0], in_rows[i1], in_rows[i2], row_out, rw);
            }

            pipe_consume_row(&ctx, row_out, rw, r.y + ry);

            if ((ry + 2U) < rh) {
                pipe_ingest_row(img, r.y + ry + 2U, r.x, rw, local_cfg.lens_k1, in_rows[i0]);
            }
            uint32_t old0 = i0;
            i0 = i1; i1 = i2; i2 = old0;
        }

        /* Bottom border row */
        pipe_consume_row(&ctx, in_rows[i1], rw, r.y + rh - 1U);
    }

    /* Collapse Union-Find roots */
    for (uint16_t lbl = 1U; lbl < ctx.next_label; ++lbl) {
        uint16_t root = pipe_uf_find(ctx.parent, lbl);
        if (root != lbl && ctx.acc[lbl].pixels > 0U) {
            pipe_acc_t *d = &ctx.acc[root];
            const pipe_acc_t *s = &ctx.acc[lbl];
            if (s->min_x < d->min_x) { d->min_x = s->min_x; }
            if (s->min_y < d->min_y) { d->min_y = s->min_y; }
            if (s->max_x > d->max_x) { d->max_x = s->max_x; }
            if (s->max_y > d->max_y) { d->max_y = s->max_y; }
            d->code   |= s->code;
            d->pixels += s->pixels;
            d->sum_x  += s->sum_x;
            d->sum_y  += s->sum_y;
            ctx.acc[lbl].pixels = 0U;
        }
    }

    size_t found = 0U;
    for (uint16_t lbl = 1U; lbl < ctx.next_label; ++lbl) {
        const pipe_acc_t *a = &ctx.acc[lbl];
        if (a->pixels == 0U) {
            continue;
        }
        uint16_t bw   = (uint16_t)(a->max_x - a->min_x + 1U);
        uint16_t bh   = (uint16_t)(a->max_y - a->min_y + 1U);
        uint32_t area = (uint32_t)bw * (uint32_t)bh;

        if (a->pixels >= local_cfg.min_pixels && area >= local_cfg.min_area && found < max_blobs) {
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

    pipe_sort_blobs(out_blobs, found);
    *out_count = found;

    size_t peak_used = fb_alloc_get_peak_used();
    fb_alloc_free_till_mark();
    size_t used_after = fb_alloc_get_used();

    if (out_stats != NULL) {
        out_stats->fb_alloc_peak_bytes   = (peak_used > used_before) ? (peak_used - used_before) : 0U;
        out_stats->fb_alloc_leaked_bytes = (used_after > used_before) ? (used_after - used_before) : 0U;
        out_stats->runs_processed        = ctx.runs_total;
        out_stats->labels_created        = (uint32_t)(ctx.next_label - 1U);
    }

    return IMLIB_OK;
}
