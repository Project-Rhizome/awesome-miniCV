#include "imlib.h"
#include "imlib_dtcm.h"
#include "arm_dsp.h"
#include "fb_alloc.h"
#include "mem_layout.h"

#include <math.h>
#include <string.h>

/* ============================================================================
 * Physical-Limit Single-Pass Fused Streaming Vision Pipeline (pipeline.c)
 *
 * Breaks through both STM32H743 AXI SRAM bandwidth and CPU instruction limits:
 *   1. 64 KB Zero-Wait DTCM Direct-Mapped RGB565 LUT (memoized across frames):
 *      Single `LDRB` (1 cycle/pixel) classifies up to 8 color classes at once.
 *   2. 1-bit-per-pixel Bit-Packed DTCM Row Rings (40 B/row QVGA, 80 B/row VGA):
 *      - Separable 3x3 bit-parallel erode/dilate/open operates on 32 PIXELS
 *        PER SINGLE 32-BIT AND/OR (~0.25 cyc/px, 0 B fb_alloc for rows!).
 *   3. Hardware `RBIT+CLZ` (`arm_ctz32`) Edge-Jump RLE Consumer:
 *      - Skips 32 background pixels OR extends 32 uniform foreground interior
 *        pixels in ONE branch, jumping directly to exact color transition bits
 *        in O(number of edges) instead of O(width)!
 *   4. Zero write-back to original AXI framebuffer; 1x sequential AXI read!
 * ============================================================================ */

#define PIPE_MAX_LABELS      (512U)
#define PIPE_MAX_THRESH      (8U)
#define PIPE_BITPACK_MAX_RW  (1280U)
#define PIPE_BITPACK_MAX_W   (PIPE_BITPACK_MAX_RW / 32U)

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
    uint32_t    labels_overflow;
    uint32_t    x_offset;
} pipe_rle_ctx_t;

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

static inline void pipe_link_runs_row(pipe_rle_ctx_t *ctx, size_t curr_count, uint32_t abs_y) {
    ctx->runs_total += (uint32_t)curr_count;

    size_t j_start = 0U;
    for (size_t i = 0U; i < curr_count; ++i) {
        pipe_run_t *cr = &ctx->curr_runs[i];
        uint16_t root = 0U;

        /* Both prev_runs and curr_runs are sorted by x0: advance j_start monotonically
         * so run linking is strictly O(R) instead of O(R^2) on dense 1280-px rows! */
        while (j_start < ctx->prev_count && ctx->prev_runs[j_start].x1 < cr->x0) {
            j_start++;
        }

        for (size_t j = j_start; j < ctx->prev_count; ++j) {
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
                uint16_t lbl         = ctx->next_label++;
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
            } else {
                ctx->labels_overflow++;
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

/* ============================================================================
 * PART A: 32-Pixel-Per-Instruction Bit-Packed Streaming Engine (DTCM Resident)
 * ============================================================================ */

static void pipe_ingest_bitpacked_row(
    const image_t *img,
    const uint8_t *lut,
    uint32_t       y,
    uint32_t       x_begin,
    uint32_t       rw,
    size_t         nplanes,
    uint32_t       nwords,
    float          lens_k1,
    uint32_t      *dst_planes
) {
    const uint32_t stride = img->w;

    if (lens_k1 == 0.0f) {
        if (nplanes == 1U) {
            uint32_t *p0 = dst_planes;
            if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
                const uint8_t *row = &img->data[y * stride + x_begin];
                uint32_t rx = 0U;
                uint32_t w  = 0U;
                for (; (rx + 32U) <= rw; rx += 32U, ++w) {
                    uint32_t acc = 0U;
                    for (uint32_t sub = 0U; sub < 32U; sub += 4U) {
                        uint32_t q = load_u32_unaligned(&row[rx + sub]);
                        uint32_t m = ((uint32_t)lut[q & 0xFFU]) |
                                     ((uint32_t)lut[(q >> 8) & 0xFFU] << 1) |
                                     ((uint32_t)lut[(q >> 16) & 0xFFU] << 2) |
                                     ((uint32_t)lut[q >> 24] << 3);
                        acc |= (m << sub);
                    }
                    p0[w] = acc;
                }
                if (rx < rw) {
                    uint32_t acc = 0U;
                    for (uint32_t b = 0U; rx < rw; ++rx, ++b) {
                        acc |= ((uint32_t)lut[row[rx]] << b);
                    }
                    p0[w] = acc;
                }
            } else {
                const uint16_t *row = &((const uint16_t *)img->data)[y * stride + x_begin];
                uint32_t rx = 0U;
                uint32_t w  = 0U;
                for (; (rx + 32U) <= rw; rx += 32U, ++w) {
                    uint32_t acc = 0U;
                    for (uint32_t sub = 0U; sub < 32U; sub += 4U) {
                        uint32_t p01 = load_u32_unaligned(&row[rx + sub]);
                        uint32_t p23 = load_u32_unaligned(&row[rx + sub + 2U]);
                        uint32_t m = ((uint32_t)lut[p01 & 0xFFFFU]) |
                                     ((uint32_t)lut[p01 >> 16] << 1) |
                                     ((uint32_t)lut[p23 & 0xFFFFU] << 2) |
                                     ((uint32_t)lut[p23 >> 16] << 3);
                        acc |= (m << sub);
                    }
                    p0[w] = acc;
                }
                if (rx < rw) {
                    uint32_t acc = 0U;
                    for (uint32_t b = 0U; rx < rw; ++rx, ++b) {
                        acc |= ((uint32_t)lut[row[rx]] << b);
                    }
                    p0[w] = acc;
                }
            }
            return;
        }

        if (nplanes == 2U) {
            uint32_t *p0 = dst_planes;
            uint32_t *p1 = &dst_planes[nwords];
            if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
                const uint8_t *row = &img->data[y * stride + x_begin];
                uint32_t rx = 0U;
                uint32_t w  = 0U;
                for (; (rx + 32U) <= rw; rx += 32U, ++w) {
                    uint32_t acc0 = 0U, acc1 = 0U;
                    for (uint32_t sub = 0U; sub < 32U; sub += 4U) {
                        uint32_t q  = load_u32_unaligned(&row[rx + sub]);
                        uint32_t c0 = lut[q & 0xFFU];
                        uint32_t c1 = lut[(q >> 8) & 0xFFU];
                        uint32_t c2 = lut[(q >> 16) & 0xFFU];
                        uint32_t c3 = lut[q >> 24];
                        if ((c0 | c1 | c2 | c3) != 0U) {
                            uint32_t m0 = (c0 & 1U) | ((c1 & 1U) << 1) | ((c2 & 1U) << 2) | ((c3 & 1U) << 3);
                            uint32_t m1 = ((c0 >> 1) & 1U) | (((c1 >> 1) & 1U) << 1) |
                                          (((c2 >> 1) & 1U) << 2) | (((c3 >> 1) & 1U) << 3);
                            acc0 |= (m0 << sub);
                            acc1 |= (m1 << sub);
                        }
                    }
                    p0[w] = acc0;
                    p1[w] = acc1;
                }
                if (rx < rw) {
                    uint32_t acc0 = 0U, acc1 = 0U;
                    for (uint32_t b = 0U; rx < rw; ++rx, ++b) {
                        uint32_t c = lut[row[rx]];
                        acc0 |= ((c & 1U) << b);
                        acc1 |= (((c >> 1) & 1U) << b);
                    }
                    p0[w] = acc0;
                    p1[w] = acc1;
                }
            } else {
                const uint16_t *row = &((const uint16_t *)img->data)[y * stride + x_begin];
                uint32_t rx = 0U;
                uint32_t w  = 0U;
                for (; (rx + 32U) <= rw; rx += 32U, ++w) {
                    uint32_t acc0 = 0U, acc1 = 0U;
                    /* Keep 4-pixel inner unroll so live registers fit in Cortex-M7 without stack spills. */
                    for (uint32_t sub = 0U; sub < 32U; sub += 4U) {
                        uint32_t p01 = load_u32_unaligned(&row[rx + sub]);
                        uint32_t p23 = load_u32_unaligned(&row[rx + sub + 2U]);
                        uint32_t c0  = lut[p01 & 0xFFFFU];
                        uint32_t c1  = lut[p01 >> 16];
                        uint32_t c2  = lut[p23 & 0xFFFFU];
                        uint32_t c3  = lut[p23 >> 16];
                        if ((c0 | c1 | c2 | c3) != 0U) {
                            uint32_t m0 = (c0 & 1U) | ((c1 & 1U) << 1) | ((c2 & 1U) << 2) | ((c3 & 1U) << 3);
                            uint32_t m1 = ((c0 >> 1) & 1U) | (((c1 >> 1) & 1U) << 1) |
                                          (((c2 >> 1) & 1U) << 2) | (((c3 >> 1) & 1U) << 3);
                            acc0 |= (m0 << sub);
                            acc1 |= (m1 << sub);
                        }
                    }
                    p0[w] = acc0;
                    p1[w] = acc1;
                }
                if (rx < rw) {
                    uint32_t acc0 = 0U, acc1 = 0U;
                    for (uint32_t b = 0U; rx < rw; ++rx, ++b) {
                        uint32_t c = lut[row[rx]];
                        acc0 |= ((c & 1U) << b);
                        acc1 |= (((c >> 1) & 1U) << b);
                    }
                    p0[w] = acc0;
                    p1[w] = acc1;
                }
            }
            return;
        }

        /* General 3..8 planes bit-packed ingest */
        memset(dst_planes, 0, nplanes * nwords * sizeof(uint32_t));
        if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
            const uint8_t *row = &img->data[y * stride + x_begin];
            for (uint32_t rx = 0U; rx < rw; ++rx) {
                uint8_t c = lut[row[rx]];
                if (c == 0U) { continue; }
                uint32_t w   = rx >> 5;
                uint32_t bit = 1UL << (rx & 31U);
                while (c != 0U) {
                    uint32_t p = arm_ctz32((uint32_t)c);
                    dst_planes[p * nwords + w] |= bit;
                    c = (uint8_t)(c & (uint8_t)(c - 1U));
                }
            }
        } else {
            const uint16_t *row = &((const uint16_t *)img->data)[y * stride + x_begin];
            for (uint32_t rx = 0U; rx < rw; ++rx) {
                uint8_t c = lut[row[rx]];
                if (c == 0U) { continue; }
                uint32_t w   = rx >> 5;
                uint32_t bit = 1UL << (rx & 31U);
                while (c != 0U) {
                    uint32_t p = arm_ctz32((uint32_t)c);
                    dst_planes[p * nwords + w] |= bit;
                    c = (uint8_t)(c & (uint8_t)(c - 1U));
                }
            }
        }
        return;
    }

    /* Inline radial lens undistort directly into bit-packed planes (0 full-frame buffer!) */
    memset(dst_planes, 0, nplanes * nwords * sizeof(uint32_t));
    const float cx     = (float)img->w * 0.5f;
    const float cy     = (float)img->h * 0.5f;
    const float k1_inv = lens_k1 / (cx * cx + cy * cy);
    const float dy     = (float)y - cy;
    const float dy2    = dy * dy;

    for (uint32_t rx = 0U; rx < rw; ++rx) {
        float dx    = (float)(x_begin + rx) - cx;
        float scale = 1.0f + (dx * dx + dy2) * k1_inv;
        float sx_f  = cx + dx * scale;
        float sy_f  = cy + dy * scale;
        if (!(sx_f >= 0.0f && sy_f >= 0.0f && sx_f < (float)img->w && sy_f < (float)img->h)) {
            continue;
        }
        uint32_t sx = (uint32_t)sx_f;
        uint32_t sy = (uint32_t)sy_f;
        uint8_t c = (img->pixfmt == PIXFORMAT_GRAYSCALE)
                  ? lut[img->data[sy * stride + sx]]
                  : lut[((const uint16_t *)img->data)[sy * stride + sx]];
        if (c == 0U) { continue; }
        uint32_t w   = rx >> 5;
        uint32_t bit = 1UL << (rx & 31U);
        while (c != 0U) {
            uint32_t p = arm_ctz32((uint32_t)c);
            dst_planes[p * nwords + w] |= bit;
            c = (uint8_t)(c & (uint8_t)(c - 1U));
        }
    }
}

/* Horizontal 1x3 bit-parallel morph: 32 PIXELS IN 3 INSTRUCTIONS!
 * Also captures raw left/right border bits in *b_left / *b_right for exactness. */
static inline void pipe_bitpack_horiz(
    const uint32_t *src_planes,
    uint32_t       *dst_hplanes,
    uint8_t        *b_left,
    uint8_t        *b_right,
    size_t          nplanes,
    uint32_t        nwords,
    uint32_t        rw,
    int             is_dilate
) {
    const uint32_t last_w   = (rw - 1U) >> 5;
    const uint32_t last_bit = (rw - 1U) & 31U;
    uint8_t bl = 0U;
    uint8_t br = 0U;

    for (size_t p = 0U; p < nplanes; ++p) {
        const uint32_t *s = &src_planes[p * nwords];
        uint32_t       *d = &dst_hplanes[p * nwords];

        if ((s[0] & 1UL) != 0UL)                { bl |= (uint8_t)(1U << p); }
        if (((s[last_w] >> last_bit) & 1UL) != 0UL) { br |= (uint8_t)(1U << p); }

        uint32_t prev = 0U;
        for (uint32_t w = 0U; w < nwords; ++w) {
            uint32_t cur  = s[w];
            uint32_t next = ((w + 1U) < nwords) ? s[w + 1U] : 0U;
            uint32_t left  = (cur << 1) | (prev >> 31);
            uint32_t right = (cur >> 1) | (next << 31);
            d[w] = is_dilate ? (left | cur | right) : (left & cur & right);
            prev = cur;
        }
    }

    *b_left  = bl;
    *b_right = br;
}

/* Vertical 3x1 bit-parallel morph: 32 PIXELS IN 2 INSTRUCTIONS! */
static inline void pipe_bitpack_vert(
    const uint32_t *h0_planes,
    const uint32_t *h1_planes,
    const uint32_t *h2_planes,
    uint8_t         center_b_left,
    uint8_t         center_b_right,
    uint32_t       *out_planes,
    size_t          nplanes,
    uint32_t        nwords,
    uint32_t        rw,
    int             is_dilate
) {
    const uint32_t last_w    = (rw - 1U) >> 5;
    const uint32_t last_bit  = (rw - 1U) & 31U;
    const uint32_t last_mask = 1UL << last_bit;
    const uint32_t tail_mask = ((rw & 31U) != 0U) ? ((1UL << (rw & 31U)) - 1UL) : 0xFFFFFFFFUL;

    for (size_t p = 0U; p < nplanes; ++p) {
        const uint32_t *a = &h0_planes[p * nwords];
        const uint32_t *b = &h1_planes[p * nwords];
        const uint32_t *c = &h2_planes[p * nwords];
        uint32_t       *o = &out_planes[p * nwords];

        if (!is_dilate) {
            for (uint32_t w = 0U; w < nwords; ++w) {
                o[w] = a[w] & b[w] & c[w];
            }
        } else {
            for (uint32_t w = 0U; w < nwords; ++w) {
                o[w] = a[w] | b[w] | c[w];
            }
        }

        /* Restore exact left (x=0) & right (x=rw-1) border pixels from center row */
        if ((center_b_left & (1U << p)) != 0U)  { o[0] |= 1UL; }
        else                                    { o[0] &= ~1UL; }

        if ((center_b_right & (1U << p)) != 0U) { o[last_w] |= last_mask; }
        else                                    { o[last_w] &= ~last_mask; }

        o[last_w] &= tail_mask;
    }
}

/* Hardware RBIT+CLZ Edge-Jump RLE Consumer (O(edges) instead of O(width)!) */
static void pipe_consume_bitpacked_row(
    pipe_rle_ctx_t *ctx,
    const uint32_t *planes,
    size_t          nplanes,
    uint32_t        nwords,
    uint32_t        rw,
    uint32_t        abs_y
) {
    size_t   curr_count  = 0U;
    uint8_t  active_code = 0U;
    uint32_t run_x0      = ctx->x_offset;
    const uint32_t tail_bits = rw & 31U;

    if (nplanes == 1U) {
        const uint32_t *p0 = planes;
        for (uint32_t w = 0U; w < nwords; ++w) {
            uint32_t bits = p0[w];
            if (active_code == 0U) {
                if (bits == 0U) { continue; }
            } else {
                if (bits == 0xFFFFFFFFUL) { continue; }
            }

            uint32_t base_x = ctx->x_offset + (w << 5);
            uint32_t limit  = (w == (nwords - 1U) && tail_bits != 0U) ? tail_bits : 32U;
            uint32_t pos    = 0U;

            while (pos < limit) {
                if (active_code == 0U) {
                    uint32_t rem = bits >> pos;
                    if (rem == 0U) { break; }
                    pos += arm_ctz32(rem);
                    if (pos >= limit) { break; }
                    active_code = 1U;
                    run_x0      = base_x + pos;
                } else {
                    uint32_t rem_inv = (~bits) >> pos;
                    if (rem_inv == 0U) { break; }
                    pos += arm_ctz32(rem_inv);
                    if (pos >= limit) { break; }
                    if (curr_count < ctx->max_row_runs) {
                        ctx->curr_runs[curr_count].x0    = (uint16_t)run_x0;
                        ctx->curr_runs[curr_count].x1    = (uint16_t)(base_x + pos - 1U);
                        ctx->curr_runs[curr_count].code  = 1U;
                        ctx->curr_runs[curr_count].label = 0U;
                        curr_count++;
                    }
                    active_code = 0U;
                }
            }
        }
    } else {
        for (uint32_t w = 0U; w < nwords; ++w) {
            uint32_t diff = 0U;
            for (size_t p = 0U; p < nplanes; ++p) {
                uint32_t expect = (active_code & (1U << p)) ? 0xFFFFFFFFUL : 0UL;
                diff |= (planes[p * nwords + w] ^ expect);
            }
            if (diff == 0U) {
                continue; /* Skip 32 bg pixels OR extend 32 uniform fg pixels in 1 branch! */
            }

            uint32_t base_x = ctx->x_offset + (w << 5);
            uint32_t limit  = (w == (nwords - 1U) && tail_bits != 0U) ? tail_bits : 32U;
            uint32_t pos    = 0U;

            while (pos < limit) {
                uint32_t rem = diff >> pos;
                if (rem == 0U) { break; }
                pos += arm_ctz32(rem);
                if (pos >= limit) { break; }

                uint8_t new_code = 0U;
                for (size_t p = 0U; p < nplanes; ++p) {
                    new_code |= (uint8_t)(((planes[p * nwords + w] >> pos) & 1UL) << p);
                }

                if (active_code != 0U && curr_count < ctx->max_row_runs) {
                    ctx->curr_runs[curr_count].x0    = (uint16_t)run_x0;
                    ctx->curr_runs[curr_count].x1    = (uint16_t)(base_x + pos - 1U);
                    ctx->curr_runs[curr_count].code  = (uint16_t)active_code;
                    ctx->curr_runs[curr_count].label = 0U;
                    curr_count++;
                }

                active_code = new_code;
                run_x0      = base_x + pos;
                pos++;

                /* Recompute diff mask against new active_code */
                diff = 0U;
                for (size_t p = 0U; p < nplanes; ++p) {
                    uint32_t expect = (active_code & (1U << p)) ? 0xFFFFFFFFUL : 0UL;
                    diff |= (planes[p * nwords + w] ^ expect);
                }
            }
        }
    }

    if (active_code != 0U && curr_count < ctx->max_row_runs) {
        ctx->curr_runs[curr_count].x0    = (uint16_t)run_x0;
        ctx->curr_runs[curr_count].x1    = (uint16_t)(ctx->x_offset + rw - 1U);
        ctx->curr_runs[curr_count].code  = (uint16_t)active_code;
        ctx->curr_runs[curr_count].label = 0U;
        curr_count++;
    }

    pipe_link_runs_row(ctx, curr_count, abs_y);
}

/* ============================================================================
 * PART B: Byte-Mask Fallback Path (for 3x3 majority denoise or rw > 1024 px)
 * ============================================================================ */

static void pipe_ingest_byte_row(
    const image_t *img,
    const uint8_t *lut,
    uint32_t       y,
    uint32_t       x_begin,
    uint32_t       rw,
    float          lens_k1,
    uint8_t       *dst_mask
) {
    const uint32_t stride = img->w;

    if (lens_k1 == 0.0f) {
        if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
            const uint8_t *row = &img->data[y * stride + x_begin];
            uint32_t x = 0U;
            for (; (x + 4U) <= rw; x += 4U) {
                uint32_t q = load_u32_unaligned(&row[x]);
                uint32_t m = ((uint32_t)lut[q & 0xFFU]) |
                             ((uint32_t)lut[(q >> 8) & 0xFFU] << 8) |
                             ((uint32_t)lut[(q >> 16) & 0xFFU] << 16) |
                             ((uint32_t)lut[q >> 24] << 24);
                store_u32_unaligned(&dst_mask[x], m);
            }
            for (; x < rw; ++x) { dst_mask[x] = lut[row[x]]; }
        } else {
            const uint16_t *row = &((const uint16_t *)img->data)[y * stride + x_begin];
            uint32_t x = 0U;
            for (; (x + 4U) <= rw; x += 4U) {
                uint32_t p01 = load_u32_unaligned(&row[x]);
                uint32_t p23 = load_u32_unaligned(&row[x + 2U]);
                uint32_t m = ((uint32_t)lut[p01 & 0xFFFFU]) |
                             ((uint32_t)lut[p01 >> 16] << 8) |
                             ((uint32_t)lut[p23 & 0xFFFFU] << 16) |
                             ((uint32_t)lut[p23 >> 16] << 24);
                store_u32_unaligned(&dst_mask[x], m);
            }
            for (; x < rw; ++x) { dst_mask[x] = lut[row[x]]; }
        }
        return;
    }

    const float cx     = (float)img->w * 0.5f;
    const float cy     = (float)img->h * 0.5f;
    const float k1_inv = lens_k1 / (cx * cx + cy * cy);
    const float dy     = (float)y - cy;
    const float dy2    = dy * dy;

    for (uint32_t rx = 0U; rx < rw; ++rx) {
        float dx    = (float)(x_begin + rx) - cx;
        float scale = 1.0f + (dx * dx + dy2) * k1_inv;
        float sx_f  = cx + dx * scale;
        float sy_f  = cy + dy * scale;
        if (!(sx_f >= 0.0f && sy_f >= 0.0f && sx_f < (float)img->w && sy_f < (float)img->h)) {
            dst_mask[rx] = 0U;
        } else if (img->pixfmt == PIXFORMAT_GRAYSCALE) {
            dst_mask[rx] = lut[img->data[(uint32_t)sy_f * stride + (uint32_t)sx_f]];
        } else {
            dst_mask[rx] = lut[((const uint16_t *)img->data)[(uint32_t)sy_f * stride + (uint32_t)sx_f]];
        }
    }
}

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

static void pipe_consume_byte_row(pipe_rle_ctx_t *ctx, const uint8_t *mask, uint32_t rw, uint32_t abs_y) {
    size_t   curr_count  = 0U;
    uint8_t  active_code = 0U;
    uint32_t run_x0      = ctx->x_offset;
    uint32_t rx          = 0U;

    for (; (rx + 4U) <= rw; rx += 4U) {
        uint32_t q  = load_u32_unaligned(&mask[rx]);
        uint32_t ac = (uint32_t)active_code * 0x01010101UL;
        if (q == ac) { continue; }
        uint32_t ax = ctx->x_offset + rx;
        pipe_push_px(ax + 0U, (uint8_t)(q & 0xFFU),         &active_code, &run_x0, ctx->curr_runs, &curr_count, ctx->max_row_runs);
        pipe_push_px(ax + 1U, (uint8_t)((q >> 8) & 0xFFU),  &active_code, &run_x0, ctx->curr_runs, &curr_count, ctx->max_row_runs);
        pipe_push_px(ax + 2U, (uint8_t)((q >> 16) & 0xFFU), &active_code, &run_x0, ctx->curr_runs, &curr_count, ctx->max_row_runs);
        pipe_push_px(ax + 3U, (uint8_t)(q >> 24),           &active_code, &run_x0, ctx->curr_runs, &curr_count, ctx->max_row_runs);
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

    pipe_link_runs_row(ctx, curr_count, abs_y);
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

/* ============================================================================
 * Public Entry: imlib_fused_find_blobs()
 * ============================================================================ */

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
        .color_space = IMLIB_CS_RGB,
    };
    if (cfg != NULL) {
        local_cfg = *cfg;
    }

    if (local_cfg.color_space == IMLIB_CS_LAB && img->pixfmt != PIXFORMAT_RGB565) {
        return IMLIB_ERR_INVALID;
    }
    if (!isfinite(local_cfg.lens_k1)) {
        return IMLIB_ERR_INVALID;
    }
    if (local_cfg.morph_op != IMLIB_MORPH_NONE &&
        local_cfg.morph_op != IMLIB_MORPH_ERODE &&
        local_cfg.morph_op != IMLIB_MORPH_DILATE &&
        local_cfg.morph_op != IMLIB_MORPH_OPEN) {
        return IMLIB_ERR_INVALID;
    }

    const uint32_t rw         = r.w;
    const uint32_t rh         = r.h;
    const uint32_t nwords     = (rw + 31U) >> 5;
    const size_t   slot_words = num_thresholds * (size_t)nwords;
    const size_t   slot_bytes = slot_words * sizeof(uint32_t);
    const int      use_bitpack = (local_cfg.denoise_3x3 == 0U) &&
                                 (rw <= PIPE_BITPACK_MAX_RW) &&
                                 ((8U * slot_bytes) <= IMLIB_DTCM_SCRATCH_BYTES);
    if (!use_bitpack && local_cfg.morph_op != IMLIB_MORPH_NONE) {
        return IMLIB_ERR_UNSUPPORTED;
    }

    const uint8_t *lut = (img->pixfmt == PIXFORMAT_GRAYSCALE)
                       ? imlib_prepare_gray_lut8(thresholds, num_thresholds)
                       : ((local_cfg.color_space == IMLIB_CS_LAB)
                              ? imlib_prepare_rgb565_lab_lut8(thresholds, num_thresholds)
                              : imlib_prepare_rgb565_lut8(thresholds, num_thresholds));

    const size_t max_row_runs = (num_thresholds > 1U)
                              ? ((size_t)rw + 2U)
                              : (((size_t)rw / 2U) + 2U);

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

    if (ctx.prev_runs == NULL || ctx.curr_runs == NULL ||
        ctx.parent == NULL || ctx.acc == NULL) {
        fb_alloc_free_till_mark();
        return IMLIB_ERR_NOMEM;
    }
    ctx.parent[0] = 0U;

    if (use_bitpack) {
        /* All 8 bit-packed row slots live inside zero-wait DTCM (0 B fb_alloc!) */
        uint32_t *dtcm_u32 = (uint32_t *)(void *)g_imlib_dtcm_scratch;
        uint32_t *raw_tmp  = &dtcm_u32[0U * slot_words];
        uint32_t *h_in[3]  = { &dtcm_u32[1U * slot_words], &dtcm_u32[2U * slot_words], &dtcm_u32[3U * slot_words] };
        uint32_t *h_mid[3] = { &dtcm_u32[4U * slot_words], &dtcm_u32[5U * slot_words], &dtcm_u32[6U * slot_words] };
        uint32_t *row_out  = &dtcm_u32[7U * slot_words];

        const int need_morph = (local_cfg.morph_op != IMLIB_MORPH_NONE) && (rw >= 3U && rh >= 3U);

        if (!need_morph) {
            /* Ultra-fast 1-pass: AXI -> bitpack -> hardware CTZ RLE */
            for (uint32_t ry = 0U; ry < rh; ++ry) {
                pipe_ingest_bitpacked_row(img, lut, r.y + ry, r.x, rw, num_thresholds, nwords, local_cfg.lens_k1, row_out);
                pipe_consume_bitpacked_row(&ctx, row_out, num_thresholds, nwords, rw, r.y + ry);
            }
        } else if (local_cfg.morph_op == IMLIB_MORPH_OPEN) {
            /* Cascaded 32-px bit-parallel OPEN (erode -> dilate) in DTCM */
            uint8_t in_bl[3], in_br[3], mid_bl[3], mid_br[3];

            /* Row 0: border passthrough */
            pipe_ingest_bitpacked_row(img, lut, r.y + 0U, r.x, rw, num_thresholds, nwords, local_cfg.lens_k1, raw_tmp);
            pipe_bitpack_horiz(raw_tmp, h_in[0], &in_bl[0], &in_br[0], num_thresholds, nwords, rw, 0);
            pipe_bitpack_horiz(raw_tmp, h_mid[0], &mid_bl[0], &mid_br[0], num_thresholds, nwords, rw, 1);
            pipe_consume_bitpacked_row(&ctx, raw_tmp, num_thresholds, nwords, rw, r.y);

            /* Rows 1 and 2 */
            for (uint32_t k = 1U; k < 3U; ++k) {
                pipe_ingest_bitpacked_row(img, lut, r.y + k, r.x, rw, num_thresholds, nwords, local_cfg.lens_k1, raw_tmp);
                pipe_bitpack_horiz(raw_tmp, h_in[k], &in_bl[k], &in_br[k], num_thresholds, nwords, rw, 0);
            }
            /* Eroded row 1 -> horizontal dilate into h_mid[1] */
            pipe_bitpack_vert(h_in[0], h_in[1], h_in[2], in_bl[1], in_br[1], row_out, num_thresholds, nwords, rw, 0);
            pipe_bitpack_horiz(row_out, h_mid[1], &mid_bl[1], &mid_br[1], num_thresholds, nwords, rw, 1);

            uint32_t in_i0 = 0U, in_i1 = 1U, in_i2 = 2U;
            uint32_t mid_i0 = 0U, mid_i1 = 1U, mid_i2 = 2U;

            for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
                if ((ry + 1U) < (rh - 1U)) {
                    pipe_ingest_bitpacked_row(img, lut, r.y + ry + 2U, r.x, rw, num_thresholds, nwords, local_cfg.lens_k1, raw_tmp);
                    pipe_bitpack_horiz(raw_tmp, h_in[in_i0], &in_bl[in_i0], &in_br[in_i0], num_thresholds, nwords, rw, 0);
                    uint32_t old_in = in_i0;
                    in_i0 = in_i1; in_i1 = in_i2; in_i2 = old_in;

                    pipe_bitpack_vert(h_in[in_i0], h_in[in_i1], h_in[in_i2],
                                      in_bl[in_i1], in_br[in_i1], row_out, num_thresholds, nwords, rw, 0);
                    pipe_bitpack_horiz(row_out, h_mid[mid_i2], &mid_bl[mid_i2], &mid_br[mid_i2], num_thresholds, nwords, rw, 1);
                } else {
                    /* Bottom border row raw_tmp already holds row rh-1 */
                    pipe_bitpack_horiz(raw_tmp, h_mid[mid_i2], &mid_bl[mid_i2], &mid_br[mid_i2], num_thresholds, nwords, rw, 1);
                }

                pipe_bitpack_vert(h_mid[mid_i0], h_mid[mid_i1], h_mid[mid_i2],
                                  mid_bl[mid_i1], mid_br[mid_i1], row_out, num_thresholds, nwords, rw, 1);
                pipe_consume_bitpacked_row(&ctx, row_out, num_thresholds, nwords, rw, r.y + ry);

                uint32_t old_m = mid_i0;
                mid_i0 = mid_i1; mid_i1 = mid_i2; mid_i2 = old_m;
            }

            /* Bottom border row (raw_tmp holds row rh-1) */
            pipe_consume_bitpacked_row(&ctx, raw_tmp, num_thresholds, nwords, rw, r.y + rh - 1U);
        } else {
            /* Single 3x3 bit-parallel ERODE or DILATE -> hardware CTZ RLE */
            const int is_dilate = (local_cfg.morph_op == IMLIB_MORPH_DILATE) ? 1 : 0;
            uint8_t bl[3], br[3];

            /* Row 0: consume border immediately + compute horiz morph */
            pipe_ingest_bitpacked_row(img, lut, r.y + 0U, r.x, rw, num_thresholds, nwords, local_cfg.lens_k1, raw_tmp);
            pipe_consume_bitpacked_row(&ctx, raw_tmp, num_thresholds, nwords, rw, r.y);
            pipe_bitpack_horiz(raw_tmp, h_in[0], &bl[0], &br[0], num_thresholds, nwords, rw, is_dilate);

            /* Rows 1 and 2 */
            for (uint32_t k = 1U; k < 3U; ++k) {
                pipe_ingest_bitpacked_row(img, lut, r.y + k, r.x, rw, num_thresholds, nwords, local_cfg.lens_k1, raw_tmp);
                pipe_bitpack_horiz(raw_tmp, h_in[k], &bl[k], &br[k], num_thresholds, nwords, rw, is_dilate);
            }

            uint32_t i0 = 0U, i1 = 1U, i2 = 2U;
            for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
                pipe_bitpack_vert(h_in[i0], h_in[i1], h_in[i2],
                                  bl[i1], br[i1], row_out, num_thresholds, nwords, rw, is_dilate);
                pipe_consume_bitpacked_row(&ctx, row_out, num_thresholds, nwords, rw, r.y + ry);

                if ((ry + 2U) < rh) {
                    pipe_ingest_bitpacked_row(img, lut, r.y + ry + 2U, r.x, rw, num_thresholds, nwords, local_cfg.lens_k1, raw_tmp);
                    pipe_bitpack_horiz(raw_tmp, h_in[i0], &bl[i0], &br[i0], num_thresholds, nwords, rw, is_dilate);
                }
                uint32_t old0 = i0;
                i0 = i1; i1 = i2; i2 = old0;
            }

            /* Bottom border row (raw_tmp still holds row rh-1!) */
            pipe_consume_bitpacked_row(&ctx, raw_tmp, num_thresholds, nwords, rw, r.y + rh - 1U);
        }
    } else {
        /* Fallback byte-mask path (for 3x3 majority denoise or rw > 1024 px) */
        uint8_t *ring_in = (uint8_t *)fb_alloc(3U * (size_t)rw);
        uint8_t *row_out = (uint8_t *)fb_alloc((size_t)rw);
        if (ring_in == NULL || row_out == NULL) {
            fb_alloc_free_till_mark();
            return IMLIB_ERR_NOMEM;
        }
        uint8_t *in_rows[3] = { &ring_in[0], &ring_in[rw], &ring_in[2U * rw] };

        if (local_cfg.denoise_3x3 == 0U || rw < 3U || rh < 3U) {
            for (uint32_t ry = 0U; ry < rh; ++ry) {
                pipe_ingest_byte_row(img, lut, r.y + ry, r.x, rw, local_cfg.lens_k1, row_out);
                pipe_consume_byte_row(&ctx, row_out, rw, r.y + ry);
            }
        } else {
            for (uint32_t k = 0U; k < 3U; ++k) {
                pipe_ingest_byte_row(img, lut, r.y + k, r.x, rw, local_cfg.lens_k1, in_rows[k]);
            }
            uint32_t i0 = 0U, i1 = 1U, i2 = 2U;
            pipe_consume_byte_row(&ctx, in_rows[0], rw, r.y);
            for (uint32_t ry = 1U; ry < (rh - 1U); ++ry) {
                pipe_denoise_mask_row(in_rows[i0], in_rows[i1], in_rows[i2], row_out, rw);
                pipe_consume_byte_row(&ctx, row_out, rw, r.y + ry);
                if ((ry + 2U) < rh) {
                    pipe_ingest_byte_row(img, lut, r.y + ry + 2U, r.x, rw, local_cfg.lens_k1, in_rows[i0]);
                }
                uint32_t old0 = i0;
                i0 = i1; i1 = i2; i2 = old0;
            }
            pipe_consume_byte_row(&ctx, in_rows[i1], rw, r.y + rh - 1U);
        }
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
        out_stats->labels_overflow       = ctx.labels_overflow;
    }

    return IMLIB_OK;
}

/* ============================================================================
 * Mode B: Zero-Framebuffer Incremental Line-Streaming Engine
 *
 * Feeds live DCMI DMA ping-pong strips directly into the 1-cycle DTCM LUT +
 * 32-pixel bit-packed morph + hardware RBIT+CLZ CTZ RLE engine (up to 1280 px).
 * ============================================================================ */

int imlib_stream_begin(
    imlib_stream_ctx_t      *ctx,
    uint32_t                 w,
    uint32_t                 h,
    pixformat_t              pixfmt,
    const imlib_threshold_t *thresholds,
    size_t                   num_thresholds,
    imlib_color_space_t      color_space,
    imlib_morph_op_t         morph_op,
    uint32_t                 min_pixels,
    uint32_t                 min_area
) {
    if (ctx == NULL || w == 0U || h == 0U || w > PIPE_BITPACK_MAX_RW ||
        thresholds == NULL || num_thresholds == 0U || num_thresholds > PIPE_MAX_THRESH) {
        return IMLIB_ERR_INVALID;
    }
    if (pixfmt != PIXFORMAT_GRAYSCALE && pixfmt != PIXFORMAT_RGB565) {
        return IMLIB_ERR_UNSUPPORTED;
    }
    if (color_space == IMLIB_CS_LAB && pixfmt != PIXFORMAT_RGB565) {
        return IMLIB_ERR_INVALID;
    }
    if (morph_op == IMLIB_MORPH_OPEN) {
        /* Stream ring uses 5 DTCM slots (NONE/ERODE/DILATE); reject OPEN explicitly */
        return IMLIB_ERR_UNSUPPORTED;
    }
    if (morph_op != IMLIB_MORPH_NONE &&
        morph_op != IMLIB_MORPH_ERODE &&
        morph_op != IMLIB_MORPH_DILATE) {
        return IMLIB_ERR_INVALID;
    }

    const uint32_t nwords     = (w + 31U) >> 5;
    const size_t   slot_words = num_thresholds * (size_t)nwords;
    if ((5U * slot_words * sizeof(uint32_t)) > IMLIB_DTCM_SCRATCH_BYTES) {
        return IMLIB_ERR_NOMEM;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->lut = (pixfmt == PIXFORMAT_GRAYSCALE)
             ? imlib_prepare_gray_lut8(thresholds, num_thresholds)
             : ((color_space == IMLIB_CS_LAB)
                    ? imlib_prepare_rgb565_lab_lut8(thresholds, num_thresholds)
                    : imlib_prepare_rgb565_lut8(thresholds, num_thresholds));

    const size_t max_row_runs = (num_thresholds > 1U)
                              ? ((size_t)w + 2U)
                              : (((size_t)w / 2U) + 2U);
    ctx->fb_used_before = fb_alloc_get_used();
    fb_alloc_reset_peak();
    if (fb_alloc_mark() != 0) {
        return IMLIB_ERR_NOMEM;
    }

    ctx->rle_prev_runs = fb_alloc(max_row_runs * sizeof(pipe_run_t));
    ctx->rle_curr_runs = fb_alloc(max_row_runs * sizeof(pipe_run_t));
    ctx->rle_parent    = (uint16_t *)fb_alloc(PIPE_MAX_LABELS * sizeof(uint16_t));
    ctx->rle_acc       = fb_alloc(PIPE_MAX_LABELS * sizeof(pipe_acc_t));
    if (ctx->rle_prev_runs == NULL || ctx->rle_curr_runs == NULL ||
        ctx->rle_parent == NULL || ctx->rle_acc == NULL) {
        fb_alloc_free_till_mark();
        return IMLIB_ERR_NOMEM;
    }

    ctx->rle_parent[0]    = 0U;
    ctx->rle_max_row_runs = max_row_runs;
    ctx->rle_prev_count      = 0U;
    ctx->rle_next_label      = 1U;
    ctx->rle_runs_total      = 0U;
    ctx->rle_labels_overflow = 0U;
    ctx->w                = w;
    ctx->h                = h;
    ctx->pixfmt           = pixfmt;
    ctx->nplanes          = num_thresholds;
    ctx->nwords           = nwords;
    ctx->slot_words       = slot_words;
    ctx->morph_op         = morph_op;
    ctx->min_pixels       = (min_pixels > 0U) ? min_pixels : 1U;
    ctx->min_area         = (min_area > 0U) ? min_area : 1U;
    ctx->ring_i0          = 0U;
    ctx->ring_i1          = 1U;
    ctx->ring_i2          = 2U;
    ctx->rows_fed         = 0U;
    ctx->active           = 1U;
    return IMLIB_OK;
}

void imlib_stream_feed_row(
    imlib_stream_ctx_t *ctx,
    const void         *row_pixels,
    uint32_t            y
) {
    if (ctx == NULL || !ctx->active || row_pixels == NULL || y >= ctx->h) {
        return;
    }

    /* Zero-copy 1-row image_t alias pointing directly at the DMA strip scanline */
    image_t row_img = {
        .w      = ctx->w,
        .h      = 1U,
        .pixfmt = ctx->pixfmt,
        .size   = 0U,
        .data   = (uint8_t *)(uintptr_t)row_pixels,
    };

    pipe_rle_ctx_t rle = {
        .prev_runs    = (pipe_run_t *)ctx->rle_prev_runs,
        .curr_runs    = (pipe_run_t *)ctx->rle_curr_runs,
        .parent       = ctx->rle_parent,
        .acc          = (pipe_acc_t *)ctx->rle_acc,
        .max_row_runs = ctx->rle_max_row_runs,
        .prev_count   = ctx->rle_prev_count,
        .next_label      = ctx->rle_next_label,
        .runs_total      = ctx->rle_runs_total,
        .labels_overflow = ctx->rle_labels_overflow,
        .x_offset        = 0U,
    };

    uint32_t *dtcm_u32 = (uint32_t *)(void *)g_imlib_dtcm_scratch;
    uint32_t *raw_tmp  = &dtcm_u32[0U * ctx->slot_words];
    uint32_t *h_in[3]  = {
        &dtcm_u32[1U * ctx->slot_words],
        &dtcm_u32[2U * ctx->slot_words],
        &dtcm_u32[3U * ctx->slot_words]
    };
    uint32_t *row_out  = &dtcm_u32[4U * ctx->slot_words];

    const int need_morph = (ctx->morph_op != IMLIB_MORPH_NONE) && (ctx->w >= 3U && ctx->h >= 3U);

    if (!need_morph) {
        pipe_ingest_bitpacked_row(&row_img, ctx->lut, 0U, 0U, ctx->w, ctx->nplanes, ctx->nwords, 0.0f, row_out);
        pipe_consume_bitpacked_row(&rle, row_out, ctx->nplanes, ctx->nwords, ctx->w, y);
    } else {
        const int is_dilate = (ctx->morph_op == IMLIB_MORPH_DILATE) ? 1 : 0;
        pipe_ingest_bitpacked_row(&row_img, ctx->lut, 0U, 0U, ctx->w, ctx->nplanes, ctx->nwords, 0.0f, raw_tmp);

        if (y == 0U) {
            pipe_consume_bitpacked_row(&rle, raw_tmp, ctx->nplanes, ctx->nwords, ctx->w, 0U);
            pipe_bitpack_horiz(raw_tmp, h_in[0], &ctx->bl[0], &ctx->br[0], ctx->nplanes, ctx->nwords, ctx->w, is_dilate);
        } else if (y == 1U) {
            pipe_bitpack_horiz(raw_tmp, h_in[1], &ctx->bl[1], &ctx->br[1], ctx->nplanes, ctx->nwords, ctx->w, is_dilate);
        } else {
            pipe_bitpack_horiz(raw_tmp, h_in[ctx->ring_i2], &ctx->bl[ctx->ring_i2], &ctx->br[ctx->ring_i2],
                               ctx->nplanes, ctx->nwords, ctx->w, is_dilate);
            pipe_bitpack_vert(h_in[ctx->ring_i0], h_in[ctx->ring_i1], h_in[ctx->ring_i2],
                              ctx->bl[ctx->ring_i1], ctx->br[ctx->ring_i1],
                              row_out, ctx->nplanes, ctx->nwords, ctx->w, is_dilate);
            pipe_consume_bitpacked_row(&rle, row_out, ctx->nplanes, ctx->nwords, ctx->w, y - 1U);

            uint32_t old0 = ctx->ring_i0;
            ctx->ring_i0  = ctx->ring_i1;
            ctx->ring_i1  = ctx->ring_i2;
            ctx->ring_i2  = old0;

            if (y == (ctx->h - 1U)) {
                pipe_consume_bitpacked_row(&rle, raw_tmp, ctx->nplanes, ctx->nwords, ctx->w, y);
            }
        }
    }

    ctx->rle_prev_runs  = rle.prev_runs;
    ctx->rle_curr_runs  = rle.curr_runs;
    ctx->rle_prev_count = rle.prev_count;
    ctx->rle_next_label      = rle.next_label;
    ctx->rle_runs_total      = rle.runs_total;
    ctx->rle_labels_overflow = rle.labels_overflow;
    ctx->rows_fed++;
}

int imlib_stream_finish(
    imlib_stream_ctx_t *ctx,
    imlib_blob_t       *out_blobs,
    size_t              max_blobs,
    size_t             *out_count,
    imlib_blob_stats_t *out_stats
) {
    if (out_count != NULL) { *out_count = 0U; }
    if (out_stats != NULL) { memset(out_stats, 0, sizeof(*out_stats)); }
    if (ctx == NULL || !ctx->active) {
        return IMLIB_ERR_INVALID;
    }
    if (out_blobs == NULL || max_blobs == 0U || out_count == NULL) {
        imlib_stream_abort(ctx);
        return IMLIB_ERR_INVALID;
    }

    uint16_t   *parent = ctx->rle_parent;
    pipe_acc_t *acc    = (pipe_acc_t *)ctx->rle_acc;

    for (uint16_t lbl = 1U; lbl < ctx->rle_next_label; ++lbl) {
        uint16_t root = pipe_uf_find(parent, lbl);
        if (root != lbl && acc[lbl].pixels > 0U) {
            pipe_acc_t *d = &acc[root];
            const pipe_acc_t *s = &acc[lbl];
            if (s->min_x < d->min_x) { d->min_x = s->min_x; }
            if (s->min_y < d->min_y) { d->min_y = s->min_y; }
            if (s->max_x > d->max_x) { d->max_x = s->max_x; }
            if (s->max_y > d->max_y) { d->max_y = s->max_y; }
            d->code   |= s->code;
            d->pixels += s->pixels;
            d->sum_x  += s->sum_x;
            d->sum_y  += s->sum_y;
            acc[lbl].pixels = 0U;
        }
    }

    size_t found = 0U;
    for (uint16_t lbl = 1U; lbl < ctx->rle_next_label; ++lbl) {
        const pipe_acc_t *a = &acc[lbl];
        if (a->pixels == 0U) { continue; }
        uint16_t bw   = (uint16_t)(a->max_x - a->min_x + 1U);
        uint16_t bh   = (uint16_t)(a->max_y - a->min_y + 1U);
        uint32_t area = (uint32_t)bw * (uint32_t)bh;

        if (a->pixels >= ctx->min_pixels && area >= ctx->min_area && found < max_blobs) {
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
    ctx->active = 0U;

    if (out_stats != NULL) {
        out_stats->fb_alloc_peak_bytes   = (peak_used > ctx->fb_used_before) ? (peak_used - ctx->fb_used_before) : 0U;
        out_stats->fb_alloc_leaked_bytes = (used_after > ctx->fb_used_before) ? (used_after - ctx->fb_used_before) : 0U;
        out_stats->runs_processed        = ctx->rle_runs_total;
        out_stats->labels_created        = (uint32_t)(ctx->rle_next_label - 1U);
        out_stats->labels_overflow       = ctx->rle_labels_overflow;
    }

    return IMLIB_OK;
}

void imlib_stream_abort(imlib_stream_ctx_t *ctx) {
    if (ctx != NULL && ctx->active) {
        fb_alloc_free_till_mark();
        ctx->active = 0U;
    }
}
