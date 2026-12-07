#ifndef MINORCV_IMLIB_H
#define MINORCV_IMLIB_H

#include "framebuffer.h"

#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * Hardware-Independent Pure C Embedded Vision Library (lib/imlib)
 *
 * Design rules:
 *   - ZERO hardware/HAL headers.
 *   - ZERO standard malloc()/free().
 *   - ALL temporary algorithm buffers live strictly inside fb_alloc_mark() /
 *     fb_alloc() and are completely released via fb_alloc_free_till_mark().
 * ============================================================================ */

#define IMLIB_OK                (0)
#define IMLIB_ERR_INVALID       (-1)
#define IMLIB_ERR_UNSUPPORTED   (-2)
#define IMLIB_ERR_NOMEM         (-3)

#define IMLIB_MAX_THRESHOLDS    (16U)

/* Region of Interest (ROI) rectangle */
typedef struct {
    uint16_t x;
    uint16_t y;
    uint16_t w;
    uint16_t h;
} imlib_roi_t;

/* Color / luminance threshold specification:
 *   - PIXFORMAT_GRAYSCALE: uses [min0, max0] in 0..255
 *   - PIXFORMAT_RGB565:    uses R=[min0, max0], G=[min1, max1], B=[min2, max2]
 *                          expanded to full 8-bit 0..255 channels */
typedef struct {
    uint8_t min0;
    uint8_t max0;
    uint8_t min1;
    uint8_t max1;
    uint8_t min2;
    uint8_t max2;
} imlib_threshold_t;

#define IMLIB_THRESH_GRAY(lo, hi) \
    ((imlib_threshold_t){ (lo), (hi), 0U, 255U, 0U, 255U })

#define IMLIB_THRESH_RGB(r_lo, r_hi, g_lo, g_hi, b_lo, b_hi) \
    ((imlib_threshold_t){ (r_lo), (r_hi), (g_lo), (g_hi), (b_lo), (b_hi) })

/* Connected-component blob descriptor */
typedef struct {
    uint16_t x;       /* Bounding box left X                     */
    uint16_t y;       /* Bounding box top Y                      */
    uint16_t w;       /* Bounding box width                      */
    uint16_t h;       /* Bounding box height                     */
    uint16_t cx;      /* Centroid X (integer mean)               */
    uint16_t cy;      /* Centroid Y (integer mean)               */
    uint32_t pixels;  /* Exact foreground pixel count            */
    uint16_t code;    /* Threshold match bitmask (1U << idx)     */
} imlib_blob_t;

/* Per-invocation memory & algorithm telemetry */
typedef struct {
    size_t   fb_alloc_peak_bytes;   /* Peak fb_alloc stack usage during call */
    size_t   fb_alloc_leaked_bytes; /* Bytes still held after cleanup (0=OK) */
    uint32_t runs_processed;        /* Total horizontal RLE runs scanned     */
    uint32_t labels_created;        /* Total provisional labels allocated    */
} imlib_blob_stats_t;

/* Grayscale / luminance histogram summary & Otsu auto-threshold */
typedef struct {
    uint32_t pixels;          /* Total pixels sampled in ROI         */
    uint8_t  min_val;         /* Minimum luminance (0..255)          */
    uint8_t  max_val;         /* Maximum luminance (0..255)          */
    uint8_t  mean;            /* Integer mean luminance              */
    uint8_t  median;          /* 50th percentile luminance           */
    uint8_t  lq;              /* 25th percentile luminance           */
    uint8_t  uq;              /* 75th percentile luminance           */
    uint8_t  otsu_threshold;  /* Optimal Otsu foreground threshold   */
} imlib_statistics_t;

/* Clamp optional ROI to image bounds; returns 0 on valid non-empty ROI, <0 on invalid */
static inline int imlib_clamp_roi(const image_t *img, const imlib_roi_t *roi, imlib_roi_t *out) {
    if (img == NULL || out == NULL || img->w == 0U || img->h == 0U) {
        return IMLIB_ERR_INVALID;
    }
    if (roi == NULL) {
        out->x = 0U;
        out->y = 0U;
        out->w = (uint16_t)img->w;
        out->h = (uint16_t)img->h;
        return IMLIB_OK;
    }
    if (roi->x >= img->w || roi->y >= img->h || roi->w == 0U || roi->h == 0U) {
        return IMLIB_ERR_INVALID;
    }
    uint32_t x1 = (uint32_t)roi->x + (uint32_t)roi->w;
    uint32_t y1 = (uint32_t)roi->y + (uint32_t)roi->h;
    if (x1 > img->w) { x1 = img->w; }
    if (y1 > img->h) { y1 = img->h; }
    out->x = roi->x;
    out->y = roi->y;
    out->w = (uint16_t)(x1 - roi->x);
    out->h = (uint16_t)(y1 - roi->y);
    return IMLIB_OK;
}

/* 128-byte zero-wait-state DTCM RGB565-to-Luma LUT (defined in lib/imlib/stats.c) */
extern uint8_t g_imlib_r_luma_lut[32];
extern uint8_t g_imlib_g_luma_lut[64];
extern uint8_t g_imlib_b_luma_lut[32];

/* Convert RGB565 pixel to 8-bit ITU-R BT.601 luminance via 3 DTCM LUT reads */
static inline uint8_t imlib_rgb565_to_luma(uint16_t px) {
    return (uint8_t)(g_imlib_r_luma_lut[px >> 11] +
                     g_imlib_g_luma_lut[(px >> 5) & 0x3FU] +
                     g_imlib_b_luma_lut[px & 0x1FU]);
}

/* Single-pass RLE + Union-Find threshold segmentation & connected-component
 * blob detector (optional ROI; NULL = full frame). */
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
);

/* Full-frame convenience wrapper */
static inline int imlib_find_blobs(
    const image_t           *img,
    const imlib_threshold_t *thresholds,
    size_t                   num_thresholds,
    uint32_t                 min_pixels,
    uint32_t                 min_area,
    imlib_blob_t            *out_blobs,
    size_t                   max_blobs,
    size_t                  *out_count,
    imlib_blob_stats_t      *out_stats
) {
    return imlib_find_blobs_roi(
        img, thresholds, num_thresholds,
        min_pixels, min_area, NULL,
        out_blobs, max_blobs, out_count, out_stats
    );
}

/* Histogram statistics + Otsu optimal auto-threshold (uses fb_alloc 256-bin scratch) */
int imlib_get_statistics(
    const image_t      *img,
    const imlib_roi_t  *roi,
    imlib_statistics_t *out_stats
);

/* In-place threshold binarization (matched -> white, unmatched -> black) */
int imlib_binary(
    image_t                 *img,
    const imlib_threshold_t *thresholds,
    size_t                   num_thresholds,
    const imlib_roi_t       *roi,
    int                      invert
);

/* 3x3 morphological erosion (is_dilate=0) or dilation (is_dilate=1) via fb_alloc scratch */
int imlib_morph_3x3(
    image_t           *img,
    int                is_dilate,
    const imlib_roi_t *roi
);

/* 3x3 Sobel gradient magnitude edge detector via 3-row sliding buffer */
int imlib_sobel_edges(
    image_t           *img,
    uint8_t            edge_threshold,
    const imlib_roi_t *roi
);

/* SIMD-accelerated grayscale frame difference (|a - b| via USUB8/SEL & USAD8) */
int imlib_frame_diff_gray(
    image_t       *dst_and_a,
    const image_t *b,
    uint32_t      *out_sad
);

/* Drawing primitives (for bounding-box / centroid overlay annotation) */
int imlib_draw_rectangle(
    image_t *img,
    uint16_t x, uint16_t y, uint16_t w, uint16_t h,
    uint16_t color
);

int imlib_draw_cross(
    image_t *img,
    uint16_t cx, uint16_t cy, uint16_t size,
    uint16_t color
);

/* ----------------------------------------------------------------------------
 * OpenMV-Style Extended Algorithms (features.c & pipeline.c)
 * ---------------------------------------------------------------------------- */

typedef struct {
    uint16_t x1;
    uint16_t y1;
    uint16_t x2;
    uint16_t y2;
    uint16_t theta;      /* Line angle in degrees [0..179]              */
    int16_t  rho;        /* Signed perpendicular distance from origin   */
    uint16_t magnitude;  /* Fit confidence / linearity score [0..100]   */
    uint32_t pixels;     /* Foreground pixels contributing to line fit  */
} imlib_line_t;

int imlib_median_3x3(
    image_t           *img,
    const imlib_roi_t *roi
);

int imlib_get_regression(
    const image_t           *img,
    const imlib_threshold_t *thresholds,
    size_t                   num_thresholds,
    const imlib_roi_t       *roi,
    imlib_line_t            *out_line
);

typedef enum {
    IMLIB_MORPH_NONE   = 0,
    IMLIB_MORPH_ERODE  = 1,
    IMLIB_MORPH_DILATE = 2,
    IMLIB_MORPH_OPEN   = 3,
} imlib_morph_op_t;

typedef struct {
    float            lens_k1;
    uint8_t          denoise_3x3;
    imlib_morph_op_t morph_op;
    uint32_t         min_pixels;
    uint32_t         min_area;
} imlib_pipeline_cfg_t;

int imlib_fused_find_blobs(
    const image_t              *img,
    const imlib_threshold_t    *thresholds,
    size_t                      num_thresholds,
    const imlib_roi_t          *roi,
    const imlib_pipeline_cfg_t *cfg,
    imlib_blob_t               *out_blobs,
    size_t                      max_blobs,
    size_t                     *out_count,
    imlib_blob_stats_t         *out_stats
);

#endif /* MINORCV_IMLIB_H */
