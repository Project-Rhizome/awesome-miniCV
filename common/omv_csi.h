#ifndef MINORCV_OMV_CSI_H
#define MINORCV_OMV_CSI_H

#include "framebuffer.h"
#include "imlib.h"

#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * Cross-Platform Camera Sensor Interface (CSI) Abstraction
 *
 * Upper vision layers depend ONLY on this header and framebuffer.h.
 * Concrete backends are selected at build time via TARGET_BACKEND:
 *   - TARGET_RENODE     -> ports/renode/renode_csi.c  (SysTick VSYNC + Flash test image)
 *   - TARGET_STM32H7_HW -> ports/stm32h7/stm32_csi.c  (DCMI + DMA + SCCB)
 * ============================================================================ */

#define CSI_OK              (0)
#define CSI_ERR_INVALID     (-1)
#define CSI_ERR_TIMEOUT     (-2)
#define CSI_ERR_NOMEM       (-3)
#define CSI_ERR_UNSUPPORTED (-4)
#define CSI_ERR_NOT_READY   (-5)

typedef enum {
    FRAMESIZE_INVALID = 0,
    FRAMESIZE_QQQVGA  = 1, /*   80 x  60 */
    FRAMESIZE_QQVGA   = 2, /*  160 x 120 */
    FRAMESIZE_QVGA    = 3, /*  320 x 240 */
    FRAMESIZE_VGA     = 4, /*  640 x 480 */
    FRAMESIZE_HD      = 5, /* 1280 x 720 (Mode B zero-FB line streaming!) */
    FRAMESIZE_960P    = 6, /* 1280 x 960 (Full MT9M114 array, Mode B zero-FB!) */
} framesize_t;

/* Mode B zero-framebuffer line-streaming telemetry */
typedef struct {
    uint32_t w;
    uint32_t h;
    uint32_t strip_lines;
    uint32_t strip_ram_bytes; /* Total ping-pong DMA strip RAM (2 x strip) */
    uint32_t total_us;        /* End-to-end capture + vision time */
    uint32_t post_frame_us;   /* Latency AFTER last DMA pixel arrived! */
    uint32_t overruns;        /* Strip/DCMI overrun count (0 = lossless) */
    uint32_t labels_overflow; /* New runs dropped due to label cap (0 = lossless) */
} csi_stream_stats_t;

/* Core CSI lifecycle & capture API */
int  csi_init(void);
void csi_deinit(void);
int  csi_set_pixformat(pixformat_t pixfmt);
int  csi_set_framesize(framesize_t framesize);

/* Acquire the latest captured frame zero-copy into `img` (blocks up to timeout_ms).
 * The returned img->data points directly into AXI SRAM framebuffer memory and
 * remains valid until the next csi_snapshot() or csi_deinit() call. */
int  csi_snapshot(image_t *img, uint32_t timeout_ms);

/* Mode B: Zero-framebuffer DCMI line-streaming blob detection.
 * Streams 8-line ping-pong DMA strips (10-20 KB) directly into the 1-cycle DTCM
 * LUT + 32-px bit-packed morph + hardware CTZ RLE engine without ever allocating
 * a full framebuffer. Supports up to VGA RGB565 (614 KB) & HD 720p Gray (921 KB)! */
int csi_stream_find_blobs(
    pixformat_t              pixfmt,
    framesize_t              framesize,
    const imlib_threshold_t *thresholds,
    size_t                   num_thresholds,
    imlib_color_space_t      color_space,
    imlib_morph_op_t         morph_op,
    uint32_t                 min_pixels,
    uint32_t                 min_area,
    imlib_blob_t            *out_blobs,
    size_t                   max_blobs,
    size_t                  *out_count,
    csi_stream_stats_t      *out_stats,
    uint32_t                 timeout_ms
);

/* Mode B zero-framebuffer sub-pixel bright-spot / laser peak result */
typedef struct {
    float    cx;         /* Intensity-weighted 3x3 sub-pixel X centroid */
    float    cy;         /* Intensity-weighted 3x3 sub-pixel Y centroid */
    uint16_t peak_x;     /* Integer peak X */
    uint16_t peak_y;     /* Integer peak Y */
    uint8_t  peak_val;   /* Peak grayscale intensity (0..255) */
    uint8_t  found;      /* 1 if peak_val >= min_luma, else 0 */
    uint32_t pixels;     /* Count of pixels >= min_luma */
} csi_peak_t;

/* Mode B: Zero-framebuffer sub-pixel bright peak / laser centroid tracker.
 * Runs in 20 KB ping-pong DMA strips up to HD 1280x720 grayscale (~9 ms/frame). */
int csi_stream_find_peak(
    pixformat_t         pixfmt,
    framesize_t         framesize,
    uint8_t             min_luma,
    csi_peak_t         *out_peak,
    csi_stream_stats_t *out_stats,
    uint32_t            timeout_ms
);

/* Diagnostics & metadata */
const char *csi_get_backend_name(void);
uint32_t    csi_get_frame_seq(void);
uint32_t    csi_get_dropped_frames(void);
uint32_t    csi_get_vsync_count(void);
uint32_t    csi_get_buffer_count(void);
uint32_t    csi_get_fb_generation(void);

/* Low-level sensor register inspection & live ISP tuning (MT9M114 over I2C1) */
int csi_reg_read16(uint16_t reg, uint16_t *out_val);
int csi_reg_write(uint16_t reg, uint16_t val, uint8_t bits);
int csi_apply_config(void);

/* High-level ISP manual controls for deterministic lighting (laser/line/factory) */
int csi_set_auto_exposure(int enable, int32_t exposure_us);
int csi_set_auto_gain(int enable, int32_t gain_db);
int csi_set_auto_whitebal(int enable);

/* Utility: resolve framesize_t to (width, height) */
static inline int csi_framesize_dims(framesize_t fs, uint32_t *out_w, uint32_t *out_h) {
    uint32_t w = 0U, h = 0U;
    switch (fs) {
        case FRAMESIZE_QQQVGA: w = 80U;  h = 60U;  break;
        case FRAMESIZE_QQVGA:  w = 160U; h = 120U; break;
        case FRAMESIZE_QVGA:   w = 320U;  h = 240U; break;
        case FRAMESIZE_VGA:    w = 640U;  h = 480U; break;
        case FRAMESIZE_HD:     w = 1280U; h = 720U; break;
        case FRAMESIZE_960P:   w = 1280U; h = 960U; break;
        default: return CSI_ERR_INVALID;
    }
    if (out_w != NULL) { *out_w = w; }
    if (out_h != NULL) { *out_h = h; }
    return CSI_OK;
}

#endif /* MINORCV_OMV_CSI_H */
