#if !defined(TARGET_RENODE)
#error "renode_csi.c must only be compiled when TARGET_RENODE is defined"
#endif

#include "omv_csi.h"
#include "board.h"
#include "dwt_perf.h"
#include "fb_alloc.h"
#include "framebuffer.h"
#include "mem_layout.h"
#include "renode_test_img_qvga.h"

#include <string.h>

/* ============================================================================
 * Renode Virtual Camera Sensor Backend (Production QVGA 320x240 & VGA 640x480)
 *
 * Adaptive OpenMV-style buffering inside AXI SRAM 400 KB pool (_fb_base.._fb_end):
 *   - QQVGA (160x120 RGB565, 37.5 KB) : Triple-buffered (3 slots = 112.5 KB)
 *   - QVGA  (320x240 GRAY,   75   KB) : Triple-buffered (3 slots = 225   KB)
 *   - QVGA  (320x240 RGB565, 150  KB) : Double-buffered (2 slots = 300   KB, 100 KB fb_alloc)
 *   - VGA   (640x480 GRAY,   300  KB) : Single-buffered (1 slot  = 300   KB, 100 KB fb_alloc)
 *
 * Always guarantees >= 64 KB headroom for fb_alloc temporary vision buffers!
 * ============================================================================ */

#define RENODE_CSI_VSYNC_PERIOD_MS  (50U)
#define RENODE_CSI_MIN_FB_ALLOC_B   (64U * 1024U)

static framebuffer_t    s_fb;
static vbuffer_t       *s_active_vbuf    = NULL;
static pixformat_t      s_pixfmt         = PIXFORMAT_INVALID;
static framesize_t      s_framesize      = FRAMESIZE_INVALID;
static uint32_t         s_width          = 0U;
static uint32_t         s_height         = 0U;
static uint32_t         s_buf_count      = 0U;
static volatile uint8_t s_initialized    = 0U;
static volatile uint8_t s_streaming      = 0U;
static volatile uint32_t s_vsync_ms      = 0U;
static volatile uint32_t s_vsync_count   = 0U;
static volatile uint32_t s_dropped_count = 0U;
static volatile uint32_t s_fb_generation = 0U;
static uint32_t          s_last_seq      = 0U;

static inline uint8_t rgb565_to_gray(uint16_t px) {
    uint32_t r = ((uint32_t)(px >> 11) & 0x1FU) << 3;
    uint32_t g = ((uint32_t)(px >> 5)  & 0x3FU) << 2;
    uint32_t b = ((uint32_t)(px >> 0)  & 0x1FU) << 3;
    return (uint8_t)((r * 77U + g * 150U + b * 29U) >> 8);
}

static uint32_t select_buffer_count(uint32_t frame_bytes) {
    size_t pool_size = mem_span(_fb_base, _fb_end);
    uint32_t aligned = (frame_bytes + (FB_BUFFER_ALIGNMENT - 1U)) & ~(FB_BUFFER_ALIGNMENT - 1U);

    for (uint32_t n = FB_MAX_BUFFERS; n >= 1U; --n) {
        size_t needed = (size_t)aligned * (size_t)n;
        if (needed + RENODE_CSI_MIN_FB_ALLOC_B <= pool_size) {
            return n;
        }
    }
    return 0U;
}

static int renode_csi_reconfigure_fb(void) {
    if (s_pixfmt == PIXFORMAT_INVALID || s_framesize == FRAMESIZE_INVALID) {
        return CSI_OK;
    }

    uint32_t bpp = image_bpp(s_pixfmt);
    if (bpp == 0U) {
        return CSI_ERR_UNSUPPORTED;
    }

    uint32_t frame_bytes = s_width * s_height * bpp;
    uint32_t buf_count   = select_buffer_count(frame_bytes);
    if (buf_count == 0U) {
        return CSI_ERR_NOMEM;
    }

    s_streaming   = 0U;
    s_active_vbuf = NULL;
    s_fb_generation++;
    s_last_seq    = 0U;
    s_vsync_ms    = 0U;
    s_buf_count   = 0U;

    framebuffer_deinit(&s_fb);
    if (framebuffer_init(&s_fb, buf_count, frame_bytes) != 0) {
        return CSI_ERR_NOMEM;
    }

    s_buf_count = buf_count;
    s_streaming = 1U;
    return CSI_OK;
}

static const uint16_t *qvga_flash_row(uint32_t y) {
    if (y >= 48U && y <= 95U) {
        return k_qvga_row_blob1;
    }
    if (y >= 128U && y <= 191U) {
        return k_qvga_row_blob2;
    }
    return k_qvga_row_bg;
}

static const uint8_t *vga_flash_row(uint32_t y) {
    if (y >= 96U && y <= 191U) {
        return k_vga_row_blob1;
    }
    if (y >= 256U && y <= 383U) {
        return k_vga_row_blob2;
    }
    return k_vga_row_bg;
}

/* Fill AXI SRAM vbuffer directly from native Flash const scanlines */
static void fill_vbuffer_from_flash(vbuffer_t *vb) {
    const uint32_t w = s_width;
    const uint32_t h = s_height;

    if (s_pixfmt == PIXFORMAT_RGB565) {
        uint16_t *dst = (uint16_t *)vb->data;
        if (w == RENODE_QVGA_W && h == RENODE_QVGA_H) {
            /* Native 320x240 RGB565 fast memcpy row-by-row from Flash .rodata */
            for (uint32_t y = 0U; y < h; ++y) {
                memcpy(&dst[y * w], qvga_flash_row(y), w * sizeof(uint16_t));
            }
        } else {
            for (uint32_t y = 0U; y < h; ++y) {
                const uint16_t *src = qvga_flash_row((y * RENODE_QVGA_H) / h);
                uint16_t *drow = &dst[y * w];
                for (uint32_t x = 0U; x < w; ++x) {
                    drow[x] = src[(x * RENODE_QVGA_W) / w];
                }
            }
        }
        vb->size = w * h * 2U;
    } else if (s_pixfmt == PIXFORMAT_GRAYSCALE) {
        uint8_t *dst = vb->data;
        if (w == RENODE_VGA_W && h == RENODE_VGA_H) {
            /* Native 640x480 VGA grayscale fast memcpy from Flash .rodata */
            for (uint32_t y = 0U; y < h; ++y) {
                memcpy(&dst[y * w], vga_flash_row(y), w);
            }
        } else {
            for (uint32_t y = 0U; y < h; ++y) {
                const uint16_t *src = qvga_flash_row((y * RENODE_QVGA_H) / h);
                uint8_t *drow = &dst[y * w];
                for (uint32_t x = 0U; x < w; ++x) {
                    drow[x] = rgb565_to_gray(src[(x * RENODE_QVGA_W) / w]);
                }
            }
        }
        vb->size = w * h;
    }

    vb->w      = w;
    vb->h      = h;
    vb->pixfmt = s_pixfmt;
}

static void renode_csi_systick_isr(uint32_t tick_ms) {
    (void)tick_ms;

    if (!s_streaming) {
        return;
    }

    if (++s_vsync_ms < RENODE_CSI_VSYNC_PERIOD_MS) {
        return;
    }
    s_vsync_ms = 0U;
    s_vsync_count++;

    vbuffer_t *vb = framebuffer_get_free(&s_fb);
    if (vb == NULL) {
        s_dropped_count++;
        return;
    }

    fill_vbuffer_from_flash(vb);

    if (framebuffer_push(&s_fb, vb) != 0) {
        (void)framebuffer_release(&s_fb, vb);
        s_dropped_count++;
    }
}

int csi_init(void) {
    board_set_systick_callback(NULL);
    s_streaming     = 0U;
    s_active_vbuf   = NULL;
    s_pixfmt        = PIXFORMAT_INVALID;
    s_framesize     = FRAMESIZE_INVALID;
    s_width         = 0U;
    s_height        = 0U;
    s_buf_count     = 0U;
    s_vsync_ms      = 0U;
    s_vsync_count   = 0U;
    s_dropped_count = 0U;
    s_last_seq      = 0U;
    s_fb_generation++;

    framebuffer_deinit(&s_fb);
    fb_alloc_init();

    board_systick_init();
    board_set_systick_callback(renode_csi_systick_isr);

    s_initialized = 1U;
    return CSI_OK;
}

void csi_deinit(void) {
    s_streaming = 0U;
    board_set_systick_callback(NULL);
    s_active_vbuf = NULL;
    s_buf_count   = 0U;
    s_fb_generation++;
    framebuffer_deinit(&s_fb);
    s_initialized = 0U;
}

int csi_set_pixformat(pixformat_t pixfmt) {
    if (!s_initialized) {
        return CSI_ERR_NOT_READY;
    }
    if (pixfmt != PIXFORMAT_RGB565 && pixfmt != PIXFORMAT_GRAYSCALE) {
        return CSI_ERR_UNSUPPORTED;
    }
    pixformat_t prev = s_pixfmt;
    s_pixfmt = pixfmt;
    int rc = renode_csi_reconfigure_fb();
    if (rc != CSI_OK) {
        s_pixfmt = prev;
    }
    return rc;
}

int csi_set_framesize(framesize_t framesize) {
    if (!s_initialized) {
        return CSI_ERR_NOT_READY;
    }
    uint32_t w = 0U, h = 0U;
    if (csi_framesize_dims(framesize, &w, &h) != CSI_OK) {
        return CSI_ERR_INVALID;
    }
    framesize_t prev_fs = s_framesize;
    uint32_t    prev_w  = s_width;
    uint32_t    prev_h  = s_height;
    s_framesize = framesize;
    s_width     = w;
    s_height    = h;
    int rc = renode_csi_reconfigure_fb();
    if (rc != CSI_OK) {
        s_framesize = prev_fs;
        s_width     = prev_w;
        s_height    = prev_h;
    }
    return rc;
}

int csi_snapshot(image_t *img, uint32_t timeout_ms) {
    if (img == NULL) {
        return CSI_ERR_INVALID;
    }
    if (!s_initialized || !s_streaming) {
        return CSI_ERR_NOT_READY;
    }

    if (s_active_vbuf != NULL) {
        (void)framebuffer_release(&s_fb, s_active_vbuf);
        s_active_vbuf = NULL;
    }
    s_fb_generation++;

    uint32_t start_ms = board_millis();
    vbuffer_t *latest = NULL;

    for (;;) {
        vbuffer_t *vb = framebuffer_pop(&s_fb);
        if (vb != NULL) {
            latest = vb;
            while (framebuffer_ready_count(&s_fb) > 0U) {
                vbuffer_t *newer = framebuffer_pop(&s_fb);
                if (newer == NULL) {
                    break;
                }
                (void)framebuffer_release(&s_fb, latest);
                latest = newer;
            }
            break;
        }

        if ((uint32_t)(board_millis() - start_ms) >= timeout_ms) {
            return CSI_ERR_TIMEOUT;
        }

        __asm__ volatile("wfi");
    }

    s_active_vbuf = latest;
    s_last_seq    = latest->seq;
    framebuffer_vbuf_to_image(latest, img);
    return CSI_OK;
}

const char *csi_get_backend_name(void) {
    return "renode-virtual-csi (QVGA/VGA SysTick 50ms VSYNC)";
}

uint32_t csi_get_frame_seq(void) {
    return s_last_seq;
}

uint32_t csi_get_dropped_frames(void) {
    return s_dropped_count;
}

uint32_t csi_get_vsync_count(void) {
    return s_vsync_count;
}

uint32_t csi_get_buffer_count(void) {
    return s_buf_count;
}

uint32_t csi_get_fb_generation(void) {
    return s_fb_generation;
}

int csi_reg_read16(uint16_t reg, uint16_t *out_val) {
    (void)reg;
    if (out_val != NULL) { *out_val = 0U; }
    return CSI_OK;
}

int csi_reg_write(uint16_t reg, uint16_t val, uint8_t bits) {
    (void)reg; (void)val; (void)bits;
    return CSI_OK;
}

int csi_apply_config(void) {
    return CSI_OK;
}

/* Mode B: Zero-Framebuffer Virtual Line-Streaming (supports up to HD 1280x720!) */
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
) {
    (void)timeout_ms;
    if (out_count != NULL) { *out_count = 0U; }
    if (out_stats != NULL) { memset(out_stats, 0, sizeof(*out_stats)); }
    if (!s_initialized) { return CSI_ERR_NOT_READY; }
    if (out_blobs == NULL || max_blobs == 0U || out_count == NULL) {
        return CSI_ERR_INVALID;
    }

    uint32_t w = 0U, h = 0U;
    if (csi_framesize_dims(framesize, &w, &h) != CSI_OK) {
        return CSI_ERR_INVALID;
    }
    uint32_t bpp = image_bpp(pixfmt);
    if (bpp == 0U) {
        return CSI_ERR_UNSUPPORTED;
    }

    const uint32_t strip_lines = ((h % 8U) == 0U) ? 8U : 4U;
    const uint32_t row_bytes   = w * bpp;

    if (fb_alloc_mark() != 0) {
        return CSI_ERR_NOMEM;
    }
    uint8_t *row_buf = (uint8_t *)fb_alloc(row_bytes);
    if (row_buf == NULL) {
        fb_alloc_free_till_mark();
        return CSI_ERR_NOMEM;
    }

    imlib_stream_ctx_t sctx;
    int rc = imlib_stream_begin(&sctx, w, h, pixfmt, thresholds, num_thresholds,
                                color_space, morph_op, min_pixels, min_area);
    if (rc != IMLIB_OK) {
        fb_alloc_free_till_mark();
        if (rc == IMLIB_ERR_NOMEM) {
            return CSI_ERR_NOMEM;
        }
        return (rc == IMLIB_ERR_UNSUPPORTED) ? CSI_ERR_UNSUPPORTED : CSI_ERR_INVALID;
    }

    dwt_init();
    uint32_t cyc_start = dwt_cycles();

    for (uint32_t y = 0U; y < h; ++y) {
        if (pixfmt == PIXFORMAT_RGB565) {
            uint16_t *dst = (uint16_t *)(void *)row_buf;
            if (w == RENODE_QVGA_W && h == RENODE_QVGA_H) {
                memcpy(dst, qvga_flash_row(y), row_bytes);
            } else {
                const uint16_t *src = qvga_flash_row((y * RENODE_QVGA_H) / h);
                for (uint32_t x = 0U; x < w; ++x) {
                    dst[x] = src[(x * RENODE_QVGA_W) / w];
                }
            }
        } else {
            if (w == RENODE_VGA_W && h == RENODE_VGA_H) {
                memcpy(row_buf, vga_flash_row(y), row_bytes);
            } else {
                const uint16_t *src = qvga_flash_row((y * RENODE_QVGA_H) / h);
                for (uint32_t x = 0U; x < w; ++x) {
                    row_buf[x] = rgb565_to_gray(src[(x * RENODE_QVGA_W) / w]);
                }
            }
        }
        imlib_stream_feed_row(&sctx, row_buf, y);
    }

    uint32_t cyc_last_row = dwt_cycles();
    imlib_blob_stats_t bstats;
    rc = imlib_stream_finish(&sctx, out_blobs, max_blobs, out_count, &bstats);
    uint32_t cyc_end = dwt_cycles();

    fb_alloc_free_till_mark();
    s_last_seq++;

    if (out_stats != NULL) {
        out_stats->w               = w;
        out_stats->h               = h;
        out_stats->strip_lines     = strip_lines;
        out_stats->strip_ram_bytes = row_bytes * strip_lines * 2U;
        out_stats->total_us        = dwt_cycles_to_us(cyc_end - cyc_start, board_sysclk_hz());
        out_stats->post_frame_us   = dwt_cycles_to_us(cyc_end - cyc_last_row, board_sysclk_hz());
        out_stats->overruns        = 0U;
        out_stats->labels_overflow = bstats.labels_overflow;
    }

    return (rc == IMLIB_OK) ? CSI_OK : CSI_ERR_INVALID;
}

int csi_set_auto_exposure(int enable, int32_t exposure_us) {
    (void)enable;
    (void)exposure_us;
    return s_initialized ? CSI_OK : CSI_ERR_NOT_READY;
}

int csi_set_auto_gain(int enable, int32_t gain_db) {
    (void)enable;
    (void)gain_db;
    return s_initialized ? CSI_OK : CSI_ERR_NOT_READY;
}

int csi_set_auto_whitebal(int enable) {
    (void)enable;
    return s_initialized ? CSI_OK : CSI_ERR_NOT_READY;
}

int csi_stream_find_peak(
    pixformat_t         pixfmt,
    framesize_t         framesize,
    uint8_t             min_luma,
    csi_peak_t         *out_peak,
    csi_stream_stats_t *out_stats,
    uint32_t            timeout_ms
) {
    (void)timeout_ms;
    if (out_peak != NULL) { memset(out_peak, 0, sizeof(*out_peak)); }
    if (out_stats != NULL) { memset(out_stats, 0, sizeof(*out_stats)); }
    if (!s_initialized) { return CSI_ERR_NOT_READY; }
    if (out_peak == NULL) { return CSI_ERR_INVALID; }

    uint32_t w = 0U, h = 0U;
    if (csi_framesize_dims(framesize, &w, &h) != CSI_OK) { return CSI_ERR_INVALID; }
    uint32_t bpp = image_bpp(pixfmt);
    if (bpp == 0U) { return CSI_ERR_UNSUPPORTED; }

    const uint32_t strip_lines = ((h % 8U) == 0U) ? 8U : 4U;
    uint8_t  best_val = 0U;
    uint16_t best_x   = 0U;
    uint16_t best_y   = 0U;
    uint32_t hits     = 0U;

    dwt_init();
    uint32_t cyc_start = dwt_cycles();

    for (uint32_t y = 0U; y < h; ++y) {
        const uint16_t *src = qvga_flash_row((y * RENODE_QVGA_H) / h);
        for (uint32_t x = 0U; x < w; ++x) {
            uint8_t v = rgb565_to_gray(src[(x * RENODE_QVGA_W) / w]);
            if (v >= min_luma) {
                hits++;
                if (v > best_val) {
                    best_val = v;
                    best_x   = (uint16_t)x;
                    best_y   = (uint16_t)y;
                }
            }
        }
    }

    uint32_t cyc_end = dwt_cycles();
    out_peak->pixels = hits;
    if (hits > 0U && best_val >= min_luma) {
        out_peak->found    = 1U;
        out_peak->peak_x   = best_x;
        out_peak->peak_y   = best_y;
        out_peak->peak_val = best_val;
        out_peak->cx       = (float)best_x;
        out_peak->cy       = (float)best_y;
    }

    if (out_stats != NULL) {
        out_stats->w               = w;
        out_stats->h               = h;
        out_stats->strip_lines     = strip_lines;
        out_stats->strip_ram_bytes = w * bpp * strip_lines * 2U;
        out_stats->total_us        = dwt_cycles_to_us(cyc_end - cyc_start, board_sysclk_hz());
        out_stats->post_frame_us   = 0U;
        out_stats->overruns        = 0U;
        out_stats->labels_overflow = 0U;
    }
    s_last_seq++;
    return CSI_OK;
}
