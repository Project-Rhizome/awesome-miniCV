#if !defined(TARGET_RENODE)
#error "renode_csi.c must only be compiled when TARGET_RENODE is defined"
#endif

#include "omv_csi.h"
#include "board.h"
#include "fb_alloc.h"
#include "framebuffer.h"
#include "renode_test_img_80x60.h"

#include <string.h>

/* ============================================================================
 * Renode Virtual Camera Sensor Backend
 *
 * Simulates an asynchronous hardware camera pipeline:
 *   1. SysTick 1 ms interrupt counts down a 50 ms VSYNC period (20 FPS).
 *   2. On each simulated VSYNC, the ISR acquires a free AXI SRAM vbuffer,
 *      copies the Flash const 80x60 RGB565 test pattern (or converts it to
 *      8-bit grayscale), and pushes the buffer into the framebuffer FIFO —
 *      mirroring real STM32H7 DCMI + DMA Frame-Complete ISR behavior.
 *   3. csi_snapshot() releases the previously consumed frame, waits cleanly
 *      with WFI up to timeout_ms, and returns the latest ready frame pointer
 *      zero-copy directly from AXI SRAM.
 * ============================================================================ */

#define RENODE_CSI_VSYNC_PERIOD_MS  (50U)
#define RENODE_CSI_BUFFER_COUNT     (3U) /* Triple buffering: 1 active + 1 ready + 1 ISR capture */

static framebuffer_t    s_fb;
static vbuffer_t       *s_active_vbuf    = NULL;
static pixformat_t      s_pixfmt         = PIXFORMAT_INVALID;
static framesize_t      s_framesize      = FRAMESIZE_INVALID;
static uint32_t         s_width          = 0U;
static uint32_t         s_height         = 0U;
static volatile uint8_t s_initialized    = 0U;
static volatile uint8_t s_streaming      = 0U;
static volatile uint32_t s_vsync_ms      = 0U;
static volatile uint32_t s_vsync_count   = 0U;
static volatile uint32_t s_dropped_count = 0U;
static uint32_t          s_last_seq      = 0U;

static inline uint8_t rgb565_to_gray(uint16_t px) {
    uint32_t r = ((uint32_t)(px >> 11) & 0x1FU) << 3;
    uint32_t g = ((uint32_t)(px >> 5)  & 0x3FU) << 2;
    uint32_t b = ((uint32_t)(px >> 0)  & 0x1FU) << 3;
    return (uint8_t)((r * 77U + g * 150U + b * 29U) >> 8);
}

/* Reconfigure AXI SRAM triple-buffer pool whenever pixformat & framesize are both set */
static int renode_csi_reconfigure_fb(void) {
    if (s_pixfmt == PIXFORMAT_INVALID || s_framesize == FRAMESIZE_INVALID) {
        return CSI_OK;
    }

    uint32_t bpp = image_bpp(s_pixfmt);
    if (bpp == 0U) {
        return CSI_ERR_UNSUPPORTED;
    }

    uint32_t frame_bytes = s_width * s_height * bpp;

    /* Pause ISR producer while reconfiguring framebuffer pool */
    s_streaming   = 0U;
    s_active_vbuf = NULL;
    s_last_seq    = 0U;
    s_vsync_ms    = 0U;

    framebuffer_deinit(&s_fb);
    if (framebuffer_init(&s_fb, RENODE_CSI_BUFFER_COUNT, frame_bytes) != 0) {
        return CSI_ERR_NOMEM;
    }

    s_streaming = 1U;
    return CSI_OK;
}

/* Fill destination AXI SRAM vbuffer from Flash const 80x60 RGB565 test pattern */
static void fill_vbuffer_from_flash(vbuffer_t *vb) {
    uint32_t w = s_width;
    uint32_t h = s_height;

    if (s_pixfmt == PIXFORMAT_RGB565) {
        uint32_t bytes = w * h * 2U;
        if (w == RENODE_TEST_IMG_W && h == RENODE_TEST_IMG_H) {
            memcpy(vb->data, k_renode_test_img_80x60_rgb565, bytes);
        } else {
            uint16_t *dst = (uint16_t *)vb->data;
            for (uint32_t y = 0U; y < h; ++y) {
                uint32_t sy = (y * RENODE_TEST_IMG_H) / h;
                const uint16_t *src_row = &k_renode_test_img_80x60_rgb565[sy * RENODE_TEST_IMG_W];
                for (uint32_t x = 0U; x < w; ++x) {
                    uint32_t sx = (x * RENODE_TEST_IMG_W) / w;
                    dst[y * w + x] = src_row[sx];
                }
            }
        }
        vb->size = bytes;
    } else if (s_pixfmt == PIXFORMAT_GRAYSCALE) {
        uint8_t *dst = vb->data;
        for (uint32_t y = 0U; y < h; ++y) {
            uint32_t sy = (y * RENODE_TEST_IMG_H) / h;
            const uint16_t *src_row = &k_renode_test_img_80x60_rgb565[sy * RENODE_TEST_IMG_W];
            for (uint32_t x = 0U; x < w; ++x) {
                uint32_t sx = (x * RENODE_TEST_IMG_W) / w;
                dst[y * w + x] = rgb565_to_gray(src_row[sx]);
            }
        }
        vb->size = w * h;
    }

    vb->w      = w;
    vb->h      = h;
    vb->pixfmt = s_pixfmt;
}

/* Simulated VSYNC + DMA Frame Complete ISR (invoked from SysTick_Handler every 1 ms) */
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
        /* All vbuffers occupied by consumer/ready queue -> drop frame cleanly */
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
    s_vsync_ms      = 0U;
    s_vsync_count   = 0U;
    s_dropped_count = 0U;
    s_last_seq      = 0U;

    framebuffer_deinit(&s_fb);
    fb_alloc_init();

    /* Start 1 ms SysTick heartbeat and attach virtual VSYNC ISR hook */
    board_systick_init();
    board_set_systick_callback(renode_csi_systick_isr);

    s_initialized = 1U;
    return CSI_OK;
}

void csi_deinit(void) {
    s_streaming = 0U;
    board_set_systick_callback(NULL);
    s_active_vbuf = NULL;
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
    s_pixfmt = pixfmt;
    return renode_csi_reconfigure_fb();
}

int csi_set_framesize(framesize_t framesize) {
    if (!s_initialized) {
        return CSI_ERR_NOT_READY;
    }
    uint32_t w = 0U, h = 0U;
    if (csi_framesize_dims(framesize, &w, &h) != CSI_OK) {
        return CSI_ERR_INVALID;
    }
    s_framesize = framesize;
    s_width     = w;
    s_height    = h;
    return renode_csi_reconfigure_fb();
}

int csi_snapshot(image_t *img, uint32_t timeout_ms) {
    if (img == NULL) {
        return CSI_ERR_INVALID;
    }
    if (!s_initialized || !s_streaming) {
        return CSI_ERR_NOT_READY;
    }

    /* Release the buffer held by the previous snapshot back to ISR producer */
    if (s_active_vbuf != NULL) {
        (void)framebuffer_release(&s_fb, s_active_vbuf);
        s_active_vbuf = NULL;
    }

    uint32_t start_ms = board_millis();
    vbuffer_t *latest = NULL;

    for (;;) {
        vbuffer_t *vb = framebuffer_pop(&s_fb);
        if (vb != NULL) {
            /* Drain any older stale frames so we always return the latest frame zero-copy */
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

        /* Sleep cleanly until next SysTick interrupt */
        __asm__ volatile("wfi");
    }

    s_active_vbuf = latest;
    s_last_seq    = latest->seq;

    /* Zero-copy: img->data points straight to the AXI SRAM vbuffer */
    framebuffer_vbuf_to_image(latest, img);
    return CSI_OK;
}

const char *csi_get_backend_name(void) {
    return "renode-virtual-csi (SysTick 50ms VSYNC)";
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
