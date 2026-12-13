#ifndef MINORCV_FRAMEBUFFER_H
#define MINORCV_FRAMEBUFFER_H

#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * OpenMV-Style Multi-Buffered Framebuffer Subsystem (Single / Double / Triple)
 *
 * Buffers are carved UPWARD from _fb_base (AXI SRAM 0x24000000), each aligned
 * to 32 bytes (Cortex-M7 D-Cache line). The resulting upper bound is registered
 * with fb_alloc_set_lower_bound() so downward fb_alloc() allocations can never
 * silently overwrite active camera framebuffers.
 * ============================================================================ */

#define FB_MAX_BUFFERS      (3U)
#define FB_BUFFER_ALIGNMENT (32U)

typedef enum {
    PIXFORMAT_INVALID   = 0,
    PIXFORMAT_BINARY    = 1, /* 1-bit packed binary                */
    PIXFORMAT_GRAYSCALE = 2, /* 8-bit grayscale (1 byte/pixel)     */
    PIXFORMAT_RGB565    = 3, /* 16-bit RGB565 (2 bytes/pixel)      */
    PIXFORMAT_BAYER     = 4, /* 8-bit raw Bayer                    */
    PIXFORMAT_JPEG      = 5, /* Compressed JPEG bitstream          */
} pixformat_t;

typedef struct {
    uint32_t    w;
    uint32_t    h;
    pixformat_t pixfmt;
    uint32_t    size;
    uint8_t    *data;
} image_t;

typedef enum {
    VBUF_STATE_FREE    = 0, /* Available in free queue for producer capture  */
    VBUF_STATE_WRITING = 1, /* Acquired by producer (DMA/CSI) via get_free() */
    VBUF_STATE_READY   = 2, /* Filled & waiting in ready queue for consumer  */
    VBUF_STATE_READING = 3, /* Popped by consumer (vision algorithm)         */
} vbuffer_state_t;

typedef struct {
    uint8_t        *data;
    uint32_t        capacity;
    uint32_t        w;
    uint32_t        h;
    pixformat_t     pixfmt;
    uint32_t        size;
    uint32_t        seq;
    uint8_t         index;
    vbuffer_state_t state;
} vbuffer_t;

typedef struct {
    vbuffer_t buffers[FB_MAX_BUFFERS];
    uint32_t  buf_count;
    uint32_t  slot_size;
    uintptr_t upper_bound;

    /* Producer free queue (FIFO) */
    uint8_t          free_q[FB_MAX_BUFFERS];
    uint8_t          free_head;
    uint8_t          free_tail;
    volatile uint8_t free_count;

    /* Consumer ready queue (FIFO) */
    uint8_t          ready_q[FB_MAX_BUFFERS];
    uint8_t          ready_head;
    uint8_t          ready_tail;
    volatile uint8_t ready_count;

    uint32_t         next_seq;
    volatile uint8_t initialized;
} framebuffer_t;

/* Initialize 1 (single), 2 (double), or 3 (triple) vbuffers from _fb_base.
 * Automatically updates fb_alloc lower bound. Returns 0 on success, <0 on error. */
int framebuffer_init(framebuffer_t *fb, uint32_t buf_count, uint32_t buf_size);

/* Release framebuffer pool and reset fb_alloc lower bound back to _fb_base. */
void framebuffer_deinit(framebuffer_t *fb);

/* Producer API: acquire a free buffer to write a new frame (NULL if none free). */
vbuffer_t *framebuffer_get_free(framebuffer_t *fb);

/* Producer API: push a filled buffer into the ready queue (0 on success, <0 on error). */
int framebuffer_push(framebuffer_t *fb, vbuffer_t *vbuf);

/* Consumer API: pop the oldest ready buffer in FIFO order (NULL if queue empty). */
vbuffer_t *framebuffer_pop(framebuffer_t *fb);

/* Consumer API: return a processed buffer back to the free queue (0 on success). */
int framebuffer_release(framebuffer_t *fb, vbuffer_t *vbuf);

/* Convert a vbuffer descriptor into a lightweight image_t view (zero-copy). */
void framebuffer_vbuf_to_image(const vbuffer_t *vbuf, image_t *out_img);

/* Queue & pool introspection */
uint32_t  framebuffer_free_count(const framebuffer_t *fb);
uint32_t  framebuffer_ready_count(const framebuffer_t *fb);
uintptr_t framebuffer_get_upper_bound(const framebuffer_t *fb);
uint32_t  image_bpp(pixformat_t pixfmt);

/* Exact contiguous byte span from pixel (x, y) through (x + w - 1, y + h - 1)
 * inclusive. Guarantees D-Cache maintenance never overshoots past img->data end. */
static inline size_t image_roi_span_bytes(
    uint32_t stride_px, uint32_t w, uint32_t h, uint32_t bpp
) {
    if (w == 0U || h == 0U || bpp == 0U) {
        return 0U;
    }
    return (((size_t)(h - 1U) * (size_t)stride_px) + (size_t)w) * (size_t)bpp;
}

#endif /* MINORCV_FRAMEBUFFER_H */
