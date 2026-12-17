#include "framebuffer.h"
#include "fb_alloc.h"
#include "mem_layout.h"

#include <limits.h>
#include <string.h>

static inline uintptr_t align_up_32_ptr(uintptr_t addr) {
    return (addr + (uintptr_t)(FB_BUFFER_ALIGNMENT - 1U)) & ~(uintptr_t)(FB_BUFFER_ALIGNMENT - 1U);
}

static inline uint32_t align_up_32_u32(uint32_t val) {
    return (val + (FB_BUFFER_ALIGNMENT - 1U)) & ~(uint32_t)(FB_BUFFER_ALIGNMENT - 1U);
}

/* Nesting-safe Cortex-M7 IRQ critical section for ISR/main queue safety */
static inline uint32_t fb_irq_lock(void) {
    uint32_t primask;
    __asm__ volatile(
        "mrs %0, primask\n"
        "cpsid i\n"
        : "=r"(primask)
        :
        : "memory"
    );
    return primask;
}

static inline void fb_irq_unlock(uint32_t primask) {
    __asm__ volatile(
        "msr primask, %0\n"
        :
        : "r"(primask)
        : "memory"
    );
}

static int vbuf_belongs_to_fb(const framebuffer_t *fb, const vbuffer_t *vbuf) {
    if (fb == NULL || vbuf == NULL || !fb->initialized) {
        return 0;
    }
    if (vbuf->index >= fb->buf_count) {
        return 0;
    }
    return (&fb->buffers[vbuf->index] == vbuf) ? 1 : 0;
}

uint32_t image_bpp(pixformat_t pixfmt) {
    switch (pixfmt) {
        case PIXFORMAT_GRAYSCALE:
        case PIXFORMAT_BAYER:
            return 1U;
        case PIXFORMAT_RGB565:
            return 2U;
        default:
            return 0U;
    }
}

int framebuffer_init(framebuffer_t *fb, uint32_t buf_count, uint32_t buf_size) {
    if (fb == NULL || buf_count == 0U || buf_count > FB_MAX_BUFFERS || buf_size == 0U) {
        return -1;
    }

    if (buf_size > (UINT32_MAX - (FB_BUFFER_ALIGNMENT - 1U))) {
        return -2;
    }

    uint32_t slot_size = align_up_32_u32(buf_size);
    if (slot_size > (UINT32_MAX / buf_count)) {
        return -2;
    }

    uint32_t total_bytes = slot_size * buf_count;
    uintptr_t pool_base  = align_up_32_ptr(mem_addr(_fb_base));
    uintptr_t pool_end   = mem_addr(_fb_end) & ~(uintptr_t)(FB_BUFFER_ALIGNMENT - 1U);
    size_t pool_capacity = (pool_end > pool_base) ? (size_t)(pool_end - pool_base) : 0U;

    if ((size_t)total_bytes > pool_capacity) {
        return -3; /* Exceeds total _fb_base .. _fb_end vision pool */
    }

    uintptr_t new_upper = pool_base + (uintptr_t)total_bytes;

    /* Enforce collision boundary with fb_alloc downward stack */
    if (fb_alloc_set_lower_bound(new_upper) != 0) {
        return -4; /* Collides with active fb_alloc allocations */
    }

    memset(fb, 0, sizeof(*fb));
    fb->buf_count   = buf_count;
    fb->slot_size   = slot_size;
    fb->upper_bound = new_upper;

    for (uint32_t i = 0U; i < buf_count; ++i) {
        vbuffer_t *vb = &fb->buffers[i];
        vb->data     = (uint8_t *)(pool_base + ((uintptr_t)i * (uintptr_t)slot_size));
        vb->capacity = slot_size;
        vb->index    = (uint8_t)i;
        vb->state    = VBUF_STATE_FREE;
        vb->pixfmt   = PIXFORMAT_INVALID;

        fb->free_q[i] = (uint8_t)i;
    }

    fb->free_head   = 0U;
    fb->free_tail   = 0U;
    fb->free_count  = (uint8_t)buf_count;
    fb->ready_head  = 0U;
    fb->ready_tail  = 0U;
    fb->ready_count = 0U;
    fb->next_seq    = 0U;
    fb->initialized = 1U;
    return 0;
}

void framebuffer_deinit(framebuffer_t *fb) {
    if (fb == NULL) {
        return;
    }
    uint32_t key = fb_irq_lock();
    memset(fb, 0, sizeof(*fb));
    fb_irq_unlock(key);
    (void)fb_alloc_set_lower_bound(align_up_32_ptr(mem_addr(_fb_base)));
}

vbuffer_t *framebuffer_get_free(framebuffer_t *fb) {
    if (fb == NULL) {
        return NULL;
    }

    uint32_t key = fb_irq_lock();
    if (!fb->initialized || fb->free_count == 0U) {
        fb_irq_unlock(key);
        return NULL;
    }

    uint8_t idx = fb->free_q[fb->free_head];
    fb->free_head = (uint8_t)((fb->free_head + 1U) % fb->buf_count);
    fb->free_count--;

    vbuffer_t *vb = &fb->buffers[idx];
    vb->state  = VBUF_STATE_WRITING;
    vb->w      = 0U;
    vb->h      = 0U;
    vb->pixfmt = PIXFORMAT_INVALID;
    vb->size   = 0U;

    fb_irq_unlock(key);
    return vb;
}

int framebuffer_push(framebuffer_t *fb, vbuffer_t *vbuf) {
    uint32_t key = fb_irq_lock();
    if (!vbuf_belongs_to_fb(fb, vbuf)) {
        fb_irq_unlock(key);
        return -1;
    }
    if (vbuf->state != VBUF_STATE_WRITING) {
        fb_irq_unlock(key);
        return -2;
    }
    if (vbuf->size > vbuf->capacity) {
        fb_irq_unlock(key);
        return -3;
    }
    if (fb->ready_count >= fb->buf_count) {
        fb_irq_unlock(key);
        return -4;
    }

    vbuf->seq   = ++fb->next_seq;
    vbuf->state = VBUF_STATE_READY;

    fb->ready_q[fb->ready_tail] = vbuf->index;
    fb->ready_tail = (uint8_t)((fb->ready_tail + 1U) % fb->buf_count);
    fb->ready_count++;

    fb_irq_unlock(key);
    return 0;
}

vbuffer_t *framebuffer_pop(framebuffer_t *fb) {
    if (fb == NULL) {
        return NULL;
    }

    uint32_t key = fb_irq_lock();
    if (!fb->initialized || fb->ready_count == 0U) {
        fb_irq_unlock(key);
        return NULL;
    }

    uint8_t idx = fb->ready_q[fb->ready_head];
    fb->ready_head = (uint8_t)((fb->ready_head + 1U) % fb->buf_count);
    fb->ready_count--;

    vbuffer_t *vb = &fb->buffers[idx];
    vb->state = VBUF_STATE_READING;

    fb_irq_unlock(key);
    return vb;
}

int framebuffer_release(framebuffer_t *fb, vbuffer_t *vbuf) {
    uint32_t key = fb_irq_lock();
    if (!vbuf_belongs_to_fb(fb, vbuf)) {
        fb_irq_unlock(key);
        return -1;
    }
    if (vbuf->state != VBUF_STATE_READING && vbuf->state != VBUF_STATE_WRITING) {
        fb_irq_unlock(key);
        return -2;
    }
    if (fb->free_count >= fb->buf_count) {
        fb_irq_unlock(key);
        return -3;
    }

    vbuf->state = VBUF_STATE_FREE;
    fb->free_q[fb->free_tail] = vbuf->index;
    fb->free_tail = (uint8_t)((fb->free_tail + 1U) % fb->buf_count);
    fb->free_count++;

    fb_irq_unlock(key);
    return 0;
}

void framebuffer_vbuf_to_image(const vbuffer_t *vbuf, image_t *out_img) {
    if (out_img == NULL) {
        return;
    }
    if (vbuf == NULL) {
        memset(out_img, 0, sizeof(*out_img));
        return;
    }

    out_img->w      = vbuf->w;
    out_img->h      = vbuf->h;
    out_img->pixfmt = vbuf->pixfmt;
    out_img->size   = vbuf->size;
    out_img->data   = vbuf->data;
}

uint32_t framebuffer_free_count(const framebuffer_t *fb) {
    return (fb != NULL && fb->initialized) ? (uint32_t)fb->free_count : 0U;
}

uint32_t framebuffer_ready_count(const framebuffer_t *fb) {
    return (fb != NULL && fb->initialized) ? (uint32_t)fb->ready_count : 0U;
}

uintptr_t framebuffer_get_upper_bound(const framebuffer_t *fb) {
    return (fb != NULL && fb->initialized) ? fb->upper_bound : mem_addr(_fb_base);
}
