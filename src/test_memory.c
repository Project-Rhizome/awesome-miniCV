#include "fb_alloc.h"
#include "framebuffer.h"
#include "mem_layout.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* ============================================================================
 * Step 1 Self-Test Suite: fb_alloc + Multi-Buffered Framebuffer
 * ============================================================================ */

static volatile uint32_t s_oom_hits       = 0U;
static volatile size_t   s_oom_last_req   = 0U;
static volatile size_t   s_oom_last_avail = 0U;

static void test_oom_callback(size_t requested, size_t available) {
    s_oom_hits++;
    s_oom_last_req   = requested;
    s_oom_last_avail = available;
}

static int verify_pattern(const uint8_t *buf, size_t len, uint8_t expected) {
    for (size_t i = 0U; i < len; ++i) {
        if (buf[i] != expected) {
            return 0;
        }
    }
    return 1;
}

/* 1. Normal allocation, single pop, mark rollback, and fb_avail() accounting */
static int test_fb_alloc_basic(void) {
    fb_alloc_init();

    uintptr_t pool_base = mem_addr(_fb_base);
    uintptr_t pool_end  = mem_addr(_fb_end);
    size_t pool_size    = (size_t)(pool_end - pool_base);
    size_t avail_init   = fb_avail();

    if (fb_alloc_get_sp() != pool_end ||
        fb_alloc_get_lower_bound() != pool_base ||
        avail_init != (pool_size - FB_ALLOC_ALIGNMENT)) {
        printf("  [FAIL] basic: init state mismatch (avail=%lu, expected=%lu)\n",
               (unsigned long)avail_init,
               (unsigned long)(pool_size - FB_ALLOC_ALIGNMENT));
        return 0;
    }

    if (fb_alloc_mark() != 0) {
        printf("  [FAIL] basic: fb_alloc_mark() failed\n");
        return 0;
    }

    uint8_t *a = (uint8_t *)fb_alloc(64U);
    uint8_t *b = (uint8_t *)fb_alloc(512U);
    uint8_t *c = (uint8_t *)fb_alloc0(4096U);

    if (a == NULL || b == NULL || c == NULL) {
        printf("  [FAIL] basic: normal fb_alloc returned NULL\n");
        return 0;
    }

    /* Downward growth check: pool_end > a > b > c >= pool_base */
    if (!(mem_addr(a) > mem_addr(b) && mem_addr(b) > mem_addr(c) && mem_addr(c) >= pool_base)) {
        printf("  [FAIL] basic: stack did not grow downward cleanly\n");
        return 0;
    }

    /* fb_alloc0 must zero-initialize */
    if (!verify_pattern(c, 4096U, 0x00U)) {
        printf("  [FAIL] basic: fb_alloc0 buffer not zeroed\n");
        return 0;
    }

    memset(a, 0x12, 64U);
    memset(b, 0x34, 512U);
    memset(c, 0x56, 4096U);

    if (!verify_pattern(a, 64U, 0x12U) ||
        !verify_pattern(b, 512U, 0x34U) ||
        !verify_pattern(c, 4096U, 0x56U)) {
        printf("  [FAIL] basic: adjacent allocations overlapped\n");
        return 0;
    }

    size_t avail_with_abc = fb_avail();
    fb_alloc_free(); /* Pop c */
    size_t avail_after_pop_c = fb_avail();
    if (avail_after_pop_c <= avail_with_abc) {
        printf("  [FAIL] basic: fb_alloc_free() did not reclaim memory\n");
        return 0;
    }

    fb_alloc_free_till_mark();
    if (fb_avail() != avail_init || fb_alloc_get_sp() != pool_end) {
        printf("  [FAIL] basic: rollback did not restore initial avail\n");
        return 0;
    }

    printf("  [OK]   Test 1: Basic alloc/free & fb_avail() (%lu KB pool)\n",
           (unsigned long)(pool_size / 1024U));
    return 1;
}

/* 2. Strict 32-byte D-Cache line alignment for arbitrary odd sizes */
static int test_fb_alloc_alignment(void) {
    static const size_t sizes[] = {
        1U, 3U, 7U, 15U, 17U, 31U, 32U, 33U, 63U, 65U, 127U, 1023U
    };
    const size_t count = sizeof(sizes) / sizeof(sizes[0]);

    fb_alloc_init();
    if (fb_alloc_mark() != 0) {
        return 0;
    }

    for (size_t i = 0U; i < count; ++i) {
        void *p = fb_alloc(sizes[i]);
        if (p == NULL) {
            printf("  [FAIL] align: allocation %lu (%lu B) returned NULL\n",
                   (unsigned long)i, (unsigned long)sizes[i]);
            return 0;
        }
        if ((mem_addr(p) & (FB_ALLOC_ALIGNMENT - 1U)) != 0U) {
            printf("  [FAIL] align: ptr 0x%08lX (size=%lu) not 32-byte aligned\n",
                   (unsigned long)mem_addr(p), (unsigned long)sizes[i]);
            return 0;
        }
    }

    fb_alloc_free_till_mark();
    printf("  [OK]   Test 2: 32-byte D-Cache alignment verified (%lu odd sizes)\n",
           (unsigned long)count);
    return 1;
}

/* 3. Arbitrarily nested mark / rollback (including empty nested mark) */
static int test_fb_alloc_nested_marks(void) {
    fb_alloc_init();
    size_t avail_initial = fb_avail();

    /* Level 1 (outer) */
    if (fb_alloc_mark() != 0) {
        return 0;
    }
    uint8_t *outer_buf = (uint8_t *)fb_alloc(256U);
    if (outer_buf == NULL) {
        return 0;
    }
    memset(outer_buf, 0xA5, 256U);
    size_t avail_after_outer = fb_avail();

    /* Level 2 (middle) */
    if (fb_alloc_mark() != 0) {
        return 0;
    }
    uint8_t *mid_buf1 = (uint8_t *)fb_alloc(1024U);
    uint8_t *mid_buf2 = (uint8_t *)fb_alloc(300U);
    if (mid_buf1 == NULL || mid_buf2 == NULL) {
        return 0;
    }
    memset(mid_buf1, 0x5A, 1024U);
    memset(mid_buf2, 0x3C, 300U);
    size_t avail_after_mid = fb_avail();

    /* Level 3 (inner empty mark: zero allocations inside) */
    if (fb_alloc_mark() != 0) {
        return 0;
    }
    fb_alloc_free_till_mark(); /* Must pop only Level 3 mark */
    if (fb_avail() != avail_after_mid ||
        !verify_pattern(mid_buf1, 1024U, 0x5AU) ||
        !verify_pattern(mid_buf2, 300U, 0x3CU)) {
        printf("  [FAIL] nested: empty inner mark rollback corrupted Level 2\n");
        return 0;
    }

    /* Pop Level 2 -> must restore avail_after_outer and preserve outer_buf */
    fb_alloc_free_till_mark();
    if (fb_avail() != avail_after_outer || !verify_pattern(outer_buf, 256U, 0xA5U)) {
        printf("  [FAIL] nested: Level 2 rollback failed (avail=%lu vs %lu)\n",
               (unsigned long)fb_avail(), (unsigned long)avail_after_outer);
        return 0;
    }

    /* Pop Level 1 -> must restore avail_initial completely */
    fb_alloc_free_till_mark();
    if (fb_avail() != avail_initial) {
        printf("  [FAIL] nested: Level 1 rollback did not restore full pool\n");
        return 0;
    }

    printf("  [OK]   Test 3: Nested mark rollback (3 levels incl. empty mark)\n");
    return 1;
}

/* 4. Deliberate OOM collision against active Framebuffer upper bound */
static int test_fb_alloc_oom_collision(void) {
    fb_alloc_init();
    s_oom_hits       = 0U;
    s_oom_last_req   = 0U;
    s_oom_last_avail = 0U;
    fb_alloc_set_oom_callback(test_oom_callback);

    /* Allocate double-buffered QVGA grayscale (2 x 76,800 B = 153,600 B = 150 KB) */
    framebuffer_t fb;
    const uint32_t frame_bytes = 320U * 240U;
    if (framebuffer_init(&fb, 2U, frame_bytes) != 0) {
        printf("  [FAIL] oom: framebuffer_init(2, 76800) failed\n");
        return 0;
    }

    uintptr_t fb_upper = framebuffer_get_upper_bound(&fb);
    if (fb_alloc_get_lower_bound() != fb_upper) {
        printf("  [FAIL] oom: fb_alloc lower bound not synced with FB upper bound\n");
        framebuffer_deinit(&fb);
        return 0;
    }

    /* Place guard sentinels at very start and very end of top framebuffer slot */
    vbuffer_t *top_slot = &fb.buffers[1];
    top_slot->data[0]                      = 0xDEU;
    top_slot->data[top_slot->capacity - 1] = 0xADU;

    /* Fill right up to the exact boundary */
    if (fb_alloc_mark() != 0) {
        framebuffer_deinit(&fb);
        return 0;
    }
    size_t exact_avail = fb_avail();
    uint8_t *edge_blk  = (uint8_t *)fb_alloc(exact_avail);
    if (edge_blk == NULL ||
        (mem_addr(edge_blk) & (FB_ALLOC_ALIGNMENT - 1U)) != 0U ||
        mem_addr(edge_blk) < fb_upper) {
        printf("  [FAIL] oom: exact boundary allocation failed or crossed FB upper\n");
        framebuffer_deinit(&fb);
        return 0;
    }
    edge_blk[0]               = 0x77U;
    edge_blk[exact_avail - 1] = 0x88U;

    uintptr_t sp_before_oom = fb_alloc_get_sp();

    /* Deliberately trigger OOM by requesting 32 more bytes into FB territory */
    void *oom_ptr1 = fb_alloc(32U);
    if (oom_ptr1 != NULL ||
        s_oom_hits != 1U ||
        fb_alloc_get_oom_count() != 1U ||
        fb_alloc_get_sp() != sp_before_oom) {
        printf("  [FAIL] oom: collision #1 was not caught cleanly\n");
        framebuffer_deinit(&fb);
        return 0;
    }

    /* Confirm framebuffer memory right below lower_bound is completely untouched */
    if (top_slot->data[0] != 0xDEU || top_slot->data[top_slot->capacity - 1] != 0xADU) {
        printf("  [FAIL] oom: framebuffer guard bytes were corrupted!\n");
        framebuffer_deinit(&fb);
        return 0;
    }

    /* Free edge block and try a single oversized allocation exceeding remaining pool */
    fb_alloc_free_till_mark();
    size_t oversized = fb_avail() + 64U;
    void *oom_ptr2   = fb_alloc(oversized);
    if (oom_ptr2 != NULL ||
        s_oom_hits != 2U ||
        s_oom_last_req != oversized ||
        fb_alloc_get_oom_count() != 2U) {
        printf("  [FAIL] oom: oversized request #2 was not caught cleanly\n");
        framebuffer_deinit(&fb);
        return 0;
    }

    fb_alloc_set_oom_callback(NULL);
    framebuffer_deinit(&fb);

    printf("  [OK]   Test 4: OOM collision caught (hits=%lu, FB upper=0x%08lX intact)\n",
           (unsigned long)s_oom_hits, (unsigned long)fb_upper);
    return 1;
}

/* 5. Single / Double / Triple buffering vbuffer push/pop & image_t verification */
static int test_framebuffer_queues(void) {
    fb_alloc_init();

    /* --- 5A. Double buffering full producer/consumer FIFO cycle --- */
    framebuffer_t fb;
    const uint32_t w = 320U, h = 240U, frame_bytes = w * h;
    if (framebuffer_init(&fb, 2U, frame_bytes) != 0) {
        printf("  [FAIL] fb: double-buffer init failed\n");
        return 0;
    }

    /* Check alignment & non-overlap of slots */
    if ((mem_addr(fb.buffers[0].data) & 31U) != 0U ||
        (mem_addr(fb.buffers[1].data) & 31U) != 0U ||
        fb.buffers[0].data == fb.buffers[1].data ||
        framebuffer_free_count(&fb) != 2U ||
        framebuffer_ready_count(&fb) != 0U) {
        printf("  [FAIL] fb: double-buffer slot geometry invalid\n");
        framebuffer_deinit(&fb);
        return 0;
    }

    /* Push frame #1 into slot 0 */
    vbuffer_t *v0 = framebuffer_get_free(&fb);
    if (v0 == NULL) {
        framebuffer_deinit(&fb);
        return 0;
    }
    v0->w      = w;
    v0->h      = h;
    v0->pixfmt = PIXFORMAT_GRAYSCALE;
    v0->size   = frame_bytes;
    v0->data[0]               = 0x11U;
    v0->data[frame_bytes - 1] = 0x1AU;
    if (framebuffer_push(&fb, v0) != 0) {
        framebuffer_deinit(&fb);
        return 0;
    }

    /* Push frame #2 into slot 1 */
    vbuffer_t *v1 = framebuffer_get_free(&fb);
    if (v1 == NULL || v1 == v0) {
        framebuffer_deinit(&fb);
        return 0;
    }
    v1->w      = w;
    v1->h      = h;
    v1->pixfmt = PIXFORMAT_GRAYSCALE;
    v1->size   = frame_bytes;
    v1->data[0]               = 0x22U;
    v1->data[frame_bytes - 1] = 0x2BU;
    if (framebuffer_push(&fb, v1) != 0) {
        framebuffer_deinit(&fb);
        return 0;
    }

    /* Queue now full: 3rd get_free must return NULL */
    if (framebuffer_ready_count(&fb) != 2U ||
        framebuffer_free_count(&fb) != 0U ||
        framebuffer_get_free(&fb) != NULL) {
        printf("  [FAIL] fb: full double-buffer did not block 3rd acquire\n");
        framebuffer_deinit(&fb);
        return 0;
    }

    /* Pop frame #1 (FIFO order) and inspect via image_t */
    vbuffer_t *p0 = framebuffer_pop(&fb);
    image_t img;
    framebuffer_vbuf_to_image(p0, &img);
    if (p0 != v0 || p0->seq != 1U ||
        img.w != w || img.h != h ||
        img.pixfmt != PIXFORMAT_GRAYSCALE ||
        img.size != frame_bytes ||
        img.data != v0->data ||
        img.data[0] != 0x11U || img.data[frame_bytes - 1] != 0x1AU) {
        printf("  [FAIL] fb: pop #1 FIFO or image_t mismatch\n");
        framebuffer_deinit(&fb);
        return 0;
    }

    /* Release slot 0 -> producer immediately acquires recycled slot 0 for frame #3 */
    if (framebuffer_release(&fb, p0) != 0) {
        framebuffer_deinit(&fb);
        return 0;
    }

    vbuffer_t *v2 = framebuffer_get_free(&fb);
    if (v2 != v0) {
        printf("  [FAIL] fb: released slot 0 was not recycled\n");
        framebuffer_deinit(&fb);
        return 0;
    }
    v2->w      = w;
    v2->h      = h;
    v2->pixfmt = PIXFORMAT_GRAYSCALE;
    v2->size   = frame_bytes;
    v2->data[0] = 0x33U;
    if (framebuffer_push(&fb, v2) != 0) {
        framebuffer_deinit(&fb);
        return 0;
    }

    /* Pop frame #2 then frame #3 in strict FIFO order */
    vbuffer_t *p1 = framebuffer_pop(&fb);
    if (p1 != v1 || p1->seq != 2U || p1->data[0] != 0x22U) {
        printf("  [FAIL] fb: pop #2 FIFO mismatch\n");
        framebuffer_deinit(&fb);
        return 0;
    }
    (void)framebuffer_release(&fb, p1);

    vbuffer_t *p2 = framebuffer_pop(&fb);
    if (p2 != v0 || p2->seq != 3U || p2->data[0] != 0x33U) {
        printf("  [FAIL] fb: pop #3 FIFO mismatch\n");
        framebuffer_deinit(&fb);
        return 0;
    }
    (void)framebuffer_release(&fb, p2);

    if (framebuffer_pop(&fb) != NULL ||
        framebuffer_ready_count(&fb) != 0U ||
        framebuffer_free_count(&fb) != 2U) {
        printf("  [FAIL] fb: queue not cleanly empty after draining\n");
        framebuffer_deinit(&fb);
        return 0;
    }
    framebuffer_deinit(&fb);

    /* --- 5B. Single (1) and Triple (3) buffer sanity verification --- */
    const uint32_t counts[2] = { 1U, 3U };
    const uint32_t rgb565_qqvga = 160U * 120U * 2U; /* 38,400 B (x3 = 112.5 KB) */

    for (size_t k = 0U; k < 2U; ++k) {
        uint32_t n = counts[k];
        if (framebuffer_init(&fb, n, rgb565_qqvga) != 0) {
            printf("  [FAIL] fb: %lu-buffer init failed\n", (unsigned long)n);
            return 0;
        }
        for (uint32_t i = 0U; i < n; ++i) {
            vbuffer_t *vb = framebuffer_get_free(&fb);
            if (vb == NULL) {
                framebuffer_deinit(&fb);
                return 0;
            }
            vb->w      = 160U;
            vb->h      = 120U;
            vb->pixfmt = PIXFORMAT_RGB565;
            vb->size   = rgb565_qqvga;
            vb->data[0] = (uint8_t)(0xA0U + i);
            if (framebuffer_push(&fb, vb) != 0) {
                framebuffer_deinit(&fb);
                return 0;
            }
        }
        if (framebuffer_get_free(&fb) != NULL || framebuffer_ready_count(&fb) != n) {
            framebuffer_deinit(&fb);
            return 0;
        }
        for (uint32_t i = 0U; i < n; ++i) {
            vbuffer_t *vb = framebuffer_pop(&fb);
            if (vb == NULL || vb->seq != (i + 1U) || vb->data[0] != (uint8_t)(0xA0U + i)) {
                framebuffer_deinit(&fb);
                return 0;
            }
            (void)framebuffer_release(&fb, vb);
        }
        framebuffer_deinit(&fb);
    }

    if (fb_alloc_get_lower_bound() != mem_addr(_fb_base)) {
        printf("  [FAIL] fb: deinit did not restore fb_alloc lower bound to _fb_base\n");
        return 0;
    }

    printf("  [OK]   Test 5: Single/Double/Triple vbuffer push/pop & image_t OK\n");
    return 1;
}

int test_memory(void) {
    printf("\n=== Step1 Memory & Framebuffer Self-Tests ===\n");
    printf("  Vision pool : _fb_base=0x%08lX .. _fb_end=0x%08lX (%lu KB)\n",
           (unsigned long)mem_addr(_fb_base),
           (unsigned long)mem_addr(_fb_end),
           (unsigned long)(mem_span(_fb_base, _fb_end) / 1024U));

    int ok = 1;
    if (!test_fb_alloc_basic())         { ok = 0; }
    if (!test_fb_alloc_alignment())     { ok = 0; }
    if (!test_fb_alloc_nested_marks())  { ok = 0; }
    if (!test_fb_alloc_oom_collision()) { ok = 0; }
    if (!test_framebuffer_queues())     { ok = 0; }

    if (ok) {
        printf("\n[PASS] Step1 Memory & FB OK\n");
    } else {
        printf("\n[FAIL] Step1 Memory & FB Self-Test Failed!\n");
    }
    return ok;
}
