#ifndef MINORCV_CSI_STREAM_RING_H
#define MINORCV_CSI_STREAM_RING_H

#include <stdint.h>

/* ============================================================================
 * Mode B Double-Buffer (DBM) Strip Notification Ring
 *
 * Physical DMA2 Double-Buffer Mode (DBM) has ONLY 2 hardware strip buffers
 * (index 0 = strip0 / M0AR, index 1 = strip1 / M1AR).
 *
 * Race-free & accurate overrun semantics:
 *   - Consumer MUST call peek() -> invalidate/process strip -> commit().
 *     Keeping `tail` unadvanced while reading guarantees `pending = head - tail`
 *     accurately reflects strips that are either queued OR actively being read.
 *   - Producer (DMA2 TC ISR) calls on_strip_done(finished_idx):
 *     * If `done < total_strips`, DMA hardware has ALREADY switched CT to
 *       `finished_idx ^ 1` and is streaming the next strip into that buffer.
 *       Therefore if `pending >= 1` BEFORE enqueue, that target buffer is
 *       still unconsumed/in-use by the CPU -> TRUE physical DBM overrun!
 *     * If `done >= total_strips` (final strip of frame), ISR immediately stops
 *       DCMI & DMA2, so no further writes occur into `finished_idx ^ 1`.
 *       Thus `pending == 1` is still lossless (penultimate strip being read +
 *       final strip just finished); only `pending >= 2` means an earlier strip
 *       was already clobbered.
 * ============================================================================ */

#define CSI_STREAM_RING_CAP  (4U)
#define CSI_STREAM_RING_MASK (CSI_STREAM_RING_CAP - 1U)

typedef struct {
    volatile uint8_t  buf[CSI_STREAM_RING_CAP];
    volatile uint32_t head;
    volatile uint32_t tail;
    volatile uint32_t strips_done;
    volatile uint32_t total_strips;
    volatile uint32_t overruns;
    volatile uint32_t dropped;
} csi_stream_ring_t;

static inline void csi_stream_ring_init(csi_stream_ring_t *r, uint32_t total_strips) {
    r->head         = 0U;
    r->tail         = 0U;
    r->strips_done  = 0U;
    r->total_strips = total_strips;
    r->overruns     = 0U;
    r->dropped      = 0U;
}

static inline uint32_t csi_stream_ring_pending(const csi_stream_ring_t *r) {
    return (uint32_t)(r->head - r->tail);
}

/* Called from DMA2_Stream1 TC ISR (or deterministic unit test).
 * Returns 1 if this was the final strip of the frame (`strips_done >= total_strips`), else 0. */
static inline int csi_stream_ring_isr_push(csi_stream_ring_t *r, uint8_t finished_idx) {
    uint32_t pending = (uint32_t)(r->head - r->tail);
    uint32_t done    = ++r->strips_done;
    int      is_last = (done >= r->total_strips) ? 1 : 0;

    /* Physical 2-buffer DBM collision check:
     *   - Mid-frame (`!is_last`): DMA already pivoted to `finished_idx ^ 1`, so any
     *     pending >= 1 means the CPU still owns that buffer -> overrun!
     *   - Frame-end (`is_last`): DMA stops immediately, so pending == 1 is lossless;
     *     only pending >= 2 indicates physical overwrite occurred. */
    if ((!is_last && pending >= 1U) || pending >= 2U) {
        r->overruns++;
    }

    if (pending < CSI_STREAM_RING_CAP) {
        r->buf[r->head & CSI_STREAM_RING_MASK] = finished_idx;
        __asm__ volatile("" ::: "memory");
        r->head = r->head + 1U;
    } else {
        r->dropped++;
    }

    return is_last;
}

/* Called by consumer before reading strip buffer. Does NOT advance tail yet! */
static inline int csi_stream_ring_peek(const csi_stream_ring_t *r, uint8_t *out_idx) {
    if (r->tail == r->head) {
        return 0;
    }
    *out_idx = r->buf[r->tail & CSI_STREAM_RING_MASK];
    __asm__ volatile("" ::: "memory");
    return 1;
}

/* Called by consumer ONLY AFTER completely finishing reads from the peeked strip. */
static inline void csi_stream_ring_commit(csi_stream_ring_t *r) {
    __asm__ volatile("" ::: "memory");
    r->tail = r->tail + 1U;
}

#endif /* MINORCV_CSI_STREAM_RING_H */
