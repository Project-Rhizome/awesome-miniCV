#include "fb_alloc.h"
#include "mem_layout.h"

#include <limits.h>
#include <string.h>

/* ============================================================================
 * Internal 32-byte Aligned Stack Node Header
 *
 * Placed immediately BELOW each allocated payload so that:
 *   1. Both the node header and returned payload pointer are 32-byte aligned.
 *   2. Nested marks (including empty nested marks) are self-describing nodes.
 *   3. Magic word guards against stack corruption / invalid free.
 * ============================================================================ */

#define FB_ALLOC_MAGIC      (0xFBA110C5UL)
#define FB_ALLOC_FLAG_MARK  (1UL << 0)

typedef struct {
    uint32_t magic;
    uint32_t total_size; /* Header (32 B) + aligned payload size */
    uint32_t req_size;   /* Original requested size in bytes     */
    uint32_t flags;      /* FB_ALLOC_FLAG_MARK if mark sentinel  */
    uint32_t reserved[4];
} fb_alloc_node_t;

_Static_assert(sizeof(fb_alloc_node_t) == FB_ALLOC_ALIGNMENT,
               "fb_alloc_node_t must be exactly 32 bytes (1 D-Cache line)");

static uint8_t          *s_pool_base   = NULL;
static uint8_t          *s_pool_end    = NULL;
static uint8_t          *s_pointer     = NULL;
static uint8_t          *s_min_pointer = NULL;
static uintptr_t         s_lower_bound = 0U;
static fb_alloc_oom_cb_t s_oom_cb      = NULL;
static uint32_t          s_oom_count   = 0U;
static uint8_t           s_initialized = 0U;

static inline uintptr_t align_up_32(uintptr_t val) {
    return (val + (FB_ALLOC_ALIGNMENT - 1U)) & ~(uintptr_t)(FB_ALLOC_ALIGNMENT - 1U);
}

static inline uintptr_t align_down_32(uintptr_t val) {
    return val & ~(uintptr_t)(FB_ALLOC_ALIGNMENT - 1U);
}

static void trigger_oom(size_t requested) {
    s_oom_count++;
    if (s_oom_cb != NULL) {
        s_oom_cb(requested, fb_avail());
    }
}

void fb_alloc_init(void) {
    uintptr_t base_aligned = align_up_32(mem_addr(_fb_base));
    uintptr_t end_aligned  = align_down_32(mem_addr(_fb_end));

    s_pool_base   = (uint8_t *)base_aligned;
    s_pool_end    = (uint8_t *)end_aligned;
    s_pointer     = s_pool_end;
    s_min_pointer = s_pool_end;
    s_lower_bound = base_aligned;
    s_oom_cb      = NULL;
    s_oom_count   = 0U;
    s_initialized = 1U;
}

void fb_alloc_set_oom_callback(fb_alloc_oom_cb_t cb) {
    if (!s_initialized) {
        fb_alloc_init();
    }
    s_oom_cb = cb;
}

int fb_alloc_set_lower_bound(uintptr_t lower_bound) {
    if (!s_initialized) {
        fb_alloc_init();
    }

    uintptr_t base_addr = (uintptr_t)s_pool_base;
    uintptr_t end_addr  = (uintptr_t)s_pool_end;
    uintptr_t sp_addr   = (uintptr_t)s_pointer;

    if (lower_bound < base_addr) {
        return -1;
    }

    uintptr_t aligned_bound = align_up_32(lower_bound);
    if (aligned_bound < lower_bound || aligned_bound > end_addr || aligned_bound > sp_addr) {
        return -1;
    }

    s_lower_bound = aligned_bound;
    return 0;
}

size_t fb_avail(void) {
    if (!s_initialized) {
        fb_alloc_init();
    }

    uintptr_t sp_addr = (uintptr_t)s_pointer;
    if (sp_addr <= s_lower_bound) {
        return 0U;
    }

    size_t raw_gap = (size_t)(sp_addr - s_lower_bound);
    if (raw_gap <= sizeof(fb_alloc_node_t)) {
        return 0U;
    }

    return (raw_gap - sizeof(fb_alloc_node_t)) & ~(size_t)(FB_ALLOC_ALIGNMENT - 1U);
}

int fb_alloc_mark(void) {
    if (!s_initialized) {
        fb_alloc_init();
    }

    uintptr_t sp_addr = (uintptr_t)s_pointer;
    size_t raw_gap = (sp_addr > s_lower_bound) ? (size_t)(sp_addr - s_lower_bound) : 0U;

    if (raw_gap < sizeof(fb_alloc_node_t)) {
        trigger_oom(sizeof(fb_alloc_node_t));
        return -1;
    }

    s_pointer -= sizeof(fb_alloc_node_t);
    fb_alloc_node_t *node = (fb_alloc_node_t *)s_pointer;
    node->magic       = FB_ALLOC_MAGIC;
    node->total_size  = (uint32_t)sizeof(fb_alloc_node_t);
    node->req_size    = 0U;
    node->flags       = FB_ALLOC_FLAG_MARK;
    node->reserved[0] = 0U;
    node->reserved[1] = 0U;
    node->reserved[2] = 0U;
    node->reserved[3] = 0U;

    if (s_pointer < s_min_pointer) {
        s_min_pointer = s_pointer;
    }
    return 0;
}

void *fb_alloc(size_t size) {
    if (!s_initialized) {
        fb_alloc_init();
    }

    if (size == 0U) {
        return NULL;
    }

    /* Guard against unsigned integer overflow during 32-byte round-up */
    if (size > (SIZE_MAX - (FB_ALLOC_ALIGNMENT - 1U) - sizeof(fb_alloc_node_t))) {
        trigger_oom(size);
        return NULL;
    }

    size_t aligned_size = (size + (FB_ALLOC_ALIGNMENT - 1U)) & ~(size_t)(FB_ALLOC_ALIGNMENT - 1U);
    size_t total_bytes  = aligned_size + sizeof(fb_alloc_node_t);

    uintptr_t sp_addr = (uintptr_t)s_pointer;
    size_t raw_gap = (sp_addr > s_lower_bound) ? (size_t)(sp_addr - s_lower_bound) : 0U;

    if (total_bytes > raw_gap) {
        trigger_oom(size);
        return NULL;
    }

    uint8_t *data_ptr     = s_pointer - aligned_size;
    fb_alloc_node_t *node = (fb_alloc_node_t *)(data_ptr - sizeof(fb_alloc_node_t));

    node->magic       = FB_ALLOC_MAGIC;
    node->total_size  = (uint32_t)total_bytes;
    node->req_size    = (uint32_t)size;
    node->flags       = 0U;
    node->reserved[0] = 0U;
    node->reserved[1] = 0U;
    node->reserved[2] = 0U;
    node->reserved[3] = 0U;

    s_pointer = (uint8_t *)node;
    if (s_pointer < s_min_pointer) {
        s_min_pointer = s_pointer;
    }

    return (void *)data_ptr;
}

void *fb_alloc0(size_t size) {
    void *ptr = fb_alloc(size);
    if (ptr != NULL) {
        memset(ptr, 0, size);
    }
    return ptr;
}

void fb_alloc_free(void) {
    if (!s_initialized || s_pointer >= s_pool_end) {
        return;
    }

    fb_alloc_node_t *node = (fb_alloc_node_t *)s_pointer;
    if (node->magic != FB_ALLOC_MAGIC || (node->flags & FB_ALLOC_FLAG_MARK) != 0U) {
        return;
    }

    size_t step = (size_t)node->total_size;
    if (step < sizeof(fb_alloc_node_t) || step > (size_t)(s_pool_end - s_pointer)) {
        return;
    }

    node->magic = 0U;
    s_pointer += step;
}

void fb_alloc_free_till_mark(void) {
    if (!s_initialized) {
        return;
    }

    while (s_pointer < s_pool_end) {
        fb_alloc_node_t *node = (fb_alloc_node_t *)s_pointer;
        if (node->magic != FB_ALLOC_MAGIC) {
            /* Corruption guard: stop safely without runaway pointer arithmetic */
            break;
        }

        size_t step    = (size_t)node->total_size;
        uint32_t flags = node->flags;
        if (step < sizeof(fb_alloc_node_t) || step > (size_t)(s_pool_end - s_pointer)) {
            break;
        }

        node->magic = 0U;
        s_pointer += step;

        if ((flags & FB_ALLOC_FLAG_MARK) != 0U) {
            break;
        }
    }
}

uintptr_t fb_alloc_get_sp(void) {
    if (!s_initialized) {
        fb_alloc_init();
    }
    return (uintptr_t)s_pointer;
}

uintptr_t fb_alloc_get_lower_bound(void) {
    if (!s_initialized) {
        fb_alloc_init();
    }
    return s_lower_bound;
}

uint32_t fb_alloc_get_oom_count(void) {
    return s_oom_count;
}

size_t fb_alloc_get_used(void) {
    if (!s_initialized || s_pointer >= s_pool_end) {
        return 0U;
    }
    return (size_t)(s_pool_end - s_pointer);
}

size_t fb_alloc_get_peak_used(void) {
    if (!s_initialized || s_min_pointer >= s_pool_end) {
        return 0U;
    }
    return (size_t)(s_pool_end - s_min_pointer);
}

void fb_alloc_reset_peak(void) {
    if (!s_initialized) {
        fb_alloc_init();
    }
    s_min_pointer = s_pointer;
}
