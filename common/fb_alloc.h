#ifndef MINORCV_FB_ALLOC_H
#define MINORCV_FB_ALLOC_H

#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * OpenMV-Style Downward-Growing Stack Allocator (AXI SRAM _fb_base .. _fb_end)
 *
 * Memory layout inside [_fb_base, _fb_end):
 *
 *   _fb_base (0x24000000)
 *     +---------------------------------------+
 *     | Framebuffer vbuffers (grows UPWARD)   |
 *     +---------------------------------------+ <- lower_bound (FB upper bound)
 *     |           Free shared space           |
 *     +---------------------------------------+ <- fb_alloc stack pointer (SP)
 *     | fb_alloc temporary stack (grows DOWN) |
 *     +---------------------------------------+
 *   _fb_end  (0x24064000)
 *
 * Guarantees:
 *   - Every returned pointer is strictly 32-byte aligned (Cortex-M7 D-Cache line).
 *   - Supports arbitrarily nested marks via fb_alloc_mark() / fb_alloc_free_till_mark().
 *   - Collision with Framebuffer upper bound NEVER silently corrupts memory:
 *     triggers the optional OOM callback and returns NULL.
 * ============================================================================ */

#define FB_ALLOC_ALIGNMENT  (32U)

/* Optional capturable Out-Of-Memory callback */
typedef void (*fb_alloc_oom_cb_t)(size_t requested_bytes, size_t available_bytes);

/* Initialize / reset the fb_alloc stack to _fb_end with lower_bound = _fb_base */
void fb_alloc_init(void);

/* Register (or clear with NULL) a capturable OOM callback */
void fb_alloc_set_oom_callback(fb_alloc_oom_cb_t cb);

/* Update the dynamic lower bound (called by framebuffer when sizing vbuffers).
 * Returns 0 on success, -1 if bound would collide with active fb_alloc blocks. */
int fb_alloc_set_lower_bound(uintptr_t lower_bound);

/* Push a rollback mark onto the stack (supports arbitrary nesting).
 * Returns 0 on success, -1 on OOM (also fires OOM callback). */
int fb_alloc_mark(void);

/* Allocate `size` bytes from top of stack (32-byte aligned).
 * Returns NULL on size==0 or OOM (fires OOM callback on OOM). */
void *fb_alloc(size_t size);

/* Allocate and zero-initialize `size` bytes (32-byte aligned). */
void *fb_alloc0(size_t size);

/* Pop the single most recent non-mark allocation (LIFO). */
void fb_alloc_free(void);

/* Free all allocations back to and including the most recent fb_alloc_mark(). */
void fb_alloc_free_till_mark(void);

/* Maximum payload bytes currently allocatable in a single fb_alloc() call. */
size_t fb_avail(void);

/* Diagnostics / introspection helpers */
uintptr_t fb_alloc_get_sp(void);
uintptr_t fb_alloc_get_lower_bound(void);
uint32_t  fb_alloc_get_oom_count(void);
size_t    fb_alloc_get_used(void);
size_t    fb_alloc_get_peak_used(void);
void      fb_alloc_reset_peak(void);

#endif /* MINORCV_FB_ALLOC_H */
