#ifndef MINORCV_IMLIB_DTCM_H
#define MINORCV_IMLIB_DTCM_H

#include "imlib.h"
#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * Shared Zero-Wait-State DTCM Vision Resources (lib/imlib/imlib_dtcm.h)
 *
 * STM32H743 has 128 KB of 64-bit dual-port, 0-wait-state DTCM.
 * By reserving 64 KB for a direct-mapped 16-bit RGB565 -> 8-color LUT and
 * 8 KB for sliding row rings (while still keeping >50 KB for MSP stack):
 *   1. RGB565 multi-threshold classification collapses from 3 loads + 4 shifts
 *      + 2 ANDs (~9 cycles) to a SINGLE `LDRB` (1 cycle/pixel)!
 *   2. Threshold LUT rebuilds are memoized across frames (~40 cycles warm).
 *   3. Row sliding windows in DTCM eliminate AXI SRAM / L1 D-Cache thrashing
 *      and reduce fb_alloc() peak to 0 B for VGA-width filters!
 * ============================================================================ */

#define IMLIB_DTCM_SCRATCH_BYTES   (8192U)
#define IMLIB_DIRECT_MAX_THRESH    (8U)

/* 64 KB direct-mapped RGB565 -> 8-bit class mask LUT in zero-wait DTCM */
extern uint8_t g_imlib_rgb565_lut[65536];

/* 256 B grayscale -> 8-bit class mask LUT in zero-wait DTCM */
extern uint8_t g_imlib_gray_lut[256];

/* 8 KB 32-byte aligned DTCM scratch arena for sliding row rings & bitplanes */
extern uint8_t g_imlib_dtcm_scratch[IMLIB_DTCM_SCRATCH_BYTES];

/* Memoized LUT preparation: returns pointer to DTCM LUT (0 rebuild on hit) */
const uint8_t *imlib_prepare_rgb565_lut8(const imlib_threshold_t *th, size_t n);
const uint8_t *imlib_prepare_rgb565_lab_lut8(const imlib_threshold_t *th, size_t n);
const uint8_t *imlib_prepare_gray_lut8(const imlib_threshold_t *th, size_t n);

/* Invalidate cached LUT signatures (for benchmarking cold vs warm builds) */
void imlib_lut_cache_invalidate(void);

#endif /* MINORCV_IMLIB_DTCM_H */
