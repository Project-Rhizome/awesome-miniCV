#ifndef MINORCV_IMLIB_JPEG_H
#define MINORCV_IMLIB_JPEG_H

#include "framebuffer.h"

#include <stddef.h>
#include <stdint.h>

/* ============================================================================
 * Zero-Malloc ITU-T T.81 Baseline JPEG Encoder (Cortex-M7 Integer AAN FDCT)
 *
 *   - Supports RGB565 (YCbCr 4:2:0) and GRAYSCALE (Y-only 8x8)
 *   - Optional on-the-fly downscale (scale=1 or 2) with zero scratch framebuffer
 *   - Streams directly into caller buffer (e.g., 112 KB .axi_reserved region)
 * ============================================================================ */

#define IMLIB_JPEG_OK            (0)
#define IMLIB_JPEG_ERR_INVALID   (-1)
#define IMLIB_JPEG_ERR_OVERFLOW  (-2)

int imlib_jpeg_encode(
    const image_t *img,
    uint8_t       *out_buf,
    size_t         out_cap,
    uint8_t        quality,
    uint8_t        scale,
    size_t        *out_len
);

#endif /* MINORCV_IMLIB_JPEG_H */
