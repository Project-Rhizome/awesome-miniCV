#ifndef MINORCV_OMV_CSI_H
#define MINORCV_OMV_CSI_H

#include "framebuffer.h"

#include <stdint.h>

/* ============================================================================
 * Cross-Platform Camera Sensor Interface (CSI) Abstraction
 *
 * Upper vision layers depend ONLY on this header and framebuffer.h.
 * Concrete backends are selected at build time via TARGET_BACKEND:
 *   - TARGET_RENODE     -> ports/renode/renode_csi.c  (SysTick VSYNC + Flash test image)
 *   - TARGET_STM32H7_HW -> ports/stm32h7/stm32_csi.c  (DCMI + DMA + SCCB)
 * ============================================================================ */

#define CSI_OK              (0)
#define CSI_ERR_INVALID     (-1)
#define CSI_ERR_TIMEOUT     (-2)
#define CSI_ERR_NOMEM       (-3)
#define CSI_ERR_UNSUPPORTED (-4)
#define CSI_ERR_NOT_READY   (-5)

typedef enum {
    FRAMESIZE_INVALID = 0,
    FRAMESIZE_QQQVGA  = 1, /*  80 x  60 */
    FRAMESIZE_QQVGA   = 2, /* 160 x 120 */
    FRAMESIZE_QVGA    = 3, /* 320 x 240 */
    FRAMESIZE_VGA     = 4, /* 640 x 480 */
} framesize_t;

/* Core CSI lifecycle & capture API */
int  csi_init(void);
void csi_deinit(void);
int  csi_set_pixformat(pixformat_t pixfmt);
int  csi_set_framesize(framesize_t framesize);

/* Acquire the latest captured frame zero-copy into `img` (blocks up to timeout_ms).
 * The returned img->data points directly into AXI SRAM framebuffer memory and
 * remains valid until the next csi_snapshot() or csi_deinit() call. */
int  csi_snapshot(image_t *img, uint32_t timeout_ms);

/* Diagnostics & metadata */
const char *csi_get_backend_name(void);
uint32_t    csi_get_frame_seq(void);
uint32_t    csi_get_dropped_frames(void);
uint32_t    csi_get_vsync_count(void);
uint32_t    csi_get_buffer_count(void);

/* Utility: resolve framesize_t to (width, height) */
static inline int csi_framesize_dims(framesize_t fs, uint32_t *out_w, uint32_t *out_h) {
    uint32_t w = 0U, h = 0U;
    switch (fs) {
        case FRAMESIZE_QQQVGA: w = 80U;  h = 60U;  break;
        case FRAMESIZE_QQVGA:  w = 160U; h = 120U; break;
        case FRAMESIZE_QVGA:   w = 320U; h = 240U; break;
        case FRAMESIZE_VGA:    w = 640U; h = 480U; break;
        default: return CSI_ERR_INVALID;
    }
    if (out_w != NULL) { *out_w = w; }
    if (out_h != NULL) { *out_h = h; }
    return CSI_OK;
}

#endif /* MINORCV_OMV_CSI_H */
