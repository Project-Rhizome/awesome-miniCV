#if !defined(TARGET_STM32H7_HW)
#error "stm32_csi.c must only be compiled when TARGET_STM32H7_HW is defined"
#endif

#include "omv_csi.h"
#include "cortex_m7_cache.h"

#include <stddef.h>

/* ============================================================================
 * STM32H743 Real Hardware CSI Backend (Skeleton — Step 4 Bring-up)
 *
 * TODO (Step 4 - Real STM32H743 Hardware Migration):
 *   1. Configure camera XCLK output (MCO1 or TIMx PWM @ 12-24 MHz).
 *   2. Initialize I2C/SCCB bus and probe sensor ID (OV2640 / OV5640 / OV7725).
 *   3. Configure DCMI peripheral + DMA2 Stream1 double/triple-buffer transfer
 *      directly into AXI SRAM vbuffers allocated via framebuffer_init().
 *   4. In DCMI_IRQHandler / DMA Frame-Complete ISR:
 *      - Push completed vbuffer into framebuffer FIFO (framebuffer_push()).
 *      - Switch DMA target address to next framebuffer_get_free() slot.
 *   5. In csi_snapshot():
 *      - Pop latest ready vbuffer zero-copy.
 *      - Execute SCB_InvalidateDCache_by_Addr() on 32-byte aligned buffer
 *        before returning image_t to CPU vision algorithms.
 * ============================================================================ */

static pixformat_t s_pixfmt    = PIXFORMAT_INVALID;
static framesize_t s_framesize = FRAMESIZE_INVALID;

int csi_init(void) {
    /* TODO: Enable DCMI/DMA/I2C/GPIO clocks, generate XCLK, probe camera over SCCB */
    s_pixfmt    = PIXFORMAT_INVALID;
    s_framesize = FRAMESIZE_INVALID;
    return CSI_OK;
}

void csi_deinit(void) {
    /* TODO: Stop DCMI capture, disable DMA stream, release framebuffer pool */
}

int csi_set_pixformat(pixformat_t pixfmt) {
    if (pixfmt == PIXFORMAT_INVALID) {
        return CSI_ERR_INVALID;
    }
    /* TODO: Program sensor pixel format registers over SCCB and reconfigure framebuffer */
    s_pixfmt = pixfmt;
    return CSI_OK;
}

int csi_set_framesize(framesize_t framesize) {
    uint32_t w = 0U, h = 0U;
    if (csi_framesize_dims(framesize, &w, &h) != CSI_OK) {
        return CSI_ERR_INVALID;
    }
    /* TODO: Program sensor resolution/window registers over SCCB and reconfigure DMA/FB */
    s_framesize = framesize;
    return CSI_OK;
}

int csi_snapshot(image_t *img, uint32_t timeout_ms) {
    (void)img;
    (void)timeout_ms;
    /* TODO: Pop ready vbuffer from DCMI/DMA FIFO, invalidate D-Cache, return zero-copy */
    return CSI_ERR_UNSUPPORTED;
}

const char *csi_get_backend_name(void) {
    return "stm32h7-dcmi-csi (skeleton)";
}

uint32_t csi_get_frame_seq(void) {
    return 0U;
}

uint32_t csi_get_dropped_frames(void) {
    return 0U;
}

uint32_t csi_get_vsync_count(void) {
    return 0U;
}

uint32_t csi_get_buffer_count(void) {
    return 0U;
}
