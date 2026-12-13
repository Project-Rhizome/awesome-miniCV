#include "board.h"
#include "dwt_perf.h"
#include "fb_alloc.h"
#include "framebuffer.h"
#include "imlib.h"
#include "omv_csi.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#if defined(TARGET_STM32H7_HW)
static void bench_paint_qvga_rgb565(image_t *img) {
    uint16_t *px = (uint16_t *)img->data;
    for (uint32_t i = 0U; i < 320U * 240U; ++i) {
        px[i] = 0x0842U;
    }
    for (uint32_t y = 48U; y < 96U; ++y) {
        for (uint32_t x = 40U; x < 104U; ++x) { px[y * 320U + x] = 0xF800U; }
    }
    for (uint32_t y = 128U; y < 192U; ++y) {
        for (uint32_t x = 200U; x < 280U; ++x) { px[y * 320U + x] = 0x07E0U; }
    }
}

static void bench_paint_vga_gray(image_t *img) {
    memset(img->data, 8, 640U * 480U);
    for (uint32_t y = 96U; y < 192U; ++y) {
        memset(&img->data[y * 640U + 80U], 76, 128U);
    }
    for (uint32_t y = 256U; y < 384U; ++y) {
        memset(&img->data[y * 640U + 400U], 149, 160U);
    }
}
#endif

/* ============================================================================
 * Production-Resolution Quantitative Vision Benchmark (DWT CYCCNT @ 480 MHz)
 *
 * Benchmarks REAL embedded vision workloads:
 *   1) QVGA 320x240 RGB565 (150 KB/frame, double-buffered in AXI SRAM)
 *   2) VGA  640x480 GRAY   (300 KB/frame, single-buffered in AXI SRAM)
 * ============================================================================ */

static void print_bench_row(
    const char *name,
    uint32_t cycles,
    size_t peak_bytes,
    size_t leaked_bytes,
    uint32_t sysclk_hz
) {
    uint32_t us  = dwt_cycles_to_us(cycles, sysclk_hz);
    uint32_t fps = (cycles > 0U) ? (sysclk_hz / cycles) : 0U;
    printf("  %-26s %9lu cyc (%5lu us | %4lu FPS)  fb_peak=%6lu B  leak=%lu B\n",
           name,
           (unsigned long)cycles,
           (unsigned long)us,
           (unsigned long)fps,
           (unsigned long)peak_bytes,
           (unsigned long)leaked_bytes);
}

void run_imlib_benchmarks(void) {
    const uint32_t sysclk = board_sysclk_hz();
    dwt_init();

    printf("\n=== Quantitative DWT CYCCNT Benchmark (QVGA 320x240 & VGA 640x480) ===\n");
    printf("  DWT CYCCNT clock : %lu MHz\n", (unsigned long)(sysclk / 1000000UL));

    image_t qvga_rgb;
#if defined(TARGET_STM32H7_HW)
    /* On real silicon, benchmark directly in AXI SRAM with identical 2-blob scene
     * used for Official OpenMV v4.8.1 comparison (independent of lighting/sensor). */
    framebuffer_t hw_fb;
    if (framebuffer_init(&hw_fb, 2U, 320U * 240U * 2U) != 0) {
        printf("  [WARN] AXI QVGA framebuffer_init failed\n");
        return;
    }
    vbuffer_t *vb_q = framebuffer_get_free(&hw_fb);
    if (vb_q == NULL) {
        framebuffer_deinit(&hw_fb);
        return;
    }
    vb_q->w = 320U; vb_q->h = 240U; vb_q->pixfmt = PIXFORMAT_RGB565; vb_q->size = 320U * 240U * 2U;
    framebuffer_vbuf_to_image(vb_q, &qvga_rgb);
    bench_paint_qvga_rgb565(&qvga_rgb);
#else
    if (csi_init() != CSI_OK ||
        csi_set_pixformat(PIXFORMAT_RGB565) != CSI_OK ||
        csi_set_framesize(FRAMESIZE_QVGA) != CSI_OK) {
        printf("  [WARN] CSI QVGA init failed for benchmark\n");
        return;
    }

    if (csi_snapshot(&qvga_rgb, 500U) != CSI_OK) {
        csi_deinit();
        return;
    }
#endif

    const imlib_threshold_t rgb_th[2] = {
        IMLIB_THRESH_RGB(200U, 255U, 0U, 50U, 0U, 50U),
        IMLIB_THRESH_RGB(0U, 50U, 200U, 255U, 0U, 50U),
    };
    const imlib_threshold_t gray_th[1] = {
        IMLIB_THRESH_GRAY(60U, 255U),
    };
    const imlib_pipeline_cfg_t fused_erode_cfg = {
        .lens_k1 = 0.0f, .denoise_3x3 = 0U, .morph_op = IMLIB_MORPH_ERODE,
        .min_pixels = 16U, .min_area = 16U,
    };

    imlib_blob_t blobs[16];
    size_t count = 0U;
    imlib_blob_stats_t bstats;
    imlib_statistics_t st;
    imlib_line_t line;

    /* ------------------------------------------------------------------------
     * PART A: QVGA 320x240 RGB565 (153,600 B / 150 KB per frame)
     * ------------------------------------------------------------------------ */
    uint32_t t0 = dwt_cycles();
    (void)imlib_find_blobs(&qvga_rgb, rgb_th, 2U, 16U, 16U, blobs, 16U, &count, &bstats);
    uint32_t dt = dwt_cycles() - t0;
    print_bench_row("find_blobs RGB565 320x240", dt, bstats.fb_alloc_peak_bytes, bstats.fb_alloc_leaked_bytes, sysclk);

    t0 = dwt_cycles();
    (void)imlib_fused_find_blobs(&qvga_rgb, rgb_th, 2U, NULL, &fused_erode_cfg, blobs, 16U, &count, &bstats);
    uint32_t dt_fused_qvga = dwt_cycles() - t0;
    print_bench_row("FUSED 1-pass RGB 320x240", dt_fused_qvga, bstats.fb_alloc_peak_bytes, bstats.fb_alloc_leaked_bytes, sysclk);

    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_get_regression(&qvga_rgb, rgb_th, 2U, NULL, &line);
    dt = dwt_cycles() - t0;
    print_bench_row("regression RGB565 320x240", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_get_statistics(&qvga_rgb, NULL, &st);
    dt = dwt_cycles() - t0;
    print_bench_row("stats+otsu RGB565 320x240", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    /* Unfused 3-pass (binary -> erode_3x3 -> find_blobs) on 150 KB QVGA RGB565 */
    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_binary(&qvga_rgb, rgb_th, 2U, NULL, 0);
    uint32_t dt_bin = dwt_cycles() - t0;
    print_bench_row("binary RGB565 320x240", dt_bin, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_morph_3x3(&qvga_rgb, 0, NULL);
    uint32_t dt_erode = dwt_cycles() - t0;
    print_bench_row("erode_3x3 RGB565 320x240", dt_erode, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    const imlib_threshold_t white_th[1] = { IMLIB_THRESH_RGB(200U, 255U, 200U, 255U, 200U, 255U) };
    t0 = dwt_cycles();
    (void)imlib_find_blobs(&qvga_rgb, white_th, 1U, 16U, 16U, blobs, 16U, &count, &bstats);
    uint32_t dt_fb2 = dwt_cycles() - t0;
    uint32_t dt_unfused_qvga = dt_bin + dt_erode + dt_fb2;
    uint32_t qratio = (dt_fused_qvga > 0U) ? ((dt_unfused_qvga * 100U) / dt_fused_qvga) : 0U;
    printf("  >> QVGA 320x240 RGB565   : UNFUSED 3-pass=%lu cyc vs FUSED 1-pass=%lu cyc (%lu.%02lux, 750KB->150KB AXI)\n",
           (unsigned long)dt_unfused_qvga,
           (unsigned long)dt_fused_qvga,
           (unsigned long)(qratio / 100U),
           (unsigned long)(qratio % 100U));

    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_sobel_edges(&qvga_rgb, 80U, NULL);
    dt = dwt_cycles() - t0;
    print_bench_row("sobel_3x3 RGB565 320x240", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    /* ------------------------------------------------------------------------
     * PART B: VGA 640x480 Grayscale (307,200 B / 300 KB per frame!)
     * ------------------------------------------------------------------------ */
#if defined(TARGET_STM32H7_HW)
    framebuffer_deinit(&hw_fb);
    if (framebuffer_init(&hw_fb, 1U, 640U * 480U) == 0) {
        vbuffer_t *vb_v = framebuffer_get_free(&hw_fb);
        if (vb_v != NULL) {
            image_t vga_gray;
            vb_v->w = 640U; vb_v->h = 480U; vb_v->pixfmt = PIXFORMAT_GRAYSCALE; vb_v->size = 640U * 480U;
            framebuffer_vbuf_to_image(vb_v, &vga_gray);
            bench_paint_vga_gray(&vga_gray);
#else
    if (csi_set_pixformat(PIXFORMAT_GRAYSCALE) == CSI_OK &&
        csi_set_framesize(FRAMESIZE_VGA) == CSI_OK) {
        image_t vga_gray;
        if (csi_snapshot(&vga_gray, 500U) == CSI_OK) {
#endif
            t0 = dwt_cycles();
            (void)imlib_find_blobs(&vga_gray, gray_th, 1U, 16U, 16U, blobs, 16U, &count, &bstats);
            dt = dwt_cycles() - t0;
            print_bench_row("find_blobs GRAY 640x480", dt, bstats.fb_alloc_peak_bytes, bstats.fb_alloc_leaked_bytes, sysclk);

            t0 = dwt_cycles();
            (void)imlib_fused_find_blobs(&vga_gray, gray_th, 1U, NULL, &fused_erode_cfg, blobs, 16U, &count, &bstats);
            uint32_t dt_fused_vga = dwt_cycles() - t0;
            print_bench_row("FUSED 1-pass GRY 640x480", dt_fused_vga, bstats.fb_alloc_peak_bytes, bstats.fb_alloc_leaked_bytes, sysclk);

            /* Unfused 3-pass on 300 KB VGA Grayscale */
            t0 = dwt_cycles();
            (void)imlib_binary(&vga_gray, gray_th, 1U, NULL, 0);
            (void)imlib_morph_3x3(&vga_gray, 0, NULL);
            (void)imlib_find_blobs(&vga_gray, gray_th, 1U, 16U, 16U, blobs, 16U, &count, &bstats);
            uint32_t dt_unfused_vga = dwt_cycles() - t0;
            uint32_t vratio = (dt_fused_vga > 0U) ? ((dt_unfused_vga * 100U) / dt_fused_vga) : 0U;
            printf("  >> VGA  640x480 GRAY     : UNFUSED 3-pass=%lu cyc vs FUSED 1-pass=%lu cyc (%lu.%02lux, 1500KB->300KB AXI)\n",
                   (unsigned long)dt_unfused_vga,
                   (unsigned long)dt_fused_vga,
                   (unsigned long)(vratio / 100U),
                   (unsigned long)(vratio % 100U));

            fb_alloc_reset_peak();
            t0 = dwt_cycles();
            (void)imlib_morph_3x3(&vga_gray, 1, NULL);
            dt = dwt_cycles() - t0;
            print_bench_row("dilate_3x3 GRAY 640x480", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

            fb_alloc_reset_peak();
            t0 = dwt_cycles();
            (void)imlib_median_3x3(&vga_gray, NULL);
            dt = dwt_cycles() - t0;
            print_bench_row("median_3x3 GRAY 640x480", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

            fb_alloc_reset_peak();
            t0 = dwt_cycles();
            (void)imlib_sobel_edges(&vga_gray, 80U, NULL);
            dt = dwt_cycles() - t0;
            print_bench_row("sobel_3x3 GRAY 640x480", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);
        }
    }

#if defined(TARGET_STM32H7_HW)
    framebuffer_deinit(&hw_fb);
#else
    csi_deinit();
#endif
}
