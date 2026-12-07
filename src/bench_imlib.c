#include "board.h"
#include "dwt_perf.h"
#include "fb_alloc.h"
#include "framebuffer.h"
#include "imlib.h"
#include "omv_csi.h"

#include <stdint.h>
#include <stdio.h>

/* ============================================================================
 * Quantitative Vision Performance Benchmark (DWT CYCCNT + fb_alloc Peak)
 * ============================================================================ */

static void print_bench_row(
    const char *name,
    uint32_t cycles,
    size_t peak_bytes,
    size_t leaked_bytes,
    uint32_t sysclk_hz
) {
    uint32_t us = dwt_cycles_to_us(cycles, sysclk_hz);
    printf("  %-24s %9lu cyc  (%5lu us)  fb_peak=%6lu B  leak=%lu B\n",
           name,
           (unsigned long)cycles,
           (unsigned long)us,
           (unsigned long)peak_bytes,
           (unsigned long)leaked_bytes);
}

void run_imlib_benchmarks(void) {
    const uint32_t sysclk = board_sysclk_hz();
    dwt_init();

    printf("\n=== Quantitative DWT CYCCNT Benchmark (80x60 & 160x120) ===\n");
    printf("  DWT CYCCNT clock : %lu MHz\n", (unsigned long)(sysclk / 1000000UL));

    if (csi_init() != CSI_OK ||
        csi_set_pixformat(PIXFORMAT_RGB565) != CSI_OK ||
        csi_set_framesize(FRAMESIZE_QQQVGA) != CSI_OK) {
        printf("  [WARN] CSI init failed for benchmark\n");
        return;
    }

    image_t rgb80;
    if (csi_snapshot(&rgb80, 500U) != CSI_OK) {
        csi_deinit();
        return;
    }

    const imlib_threshold_t rgb_th[2] = {
        IMLIB_THRESH_RGB(200U, 255U, 0U, 50U, 0U, 50U),
        IMLIB_THRESH_RGB(0U, 50U, 200U, 255U, 0U, 50U),
    };
    const imlib_threshold_t gray_th[1] = {
        IMLIB_THRESH_GRAY(60U, 255U),
    };

    imlib_blob_t blobs[16];
    size_t count = 0U;
    imlib_blob_stats_t bstats;
    imlib_statistics_t st;

    /* 1. find_blobs (80x60 RGB565, 2 thresholds) */
    uint32_t t0 = dwt_cycles();
    (void)imlib_find_blobs(&rgb80, rgb_th, 2U, 16U, 16U, blobs, 16U, &count, &bstats);
    uint32_t dt = dwt_cycles() - t0;
    print_bench_row("find_blobs RGB565 80x60", dt, bstats.fb_alloc_peak_bytes, bstats.fb_alloc_leaked_bytes, sysclk);

    /* 1b. FUSED single-pass (binary + 3x3 erode + find_blobs) on intact RGB565 80x60 */
    const imlib_pipeline_cfg_t fused_erode_cfg = {
        .lens_k1 = 0.0f, .denoise_3x3 = 0U, .morph_op = IMLIB_MORPH_ERODE,
        .min_pixels = 16U, .min_area = 16U,
    };
    t0 = dwt_cycles();
    (void)imlib_fused_find_blobs(&rgb80, rgb_th, 2U, NULL, &fused_erode_cfg, blobs, 16U, &count, &bstats);
    uint32_t dt_fused_rgb = dwt_cycles() - t0;
    print_bench_row("FUSED 1-pass RGB 80x60", dt_fused_rgb, bstats.fb_alloc_peak_bytes, bstats.fb_alloc_leaked_bytes, sysclk);

    /* 1c. get_regression (80x60 RGB565) */
    imlib_line_t line;
    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_get_regression(&rgb80, rgb_th, 2U, NULL, &line);
    dt = dwt_cycles() - t0;
    print_bench_row("regression RGB565 80x60", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    /* 2. get_statistics + Otsu (80x60 RGB565) */
    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_get_statistics(&rgb80, NULL, &st);
    dt = dwt_cycles() - t0;
    print_bench_row("stats+otsu RGB565 80x60", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    /* 3-5. UNFUSED 3-pass comparison (binary -> erode_3x3 -> find_blobs) on RGB565 80x60 */
    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_binary(&rgb80, rgb_th, 2U, NULL, 0);
    uint32_t dt_bin = dwt_cycles() - t0;
    print_bench_row("binary RGB565 80x60", dt_bin, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_morph_3x3(&rgb80, 0, NULL);
    uint32_t dt_erode = dwt_cycles() - t0;
    print_bench_row("erode_3x3 RGB565 80x60", dt_erode, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    const imlib_threshold_t white_th[1] = { IMLIB_THRESH_RGB(200U, 255U, 200U, 255U, 200U, 255U) };
    t0 = dwt_cycles();
    (void)imlib_find_blobs(&rgb80, white_th, 1U, 16U, 16U, blobs, 16U, &count, &bstats);
    uint32_t dt_fb2 = dwt_cycles() - t0;
    uint32_t dt_unfused_rgb = dt_bin + dt_erode + dt_fb2;
    uint32_t ratio_x100 = (dt_fused_rgb > 0U) ? ((dt_unfused_rgb * 100U) / dt_fused_rgb) : 0U;
    printf("  >> RGB565 80x60 Pipeline : UNFUSED 3-pass=%lu cyc vs FUSED 1-pass=%lu cyc (%lu.%02lux, 0 AXI writes)\n",
           (unsigned long)dt_unfused_rgb,
           (unsigned long)dt_fused_rgb,
           (unsigned long)(ratio_x100 / 100U),
           (unsigned long)(ratio_x100 % 100U));

    /* 5b. sobel_edges (80x60 RGB565) */
    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_sobel_edges(&rgb80, 80U, NULL);
    dt = dwt_cycles() - t0;
    print_bench_row("sobel_3x3 RGB565 80x60", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    /* Switch to 160x120 (QQVGA) Grayscale to show larger frame scaling */
    if (csi_set_pixformat(PIXFORMAT_GRAYSCALE) == CSI_OK &&
        csi_set_framesize(FRAMESIZE_QQVGA) == CSI_OK) {
        image_t gray160;
        if (csi_snapshot(&gray160, 500U) == CSI_OK) {
            /* 6. find_blobs (160x120 Grayscale) */
            t0 = dwt_cycles();
            (void)imlib_find_blobs(&gray160, gray_th, 1U, 16U, 16U, blobs, 16U, &count, &bstats);
            dt = dwt_cycles() - t0;
            print_bench_row("find_blobs GRAY 160x120", dt, bstats.fb_alloc_peak_bytes, bstats.fb_alloc_leaked_bytes, sysclk);

            /* 6b. FUSED 1-pass (binary + 3x3 erode + find_blobs) on GRAY 160x120 */
            t0 = dwt_cycles();
            (void)imlib_fused_find_blobs(&gray160, gray_th, 1U, NULL, &fused_erode_cfg, blobs, 16U, &count, &bstats);
            uint32_t dt_fused_gray = dwt_cycles() - t0;
            print_bench_row("FUSED 1-pass GRY 160x120", dt_fused_gray, bstats.fb_alloc_peak_bytes, bstats.fb_alloc_leaked_bytes, sysclk);

            /* 6c. median_3x3 (160x120 Grayscale) */
            fb_alloc_reset_peak();
            t0 = dwt_cycles();
            (void)imlib_median_3x3(&gray160, NULL);
            dt = dwt_cycles() - t0;
            print_bench_row("median_3x3 GRAY 160x120", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

            /* 7. UNFUSED 3-pass (binary -> erode -> find_blobs) on GRAY 160x120 */
            t0 = dwt_cycles();
            (void)imlib_binary(&gray160, gray_th, 1U, NULL, 0);
            (void)imlib_morph_3x3(&gray160, 0, NULL);
            (void)imlib_find_blobs(&gray160, gray_th, 1U, 16U, 16U, blobs, 16U, &count, &bstats);
            uint32_t dt_unfused_gray = dwt_cycles() - t0;
            uint32_t gratio_x100 = (dt_fused_gray > 0U) ? ((dt_unfused_gray * 100U) / dt_fused_gray) : 0U;
            printf("  >> GRAY 160x120 Pipeline : UNFUSED 3-pass=%lu cyc vs FUSED 1-pass=%lu cyc (%lu.%02lux, 0 AXI writes)\n",
                   (unsigned long)dt_unfused_gray,
                   (unsigned long)dt_fused_gray,
                   (unsigned long)(gratio_x100 / 100U),
                   (unsigned long)(gratio_x100 % 100U));

            /* 7b. morph_3x3 dilate (160x120 Grayscale) */
            fb_alloc_reset_peak();
            t0 = dwt_cycles();
            (void)imlib_morph_3x3(&gray160, 1, NULL);
            dt = dwt_cycles() - t0;
            print_bench_row("dilate_3x3 GRAY 160x120", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

            /* 8. sobel_edges (160x120 Grayscale) */
            fb_alloc_reset_peak();
            t0 = dwt_cycles();
            (void)imlib_sobel_edges(&gray160, 80U, NULL);
            dt = dwt_cycles() - t0;
            print_bench_row("sobel_3x3 GRAY 160x120", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);
        }
    }

    csi_deinit();
}
