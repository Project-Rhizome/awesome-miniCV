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

    /* 2. get_statistics + Otsu (80x60 RGB565) */
    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_get_statistics(&rgb80, NULL, &st);
    dt = dwt_cycles() - t0;
    print_bench_row("stats+otsu RGB565 80x60", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    /* 3. binary (80x60 RGB565) */
    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_binary(&rgb80, rgb_th, 2U, NULL, 0);
    dt = dwt_cycles() - t0;
    print_bench_row("binary RGB565 80x60", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    /* 4. morph_3x3 erode (80x60 RGB565) */
    fb_alloc_reset_peak();
    t0 = dwt_cycles();
    (void)imlib_morph_3x3(&rgb80, 0, NULL);
    dt = dwt_cycles() - t0;
    print_bench_row("erode_3x3 RGB565 80x60", dt, fb_alloc_get_peak_used(), fb_alloc_get_used(), sysclk);

    /* 5. sobel_edges (80x60 RGB565) */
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

            /* 7. morph_3x3 dilate (160x120 Grayscale) */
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
