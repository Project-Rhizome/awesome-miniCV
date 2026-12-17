#include "csi_stream_ring.h"
#include "fb_alloc.h"
#include "imlib.h"
#include "mem_layout.h"
#include "minorcv_proto.h"
#include "omv_csi.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* ============================================================================
 * Step 3 End-to-End Test (Native QVGA 320x240 = 150 KB RGB565 / 75 KB GRAY):
 *   Virtual CSI Capture -> Pure C imlib_find_blobs() -> Protocol UART Frame
 * ============================================================================ */

static int assert_expected_qvga_blobs(
    const imlib_blob_t *blobs,
    size_t count,
    uint16_t expected_code0,
    uint16_t expected_code1
) {
    if (count != 2U) {
        printf("  [FAIL] Expected 2 blobs, got %lu\n", (unsigned long)count);
        return 0;
    }

    /* Preset QVGA Blob #1: x=[40..103], y=[48..95] -> (40, 48, 64, 48), 3072 px */
    int b0_ok = (blobs[0].x == 40U) && (blobs[0].y == 48U) &&
                (blobs[0].w == 64U) && (blobs[0].h == 48U) &&
                (blobs[0].pixels == 3072U) && (blobs[0].code == expected_code0);

    /* Preset QVGA Blob #2: x=[200..279], y=[128..191] -> (200, 128, 80, 64), 5120 px */
    int b1_ok = (blobs[1].x == 200U) && (blobs[1].y == 128U) &&
                (blobs[1].w == 80U)  && (blobs[1].h == 64U) &&
                (blobs[1].pixels == 5120U) && (blobs[1].code == expected_code1);

    if (!b0_ok || !b1_ok) {
        printf("  [FAIL] QVGA blob coordinates/pixels mismatch!\n");
        return 0;
    }
    return 1;
}

static void print_blobs_and_stats(
    const char *label,
    const imlib_blob_t *blobs,
    size_t count,
    const imlib_blob_stats_t *st
) {
    printf("  [%s] fb_alloc peak=%lu B, leaked=%lu B (used_now=%lu B), runs=%lu, labels=%lu\n",
           label,
           (unsigned long)st->fb_alloc_peak_bytes,
           (unsigned long)st->fb_alloc_leaked_bytes,
           (unsigned long)fb_alloc_get_used(),
           (unsigned long)st->runs_processed,
           (unsigned long)st->labels_created);

    for (size_t i = 0U; i < count; ++i) {
        printf("    Blob #%lu: (x=%u, y=%u, w=%u, h=%u) center=(%u,%u) pixels=%lu code=0x%02X\n",
               (unsigned long)i,
               (unsigned)blobs[i].x,
               (unsigned)blobs[i].y,
               (unsigned)blobs[i].w,
               (unsigned)blobs[i].h,
               (unsigned)blobs[i].cx,
               (unsigned)blobs[i].cy,
               (unsigned long)blobs[i].pixels,
               (unsigned)blobs[i].code);
    }
}

int run_step3_imlib_and_protocol_test(void) {
    printf("\n=== Step3 Pure C imlib & Protocol Verification (QVGA 320x240) ===\n");

    if (csi_init() != CSI_OK ||
        csi_set_pixformat(PIXFORMAT_RGB565) != CSI_OK ||
        csi_set_framesize(FRAMESIZE_QVGA) != CSI_OK) {
        printf("  [FAIL] CSI QVGA setup failed for Step 3\n");
        return 0;
    }

    int ok = 1;

    /* 1. QVGA RGB565 (150 KB) multi-threshold blob detection */
    image_t rgb_img;
    if (csi_snapshot(&rgb_img, 500U) != CSI_OK) {
        printf("  [FAIL] QVGA RGB565 csi_snapshot() failed\n");
        csi_deinit();
        return 0;
    }
    uint32_t rgb_seq = csi_get_frame_seq();

    const imlib_threshold_t rgb_thresholds[2] = {
        IMLIB_THRESH_RGB(200U, 255U, 0U, 50U, 0U, 50U),
        IMLIB_THRESH_RGB(0U, 50U, 200U, 255U, 0U, 50U),
    };

    imlib_blob_t rgb_blobs[8];
    size_t rgb_count = 0U;
    imlib_blob_stats_t rgb_stats;

    int rc = imlib_find_blobs(
        &rgb_img, rgb_thresholds, 2U,
        16U, 16U,
        rgb_blobs, 8U, &rgb_count, &rgb_stats
    );
    print_blobs_and_stats("QVGA RGB565", rgb_blobs, rgb_count, &rgb_stats);

    if (rc != IMLIB_OK ||
        rgb_stats.fb_alloc_peak_bytes == 0U ||
        rgb_stats.fb_alloc_leaked_bytes != 0U ||
        fb_alloc_get_used() != 0U ||
        !assert_expected_qvga_blobs(rgb_blobs, rgb_count, 0x01U, 0x02U)) {
        ok = 0;
    }

    /* 2. QVGA Grayscale (75 KB) threshold blob detection */
    if (csi_set_pixformat(PIXFORMAT_GRAYSCALE) != CSI_OK) {
        printf("  [FAIL] Switching CSI to QVGA GRAYSCALE failed\n");
        csi_deinit();
        return 0;
    }

    image_t gray_img;
    if (csi_snapshot(&gray_img, 500U) != CSI_OK) {
        printf("  [FAIL] QVGA GRAYSCALE csi_snapshot() failed\n");
        csi_deinit();
        return 0;
    }

    const imlib_threshold_t gray_thresholds[1] = {
        IMLIB_THRESH_GRAY(60U, 255U),
    };

    imlib_blob_t gray_blobs[8];
    size_t gray_count = 0U;
    imlib_blob_stats_t gray_stats;

    rc = imlib_find_blobs(
        &gray_img, gray_thresholds, 1U,
        16U, 16U,
        gray_blobs, 8U, &gray_count, &gray_stats
    );
    print_blobs_and_stats("QVGA GRAY", gray_blobs, gray_count, &gray_stats);

    if (rc != IMLIB_OK ||
        gray_stats.fb_alloc_peak_bytes == 0U ||
        gray_stats.fb_alloc_leaked_bytes != 0U ||
        fb_alloc_get_used() != 0U ||
        !assert_expected_qvga_blobs(gray_blobs, gray_count, 0x01U, 0x01U)) {
        ok = 0;
    }

    csi_deinit();

    /* 3. Pack QVGA RGB565 blob results into binary protocol frame & send via UART */
    const uint8_t *wire_buf = NULL;
    printf("  [PROTO] Emitting raw binary frame over USART1 (0xAA55 + CMD + LEN + Payload + CRC16):\n");
    int frame_len = proto_uart_send_blobs(
        rgb_seq,
        (uint16_t)rgb_img.w,
        (uint16_t)rgb_img.h,
        rgb_blobs,
        (uint8_t)rgb_count,
        &wire_buf
    );
    printf("\n");

    if (frame_len <= 0 || wire_buf == NULL) {
        printf("  [FAIL] proto_uart_send_blobs() failed (rc=%d)\n", frame_len);
        ok = 0;
    } else {
        uintptr_t tx_addr = mem_addr(wire_buf);
        int tx_in_d2 = (tx_addr >= mem_addr(__d2_dma_start__)) &&
                       ((tx_addr + (size_t)frame_len) <= mem_addr(__d2_dma_end__));

        printf("  [PROTO] TX buf=0x%08lX (in D2_DMA: %s), len=%d B, hex:",
               (unsigned long)tx_addr, tx_in_d2 ? "YES" : "NO", frame_len);
        for (int i = 0; i < frame_len; ++i) {
            if ((i % 16) == 0) {
                printf("\n    ");
            }
            printf("%02X ", (unsigned)wire_buf[i]);
        }
        printf("\n");

        uint8_t dec_cmd = 0U;
        const uint8_t *dec_payload = NULL;
        uint16_t dec_plen = 0U;
        int vrc = proto_verify_frame(wire_buf, (size_t)frame_len,
                                     &dec_cmd, &dec_payload, &dec_plen);

        uint32_t dec_seq = 0U;
        uint16_t dec_w = 0U, dec_h = 0U;
        uint8_t dec_cnt = 0U;
        imlib_blob_t dec_blobs[8];
        int urc = (vrc == PROTO_OK)
            ? proto_unpack_blobs(dec_payload, dec_plen,
                                 &dec_seq, &dec_w, &dec_h,
                                 dec_blobs, 8U, &dec_cnt)
            : vrc;

        uint8_t corrupted[PROTO_MAX_FRAME_SIZE];
        memcpy(corrupted, wire_buf, (size_t)frame_len);
        corrupted[PROTO_HEADER_SIZE] ^= 0x01U;
        int crc_reject_rc = proto_verify_frame(corrupted, (size_t)frame_len,
                                               NULL, NULL, NULL);

        int proto_ok = tx_in_d2 &&
                       (vrc == PROTO_OK) &&
                       (urc == PROTO_OK) &&
                       (dec_cmd == PROTO_CMD_BLOB_REPORT) &&
                       (dec_seq == rgb_seq) &&
                       (dec_w == 320U) && (dec_h == 240U) &&
                       assert_expected_qvga_blobs(dec_blobs, dec_cnt, 0x01U, 0x02U) &&
                       (crc_reject_rc == PROTO_ERR_BAD_CRC);

        printf("  [PROTO] CRC16 verify=%s, unpack=%s, corruption_reject=%s\n",
               (vrc == PROTO_OK) ? "OK" : "ERR",
               (urc == PROTO_OK) ? "OK" : "ERR",
               (crc_reject_rc == PROTO_ERR_BAD_CRC) ? "OK" : "ERR");

        if (!proto_ok) {
            ok = 0;
        }
    }

    if (ok) {
        printf("\n[PASS] Step3 imlib & Protocol OK\n");
    } else {
        printf("\n[FAIL] Step3 imlib & Protocol Failed!\n");
    }
    return ok;
}

/* ============================================================================
 * Step 8: Targeted Bugfix & Edge-Case Verification Suite (C-Level)
 *
 * Verifies:
 *   8A. Mode B DBM strip ring (normal ping-pong, mid-frame slow consumer overrun,
 *       lossless frame-end penultimate read, severe ring-full stall).
 *   8B. Mode B explicit rejection of unsupported IMLIB_MORPH_OPEN & invalid ops
 *       with zero fb_alloc leak.
 *   8C. RLE label-cap overflow telemetry (labels_overflow > 0) across find_blobs,
 *       fused_find_blobs, and Mode B streaming on a 2,048-dot dense checkerboard.
 *   8D. DMA2D ROI D-Cache span math never overshoots image tail.
 * ============================================================================ */

static int test_8a_mode_b_dbm_ring(void) {
    csi_stream_ring_t ring;
    uint8_t idx = 0xFFU;

    /* 1. Lossless alternating ping-pong (6 strips) */
    csi_stream_ring_init(&ring, 6U);
    for (uint32_t i = 0U; i < 6U; ++i) {
        int is_last = csi_stream_ring_isr_push(&ring, (uint8_t)(i & 1U));
        if (is_last != ((i == 5U) ? 1 : 0)) {
            printf("  [FAIL 8A.1] unexpected is_last=%d at strip %lu\n", is_last, (unsigned long)i);
            return 0;
        }
        if (!csi_stream_ring_peek(&ring, &idx) || idx != (uint8_t)(i & 1U)) {
            printf("  [FAIL 8A.1] peek mismatch at strip %lu\n", (unsigned long)i);
            return 0;
        }
        csi_stream_ring_commit(&ring);
    }
    if (ring.overruns != 0U || ring.dropped != 0U || csi_stream_ring_pending(&ring) != 0U) {
        printf("  [FAIL 8A.1] lossless ping-pong reported ovr=%lu drop=%lu\n",
               (unsigned long)ring.overruns, (unsigned long)ring.dropped);
        return 0;
    }

    /* 2. Mid-frame slow consumer (still reading strip0 when strip1 finishes) -> MUST detect overrun! */
    csi_stream_ring_init(&ring, 6U);
    (void)csi_stream_ring_isr_push(&ring, 0U); /* Strip 0 done, DMA starts strip1 */
    if (!csi_stream_ring_peek(&ring, &idx) || idx != 0U) {
        printf("  [FAIL 8A.2] failed to peek strip0\n");
        return 0;
    }
    /* Consumer has NOT called commit() yet -> strip0 still in use! */
    int last1 = csi_stream_ring_isr_push(&ring, 1U); /* Strip 1 done, DMA immediately overwrites strip0! */
    if (last1 != 0 || ring.overruns != 1U) {
        printf("  [FAIL 8A.2] missed mid-frame DBM overrun! last=%d ovr=%lu\n",
               last1, (unsigned long)ring.overruns);
        return 0;
    }
    csi_stream_ring_commit(&ring);
    if (!csi_stream_ring_peek(&ring, &idx) || idx != 1U) {
        printf("  [FAIL 8A.2] failed to peek strip1 after overrun\n");
        return 0;
    }
    csi_stream_ring_commit(&ring);

    /* 3. Frame-end: consumer still reading penultimate strip when final strip completes -> lossless! */
    csi_stream_ring_init(&ring, 4U);
    for (uint32_t i = 0U; i < 2U; ++i) {
        (void)csi_stream_ring_isr_push(&ring, (uint8_t)(i & 1U));
        (void)csi_stream_ring_peek(&ring, &idx);
        csi_stream_ring_commit(&ring);
    }
    (void)csi_stream_ring_isr_push(&ring, 0U); /* Strip 2 (penultimate) */
    if (!csi_stream_ring_peek(&ring, &idx) || idx != 0U) {
        printf("  [FAIL 8A.3] failed to peek penultimate strip\n");
        return 0;
    }
    int last3 = csi_stream_ring_isr_push(&ring, 1U); /* Strip 3 (final): DMA stops immediately */
    if (last3 != 1 || ring.overruns != 0U || csi_stream_ring_pending(&ring) != 2U) {
        printf("  [FAIL 8A.3] false overrun at frame-end! last=%d ovr=%lu pend=%lu\n",
               last3, (unsigned long)ring.overruns, (unsigned long)csi_stream_ring_pending(&ring));
        return 0;
    }
    csi_stream_ring_commit(&ring);
    if (!csi_stream_ring_peek(&ring, &idx) || idx != 1U) {
        printf("  [FAIL 8A.3] failed to peek final strip\n");
        return 0;
    }
    csi_stream_ring_commit(&ring);

    /* 4. Severe stall: push 6 strips without consuming -> overruns & drops tracked safely */
    csi_stream_ring_init(&ring, 8U);
    for (uint32_t i = 0U; i < 6U; ++i) {
        (void)csi_stream_ring_isr_push(&ring, (uint8_t)(i & 1U));
    }
    if (ring.overruns != 5U || ring.dropped != 2U || csi_stream_ring_pending(&ring) != CSI_STREAM_RING_CAP) {
        printf("  [FAIL 8A.4] severe stall mismatch: ovr=%lu drop=%lu pend=%lu\n",
               (unsigned long)ring.overruns, (unsigned long)ring.dropped,
               (unsigned long)csi_stream_ring_pending(&ring));
        return 0;
    }
    while (csi_stream_ring_peek(&ring, &idx)) {
        csi_stream_ring_commit(&ring);
    }

    printf("  [8A] Mode B DBM strip ring overrun/boundary state machine: OK\n");
    return 1;
}

static int test_8b_mode_b_morph_rejection(void) {
    size_t used_before = fb_alloc_get_used();
    const imlib_threshold_t gth[1] = { IMLIB_THRESH_GRAY(100U, 255U) };
    imlib_stream_ctx_t sctx;

    int rc_open = imlib_stream_begin(&sctx, 320U, 240U, PIXFORMAT_GRAYSCALE,
                                     gth, 1U, IMLIB_CS_RGB, IMLIB_MORPH_OPEN, 16U, 16U);
    int rc_bad  = imlib_stream_begin(&sctx, 320U, 240U, PIXFORMAT_GRAYSCALE,
                                     gth, 1U, IMLIB_CS_RGB, (imlib_morph_op_t)99, 16U, 16U);
    if (rc_open != IMLIB_ERR_UNSUPPORTED || rc_bad != IMLIB_ERR_INVALID ||
        fb_alloc_get_used() != used_before) {
        printf("  [FAIL 8B] imlib_stream_begin rc_open=%d rc_bad=%d leak=%lu\n",
               rc_open, rc_bad, (unsigned long)(fb_alloc_get_used() - used_before));
        return 0;
    }

#if !defined(TARGET_STM32H7_HW)
    if (csi_init() != CSI_OK) {
        printf("  [FAIL 8B] csi_init failed\n");
        return 0;
    }
    imlib_blob_t blobs[4];
    size_t cnt = 0U;
    csi_stream_stats_t sst;
    int csi_rc = csi_stream_find_blobs(PIXFORMAT_GRAYSCALE, FRAMESIZE_QVGA, gth, 1U,
                                       IMLIB_CS_RGB, IMLIB_MORPH_OPEN, 16U, 16U,
                                       blobs, 4U, &cnt, &sst, 500U);
    csi_deinit();
    if (csi_rc != CSI_ERR_UNSUPPORTED || fb_alloc_get_used() != used_before) {
        printf("  [FAIL 8B] csi_stream_find_blobs(MORPH_OPEN) rc=%d leak=%lu\n",
               csi_rc, (unsigned long)(fb_alloc_get_used() - used_before));
        return 0;
    }
#endif

    printf("  [8B] Mode B MORPH_OPEN explicit rejection & zero leak: OK\n");
    return 1;
}

static int test_8c_label_overflow_telemetry(void) {
    /* 128x64 grayscale image with isolated 1x1 dots at (even x, even y):
     * 64 * 32 = 2,048 disjoint components -> exceeds 511 usable provisional labels! */
    const uint32_t w = 128U;
    const uint32_t h = 64U;
    const uint32_t expected_components = (w / 2U) * (h / 2U); /* 2048 */
    const uint32_t expected_overflow   = expected_components - 511U; /* 1537 */

    size_t used_before = fb_alloc_get_used();
    if (fb_alloc_mark() != 0) {
        printf("  [FAIL 8C] fb_alloc_mark failed\n");
        return 0;
    }
    uint8_t *buf = (uint8_t *)fb_alloc0(w * h);
    if (buf == NULL) {
        fb_alloc_free_till_mark();
        printf("  [FAIL 8C] fb_alloc0 failed\n");
        return 0;
    }
    for (uint32_t y = 0U; y < h; y += 2U) {
        for (uint32_t x = 0U; x < w; x += 2U) {
            buf[y * w + x] = 255U;
        }
    }

    image_t dot_img = {
        .w = w, .h = h, .pixfmt = PIXFORMAT_GRAYSCALE, .size = w * h, .data = buf
    };
    const imlib_threshold_t th[1] = { IMLIB_THRESH_GRAY(128U, 255U) };
    imlib_blob_t blobs[8];
    size_t cnt = 0U;
    imlib_blob_stats_t st1, st2, st3;

    int rc1 = imlib_find_blobs(&dot_img, th, 1U, 1U, 1U, blobs, 8U, &cnt, &st1);

    const imlib_pipeline_cfg_t cfg = {
        .lens_k1 = 0.0f, .denoise_3x3 = 0U, .morph_op = IMLIB_MORPH_NONE,
        .min_pixels = 1U, .min_area = 1U, .color_space = IMLIB_CS_RGB
    };
    int rc2 = imlib_fused_find_blobs(&dot_img, th, 1U, NULL, &cfg, blobs, 8U, &cnt, &st2);

    imlib_stream_ctx_t sctx;
    int rc3 = imlib_stream_begin(&sctx, w, h, PIXFORMAT_GRAYSCALE, th, 1U,
                                 IMLIB_CS_RGB, IMLIB_MORPH_NONE, 1U, 1U);
    if (rc3 == IMLIB_OK) {
        for (uint32_t y = 0U; y < h; ++y) {
            imlib_stream_feed_row(&sctx, &buf[y * w], y);
        }
        rc3 = imlib_stream_finish(&sctx, blobs, 8U, &cnt, &st3);
    }

    fb_alloc_free_till_mark();

    int ok = (rc1 == IMLIB_OK && st1.labels_created == 511U && st1.labels_overflow == expected_overflow && st1.fb_alloc_leaked_bytes == 0U) &&
             (rc2 == IMLIB_OK && st2.labels_created == 511U && st2.labels_overflow == expected_overflow && st2.fb_alloc_leaked_bytes == 0U) &&
             (rc3 == IMLIB_OK && st3.labels_created == 511U && st3.labels_overflow == expected_overflow && st3.fb_alloc_leaked_bytes == 0U) &&
             (fb_alloc_get_used() == used_before);

    if (!ok) {
        printf("  [FAIL 8C] label overflow mismatch: blob=(%d,%lu,%lu) fused=(%d,%lu,%lu) stream=(%d,%lu,%lu)\n",
               rc1, (unsigned long)st1.labels_created, (unsigned long)st1.labels_overflow,
               rc2, (unsigned long)st2.labels_created, (unsigned long)st2.labels_overflow,
               rc3, (unsigned long)st3.labels_created, (unsigned long)st3.labels_overflow);
        return 0;
    }

    printf("  [8C] RLE label-cap overflow telemetry (511 created, %lu overflow across all 3 engines): OK\n",
           (unsigned long)expected_overflow);
    return 1;
}

static int test_8d_dma2d_cache_span_math(void) {
    /* Full QVGA RGB565 */
    size_t full = image_roi_span_bytes(320U, 320U, 240U, 2U);
    /* Bottom-right corner (x=300, y=230, w=20, h=10) inside 320x240 RGB565 */
    size_t br_off  = ((size_t)230U * 320U + 300U) * 2U;
    size_t br_span = image_roi_span_bytes(320U, 20U, 10U, 2U);
    /* Single-row ROI on last scanline (x=50, y=239, w=40, h=1) */
    size_t row_off  = ((size_t)239U * 320U + 50U) * 2U;
    size_t row_span = image_roi_span_bytes(320U, 40U, 1U, 2U);
    /* Degenerate zero dimension */
    size_t z0 = image_roi_span_bytes(320U, 0U, 10U, 2U);
    size_t z1 = image_roi_span_bytes(320U, 10U, 0U, 2U);

    int ok = (full == 153600U) &&
             (br_span == 5800U) && ((br_off + br_span) == 153600U) &&
             (row_span == 80U) && ((row_off + row_span) <= 153600U) &&
             (z0 == 0U) && (z1 == 0U);

    if (!ok) {
        printf("  [FAIL 8D] DMA2D span mismatch: full=%lu br=%lu (end=%lu) row=%lu\n",
               (unsigned long)full, (unsigned long)br_span,
               (unsigned long)(br_off + br_span), (unsigned long)row_span);
        return 0;
    }

    printf("  [8D] DMA2D ROI D-Cache span bounds (no tail overshoot): OK\n");
    return 1;
}

static int test_8e_sobel_simd_bit_exact(void) {
    /* Exhaustive pseudo-random bit-exactness check comparing SIMD imlib_sobel_edges()
     * against a pure scalar 3x3 Sobel reference for Grayscale & RGB565 (odd width 37!). */
    const uint32_t w = 37U;
    const uint32_t h = 19U;
    size_t used_before = fb_alloc_get_used();
    if (fb_alloc_mark() != 0) {
        printf("  [FAIL 8E] fb_alloc_mark failed\n");
        return 0;
    }

    uint8_t  *g_src = (uint8_t  *)fb_alloc(w * h);
    uint8_t  *g_tst = (uint8_t  *)fb_alloc(w * h);
    uint16_t *r_src = (uint16_t *)fb_alloc(w * h * sizeof(uint16_t));
    uint16_t *r_tst = (uint16_t *)fb_alloc(w * h * sizeof(uint16_t));
    uint8_t  *r_lum = (uint8_t  *)fb_alloc(w * h);
    if (!g_src || !g_tst || !r_src || !r_tst || !r_lum) {
        fb_alloc_free_till_mark();
        printf("  [FAIL 8E] fb_alloc failed\n");
        return 0;
    }

    uint32_t rng = 0x13579BDFUL;
    for (uint32_t i = 0U; i < w * h; ++i) {
        rng = rng * 1664525UL + 1013904223UL;
        g_src[i] = (uint8_t)(rng >> 24);
        rng = rng * 1664525UL + 1013904223UL;
        uint16_t px = (uint16_t)(rng >> 16);
        r_src[i] = px;
        r_lum[i] = imlib_rgb565_to_luma(px);
    }

    static const uint8_t k_thrs[4] = { 0U, 1U, 80U, 255U };
    int ok = 1;
    for (size_t ti = 0U; ti < 4U && ok; ++ti) {
        uint8_t thr = k_thrs[ti];
        memcpy(g_tst, g_src, w * h);
        image_t gimg = { .w = w, .h = h, .pixfmt = PIXFORMAT_GRAYSCALE, .size = w * h, .data = g_tst };
        if (imlib_sobel_edges(&gimg, thr, NULL) != IMLIB_OK) { ok = 0; break; }

        memcpy(r_tst, r_src, w * h * sizeof(uint16_t));
        image_t rimg = { .w = w, .h = h, .pixfmt = PIXFORMAT_RGB565, .size = w * h * 2U, .data = (uint8_t *)r_tst };
        if (imlib_sobel_edges(&rimg, thr, NULL) != IMLIB_OK) { ok = 0; break; }

        for (uint32_t y = 0U; y < h && ok; ++y) {
            for (uint32_t x = 0U; x < w; ++x) {
                uint8_t  exp_g = 0U;
                uint16_t exp_r = 0U;
                if (x > 0U && x + 1U < w && y > 0U && y + 1U < h) {
                    int32_t gx = -(int32_t)g_src[(y - 1U) * w + (x - 1U)] + (int32_t)g_src[(y - 1U) * w + (x + 1U)]
                                 - 2 * (int32_t)g_src[y * w + (x - 1U)]   + 2 * (int32_t)g_src[y * w + (x + 1U)]
                                 - (int32_t)g_src[(y + 1U) * w + (x - 1U)] + (int32_t)g_src[(y + 1U) * w + (x + 1U)];
                    int32_t gy = -(int32_t)g_src[(y - 1U) * w + (x - 1U)] - 2 * (int32_t)g_src[(y - 1U) * w + x] - (int32_t)g_src[(y - 1U) * w + (x + 1U)]
                                 + (int32_t)g_src[(y + 1U) * w + (x - 1U)] + 2 * (int32_t)g_src[(y + 1U) * w + x] + (int32_t)g_src[(y + 1U) * w + (x + 1U)];
                    uint32_t mag = (uint32_t)((gx < 0 ? -gx : gx) + (gy < 0 ? -gy : gy));
                    exp_g = (mag >= (uint32_t)thr) ? 0xFFU : 0x00U;

                    int32_t rgx = -(int32_t)r_lum[(y - 1U) * w + (x - 1U)] + (int32_t)r_lum[(y - 1U) * w + (x + 1U)]
                                  - 2 * (int32_t)r_lum[y * w + (x - 1U)]   + 2 * (int32_t)r_lum[y * w + (x + 1U)]
                                  - (int32_t)r_lum[(y + 1U) * w + (x - 1U)] + (int32_t)r_lum[(y + 1U) * w + (x + 1U)];
                    int32_t rgy = -(int32_t)r_lum[(y - 1U) * w + (x - 1U)] - 2 * (int32_t)r_lum[(y - 1U) * w + x] - (int32_t)r_lum[(y - 1U) * w + (x + 1U)]
                                  + (int32_t)r_lum[(y + 1U) * w + (x - 1U)] + 2 * (int32_t)r_lum[(y + 1U) * w + x] + (int32_t)r_lum[(y + 1U) * w + (x + 1U)];
                    uint32_t rmag = (uint32_t)((rgx < 0 ? -rgx : rgx) + (rgy < 0 ? -rgy : rgy));
                    exp_r = (rmag >= (uint32_t)thr) ? 0xFFFFU : 0x0000U;
                }
                if (g_tst[y * w + x] != exp_g || r_tst[y * w + x] != exp_r) {
                    printf("  [FAIL 8E] Sobel mismatch thr=%u at (%lu,%lu): g=%u(exp %u) r=0x%04X(exp 0x%04X)\n",
                           (unsigned)thr, (unsigned long)x, (unsigned long)y,
                           (unsigned)g_tst[y * w + x], (unsigned)exp_g,
                           (unsigned)r_tst[y * w + x], (unsigned)exp_r);
                    ok = 0;
                    break;
                }
            }
        }
    }

    fb_alloc_free_till_mark();
    if (ok && fb_alloc_get_used() == used_before) {
        printf("  [8E] SIMD 16-bit Sobel bit-exact parity (Gray & RGB565, thr=0/1/80/255): OK\n");
        return 1;
    }
    return 0;
}

static int test_8f_audit_regressions(void) {
    size_t used_before = fb_alloc_get_used();
    if (fb_alloc_mark() != 0) {
        printf("  [FAIL 8F] fb_alloc_mark failed\n");
        return 0;
    }

    /* 1. Multi-threshold alternating pixels (1,2,1,2...) must NOT drop right-half runs */
    const uint32_t w = 32U, h = 4U;
    uint8_t *alt = (uint8_t *)fb_alloc0(w * h);
    if (alt == NULL) {
        fb_alloc_free_till_mark();
        return 0;
    }
    for (uint32_t x = 0U; x < 24U; ++x) {
        alt[0U * w + x] = (x & 1U) ? 200U : 100U;
    }
    /* Place a 4x2 target blob of class 1 on the far right (x=26..29, y=0..1) */
    for (uint32_t y = 0U; y < 2U; ++y) {
        for (uint32_t x = 26U; x < 30U; ++x) {
            alt[y * w + x] = 100U;
        }
    }
    image_t aimg = { .w = w, .h = h, .pixfmt = PIXFORMAT_GRAYSCALE, .size = w * h, .data = alt };
    const imlib_threshold_t ath[2] = {
        IMLIB_THRESH_GRAY(90U, 110U),
        IMLIB_THRESH_GRAY(190U, 210U),
    };
    imlib_blob_t blobs[16];
    size_t cnt1 = 0U, cnt2 = 0U, cnt3 = 0U;
    const imlib_pipeline_cfg_t cfg = {
        .lens_k1 = 0.0f, .denoise_3x3 = 0U, .morph_op = IMLIB_MORPH_NONE,
        .min_pixels = 8U, .min_area = 8U, .color_space = IMLIB_CS_RGB,
    };
    int rc1 = imlib_find_blobs(&aimg, ath, 2U, 8U, 8U, blobs, 16U, &cnt1, NULL);
    int ok1 = (rc1 == IMLIB_OK && cnt1 == 1U && blobs[0].x == 26U && blobs[0].w == 4U && blobs[0].pixels == 8U);

    int rc2 = imlib_fused_find_blobs(&aimg, ath, 2U, NULL, &cfg, blobs, 16U, &cnt2, NULL);
    int ok2 = (rc2 == IMLIB_OK && cnt2 == 1U && blobs[0].x == 26U && blobs[0].w == 4U && blobs[0].pixels == 8U);

    imlib_stream_ctx_t sctx;
    int rc3 = imlib_stream_begin(&sctx, w, h, PIXFORMAT_GRAYSCALE, ath, 2U, IMLIB_CS_RGB, IMLIB_MORPH_NONE, 8U, 8U);
    if (rc3 == IMLIB_OK) {
        for (uint32_t y = 0U; y < h; ++y) { imlib_stream_feed_row(&sctx, &alt[y * w], y); }
        rc3 = imlib_stream_finish(&sctx, blobs, 16U, &cnt3, NULL);
    }
    int ok3 = (rc3 == IMLIB_OK && cnt3 == 1U && blobs[0].x == 26U && blobs[0].w == 4U && blobs[0].pixels == 8U);

    /* 2. NaN lens_k1 & unsupported denoise+morph cleanly rejected */
    imlib_pipeline_cfg_t bad_k1 = cfg;
    bad_k1.lens_k1 = NAN;
    int rc_nan = imlib_fused_find_blobs(&aimg, ath, 2U, NULL, &bad_k1, blobs, 16U, &cnt1, NULL);
    imlib_pipeline_cfg_t bad_dm = cfg;
    bad_dm.denoise_3x3 = 1U;
    bad_dm.morph_op = IMLIB_MORPH_ERODE;
    int rc_dm = imlib_fused_find_blobs(&aimg, ath, 2U, NULL, &bad_dm, blobs, 16U, &cnt1, NULL);

    /* 3. imlib_get_regression: horizontal line y=10, x=100..200 -> theta=0, rho=10; >8 thresh rejected */
    uint8_t *lbuf = (uint8_t *)fb_alloc0(240U * 24U);
    int ok_reg = 0;
    if (lbuf != NULL) {
        for (uint32_t x = 100U; x <= 200U; ++x) { lbuf[10U * 240U + x] = 255U; }
        image_t limg = { .w = 240U, .h = 24U, .pixfmt = PIXFORMAT_GRAYSCALE, .size = 240U * 24U, .data = lbuf };
        const imlib_threshold_t lth[9] = {
            IMLIB_THRESH_GRAY(200U, 255U), IMLIB_THRESH_GRAY(1U, 2U), IMLIB_THRESH_GRAY(1U, 2U),
            IMLIB_THRESH_GRAY(1U, 2U),     IMLIB_THRESH_GRAY(1U, 2U), IMLIB_THRESH_GRAY(1U, 2U),
            IMLIB_THRESH_GRAY(1U, 2U),     IMLIB_THRESH_GRAY(1U, 2U), IMLIB_THRESH_GRAY(1U, 2U),
        };
        imlib_line_t ln, ln_bad;
        int r_ok  = imlib_get_regression(&limg, lth, 1U, NULL, &ln);
        int r_too = imlib_get_regression(&limg, lth, 9U, NULL, &ln_bad);
        ok_reg = (r_ok == IMLIB_OK && ln.theta == 0U && ln.rho == 10 && ln.magnitude >= 95U &&
                  r_too == IMLIB_ERR_INVALID);
    }

    /* 4. Full 16-blob protocol packing capacity (304 B) */
    imlib_blob_t b16[16];
    memset(b16, 0, sizeof(b16));
    uint8_t pbuf[PROTO_MAX_FRAME_SIZE];
    int p16_len = proto_pack_blobs(7U, 320U, 240U, b16, 16U, pbuf, sizeof(pbuf));
    int ok_p16 = (p16_len == 304);

    fb_alloc_free_till_mark();
    int ok = ok1 && ok2 && ok3 && (rc_nan == IMLIB_ERR_INVALID) && (rc_dm == IMLIB_ERR_UNSUPPORTED) &&
             ok_reg && ok_p16 && (fb_alloc_get_used() == used_before);
    if (!ok) {
        printf("  [FAIL 8F] ok=(%d,%d,%d) nan=%d dm=%d reg=%d p16=%d leak=%lu\n",
               ok1, ok2, ok3, rc_nan, rc_dm, ok_reg, p16_len,
               (unsigned long)(fb_alloc_get_used() - used_before));
        return 0;
    }
    printf("  [8F] Audit regressions (multi-class RLE, NaN k1, regression rho, 16-blob proto): OK\n");
    return 1;
}

int run_step8_bugfix_tests(void) {
    printf("\n=== Step8 Bugfix & Edge-Case Verification Suite (C-Level) ===\n");
    int ok = 1;
    ok &= test_8a_mode_b_dbm_ring();
    ok &= test_8b_mode_b_morph_rejection();
    ok &= test_8c_label_overflow_telemetry();
    ok &= test_8d_dma2d_cache_span_math();
    ok &= test_8e_sobel_simd_bit_exact();
    ok &= test_8f_audit_regressions();

    if (ok) {
        printf("\n[PASS] Step8 C Bugfix & Stress Tests OK\n");
    } else {
        printf("\n[FAIL] Step8 C Bugfix & Stress Tests Failed!\n");
    }
    return ok;
}
