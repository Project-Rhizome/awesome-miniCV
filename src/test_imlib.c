#include "fb_alloc.h"
#include "imlib.h"
#include "mem_layout.h"
#include "minorcv_proto.h"
#include "omv_csi.h"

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
