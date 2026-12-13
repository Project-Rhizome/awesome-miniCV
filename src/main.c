#include "board.h"
#include "fb_alloc.h"
#include "imlib.h"
#include "mem_layout.h"
#include "mpy_runtime.h"
#include "omv_csi.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#if !defined(MINORCV_ENABLE_SELF_TESTS)
#define MINORCV_ENABLE_SELF_TESTS 1
#endif

/* Sample hot lookup buffer explicitly placed in DTCM */
MEM_SECTION_DTCM_HOT static uint32_t s_dtcm_hot_sentinel[8];

#if MINORCV_ENABLE_SELF_TESTS

extern int test_memory(void);
extern int run_step3_imlib_and_protocol_test(void);
extern void run_imlib_benchmarks(void);

#if !defined(TARGET_STM32H7_HW)
static const char k_step4_and_step5_boot_script[] =
    "import gc\n"
    "import csi\n"
    "import image\n"
    "import proto\n"
    "print('[PY] MicroPython ready, gc.mem_free =', gc.mem_free(), 'B')\n"
    "csi.init()\n"
    "csi.set_pixformat(csi.RGB565)\n"
    "csi.set_framesize(csi.QVGA)\n"
    "img = csi.snapshot()\n"
    "seq = csi.frame_seq()\n"
    "print('[PY] Snapshot:', img, 'seq =', seq)\n"
    "assert img.width() == 320 and img.height() == 240 and img.size() == 153600\n"
    "assert 0x24000000 <= img.data_addr() < 0x24064000\n"
    "thresholds = [\n"
    "    (200, 255, 0, 50, 0, 50),\n"
    "    (0, 50, 200, 255, 0, 50),\n"
    "]\n"
    "blobs = img.find_blobs(thresholds)\n"
    "print('[PY] Detected', len(blobs), 'blobs (QVGA 320x240):')\n"
    "for b in blobs:\n"
    "    print('  ', b)\n"
    "assert len(blobs) == 2\n"
    "assert blobs[0].rect() == (40, 48, 64, 48) and blobs[0].pixels() == 3072 and blobs[0].code() == 1\n"
    "assert blobs[1].rect() == (200, 128, 80, 64) and blobs[1].pixels() == 5120 and blobs[1].code() == 2\n"
    "print('[PASS] Step4 MicroPython Binding OK')\n"
    "\n"
    "# --- Step 5: Extended imlib (ROI, Otsu, Morph, Sobel, Draw) & Python proto ---\n"
    "roi_blobs = img.find_blobs(thresholds, roi=(0, 0, 160, 240))\n"
    "assert len(roi_blobs) == 1 and roi_blobs[0].rect() == (40, 48, 64, 48)\n"
    "print('[PY] ROI(0,0,160,240) blobs =', len(roi_blobs), roi_blobs[0].rect())\n"
    "\n"
    "st = img.get_statistics()\n"
    "print('[PY] QVGA Stats:', st)\n"
    "assert st['pixels'] == 76800 and st['min'] < st['otsu'] < st['max']\n"
    "\n"
    "pkt = proto.pack_blobs(blobs, seq=seq, width=img.width(), height=img.height())\n"
    "crc_calc = proto.crc16(pkt[:-2])\n"
    "crc_wire = pkt[-2] | (pkt[-1] << 8)\n"
    "print('[PY] proto.pack_blobs len =', len(pkt), 'crc =', hex(crc_calc))\n"
    "assert len(pkt) == 52 and pkt[0] == 0xAA and pkt[1] == 0x55 and pkt[2] == proto.CMD_BLOB_REPORT\n"
    "assert crc_calc == crc_wire\n"
    "\n"
    "# QVGA Grayscale + Otsu auto-threshold + Morphology + Sobel + Draw\n"
    "csi.set_pixformat(csi.GRAYSCALE)\n"
    "gimg = csi.snapshot()\n"
    "gst = gimg.get_statistics()\n"
    "otsu_blobs = gimg.find_blobs([(gst['otsu'], 255)])\n"
    "print('[PY] QVGA Otsu=', gst['otsu'], 'auto-threshold blobs =', len(otsu_blobs))\n"
    "assert len(otsu_blobs) == 2\n"
    "assert otsu_blobs[0].rect() == (40, 48, 64, 48) and otsu_blobs[1].rect() == (200, 128, 80, 64)\n"
    "\n"
    "gimg.binary([(gst['otsu'], 255)]).erode().dilate()\n"
    "after_morph = gimg.find_blobs([(128, 255)])\n"
    "assert len(after_morph) == 2 and after_morph[0].rect() == (40, 48, 64, 48)\n"
    "\n"
    "gimg.find_edges(threshold=80)\n"
    "est = gimg.get_statistics()\n"
    "assert est['max'] == 255 and est['mean'] > 0\n"
    "gimg.draw_rectangle(40, 48, 64, 48, color=255).draw_cross(71, 71, size=5, color=255)\n"
    "print('[PY] QVGA Morph/Sobel/Draw OK, edge mean =', est['mean'])\n"
    "print('[PASS] Step5 Extended imlib & PyProto OK')\n"
    "\n"
    "# --- Step 6: Single-Pass Fused Pipeline (QVGA RGB565 + VGA 640x480 GRAY) ---\n"
    "csi.set_pixformat(csi.RGB565)\n"
    "fimg = csi.snapshot()\n"
    "eroded = fimg.fused_find_blobs(thresholds, morph=image.MORPH_ERODE)\n"
    "print('[PY] QVGA Fused(ERODE) blobs:', eroded[0].rect(), eroded[1].rect())\n"
    "assert len(eroded) == 2\n"
    "assert eroded[0].rect() == (41, 49, 62, 46) and eroded[0].pixels() == 2852 and eroded[0].code() == 1\n"
    "assert eroded[1].rect() == (201, 129, 78, 62) and eroded[1].pixels() == 4836 and eroded[1].code() == 2\n"
    "\n"
    "# Confirm fused pipeline did NOT clobber original 150 KB AXI SRAM framebuffer!\n"
    "intact = fimg.find_blobs(thresholds)\n"
    "assert intact[0].rect() == (40, 48, 64, 48) and intact[1].rect() == (200, 128, 80, 64)\n"
    "\n"
    "# Fused Morphological Opening (Erode -> Dilate in L1 ring, 0 AXI writes)\n"
    "opened = fimg.fused_find_blobs(thresholds, morph=image.MORPH_OPEN)\n"
    "assert len(opened) == 2 and opened[0].rect() == (40, 48, 64, 48) and opened[1].rect() == (200, 128, 80, 64)\n"
    "\n"
    "# Fused inline radial lens undistort + erode + find_blobs in 1 pass\n"
    "undist = fimg.fused_find_blobs(thresholds, morph=image.MORPH_ERODE, lens_k1=-0.05)\n"
    "assert len(undist) == 2\n"
    "\n"
    "# Linear regression line fit + PROTO_CMD_LINE_REPORT (0x11)\n"
    "line = fimg.get_regression(thresholds)\n"
    "print('[PY] QVGA Regression:', line)\n"
    "assert line is not None and line['pixels'] == 8192 and line['magnitude'] >= 80\n"
    "lpkt = proto.pack_line(line, seq=csi.frame_seq(), width=fimg.width(), height=fimg.height())\n"
    "assert len(lpkt) == 33 and lpkt[0] == 0xAA and lpkt[1] == 0x55 and lpkt[2] == proto.CMD_LINE_REPORT\n"
    "assert proto.crc16(lpkt[:-2]) == (lpkt[-2] | (lpkt[-1] << 8))\n"
    "\n"
    "# VGA 640x480 Grayscale (300 KB/frame!) fused single-pass blob detection\n"
    "csi.set_pixformat(csi.GRAYSCALE)\n"
    "csi.set_framesize(csi.VGA)\n"
    "vimg = csi.snapshot()\n"
    "vblobs = vimg.fused_find_blobs([(60, 255)], morph=image.MORPH_ERODE)\n"
    "print('[PY] VGA 640x480 Fused(ERODE):', vblobs[0].rect(), vblobs[1].rect())\n"
    "assert vimg.width() == 640 and vimg.height() == 480 and vimg.size() == 307200\n"
    "assert len(vblobs) == 2\n"
    "assert vblobs[0].rect() == (81, 97, 126, 94) and vblobs[0].pixels() == 11844\n"
    "assert vblobs[1].rect() == (401, 257, 158, 126) and vblobs[1].pixels() == 19908\n"
    "\n"
    "csi.deinit()\n"
    "gc.collect()\n"
    "print('[PY] Post-GC gc.mem_free =', gc.mem_free(), 'B')\n"
    "print('[PASS] Step6 Fused Pipeline & OpenMV Features OK')\n";
#endif

static void print_region(const char *name, const void *start, const void *end, const char *role) {
    uintptr_t s = mem_addr(start);
    uintptr_t e = mem_addr(end);
    size_t bytes = (e >= s) ? (size_t)(e - s) : 0U;
    uintptr_t e_incl = (bytes > 0U) ? (e - 1U) : s;

    printf("  %-18s 0x%08lX - 0x%08lX  (%6lu B / %4lu KB)  %s\n",
           name,
           (unsigned long)s,
           (unsigned long)e_incl,
           (unsigned long)bytes,
           (unsigned long)(bytes / 1024U),
           role);
}

static uintptr_t read_current_sp(void) {
    uintptr_t sp_val;
    __asm__ volatile("mov %0, sp" : "=r"(sp_val));
    return sp_val;
}

static void print_memory_map(void) {
    printf("\n=== STM32H743 Physical Memory Domains ===\n");
    print_region("ITCM",     __itcm_start__,     __itcm_end__,     "Reserved: ultra-hot ISR/CV kernels");
    print_region("FLASH",    __flash_start__,    __flash_end__,    "Code, vector table, rodata");
    print_region("DTCM",     __dtcm_start__,     __dtcm_end__,     "Main stack (MSP) + hot globals");
    print_region("AXI_SRAM", __axi_sram_start__, __axi_sram_end__, "Image Framebuffer + fb_alloc stack");
    print_region("D2_SRAM",  __d2_sram_start__,  __d2_sram_end__,  "Small heap + UART/DMA + MPY GC");
    print_region("D3_SRAM",  __d3_sram_start__,  __d3_sram_end__,  "Reserved: BDMA / low-power");

    printf("\n=== Linker Section Layout (Start - End Inclusive) ===\n");
    print_region(".itcm_code",       __itcm_code_start__,    __itcm_code_end__,      "[ITCM]     Hot CV kernels + MPY VM");
    print_region(".isr_vector",      __vector_start__,       __vector_end__,         "[FLASH]    Cortex-M7 vector table");
    print_region(".text",            __text_start__,         __text_end__,           "[FLASH]    Executable code");
    print_region(".rodata",          __rodata_start__,       __rodata_end__,         "[FLASH]    Read-only constants");
    print_region(".data",            __data_start__,         __data_end__,           "[DTCM]     Initialized globals");
    print_region(".bss",             __bss_start__,          __bss_end__,            "[DTCM]     Zero-initialized globals");
    print_region(".dtcm_hot",        __dtcm_hot_start__,     __dtcm_hot_end__,       "[DTCM]     Hot LUT / scratch");
    print_region("Main Stack (MSP)", __stack_limit__,        __stack_top__,          "[DTCM]     Reserved >= 32 KB stack");
    print_region(".fb_memory",       _fb_base,               _fb_end,                "[AXI_SRAM] Shared FB + fb_alloc pool");
    print_region(".axi_reserved",    __axi_reserved_start__, __axi_reserved_end__,   "[AXI_SRAM] Reserved AXI SRAM tail");
    print_region(".d2_dma",          __d2_dma_start__,       __d2_dma_end__,         "[D2_SRAM]  UART/DMA 32B-aligned pool");
    print_region(".d2_heap",         __heap_start__,         __heap_limit__,         "[D2_SRAM]  Hard-capped 64 KB C heap");
    print_region(".d2_mpy_heap",     __mpy_heap_start__,     __mpy_heap_end__,       "[D2_SRAM]  MicroPython 128 KB GC heap");
}

static int run_step0_self_checks(void) {
    int ok = 1;
    uintptr_t sp = read_current_sp();
    int sp_in_dtcm = (sp >= mem_addr(__stack_limit__)) && (sp <= mem_addr(__stack_top__));

    printf("\n=== Step0 Runtime Self-Checks ===\n");
    printf("  [CHECK] Current SP = 0x%08lX (in DTCM stack: %s)\n",
           (unsigned long)sp, sp_in_dtcm ? "YES" : "NO");
    if (!sp_in_dtcm) {
        ok = 0;
    }

    void *small_ptr = malloc(128U);
    int small_in_d2 = (small_ptr != NULL) &&
                      (mem_addr(small_ptr) >= mem_addr(__heap_start__)) &&
                      (mem_addr(small_ptr) < mem_addr(__heap_limit__));
    printf("  [CHECK] malloc(128 B) -> 0x%08lX (in D2_SRAM heap: %s)\n",
           (unsigned long)mem_addr(small_ptr), small_in_d2 ? "YES" : "NO");
    if (!small_in_d2) {
        ok = 0;
    }
    free(small_ptr);

    volatile size_t forbidden_img_bytes = 128U * 1024U;
    void *big_ptr = malloc(forbidden_img_bytes);
    int big_rejected = (big_ptr == NULL);
    printf("  [CHECK] malloc(128 KB image) rejected by D2 cap: %s\n",
           big_rejected ? "YES" : "NO");
    if (!big_rejected) {
        free(big_ptr);
        ok = 0;
    }

    const char *csi_name = csi_get_backend_name();
    int csi_ok = (csi_name != NULL && csi_name[0] != '\0');
    printf("  [CHECK] CSI backend linked: %s\n", csi_ok ? csi_name : "ERR");
    if (!csi_ok) {
        ok = 0;
    }

    return ok;
}

#if !defined(TARGET_STM32H7_HW)
static uint32_t compute_byte_checksum(const uint8_t *data, size_t len) {
    uint32_t sum = 0U;
    for (size_t i = 0U; i < len; ++i) {
        sum += (uint32_t)data[i];
    }
    return sum;
}

static int run_step2_virtual_csi_test(void) {
    const uint32_t expected_w        = 320U;
    const uint32_t expected_h        = 240U;
    const uint32_t expected_bytes    = expected_w * expected_h * 2U; /* 153,600 B = 150 KB */
    const uint32_t expected_checksum = 0x006B2400UL;
    const uint32_t capture_count     = 5U;

    printf("\n=== Step2 Virtual CSI Asynchronous Pipeline Test (QVGA 320x240 RGB565) ===\n");
    printf("  Backend : %s\n", csi_get_backend_name());

    if (csi_init() != CSI_OK ||
        csi_set_pixformat(PIXFORMAT_RGB565) != CSI_OK ||
        csi_set_framesize(FRAMESIZE_QVGA) != CSI_OK) {
        printf("  [FAIL] CSI QVGA initialization failed\n");
        return 0;
    }
    printf("  Buffers : %lu x %lu KB (AXI SRAM double-buffered, fb_avail=%lu KB)\n",
           (unsigned long)csi_get_buffer_count(),
           (unsigned long)(expected_bytes / 1024U),
           (unsigned long)(fb_avail() / 1024U));

    int ok = 1;
    uint32_t prev_seq = 0U;

    for (uint32_t i = 0U; i < capture_count; ++i) {
        image_t img;
        int rc = csi_snapshot(&img, 500U);
        if (rc != CSI_OK) {
            printf("  [FAIL] Frame %lu: csi_snapshot() rc=%d\n",
                   (unsigned long)(i + 1U), rc);
            ok = 0;
            break;
        }

        uint32_t seq     = csi_get_frame_seq();
        uint32_t t_ms    = board_millis();
        uintptr_t ptr    = mem_addr(img.data);
        uint32_t cksum   = compute_byte_checksum(img.data, img.size);
        const uint16_t *px = (const uint16_t *)img.data;

        int in_axi    = (ptr >= mem_addr(_fb_base)) && (ptr + img.size <= mem_addr(_fb_end));
        int aligned32 = ((ptr & 31U) == 0U);
        int seq_inc   = (seq > prev_seq);
        int geom_ok   = (img.w == expected_w) && (img.h == expected_h) &&
                        (img.pixfmt == PIXFORMAT_RGB565) && (img.size == expected_bytes);
        int sum_ok    = (cksum == expected_checksum);
        int blobs_ok  = (px[0] == 0x0842U) &&
                        (px[71U * expected_w + 71U] == 0xF800U) &&
                        (px[159U * expected_w + 239U] == 0x07E0U);

        printf("  [FRAME %lu] seq=%lu t=%4lums ptr=0x%08lX %lux%lu (%lu KB) sum=0x%08lX %s\n",
               (unsigned long)(i + 1U),
               (unsigned long)seq,
               (unsigned long)t_ms,
               (unsigned long)ptr,
               (unsigned long)img.w,
               (unsigned long)img.h,
               (unsigned long)(img.size / 1024U),
               (unsigned long)cksum,
               (in_axi && aligned32 && seq_inc && geom_ok && sum_ok && blobs_ok) ? "OK" : "ERR");

        if (!in_axi || !aligned32 || !seq_inc || !geom_ok || !sum_ok || !blobs_ok) {
            ok = 0;
            break;
        }
        prev_seq = seq;
    }

    printf("  [STATS] vsync=%lu dropped=%lu\n",
           (unsigned long)csi_get_vsync_count(),
           (unsigned long)csi_get_dropped_frames());

    csi_deinit();

    if (ok) {
        printf("\n[PASS] Step2 Virtual CSI Pipeline OK\n");
    } else {
        printf("\n[FAIL] Step2 Virtual CSI Pipeline Failed!\n");
    }
    return ok;
}
#endif

#endif /* MINORCV_ENABLE_SELF_TESTS */

#if defined(TARGET_STM32H7_HW)
static void run_hw_live_camera_bringup(void) {
    printf("\n=== OpenMV4 H7 R2 Real Hardware MT9M114 Bring-Up ===\n");
    board_systick_init();

    int rc = csi_init();
    printf("  csi_init() -> rc=%d, backend=%s\n", rc, csi_get_backend_name());
    if (rc != CSI_OK) {
        printf("  [WARN] MT9M114 probe failed (check sensor module seating)\n");
        return;
    }

    if (csi_set_pixformat(PIXFORMAT_RGB565) == CSI_OK &&
        csi_set_framesize(FRAMESIZE_QVGA) == CSI_OK) {
        printf("  QVGA RGB565 buffers=%lu, fb_avail=%lu KB\n",
               (unsigned long)csi_get_buffer_count(),
               (unsigned long)(fb_avail() / 1024U));

        for (uint32_t i = 0U; i < 3U; ++i) {
            image_t img;
            uint32_t t0 = board_millis();
            rc = csi_snapshot(&img, 1000U);
            uint32_t dt = board_millis() - t0;
            if (rc == CSI_OK) {
                imlib_statistics_t st;
                (void)imlib_get_statistics(&img, NULL, &st);
                printf("  [LIVE QVGA #%lu] %lux%lu (%lu KB) dt=%lums luma(min=%u mean=%u max=%u otsu=%u)\n",
                       (unsigned long)(i + 1U),
                       (unsigned long)img.w, (unsigned long)img.h,
                       (unsigned long)(img.size / 1024U),
                       (unsigned long)dt,
                       (unsigned)st.min_val, (unsigned)st.mean,
                       (unsigned)st.max_val, (unsigned)st.otsu_threshold);
            } else {
                printf("  [LIVE QVGA #%lu] csi_snapshot rc=%d\n", (unsigned long)(i + 1U), rc);
                break;
            }
        }
    }

    if (csi_set_pixformat(PIXFORMAT_GRAYSCALE) == CSI_OK &&
        csi_set_framesize(FRAMESIZE_VGA) == CSI_OK) {
        image_t vga;
        uint32_t t0 = board_millis();
        rc = csi_snapshot(&vga, 1000U);
        uint32_t dt = board_millis() - t0;
        if (rc == CSI_OK) {
            imlib_statistics_t st;
            (void)imlib_get_statistics(&vga, NULL, &st);
            printf("  [LIVE VGA  #1] %lux%lu (%lu KB) dt=%lums luma(min=%u mean=%u max=%u otsu=%u)\n",
                   (unsigned long)vga.w, (unsigned long)vga.h,
                   (unsigned long)(vga.size / 1024U),
                   (unsigned long)dt,
                   (unsigned)st.min_val, (unsigned)st.mean,
                   (unsigned)st.max_val, (unsigned)st.otsu_threshold);
        } else {
            printf("  [LIVE VGA  #1] csi_snapshot rc=%d\n", rc);
        }
    }

    csi_deinit();
}
#endif

int main(void) {
    /* Touch DTCM hot sentinel so linker keeps section non-empty */
    s_dtcm_hot_sentinel[0] = 0xCAFEBABEU;

    /* Initialize USART1 console */
    board_init();

    /* Unbuffered stdout so every printf flushes immediately over USART1 */
    setvbuf(stdout, NULL, _IONBF, 0);

    printf("\n------------------------------------------------------------\n");
    printf("minorCV Embedded Vision Firmware (%s)\n",
           MINORCV_ENABLE_SELF_TESTS ? "Self-Test Mode" : "Application REPL Mode");
    printf("Target : %s\n", board_target_name());
    printf("SYSCLK : %lu MHz\n", (unsigned long)(board_sysclk_hz() / 1000000UL));
    printf("------------------------------------------------------------\n");

#if MINORCV_ENABLE_SELF_TESTS
    print_memory_map();

    if (run_step0_self_checks()) {
        printf("\n[PASS] Step0 STM32H7 Boot OK\n");
    } else {
        printf("\n[FAIL] Step0 STM32H7 Self-Check Failed!\n");
    }

    /* Step 1: AXI SRAM fb_alloc & multi-buffered Framebuffer self-test */
    (void)test_memory();

#if defined(TARGET_STM32H7_HW)
    /* Real silicon bring-up: MT9M114 live capture + apples-to-apples 480 MHz DWT benchmark */
    run_hw_live_camera_bringup();
    run_imlib_benchmarks();
    printf("\n=== OpenMV4 H7 R2 MicroPython REPL Ready (USART3 P4/P5 @ 921600) ===\n");
    mpy_runtime_init();
#else
    /* Step 2: Asynchronous Virtual CSI capture pipeline test (5 frames) */
    (void)run_step2_virtual_csi_test();

    /* Step 3: Pure C imlib blob detection + binary UART protocol test */
    (void)run_step3_imlib_and_protocol_test();

    /* Quantitative DWT CYCCNT performance benchmark */
    run_imlib_benchmarks();

    /* Step 4 & 5: Embedded MicroPython VM (128 KB D2 GC Heap) + bindings */
    printf("\n=== Step4 & Step5 MicroPython Embedded Vision Binding ===\n");
    printf("  GC Heap : 0x%08lX - 0x%08lX (%lu KB in D2_SRAM, AXI_SRAM untouched)\n",
           (unsigned long)mem_addr(__mpy_heap_start__),
           (unsigned long)(mem_addr(__mpy_heap_end__) - 1U),
           (unsigned long)(mem_span(__mpy_heap_start__, __mpy_heap_end__) / 1024U));

    mpy_runtime_init();
    if (mpy_runtime_exec_str(k_step4_and_step5_boot_script) != 0) {
        printf("\n[FAIL] Step4/Step5 MicroPython Script Execution Failed!\n");
    }
#endif
#else
    /* Clean application mode: boot directly into MicroPython VM + REPL */
    board_systick_init();
    mpy_runtime_init();
#endif

    /* Enter interactive MicroPython REPL over USART1 */
    mpy_runtime_repl();

    mpy_runtime_deinit();

    while (1) {
        __asm__ volatile("wfi");
    }
    return 0;
}
