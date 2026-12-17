#include "board.h"
#include "dwt_perf.h"
#include "fb_alloc.h"
#include "hw_io.h"
#include "imlib.h"
#include "imlib_dtcm.h"
#include "lcd.h"
#include "mem_layout.h"
#include "mpy_runtime.h"
#include "omv_csi.h"
#include "storage.h"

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
extern int run_step8_bugfix_tests(void);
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
    "# --- Step 7: Dual-Mode Vision (Mode A CIE Lab 1-Cycle LUT + Mode B Zero-FB Streaming) ---\n"
    "import lcd\n"
    "lcd.init()\n"
    "csi.set_framesize(csi.QVGA)\n"
    "csi.set_pixformat(csi.RGB565)\n"
    "limg = csi.snapshot()\n"
    "lab_th = [(30, 80, 40, 127, 20, 127), (50, 100, -128, -40, 30, 127)]\n"
    "lab_blobs = limg.fused_find_blobs(lab_th, morph=image.MORPH_ERODE, lab=True)\n"
    "print('[PY] Mode A CIE Lab Fused(ERODE):', lab_blobs[0].rect(), lab_blobs[1].rect())\n"
    "assert len(lab_blobs) == 2\n"
    "assert lab_blobs[0].rect() == (41, 49, 62, 46) and lab_blobs[0].code() == 1\n"
    "assert lab_blobs[1].rect() == (201, 129, 78, 62) and lab_blobs[1].code() == 2\n"
    "lcd.display(limg)\n"
    "\n"
    "sblobs = csi.stream_find_blobs(lab_th, pixformat=csi.RGB565, framesize=csi.QVGA, morph=image.MORPH_ERODE, lab=True)\n"
    "st_qvga = csi.stream_stats()\n"
    "print('[PY] Mode B QVGA Stream:', len(sblobs), 'blobs, strip_ram =', st_qvga['strip_ram_bytes'], 'B')\n"
    "assert len(sblobs) == 2 and sblobs[0].rect() == (41, 49, 62, 46) and sblobs[1].rect() == (201, 129, 78, 62)\n"
    "\n"
    "hd_blobs = csi.stream_find_blobs([(60, 255)], pixformat=csi.GRAYSCALE, framesize=csi.HD, morph=image.MORPH_ERODE)\n"
    "st_hd = csi.stream_stats()\n"
    "print('[PY] Mode B HD 1280x720 Stream:', len(hd_blobs), 'blobs, strip_ram =', st_hd['strip_ram_bytes'], 'B')\n"
    "assert len(hd_blobs) == 2 and st_hd['w'] == 1280 and st_hd['h'] == 720\n"
    "assert st_qvga['labels_overflow'] == 0 and st_hd['labels_overflow'] == 0\n"
    "\n"
    "# Mode A 1280x960 must raise MemoryError cleanly without corrupting current QVGA config\n"
    "hd960_oom = False\n"
    "try:\n"
    "    csi.set_framesize(csi.HD960)\n"
    "except MemoryError:\n"
    "    hd960_oom = True\n"
    "assert hd960_oom\n"
    "\n"
    "# Mode B full MT9M114 1280x960 Grayscale (20 KB strips) & 1280x720 RGB565 Lab (40 KB strips)\n"
    "b960 = csi.stream_find_blobs([(60, 255)], pixformat=csi.GRAYSCALE, framesize=csi.HD960, morph=image.MORPH_ERODE)\n"
    "st_960 = csi.stream_stats()\n"
    "print('[PY] Mode B 960p 1280x960 Gray:', len(b960), 'blobs, strip_ram =', st_960['strip_ram_bytes'], 'B')\n"
    "assert len(b960) == 2 and st_960['w'] == 1280 and st_960['h'] == 960 and st_960['strip_ram_bytes'] == 20480 and st_960['labels_overflow'] == 0\n"
    "\n"
    "b720c = csi.stream_find_blobs(lab_th, pixformat=csi.RGB565, framesize=csi.HD, morph=image.MORPH_ERODE, lab=True)\n"
    "st_720c = csi.stream_stats()\n"
    "print('[PY] Mode B 720p 1280x720 RGB565 Lab:', len(b720c), 'blobs, strip_ram =', st_720c['strip_ram_bytes'], 'B')\n"
    "assert len(b720c) == 2 and st_720c['w'] == 1280 and st_720c['h'] == 720 and st_720c['strip_ram_bytes'] == 40960 and st_720c['labels_overflow'] == 0\n"
    "\n"
    "# --- Step 8 (Py): Stale Zero-Copy Image Guard & Mode B MORPH_OPEN Rejection ---\n"
    "open_rejected = False\n"
    "try:\n"
    "    csi.stream_find_blobs(lab_th, pixformat=csi.RGB565, framesize=csi.QVGA, morph=image.MORPH_OPEN, lab=True)\n"
    "except ValueError:\n"
    "    open_rejected = True\n"
    "assert open_rejected\n"
    "\n"
    "img_old = csi.snapshot()\n"
    "assert img_old.is_valid()\n"
    "img_new = csi.snapshot()\n"
    "assert (not img_old.is_valid()) and img_new.is_valid()\n"
    "assert 'STALE' in repr(img_old)\n"
    "for fn in (\n"
    "    lambda: img_old.find_blobs(thresholds),\n"
    "    lambda: img_old.fused_find_blobs(thresholds),\n"
    "    lambda: img_old.get_statistics(),\n"
    "    lambda: img_old.draw_rectangle(0, 0, 10, 10),\n"
    "    lambda: lcd.display(img_old),\n"
    "    lambda: proto.send_image(img_old, scale=2),\n"
    "):\n"
    "    stale_caught = False\n"
    "    try:\n"
    "        fn()\n"
    "    except RuntimeError:\n"
    "        stale_caught = True\n"
    "    assert stale_caught\n"
    "\n"
    "csi.set_framesize(csi.QQVGA)\n"
    "assert not img_new.is_valid()\n"
    "reconf_caught = False\n"
    "try:\n"
    "    img_new.get_statistics()\n"
    "except RuntimeError:\n"
    "    reconf_caught = True\n"
    "assert reconf_caught\n"
    "\n"
    "img_last = csi.snapshot()\n"
    "assert img_last.is_valid()\n"
    "csi.deinit()\n"
    "assert not img_last.is_valid()\n"
    "deinit_caught = False\n"
    "try:\n"
    "    img_last.find_blobs(thresholds)\n"
    "except RuntimeError:\n"
    "    deinit_caught = True\n"
    "assert deinit_caught\n"
    "\n"
    "gc.collect()\n"
    "print('[PY] Post-GC gc.mem_free =', gc.mem_free(), 'B')\n"
    "print('[PASS] Step6 Fused Pipeline & OpenMV Features OK')\n"
    "print('[PASS] Step7 Dual-Mode CIE Lab & Zero-FB Streaming OK')\n"
    "print('[PASS] Step8 Py Stale-Image & Stream Guards OK')\n"
    "\n"
    "# --- Step 9: Stage 1 Practical MVP (storage, time, math, machine Pin/PWM/LED/WDT) ---\n"
    "import storage, time, math, machine\n"
    "assert abs(math.atan2(1.0, 1.0) - (math.pi / 4.0)) < 1e-4\n"
    "assert abs(math.sqrt(2.0) - 1.4142135) < 1e-4\n"
    "t0 = time.ticks_ms()\n"
    "time.sleep_ms(5)\n"
    "assert time.ticks_diff(time.ticks_ms(), t0) >= 0\n"
    "assert time.ticks_diff(time.ticks_add(t0, 100), t0) == 100\n"
    "assert not storage.has_main()\n"
    "n_saved = storage.save_main('x = 42\\n')\n"
    "assert n_saved == 7 and storage.has_main() and storage.load_main() == 'x = 42\\n'\n"
    "storage.clear_main()\n"
    "assert not storage.has_main()\n"
    "assert storage.save_config('{\"l\":20}') == 8 and storage.load_config() == '{\"l\":20}'\n"
    "storage.clear_config()\n"
    "assert not storage.has_config()\n"
    "p = machine.Pin('P9', machine.Pin.OUT, value=1)\n"
    "assert p.value() == 1\n"
    "p.off()\n"
    "assert p.value() == 0\n"
    "p.toggle()\n"
    "assert p.value() == 1\n"
    "pwm = machine.PWM('P9', freq=50, duty_us=1500)\n"
    "pwm.duty_us(2000)\n"
    "pwm.duty_pct(7.5)\n"
    "pwm_conflict = False\n"
    "try:\n"
    "    machine.PWM('P7', freq=1000, duty_us=500)\n"
    "except ValueError:\n"
    "    pwm_conflict = True\n"
    "assert pwm_conflict\n"
    "pwm7 = machine.PWM('P7', freq=50, duty_us=1500)\n"
    "pwm7.deinit()\n"
    "pwm.deinit()\n"
    "p_stale = machine.PWM('P9', freq=50, duty_us=1500)\n"
    "p_stale.deinit()\n"
    "p_new = machine.PWM('P9', freq=1000, duty_us=500)\n"
    "stale_pwm_err = False\n"
    "try:\n"
    "    p_stale.duty_us(1000)\n"
    "except ValueError:\n"
    "    stale_pwm_err = True\n"
    "assert stale_pwm_err\n"
    "p_new.deinit()\n"
    "neg_duty_err = False\n"
    "try:\n"
    "    machine.PWM('P9', freq=1000, duty_us=-1)\n"
    "except ValueError:\n"
    "    neg_duty_err = True\n"
    "assert neg_duty_err\n"
    "led = machine.LED(2)\n"
    "led.on()\n"
    "assert led.value() == 1\n"
    "led.off()\n"
    "assert led.value() == 0\n"
    "wdt = machine.WDT(timeout=2000)\n"
    "wdt.feed()\n"
    "assert machine.freq() == 480000000 and machine.reset_cause() == machine.PWRON_RESET\n"
    "csi.init()\n"
    "csi.set_pixformat(csi.RGB565)\n"
    "csi.set_framesize(csi.QVGA)\n"
    "jimg = csi.snapshot()\n"
    "jpg = proto.encode_jpeg(jimg, quality=75, scale=1)\n"
    "assert len(jpg) > 500 and jpg[0] == 0xFF and jpg[1] == 0xD8 and jpg[-2] == 0xFF and jpg[-1] == 0xD9\n"
    "bad_jscale = False\n"
    "try:\n"
    "    proto.encode_jpeg(jimg, quality=75, scale=4)\n"
    "except ValueError:\n"
    "    bad_jscale = True\n"
    "assert bad_jscale\n"
    "u3 = machine.UART(3, 115200)\n"
    "u3.write(b'HI')\n"
    "assert u3.read(-1) is None and u3.read(2) == b'HI'\n"
    "u3.deinit()\n"
    "u3_closed_err = False\n"
    "try:\n"
    "    u3.write(b'X')\n"
    "except ValueError:\n"
    "    u3_closed_err = True\n"
    "assert u3_closed_err\n"
    "u3_read_closed = False\n"
    "try:\n"
    "    u3.read(1)\n"
    "except ValueError:\n"
    "    u3_read_closed = True\n"
    "assert u3_read_closed\n"
    "csi.set_auto_exposure(False, exposure_us=2500)\n"
    "csi.set_auto_gain(False, gain_db=0)\n"
    "csi.set_auto_whitebal(False)\n"
    "pk = csi.stream_find_peak(min_luma=100, framesize=csi.HD, pixformat=csi.GRAYSCALE)\n"
    "pk_st = csi.stream_stats()\n"
    "assert pk is not None and pk['peak'] >= 100 and pk_st['w'] == 1280 and pk_st['h'] == 720\n"
    "pk960 = csi.stream_find_peak(min_luma=100, framesize=csi.HD960, pixformat=csi.GRAYSCALE)\n"
    "pk960_st = csi.stream_stats()\n"
    "assert pk960 is not None and pk960['peak'] >= 100 and pk960_st['w'] == 1280 and pk960_st['h'] == 960 and pk960_st['strip_ram_bytes'] == 20480\n"
    "assert proto.poll_rx() == -1\n"
    "assert min(3, 1, 2) == 1 and max(600.0, min(2400.0, 2500.0)) == 2400.0\n"
    "assert ('v=%.2f n=%d' % (1.25, 7)) == 'v=1.25 n=7' and f'ok={2+3}' == 'ok=5'\n"
    "assert bytearray(b'AB')[1] == 66 and list(enumerate((10, 20))) == [(0, 10), (1, 20)] and 'snapshot' in dir(csi)\n"
    "csi.deinit()\n"
    "print('[PASS] Step9 Stage1 MVP (Storage/Time/Math/Machine) OK')\n";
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
    void * volatile big_ptr = malloc(forbidden_img_bytes);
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

#if defined(TARGET_STM32H7_HW) && MINORCV_ENABLE_SELF_TESTS
static void run_hw_live_camera_bringup(void) {
    printf("\n=== OpenMV4 H7 R2 Real Hardware Dual-Mode Bring-Up ===\n");
    board_systick_init();
    dwt_init();

    int rc = csi_init();
    printf("  csi_init() -> rc=%d, backend=%s\n", rc, csi_get_backend_name());
    if (rc != CSI_OK) {
        printf("  [WARN] MT9M114 probe failed (check sensor module seating)\n");
        return;
    }

    /* Mode A: Regular Full-Frame QVGA RGB565 + 1-Cycle CIE Lab DTCM LUT */
    if (csi_set_pixformat(PIXFORMAT_RGB565) == CSI_OK &&
        csi_set_framesize(FRAMESIZE_QVGA) == CSI_OK) {
        printf("  [Mode A] QVGA RGB565 buffers=%lu, fb_avail=%lu KB\n",
               (unsigned long)csi_get_buffer_count(),
               (unsigned long)(fb_avail() / 1024U));

        image_t img;
        uint32_t t0 = board_millis();
        rc = csi_snapshot(&img, 1000U);
        uint32_t dt = board_millis() - t0;
        if (rc == CSI_OK) {
            imlib_statistics_t st;
            (void)imlib_get_statistics(&img, NULL, &st);
            printf("  [Mode A QVGA] %lux%lu (%lu KB) dt=%lums luma(min=%u mean=%u max=%u otsu=%u)\n",
                   (unsigned long)img.w, (unsigned long)img.h,
                   (unsigned long)(img.size / 1024U), (unsigned long)dt,
                   (unsigned)st.min_val, (unsigned)st.mean,
                   (unsigned)st.max_val, (unsigned)st.otsu_threshold);

            /* Benchmark Mode A 1-cycle CIE Lab LUT (Cold bake + Warm 1-cycle hit) */
            const imlib_threshold_t lab_th[2] = {
                IMLIB_THRESH_LAB(20, 85,  25, 127,  10, 127), /* Vivid Red   */
                IMLIB_THRESH_LAB(20, 90, -128, -22, 10, 127), /* Vivid Green */
            };
            const imlib_pipeline_cfg_t lab_cfg = {
                .lens_k1     = 0.0f,
                .denoise_3x3 = 0U,
                .morph_op    = IMLIB_MORPH_ERODE,
                .min_pixels  = 32U,
                .min_area    = 32U,
                .color_space = IMLIB_CS_LAB,
            };
            imlib_blob_t blobs[8];
            size_t cnt = 0U;
            imlib_lut_cache_invalidate();
            uint32_t c0 = dwt_cycles();
            (void)imlib_fused_find_blobs(&img, lab_th, 2U, NULL, &lab_cfg, blobs, 8U, &cnt, NULL);
            uint32_t cold_us = dwt_cycles_to_us(dwt_cycles() - c0, board_sysclk_hz());

            uint32_t c1 = dwt_cycles();
            (void)imlib_fused_find_blobs(&img, lab_th, 2U, NULL, &lab_cfg, blobs, 8U, &cnt, NULL);
            uint32_t warm_us = dwt_cycles_to_us(dwt_cycles() - c1, board_sysclk_hz());
            uint32_t fps = (warm_us > 0U) ? (1000000UL / warm_us) : 0U;
            printf("  [Mode A CIE Lab] cold=%lu us (65536 LUT bake+detect), warm=%lu us (%lu FPS), blobs=%lu\n",
                   (unsigned long)cold_us, (unsigned long)warm_us,
                   (unsigned long)fps, (unsigned long)cnt);
        }
    }

    /* Mode B: Zero-Framebuffer DCMI Line-Streaming (QVGA RGB565, VGA RGB565, HD 720p Gray!) */
    {
        const imlib_threshold_t lab_th[2] = {
            IMLIB_THRESH_LAB(20, 85,  25, 127,  10, 127),
            IMLIB_THRESH_LAB(20, 90, -128, -22, 10, 127),
        };
        const imlib_threshold_t bright_th[1] = { IMLIB_THRESH_GRAY(140U, 255U) };
        imlib_blob_t sblobs[8];
        size_t scnt = 0U;
        csi_stream_stats_t sst;

        rc = csi_stream_find_blobs(PIXFORMAT_RGB565, FRAMESIZE_QVGA, lab_th, 2U,
                                   IMLIB_CS_LAB, IMLIB_MORPH_ERODE, 32U, 32U,
                                   sblobs, 8U, &scnt, &sst, 1000U);
        printf("  [Mode B QVGA RGB565 Lab] rc=%d ram=%lu KB total=%lu us post_frame=%lu us ovr=%lu blobs=%lu\n",
               rc, (unsigned long)(sst.strip_ram_bytes / 1024U),
               (unsigned long)sst.total_us, (unsigned long)sst.post_frame_us,
               (unsigned long)sst.overruns, (unsigned long)scnt);

        rc = csi_stream_find_blobs(PIXFORMAT_RGB565, FRAMESIZE_VGA, lab_th, 2U,
                                   IMLIB_CS_LAB, IMLIB_MORPH_ERODE, 64U, 64U,
                                   sblobs, 8U, &scnt, &sst, 1000U);
        printf("  [Mode B VGA  RGB565 Lab] rc=%d ram=%lu KB (vs 614 KB FB!) total=%lu us post_frame=%lu us ovr=%lu blobs=%lu\n",
               rc, (unsigned long)(sst.strip_ram_bytes / 1024U),
               (unsigned long)sst.total_us, (unsigned long)sst.post_frame_us,
               (unsigned long)sst.overruns, (unsigned long)scnt);

        rc = csi_stream_find_blobs(PIXFORMAT_GRAYSCALE, FRAMESIZE_HD, bright_th, 1U,
                                   IMLIB_CS_RGB, IMLIB_MORPH_ERODE, 128U, 128U,
                                   sblobs, 8U, &scnt, &sst, 1500U);
        printf("  [Mode B HD 1280x720 Y8 ] rc=%d ram=%lu KB (vs 921 KB FB!) total=%lu us post_frame=%lu us ovr=%lu blobs=%lu\n",
               rc, (unsigned long)(sst.strip_ram_bytes / 1024U),
               (unsigned long)sst.total_us, (unsigned long)sst.post_frame_us,
               (unsigned long)sst.overruns, (unsigned long)scnt);
    }

    csi_deinit();
}

/* Standalone Pocket Camera Live Preview (1.8" ST7735 LCD + 1-Cycle CIE Lab Tracker).
 * Exits into interactive MicroPython REPL on Ctrl-C (0x03) over USB CDC or USART3! */
static void run_hw_standalone_lcd_preview(void) {
    printf("\n=== Standalone 1.8\" ST7735 LCD Live Preview (Press Ctrl-C for REPL) ===\n");
    (void)lcd_init(2U, 0); /* Portrait 128x160 (0xC0, MY|MX): 100% upright with USB at bottom! */

    if (csi_init() != CSI_OK ||
        csi_set_pixformat(PIXFORMAT_RGB565) != CSI_OK ||
        csi_set_framesize(FRAMESIZE_QVGA) != CSI_OK) {
        printf("  [WARN] Camera init failed; dropping directly into REPL\n");
        return;
    }

    const imlib_threshold_t lab_th[3] = {
        IMLIB_THRESH_LAB(20, 85,  22, 127,    8, 127), /* Class 1: Vivid Red   -> Yellow box  */
        IMLIB_THRESH_LAB(20, 90, -128, -20,   8, 127), /* Class 2: Vivid Green -> Cyan box    */
        IMLIB_THRESH_LAB(15, 85, -25,  40, -128, -18), /* Class 3: Vivid Blue  -> Magenta box */
    };
    const imlib_pipeline_cfg_t lab_cfg = {
        .lens_k1     = 0.0f,
        .denoise_3x3 = 0U,
        .morph_op    = IMLIB_MORPH_ERODE,
        .min_pixels  = 48U,
        .min_area    = 48U,
        .color_space = IMLIB_CS_LAB,
    };

    uint32_t frames = 0U;
    uint32_t last_log_ms = board_millis();

    /* Flush any power-on noise bytes on floating USART3_RX (P5) when CH343P is unplugged */
    while (board_uart_try_getc() >= 0) {
    }

    for (;;) {
        /* Break into MicroPython REPL ONLY on explicit Ctrl-C (0x03), never on floating RX noise! */
        int ch;
        int stop_preview = 0;
        while ((ch = board_uart_try_getc()) >= 0) {
            if (ch == 0x03) {
                stop_preview = 1;
                break;
            }
        }
        if (stop_preview) {
            printf("\n  [PREVIEW] Ctrl-C received -> entering MicroPython REPL\n");
            break;
        }

        image_t img;
        if (csi_snapshot(&img, 500U) != CSI_OK) {
            continue;
        }

        imlib_blob_t blobs[8];
        size_t count = 0U;
        uint32_t c0 = dwt_cycles();
        (void)imlib_fused_find_blobs(&img, lab_th, 3U, NULL, &lab_cfg, blobs, 8U, &count, NULL);
        uint32_t alg_us = dwt_cycles_to_us(dwt_cycles() - c0, board_sysclk_hz());

        /* Draw thick 2-pixel bounding boxes & centroid crosshairs on detected Lab blobs */
        for (size_t i = 0U; i < count; ++i) {
            uint16_t color = (blobs[i].code & 1U) ? 0xFFE0U
                           : ((blobs[i].code & 2U) ? 0x07FFU : 0xF81FU);
            (void)imlib_draw_rectangle(&img, blobs[i].x, blobs[i].y, blobs[i].w, blobs[i].h, color);
            if (blobs[i].w > 2U && blobs[i].h > 2U) {
                (void)imlib_draw_rectangle(&img,
                                           (uint16_t)(blobs[i].x + 1U), (uint16_t)(blobs[i].y + 1U),
                                           (uint16_t)(blobs[i].w - 2U), (uint16_t)(blobs[i].h - 2U),
                                           color);
            }
            (void)imlib_draw_cross(&img, blobs[i].cx, blobs[i].cy, 6U, 0xFFFFU);
        }

        (void)lcd_display_image(&img);
        frames++;

        uint32_t now = board_millis();
        if (frames == 1U || (uint32_t)(now - last_log_ms) >= 3000U) {
            printf("  [LIVE LCD] frames=%lu alg=%lu us blobs=%lu (send Ctrl-C for REPL)\n",
                   (unsigned long)frames, (unsigned long)alg_us, (unsigned long)count);
            last_log_ms = now;
        }
    }

    csi_deinit();
}
#endif

#if defined(TARGET_STM32H7_HW) || !MINORCV_ENABLE_SELF_TESTS
static void run_flash_main_if_present(void) {
    if (!storage_has_main()) {
        return;
    }

    size_t len = 0U;
    const char *src = storage_get_main(&len);
    if (src == NULL || len == 0U) {
        return;
    }

    printf("[BOOT] Flash main.py found (%lu B) - press Ctrl-C within 250ms for safe REPL\n",
           (unsigned long)len);

    /* Drain floating power-on noise bytes before listening for explicit Ctrl-C */
    while (board_uart_try_getc() >= 0) {
    }

    uint32_t t0 = board_millis();
    while ((uint32_t)(board_millis() - t0) < 250U) {
        if (board_uart_try_getc() == 0x03) {
            printf("[BOOT] Ctrl-C safe-mode -> skipping main.py, entering REPL\n");
            return;
        }
        __asm__ volatile("wfi");
    }

    printf("[BOOT] Executing Flash main.py...\n");
    int rc = mpy_runtime_exec_buf(src, len);
    /* Always release user UART3 before entering REPL so USART3 console is never deadlocked */
    board_user_uart_release();
    if (rc != 0) {
        csi_deinit();
        hw_pwm_deinit_all();
    }
    printf("[BOOT] Flash main.py exited (rc=%d) -> entering REPL\n", rc);
}
#endif

int main(void) {
    /* Touch DTCM hot sentinel so linker keeps section non-empty */
    s_dtcm_hot_sentinel[0] = 0xCAFEBABEU;

    /* Initialize console UART & 1 ms SysTick immediately so board_millis() is live */
    board_init();
    board_systick_init();

    /* Unbuffered stdout so every printf flushes immediately */
    setvbuf(stdout, NULL, _IONBF, 0);

    printf("\n------------------------------------------------------------\n");
    printf("minorCV Embedded Vision Firmware (%s)\n",
           MINORCV_ENABLE_SELF_TESTS ? "Self-Test Mode" : "Application App Mode");
    printf("Target : %s\n", board_target_name());
    printf("SYSCLK : %lu MHz  |  Reset: %s\n",
           (unsigned long)(board_sysclk_hz() / 1000000UL),
           board_reset_cause_name());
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
    /* Real silicon bring-up: Mode A CIE Lab + Mode B Zero-FB Streaming + Live LCD Preview */
    (void)run_step8_bugfix_tests();
    run_hw_live_camera_bringup();
    run_imlib_benchmarks();
    if (storage_has_main()) {
        mpy_runtime_init();
        run_flash_main_if_present();
    } else {
        run_hw_standalone_lcd_preview();
        printf("\n=== OpenMV4 H7 R2 MicroPython REPL Ready (USART3 P4/P5 @ 921600) ===\n");
        mpy_runtime_init();
    }
#else
    /* Step 2: Asynchronous Virtual CSI capture pipeline test (5 frames) */
    (void)run_step2_virtual_csi_test();

    /* Step 3: Pure C imlib blob detection + binary UART protocol test */
    (void)run_step3_imlib_and_protocol_test();

    /* Step 8 (C): Mode B DBM ring overrun, MORPH_OPEN guard, label overflow & DMA2D span */
    (void)run_step8_bugfix_tests();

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
    /* Clean application mode: fast boot (<100 ms) into Flash main.py or REPL */
    dwt_init();
    mpy_runtime_init();
    run_flash_main_if_present();
#endif

    /* Enter interactive MicroPython REPL; handle Ctrl-D soft-reboot cleanly
     * so stray Ctrl-D can NEVER leave the MCU stranded in a dead WFI loop! */
    for (;;) {
        mpy_runtime_repl();
        printf("\nMPY: soft reboot\n");
        csi_deinit();
        hw_pwm_deinit_all();
        board_user_uart_release();
        mpy_runtime_deinit();
        mpy_runtime_init();
    }
    return 0;
}
