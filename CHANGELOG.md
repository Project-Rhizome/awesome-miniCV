# Changelog

All notable milestones of **awesome-miniCV** are documented in this file.

## [0.2.0] - 2026-12-14

### Added
- **Dual-Mode Vision Engine**:
  - **Mode A**: 64 KB zero-wait DTCM 1-cycle CIE Lab (D65) direct-mapped lookup table with inter-frame threshold caching (`1,222 us` / `818 FPS` on real STM32H743 @ 480 MHz, `14.9x` faster than OpenMV v4.8.1).
  - **Mode B**: Zero-framebuffer DCMI + DMA2 hardware Double-Buffer Mode (DBM) 8-line ping-pong streaming (`csi.stream_find_blobs`), running **VGA 640×480 RGB565 CIE Lab** and **HD 1280×720 Grayscale** in 20 KB RAM with zero external SDRAM.
- **Standalone Pocket Camera Output**: Bare-metal 15 MHz SPI2 ST7735S 1.8" LCD driver (`ports/stm32h7/lcd_st7735.c`) with upright `128×160` portrait preview (`rotation=2`) and real-time R/G/B CIE Lab tracking overlays.
- **Live Web & Desktop Tooling**: Pure-stdlib local web inspector (`tools/live_web.py`), bit-exact RGB565 frame grabber (`tools/grab_frame.py`), and `minorcv_studio.py`.
- **Step 8 Bugfix & Edge-Case Verification Suite**:
  - Race-free Mode B DBM strip ring (`common/csi_stream_ring.h`) with accurate mid-frame overrun vs lossless frame-end detection.
  - Explicit `IMLIB_ERR_UNSUPPORTED` / `ValueError` rejection for unsupported `MORPH_OPEN` in Mode B streaming.
  - `labels_overflow` telemetry across `imlib_find_blobs`, `imlib_fused_find_blobs`, and Mode B streaming.
  - Framebuffer-generation stale-pointer protection (`img.is_valid()` + `RuntimeError`) for zero-copy MicroPython `Image` objects.
  - Exact 2D ROI D-Cache span calculation (`image_roi_span_bytes`) for DMA2D in `ports/stm32h7/hw_accel.c`.
- **Repository Metadata & CI**: Added MIT `LICENSE`, `CITATION.cff`, `CONTRIBUTING.md`, `.editorconfig`, GitHub issue forms, and GitHub Actions CI workflow.

### Fixed
- Fixed `csi.stream_find_blobs()` return-value unpacking mismatch in `tools/grab_frame.py`, `tools/live_web.py`, and `README.md`.
- Fixed unused-function warnings in `src/main.c` when building `STM32H7_HW` with `ENABLE_SELF_TESTS=OFF`.

## [0.1.0] - 2026-12-07 ~ 2026-12-14

### Added
- Zero-HAL STM32H743 bare-metal boot stack (`startup_stm32h743.s`, `stm32h743.ld`, MPU/L1 I+D Cache, VOS0 480 MHz clock tree, DMA1 USART3/USART1, software ROM DFU via `csi.dfu()`).
- Strict multi-domain memory architecture: ITCM hot code relocation, DTCM hot tables + 32 KB stack guard, AXI SRAM upward framebuffer + downward 32B-aligned `fb_alloc` LIFO pool, D2 SRAM DMA + 64 KB C heap + 128 KB MicroPython GC heap.
- Pure-C `imlib` vision library: 32-pixel bit-parallel single-pass fused pipeline (`pipeline.c`), SIMD 3×3 morphology/Sobel/median/regression (`filter.c`, `features.c`), histogram + Otsu (`stats.c`), RLE + Union-Find (`blob.c`).
- Full OpenMV4 H7 R2 MT9M114 ISP bring-up (24 MHz TIM1 XCLK, I2C1 SCCB, CCM/AWB/AE 5×5 window sync, DCMI + DMA2 multi-burst).
- Zero-copy MicroPython bindings (`csi`, `image`, `lcd`, `proto`), `0xAA55 + CRC16` binary protocol, and Renode Step 0–7 simulation CI.
