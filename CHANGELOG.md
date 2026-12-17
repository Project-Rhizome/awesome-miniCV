# Changelog

All notable milestones of **awesome-miniCV** are documented in this file.

## [0.3.1] - 2026-12-17

### Performance & Hardware Landing
- **Zero-Spill Full 16-bit SIMD `sobel_3x3` (`common/arm_dsp.h`, `lib/imlib/filter.c`)**:
  - Added `arm_pkhbt`, `arm_pkhbt_lsl16`, `arm_pkhtb`, `arm_pkhtb_asr16`, `arm_sel`, `arm_abs2_s16`, and `arm_ge2_s16_sel` with portable C fallbacks.
  - Replaced scalar-unpacked Sobel row loops with zero-spill, 4-byte-aligned dual-16-bit Cortex-M7 SIMD loops (`PKHBT/PKHTB` + 2-insn `SSUB16/SEL` `|g|` + `SSUB16/SEL` threshold) and 4-word unrolled ITCM row copy.
  - Verified 100% bit-exact parity (`Step 8E` exhaustive test on odd widths and thresholds `0/1/80/255`): Renode VGA Grayscale improved **1.92×** (`5.45M → 2.84M cyc`, 169 FPS) and QVGA RGB565 **1.42×** (`1.79M → 1.26M cyc`, 379 FPS); real STM32H743 silicon improved to **`4.03M cyc` (`8,393 μs`, 119 FPS)** on VGA Grayscale and **`1.90M cyc` (`3,967 μs`, 252 FPS, 1.32× over 5,222 μs)** on QVGA RGB565.
- **Mode A Background Continuous Multi-Buffering + 30 FPS Web IDE Continuous JPEG Streaming (`ports/stm32h7/stm32_csi.c`, `ports/stm32h7/board_stm32h7.c`, `modules/py_proto.c`, `tools/grab_frame.py`, `tools/live_web.py`)**:
  - Implemented VSYNC/DCMI background continuous capture for Mode A when `s_buf_count >= 2` (QVGA RGB565 double-buffered at 30 FPS, QVGA/QQVGA Gray triple-buffered), keeping single-buffered modes (VGA Gray 300 KB) strictly single-shot, with thread-context Pre-DMA + Post-DMA D-Cache invalidation, stale-frame rejection (`>= 150 ms`), and clean `mode_a_cont_stop()` across Mode A/B switches and reconfig.
  - Routed active USB CDC console output directly to USB2 FS (eliminating 921.6 kbps USART3 TX throttling on `COM7`) while preserving automatic fallback to `COM6` (`USART3`).
  - Added `proto.poll_rx()`, board-side `_mcv_stream()` with live 1-byte mode/scale/codec switching and graceful `Ctrl-C` (`MCV_STOP`) exit, and stateful `FrameStreamReader` + `in_waiting` non-blocking reads. Real-silicon `COM7` Web IDE QVGA JPEG streaming jumped from **~9.5 FPS → 30.2–30.4 FPS (3.2×)**.
- **Mode B Full-Array `1280×960` (`csi.HD960`) Grayscale & `1280×720` RGB565 CIE Lab (`common/omv_csi.h`, `modules/py_csi.c`, `ports/stm32h7/stm32_csi.c`, `lib/imlib/pipeline.c`)**:
  - Added `FRAMESIZE_960P` (`csi.HD960`) with transactional Mode A `MemoryError` protection and dynamic MT9M114 `1296×976` full-array readout windowing for 1280px modes (exact `1,228,800` pixels verified on silicon).
  - Upgraded `pipe_link_runs_row()` from $O(R^2)$ to $O(R)$ monotonic two-pointer scan while keeping 4-pixel zero-spill RGB565 ingest in `lib/imlib/pipeline.c` (eliminating Cortex-M7 register spilling and recovering ~90k cycles on QVGA fused detection).
  - Real-silicon Mode B verified lossless (`overruns == 0`, `labels_overflow == 0`): `1280×960` Grayscale blobs (`20 KB` RAM, `12.05 ms`, `post_frame=100 μs`), `1280×960` Grayscale sub-pixel peak (`20 KB` RAM, `27.17 ms`, exact `1,228,800` px), and `1280×720` RGB565 CIE Lab blobs (`40 KB` RAM, `17.62 ms`, `post_frame=195 μs`).

### Fixed (Full-Coverage Hardware Audit)
- **MicroPython Builtins (`mpy_port/mpconfigport.h`)**: Enabled `MIN_MAX`, `STR_OP_MODULO`, `BYTEARRAY`, `ENUMERATE`, `DIR`, `REVERSED`, and `FSTRINGS` (+5.2 KB Flash, 0 B ITCM/DTCM), fixing `NameError`/`TypeError` when running `examples/laser_turret_720p/main.py` (`min`/`max`/`%`) and `examples/highspeed_line_follower/main.py` (`%`) on real hardware.
- **Rotation-Invariant Line Regression Confidence (`lib/imlib/features.c`)**: Replaced Pearson $r^2 = \mathrm{cov}^2/(v_x v_y)$ (which collapsed to `0` on perfectly vertical/horizontal straight lines where $\mathrm{cov} = 0$) with rotation-invariant PCA linearity $L = \sqrt{(v_x - v_y)^2 + 4\mathrm{cov}^2}/(v_x + v_y)$ so `imlib_get_regression()` and `highspeed_line_follower` hold `magnitude ≈ 96` on straight tracks while staying `0` on isotropic blobs.
- **Phase-Safe `time.sleep_us()` (`modules/py_time.c`)**: Changed `>= 2000 μs` WFI split to sleep `(us / 1000) - 1` ms and finish the exact remainder via `DWT CYCCNT`, eliminating up to 999 μs SysTick phase truncation (`time.sleep_us(1500)` now measures `~1510 μs` on silicon).
- **Live `Ctrl-C` `KeyboardInterrupt` for User Loops & Bank 2 `main.py` (`mpy_port/`, `ports/stm32h7/`)**: Enabled `MICROPY_KBD_EXCEPTION` with an ITCM `MICROPY_VM_HOOK_LOOP` + non-destructive `board_uart_consume_if(0x03)` (leaving non-`Ctrl-C` bytes intact for `proto.poll_rx()`) and `mp_hal_delay_ms()` early break, allowing Web IDE soft-reboot and Studio REPL push to cleanly interrupt running `while True:` scripts and autostarting `main.py`.
- **Host Tools Audit Fixes (`tools/live_web.py`, `tools/grab_frame.py`, `tools/minorcv_studio.py`, `tools/proto_parser.py`)**:
  - `live_web.py`: Always grab raw RGB565 in `pick_lab_roi()` when not in lossless Mode 0 (preventing Sobel/Otsu/overlay pollution); sync Mode 1 active button on Lab apply; add `/frame.download` with MIME-matched `Content-Disposition`; harden soft-reboot recovery with autostarting `main.py`.
  - `grab_frame.py`: Fix `--live` Mode B button to `wait_prompt=True` + restore `QVGA RGB565`, wrap `_mcv_stream()` in `try/except KeyboardInterrupt`, and raise Windows USB RX buffer to 256 KB.
  - `minorcv_studio.py` & `proto_parser.py`: Raise max payload from `240` to `313` B (supporting all 16 blobs = `297 B`), add `parse_stream_consume()` to eliminate split-packet drops on UART, prioritize `1209:5301` USB CDC + `dtr=True`, make Studio REPL push pace paste-mode reliably, and fix Studio's "Run Renode" hex-line regex (`sleep 18`) to parse Renode-prefixed Step 3 frames.
- **Deep QA & Real-Silicon Hardening (C/Drivers/MPY/Examples/Tools)**:
  - Fixed multi-class RLE `max_row_runs` (`w + 2`), `NaN`/`Inf` `lens_k1` validation, byte-mask `morph_op` guard, `imlib_stream_finish` leak-on-error, `imlib_get_regression` 0°/180° `rho` sign consistency & `>8` threshold check, `PROTO_MAX_PAYLOAD_SIZE` 16-blob capacity (`297 B`), and `minorcv_rx.h` embedded-frame resync & header-tear protection (`Step 8F`).
  - Fixed `UART(3)` prescaler for 1200 bps (`USART_PRESC = 1`), `USB2_OTG_FS` suspend cleanup & `O(1)` Ctrl-C flag, Bank 2 Flash erase IWDG feeding, `readline_init0()` UAF on `Ctrl-D` soft reboot, `time.sleep_us()` instant `Ctrl-C` interruption, generation-guarded `PWM`/`UART` handles & negative `duty_us` rejection, `examples/` deployment/timing/exposure fixes, and `live_web.py` chunked COM6 Flash upload + HTTP 400 validation + trailing-newline-safe script round-trip.

## [0.3.0] - 2026-12-17

### Added
- **Stage 1 Standalone Embedded Camera MVP (M0–M3)**:
  - **Bank 2 Flash Persistence (`storage` module)**: Dedicated 128 KB `USER_CFG` (Bank 2 Sector 6 `0x081C0000`) and 128 KB `USER_SCRIPT` (Bank 2 Sector 7 `0x081E0000`) with zero-HAL 256-bit Flash Word programming (payload-first atomic header commit, 5 s erase timeout), RWW execution, IEEE CRC32 validation, fast `build-hw-app` production boot (~250 ms to REPL / ~500 ms to `main.py` after USB soft-disconnect settle and the 250 ms `Ctrl-C` safe-mode escape hatch).
  - **Control & Math Bindings**: Enabled hardware-FPU `math`, glitch-free monotonic `time` (`board_millis() + SYSTICK->VAL` `ticks_us`, overflow-safe `sleep_us`), and `machine` (`Pin`, 6-channel hardware `PWM` with shared-timer conflict protection and LCD-conflict-free `P9=TIM4_CH3` & `P1=TIM12_CH1`, active-low `LED(1/2/3)`, hardware `IWDG1` `WDT`, `UART(3)` with soft-reboot auto-release, `reset`, `reset_cause`, `usb_connected`, `dfu`).
  - **CSI Cache & Timeout Hardening**: Pre-DMA + post-DMA D-Cache invalidation (preventing Write-Back dirty-line eviction), clean DMA2 stop-and-drain sequencing across Mode A/Mode B, and automatic MT9M114 pipeline re-sync after consecutive DCMI timeouts.
- **Stage 2 Field Usability & Single-Cable High-FPS Streaming (M4–M7)**:
  - **MT9M114 Manual ISP Controls**: `csi.set_auto_exposure(enable, exposure_us)`, `csi.set_auto_gain(enable, gain_db)`, and `csi.set_auto_whitebal(enable)` for deterministic lighting.
  - **Zero-Malloc Baseline JPEG Stream (`lib/imlib/jpeg.c`, `CMD 0x21`)**: Fixed-point AAN FDCT YCbCr 4:2:0 / Grayscale encoder using the 112 KB `.axi_reserved` buffer (`proto.encode_jpeg`, `proto.send_jpeg`), shrinking QVGA RGB565 frames from 150 KB to ~2–12 KB (~9.5 FPS over single-cable Web IDE REPL polling).
  - **Zero-HAL Single-Cable USB 2.0 FS CDC-ACM (`ports/stm32h7/usb_cdc_stm32h7.c`)**: Native `USB2_OTG_FS` (`PA11/PA12`, `HSI48 + CRS USB2 SOF`) virtual COM port (`VID:PID 1209:5301`, Windows/Linux/macOS inbox driver, zero external CH343P needed) freeing hardware `USART3 (P4/P5)` for `machine.UART(3)` chassis/flight-controller telemetry.
  - **Zero-Dependency Web IDE (`tools/live_web.py`)**: Fast JPEG live stream, interactive drag-box CIE Lab threshold picker (5%–95% percentile), AE/AWB lock controls, and online Bank 2 Flash `main.py` editor/burner/reboot/DFU.
- **Stage 3 High-Value Vision & Turnkey Examples (M8)**:
  - **Mode B HD 720p Sub-Pixel Peak Tracker (`csi.stream_find_peak`)**: 20 KB ping-pong DMA strip streaming with 3×3 intensity-weighted sub-pixel centroiding for laser/hotspot tracking.
  - **Turnkey Examples & Host Decoder**: Added `examples/laser_turret_720p/main.py`, `examples/highspeed_line_follower/main.py`, and single-header C99 decoder `examples/host_c_decoder/minorcv_rx.h`.
  - **Renode Step 9 CI**: Extended `tools/run_regression.ps1` and `src/main.c` to verify `storage`, `time`, `math`, `machine`, `proto.encode_jpeg`, manual ISP hooks, and `csi.stream_find_peak`.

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
