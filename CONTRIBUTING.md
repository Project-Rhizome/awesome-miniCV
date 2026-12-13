# Contributing to awesome-miniCV

Thank you for your interest in contributing to **awesome-miniCV**!

## Architectural Redlines

Before modifying firmware or vision kernels, please read [ARCHITECTURE.md](ARCHITECTURE.md) and observe these strict STM32H743 constraints:

1. **Zero STM32Cube HAL & Zero Image `malloc()`**:
   - All image buffers live in AXI SRAM (`_fb_base .. _fb_end`).
   - All algorithm scratch memory uses `fb_alloc_mark()` / `fb_alloc()` / `fb_alloc_free_till_mark()` with zero leaks.
   - Standard `_sbrk` is hard-capped to `.d2_heap` (64 KB); MicroPython GC heap is locked to `.d2_mpy_heap` (128 KB).
2. **Hardware/Simulation Separation**:
   - Keep `lib/imlib/`, `common/`, `protocol/`, and `modules/` free of raw peripheral register accesses or target `#ifdef` branches.
   - Place backend-specific drivers strictly inside `ports/stm32h7/` or `ports/renode/`.
3. **32-Byte D-Cache Line Alignment & Coherency**:
   - Any buffer shared with DMA1/DMA2/DMA2D/DCMI must either live in MPU Non-Cacheable `.d2_dma` or perform explicit 32-byte aligned `scb_clean_dcache_by_addr()` / `scb_invalidate_dcache_by_addr()`.
4. **ITCM / DTCM Budgets**:
   - Keep `.itcm_code` comfortably below 64 KB and preserve at least 32 KB MSP main stack in DTCM (enforced by linker `ASSERT` in `stm32h743.ld`).

## Local Development & Verification

### Prerequisites
- `arm-none-eabi-gcc` (13.2+ / 15.x with Binutils >= 2.39)
- `cmake` (>= 3.20) & `ninja`
- `python3` (>= 3.10)
- `renode` (for headless Step 0–8 firmware verification)

### Run Full Local Regression (Windows PowerShell)
```powershell
powershell -ExecutionPolicy Bypass -File tools/run_regression.ps1
```

### Run Host Python Self-Tests (Cross-Platform)
```bash
python3 tools/proto_parser.py --self-test
python3 tools/minorcv_studio.py --self-test
python3 tools/grab_frame.py --self-test
python3 tools/live_web.py --self-test
```

## Pull Request Checklist

- [ ] All four targets (`build-renode`, `build-renode-app`, `build-hw`, `build-hw-release`) build cleanly with **0 compiler warnings**.
- [ ] All host Python self-tests pass.
- [ ] Renode headless regression passes `Step0` through `Step8` (C + MicroPython).
- [ ] Any new algorithm kernel reports `0 B` `fb_alloc` leak and includes unit/regression assertions.
- [ ] Commit messages follow Conventional Commits (`feat:`, `fix:`, `perf:`, `docs:`, `ci:`, `refactor:`).
