<div align="center">

# awesome-miniCV

**把单颗 STM32H743 压榨到物理极限的零 HAL 裸机嵌入式视觉框架**

*Zero-HAL Bare-Metal Cortex-M7 @ 480 MHz · Dual-Mode (64 KB DTCM 1-Cycle CIE Lab + Zero-FB 960p/720p Line-Streaming & Sub-Pixel Peak) · Mode A Continuous Double-Buffering + 30 FPS Single-Cable USB CDC JPEG Stream · Bank 2 Flash Autostart + Hardware PWM/WDT · 1.8" SPI2 15 MHz LCD · Embedded MicroPython · Renode Step 0–9 CI · Zero-Dependency Web IDE*

[![Release](https://img.shields.io/badge/Version-v0.3.1-0A7E8C?style=for-the-badge)](CHANGELOG.md)
[![Hardware](https://img.shields.io/badge/Real%20Silicon-OpenMV4%20H7%20R2%20%40%20480MHz-03234B?style=for-the-badge&logo=stmicroelectronics)](ports/stm32h7/)
[![Mode A](https://img.shields.io/badge/Mode%20A%20CIE%20Lab-786%20FPS%20(1.27ms)-E53935?style=for-the-badge)](lib/imlib/imlib_dtcm.c)
[![Mode B](https://img.shields.io/badge/Mode%20B%20Zero--FB-960p%20in%2020KB%20RAM-1565C0?style=for-the-badge)](ports/stm32h7/stm32_csi.c)
[![Speedup](https://img.shields.io/badge/vs%20OpenMV%20v4.8.1-14.3x%20Faster-FF6F00?style=for-the-badge)](lib/imlib/pipeline.c)
[![Runtime](https://img.shields.io/badge/Runtime-MicroPython%20Zero--Copy-2B2728?style=for-the-badge&logo=python)](modules/)
[![CI](https://img.shields.io/github/actions/workflow/status/Project-Rhizome/awesome-miniCV/ci.yml?branch=main&style=for-the-badge&label=Renode%20Step%200-9%20CI)](https://github.com/Project-Rhizome/awesome-miniCV/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-MIT-00A86B?style=for-the-badge)](LICENSE)

</div>

---

## 一句话亮点

在**没有任何外挂 SDRAM、0 行 STM32Cube HAL、0 次 `malloc` 分配图像**的约束下，`awesome-miniCV` 从启动向量表 `Reset_Handler` 到 MicroPython REPL、1.8" 脱机掌机屏和浏览器实时验收台全栈手写打通，在真实 **OpenMV4 H7 R2（STM32H743VI Rev V @ 480 MHz + MT9M114）** 上实现了两项突破传统框架上限的物理极限能力：

1. **算力突破（同板实硅快官方 OpenMV v4.8.1 最高 14.3×）**：
   - 将 **65,536 色 RGB565 → CIE Lab 查表** 预烘焙进零等待 **64 KB DTCM**（单条 `LDRB` = **1 周期/像素**），与 **32 像素/指令位并行形态学** + **硬件 `RBIT/CLZ` 跳边 RLE 并查集** 融进单遍流水线；
   - 实硅 QVGA `320×240` CIE Lab 融合腐蚀找色块仅 **`1,271 μs`（786 FPS）**，线性回归巡线仅 **`594 μs`（1,680 FPS）**。
2. **内存墙突破（无外挂 SDRAM 跑通 VGA/720p 彩色 & 全阵列 960p 灰度）**：
   - 独创 **Mode B 零帧缓冲 DCMI + DMA2 硬件双缓冲行流（Double-Buffer Line-Streaming）**——彻底抛弃整帧缓冲，仅用 **10–40 KB 乒乓条带**在 DMA 采图的同时让 480 MHz CPU 并行算完当前条带；
   - 同一块 OpenMV4 H7 R2 上，官方固件在 VGA 灰度即报 `Frame buffer overflow`，而 `awesome-miniCV` 实测 **VGA `640×480` RGB565 CIE Lab（20 KB vs 614 KB，`ovr=0`）**、**HD `1280×720` RGB565 CIE Lab（40 KB vs 1,843 KB，`17.6 ms/帧`，`ovr=0`）** 与 **全传感器阵列 `1280×960`（`csi.HD960`，1.23 MP，20 KB vs 1,228 KB，`10.0–10.3 ms/帧`，精确 1,228,800 像素，`ovr=0`）** 全部零溢出跑通！

---

## 实硅战报（OpenMV4 H7 R2 · STM32H743VI Rev V @ 480 MHz VOS0）

以下所有数据均在同一块物理 **OpenMV4 H7 R2（`DBGMCU_IDCODE=0x20036450`, 480 MHz VOS0, 16 KB L1 I/D-Cache, MT9M114）** 上通过 Cortex-M7 `DWT->CYCCNT` 逐周期实测（[bench_imlib.c](src/bench_imlib.c)），**零估算、零水分、零内存泄漏**：

### 1. 同板 1:1 硬碰硬：`awesome-miniCV` vs 官方 OpenMV v4.8.1

| 生产级视觉任务（QVGA `320×240` RGB565 / VGA `640×480` / HD `1280×720`） | 官方 OpenMV v4.8.1 真机 | **`awesome-miniCV` 真机实测** | **同板实硅提升** | `fb_alloc` 峰值 |
| :--- | ---: | ---: | :---: | ---: |
| **CIE Lab 融合腐蚀 + `find_blobs` (QVGA RGB565)** | 18,251 μs (54.8 FPS) | **1,271 μs (786 FPS)**（Mode A） | **14.3×** | 18,656 B |
| **RGB 融合腐蚀 + `find_blobs` (QVGA RGB565)** | 18,251 μs (54.8 FPS) | **1,395 μs (716 FPS)**（Mode A） | **13.08×** | 18,656 B |
| **`find_blobs` (QVGA RGB565)** | 7,089 μs (141.1 FPS) | **1,344 μs (744 FPS)** | **5.27×** | 18,656 B |
| **`get_regression` 巡线拟合 (QVGA RGB565)** | 3,474 μs (287.9 FPS) | **594 μs (1,680 FPS)** | **5.85×** | **0 B** |
| **`get_statistics` 直方图 + Otsu (QVGA RGB565)** | 8,987 μs (111.3 FPS) | **2,527 μs (395 FPS)** | **3.56×** | **0 B** |
| **`binary` 二值化 (QVGA RGB565)** | 5,758 μs (173.7 FPS) | **1,129 μs (885 FPS)** | **5.10×** | **0 B** |
| **`erode_3x3` / `sobel_3x3` (QVGA RGB565)** | 8,209 μs / — | **5,074 μs / 3,724 μs (268 FPS)** | **1.62× / SIMD 加速** | **0 B** |
| **`sobel_3x3` 全向量 16-bit SIMD (VGA `640×480` 灰度)** | ❌ 爆内存 | **8,393 μs (119 FPS, Renode 1.92×)** | **零溢出零栈溢出** | **0 B** |
| **Mode A：VGA `640×480` 灰度全帧实拍 + 融合找色块** | ❌ `Frame buffer overflow` | **实拍成功 + 2,939 μs (340 FPS)** | **无 SDRAM 突破** | 18,656 B |
| **Mode B：QVGA `320×240` RGB565 Lab 零帧缓冲行流** | 不支持 | **10 KB RAM · `post_frame=33–75 μs` · `ovr=0`** | **省 93% RAM** | **10 KB** |
| **Mode B：VGA `640×480` RGB565 Lab 零帧缓冲行流** | ❌ 需 614 KB 爆内存 | **20 KB RAM · `post_frame=59–105 μs` · `ovr=0`** | **省 96.7% RAM** | **20 KB** |
| **Mode B：HD `1280×720` 灰度 / RGB565 Lab 零帧缓冲行流** | ❌ 需 921 KB / 1.84 MB | **20 KB (7.5–9.1 ms) / 40 KB (17.6 ms) · `ovr=0`** | **省 97.8% RAM** | **20 / 40 KB** |
| **Mode B：全阵列 `1280×960` (`csi.HD960`) 灰度行流 / 亚像素峰值** | ❌ 需 1.23 MB 爆内存 | **20 KB RAM · 10.0–10.3 ms (blobs) / 26.9 ms (peak) · `ovr=0`** | **省 98.4% RAM** | **20 KB** |
| **Web IDE 单线 USB CDC (`COM7`) QVGA JPEG 连续预览** | — | **30.0–30.2 FPS (满帧锁传感器；CH343P `COM6` 兼容 12 FPS)** | **后台双缓冲+连续推流** | **0 B 额外** |

### 2. 单遍融合算子 vs 已优化非融合 3 遍（16 KB L1 D-Cache 带宽墙实证）

| 分辨率与格式（真机 480 MHz） | 已优化非融合 3 遍 | **单遍融合算子 (`fused_find_blobs`)** | **实硅加速** | **AXI SRAM 带宽流量** |
| :--- | ---: | ---: | :---: | :---: |
| **QVGA `320×240` RGB565 (150 KB)** | 3,617,429 cyc (7.54 ms) | **669,784 cyc (1.40 ms / 716 FPS)** | **5.40×** | **750 KB → 150 KB (-80%)** |
| **VGA `640×480` GRAY (300 KB)** | 5,168,148 cyc (10.77 ms) | **1,410,969 cyc (2.94 ms / 340 FPS)** | **3.66×** | **1,500 KB → 300 KB (-80%)** |

---

## 核心架构与双模式设计

### 1. STM32H743 全片硅资源精细编排（~233.5 KB 生产固件 + Bank 2 用户脚本区）

```mermaid
flowchart LR
    subgraph FLASH["FLASH (2 MB Dual-Bank RWW)"]
        BOOT["Bank 1 (0x08000000, 1792 KB | 实占 ~233.5 KB): Firmware + ISP + MPY + JPEG + USB CDC"]
        UFLASH["Bank 2 (0x081C0000, 2x128 KB): USER_CFG (Sector 6) + USER_SCRIPT main.py (Sector 7)"]
    end
    subgraph ITCM["ITCM (0x00000000, 64 KB, 0-WS | 实占 50.0 KB / 76.3%)"]
        HOTCODE["imlib Hot Kernels + Zero-Spill SIMD Sobel + Fused Pipeline + mp_execute_bytecode"]
    end
    subgraph DTCM["DTCM (0x20000000, 128 KB, 0-WS | 实占 ~80.0 KB / 61.1%)"]
        LUT["64 KB Direct RGB565/CIE-Lab LUT + 8 KB 3-Row Ring + 32 B Boot Magic + >=32 KB MSP Stack"]
    end
    subgraph AXI["AXI SRAM (0x24000000, 512 KB, Write-Back)"]
        FB["Mode A: Background Continuous Multi-FB / Mode B: 10-40 KB Ping-Pong Strips (400 KB Pool)"]
        FBA["fb_alloc 32B-Aligned LIFO Stack (grows DOWN) + 112 KB .axi_reserved JPEG Buffer"]
    end
    subgraph D2["D2 SRAM (0x30000000, 288 KB | 物理隔离图像池)"]
        DMA[".d2_dma 32 KB (MPU Non-Cacheable): USART3 DMA1 + USB2 CDC + Proto TX"]
        CHEAP[".d2_heap 64 KB (Hard-capped _sbrk)"]
        MPY[".d2_mpy_heap 128 KB (MicroPython GC Heap)"]
    end

    BOOT -. "Startup Copy" .-> ITCM
    UFLASH -. "CRC32 Boot Autostart" .-> MPY
    FB -- "Mode A: 1x Read / Mode B: DMA2 DBM Strip" --> HOTCODE
    HOTCODE -- "1-Cycle LDRB + 32px Bit-Parallel Morph" --> LUT
    HOTCODE -- "Zero-Copy Image / Blob / Peak" --> MPY
    MPY -- "Single-Cable USB CDC / JPEG 0x21 / UART3 / PWM / LCD" --> DMA
```

### 2. Mode A vs Mode B 随心切换

| 维度 | Mode A：全帧融合模式 (`csi.snapshot()` + `img.*`) | Mode B：零帧缓冲行流模式 (`csi.stream_find_blobs()`) |
| :--- | :--- | :--- |
| **底层机制** | 32B 对齐后台连续双/三缓冲（单缓冲自动保底单次快照）+ Pre/Post-DMA D-Cache 失效 + 64 KB DTCM 1-Cycle CIE Lab 单遍融合 | DCMI + DMA2 硬件 Double-Buffer Mode (DBM) 8 行乒乓条带，DMA 采第 `N+1` 带的同时 CPU 并行算完第 `N` 带 |
| **内存占用** | QVGA 彩色 150 KB/帧（双缓冲后台连续 30 FPS）；VGA 灰度 300 KB（单缓冲安全单拍） | **QVGA 10 KB / VGA 彩色 20 KB / HD 720p 灰度 20 KB (彩色 40 KB) / 全阵列 960p 灰度 20 KB** |
| **适用场景** | 需要本地 LCD 实时显示、30 FPS 上位机连续 JPEG 预览、画框、滤波、边缘、巡线回归 | 远距离小目标（1.23 MP 激光点 / 720p 彩色产线追踪），只需坐标输出、无需留存整张大图 |

### 3. 完整真机驱动栈与独立控制闭环（零 HAL 手写）
- **MT9M114 完整 ISP 标定 + 动态全阵列窗口**（[stm32_csi.c](ports/stm32h7/stm32_csi.c)）：24 MHz TIM1 XCLK + I2C1 SCCB + onsemi Sensor Optimization & Errata 1/2 + PLL `24→48 MHz` + 3×3 CCM + 动态 AWB/AE 5×5 窗口 + **1280px 全 `1296×976` 读出窗口（精确 1,228,800 像素 960p）与 ≤640px 30 FPS 窗口自动切换** + **手动曝光 / 增益 / 白平衡锁定** + Mode A 后台连续双缓冲。
- **零 HAL 单线 USB 2.0 CDC 虚拟串口**（[usb_cdc_stm32h7.c](ports/stm32h7/usb_cdc_stm32h7.c)）：直接驱动 `USB2_OTG_FS`（`PA11/PA12`，内部 48 MHz `HSI48` + `CRS` USB2 SOF 自动校准），Windows/Linux/macOS 免驱枚举（`VID:PID 1209:5301`），活跃 USB 控制台直通输出（免受 921.6 kbps USART3 限速），单根 Micro-USB 线完成供电 + **30 FPS 连续 JPEG 图传** + REPL + `csi.dfu()`；硬件 `USART3 (P4/P5)` 可通过 `machine.UART(3, baud)` 独占给飞控/底盘。
- **零 `malloc` Baseline JPEG 连续推流**（[jpeg.c](lib/imlib/jpeg.c)、[live_web.py](tools/live_web.py)）：固定点 AAN FDCT + 标准 Annex K 哈夫曼编码，复用 112 KB `.axi_reserved` 尾区，结合 `proto.poll_rx()` 单字节不停流切换与 `Ctrl-C` 优雅打断恢复，Web IDE 单线 USB CDC QVGA `320×240` 实时预览达 **30.0–30.2 FPS**（Raw / CIE Lab / Sobel / Otsu / Line 均 29–30 FPS，Median 26 FPS）。
- **Bank 2 Flash 掉电持久化 + IWDG 看门狗 + 6 路硬件 PWM**（[storage_stm32h7.c](ports/stm32h7/storage_stm32h7.c)、[hw_io_stm32h7.c](ports/stm32h7/hw_io_stm32h7.c)）：Bank 2 Sector 6/7 独立存配置与 `main.py`（CRC32 校验 + 上电 250 ms `Ctrl-C` 防变砖逃生口 + 运行态 `Ctrl-C` `KeyboardInterrupt` 随时打断），内置 `time` / 硬浮点 `math` / `machine.Pin/PWM/LED/WDT/UART`，其中 **`P9 (TIM4_CH3)` 与 `P1 (TIM12_CH1)` 在插着 1.8" LCD 时依然 100% 无冲突**。
- **1.8" ST7735S 脱机掌机驱动**（[lcd_st7735.c](ports/stm32h7/lcd_st7735.c)）：零 HAL SPI2 Master Simplex TX @ **15 MHz**，原生竖屏正像 `128×160`（`rotation=2 / 0xC0`）。
- **免拆线软件 DFU**（[board_stm32h7.c](ports/stm32h7/board_stm32h7.c)）：MicroPython REPL 一行 `csi.dfu()` 或 `machine.dfu()` 软复位直跳 STM32H743 原厂 ROM USB DFU（`0x1FF09800`），全程免碰跳线。

---

## 零拷贝 MicroPython 体验

在 `awesome-miniCV` 上写脚本既像 OpenMV 一样简洁，又能自由在 **Mode A（全帧 + LCD）** 与 **Mode B（720p 零帧缓冲）** 之间无缝切换：

```python
import csi, image, lcd, proto

csi.init()
csi.set_pixformat(csi.RGB565)
csi.set_framesize(csi.QVGA)
lcd.init(rotation=2)               # 1.8" ST7735 15 MHz SPI2 竖屏正像 (128x160)

# --- Mode A: 64 KB DTCM 1-Cycle CIE Lab 单遍融合腐蚀 + 找色块 (实硅 1.27 ms / 786 FPS) ---
lab_thresholds = [
    (20, 85,  22, 127,    8, 127), # Class 1: Red
    (20, 90, -128, -20,   8, 127), # Class 2: Green
    (15, 85, -25,  40, -128, -18), # Class 3: Blue
]
img = csi.snapshot()               # 零拷贝包装 AXI SRAM 帧缓冲，绝不走 malloc/GC
blobs = img.fused_find_blobs(
    lab_thresholds,
    pixels_threshold=48,
    area_threshold=48,
    morph=image.MORPH_ERODE,       # 32px/指令位并行形态学：MORPH_NONE / ERODE / DILATE / OPEN
    lab=True,                      # 自动启用 64 KB DTCM 1-Cycle CIE Lab 查表（帧间缓存）
)
for b in blobs:
    img.draw_rectangle(b.x(), b.y(), b.w(), b.h(), color=0xFFE0)
    img.draw_cross(b.cx(), b.cy(), size=6, color=0xFFFF)

lcd.display(img)                   # 15 MHz SPI2 实时刷屏
proto.send_blobs(blobs, seq=csi.frame_seq(), width=img.width(), height=img.height())

# --- Mode B: 零帧缓冲双缓冲行流（20 KB RAM 突破片内限制直接跑 VGA 彩色 / HD 720p！）---
vga_blobs = csi.stream_find_blobs(
    lab_thresholds, framesize=csi.VGA, pixformat=csi.RGB565,
    lab=True, morph=image.MORPH_ERODE
)
st_vga = csi.stream_stats()
hd_blobs = csi.stream_find_blobs(
    [(180, 255)], framesize=csi.HD, pixformat=csi.GRAYSCALE
)
st_hd = csi.stream_stats()
print("VGA:", len(vga_blobs), "blobs,", st_vga["strip_ram_bytes"] // 1024, "KB RAM")
print("HD 720p:", len(hd_blobs), "blobs,", st_hd["strip_ram_bytes"] // 1024, "KB RAM,", st_hd["total_us"], "us, ovr=", st_hd["overruns"])

# --- Mode B: 720p 零帧缓冲亚像素亮点/激光追踪 + 硬件舵机 PWM + 看门狗 ---
import machine, time, storage
csi.set_auto_exposure(False, exposure_us=2000) # 锁定低曝光抗环境光干扰
pk = csi.stream_find_peak(min_luma=180, framesize=csi.HD, pixformat=csi.GRAYSCALE)
pwm_pan = machine.PWM("P9", freq=50, duty_us=1500)  # 与 1.8" LCD 零冲突
wdt = machine.WDT(timeout=2000)                      # STM32H743 硬件 IWDG1
wdt.feed()

# --- 高帧率 JPEG 流 / 持久化 main.py 掉电自启 / 免拆线 DFU ---
# proto.send_jpeg(img, quality=75, scale=1)    # ~4-12 KB JPEG (CMD 0x21)
# storage.save_main("print('boot from Bank2 Flash!')\n")
# csi.dfu()                                    # 单根 Micro-USB 直跳 ROM DFU
```

---

## 快速上手（构建 · 烧录 · 网页/桌面实时验收 · 仿真）

### 1. 克隆仓库（含 MicroPython 子模块）

```bash
git clone --recursive https://github.com/Project-Rhizome/awesome-miniCV.git
cd awesome-miniCV
```

### 2. 编译固件（CMake + Ninja + `arm-none-eabi-gcc`）

```powershell
$armBin = "$env:LOCALAPPDATA\Programs\Arm-GNU-15.2\bin"

# 1) OpenMV4 H7 R2 生产快速启动固件 (~250 ms 进 REPL / 经 250 ms Ctrl-C 逃生窗后自动运行 Bank 2 main.py)
cmake -G Ninja -B build-hw-app `
  "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" `
  "-DARM_TOOLCHAIN_DIR=$armBin" `
  "-DTARGET_BACKEND=STM32H7_HW" `
  "-DENABLE_SELF_TESTS=OFF" `
  "-DCMAKE_BUILD_TYPE=Release"
cmake --build build-hw-app --parallel

# 2) OpenMV4 H7 R2 自检 + 脱机掌机演示固件 (Step 0/1/8 + 双模式基准 + 1.8" LCD 预览)
cmake -G Ninja -B build-hw-selftest `
  "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" `
  "-DARM_TOOLCHAIN_DIR=$armBin" `
  "-DTARGET_BACKEND=STM32H7_HW" `
  "-DENABLE_SELF_TESTS=ON" `
  "-DCMAKE_BUILD_TYPE=Release"
cmake --build build-hw-selftest --parallel

# 3) Renode 仿真后端（Step 0-9 全量自检 + DWT 基准）
cmake -G Ninja -B build-renode `
  "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" `
  "-DARM_TOOLCHAIN_DIR=$armBin" `
  "-DTARGET_BACKEND=RENODE" `
  "-DENABLE_SELF_TESTS=ON" `
  "-DCMAKE_BUILD_TYPE=Debug"
cmake --build build-renode --parallel
```

### 3. 刷入 OpenMV4 H7 R2（支持 `dfu-util` 或单线 `csi.dfu()`）

```powershell
# 短接主板 BOOT-3.3V 上电（或在 REPL / Web IDE 点击 DFU）后：
dfu-util -a 0 -d 0483:df11 -s 0x08000000:leave -D build-hw-app/minorcv.bin
```

### 4. 上位机 Web IDE 与工具链（零第三方重依赖，纯 Python 标准库 + `pyserial`）

刷入固件后，直接用**单根 Micro-USB 线**接入电脑即可自动枚举原生 USB CDC 串口（如 `COM7`），无需外接串口模块（也同时兼容 CH343P `COM6`）：

```powershell
# A) 免安装 Web IDE（高速 JPEG 流 + 鼠标拖框 CIE Lab 取色器 + AE/AWB 锁定 + Bank2 Flash 烧录 main.py）
python tools/live_web.py --port COM7 --baud 921600 --http-port 8765

# B) 无损 RGB565 / JPEG 抓图与实时桌面弹窗（CRC16 校验）
python tools/grab_frame.py --port COM7 --scale 1 --out frame.png
python tools/grab_frame.py --port COM7 --live

# C) 桌面端协议上位机 Studio（支持真机 / 一键 Renode 仿真 / 20 FPS Demo / CSV 导出）
python tools/minorcv_studio.py

# D) 一键全量回归（四组固件构建含 Release LTO + C99 解码器检查 + 4 项工具自测 + Renode Step 0-9 全部断言）
powershell -ExecutionPolicy Bypass -File tools/run_regression.ps1
```

### 5. 开箱即用落地范例（`examples/`）
- [`examples/laser_turret_720p/main.py`](examples/laser_turret_720p/main.py)：HD 720p 零帧缓冲亚像素激光/光斑云台追踪（P9/P1 硬件 PWM + 低曝光锁定 + IWDG 看门狗）。
- [`examples/highspeed_line_follower/main.py`](examples/highspeed_line_follower/main.py)：3 段多 ROI `< 1 ms` 高速巡线 + 路口检测 + `0xAA55` 串口上报 + LCD HUD。
- [`examples/host_c_decoder/minorcv_rx.h`](examples/host_c_decoder/minorcv_rx.h)：单头文件零依赖 C99 下位机解码库（直接拷入 STM32 / ESP32 / Arduino 飞控或底盘工程）。

---

## 典型应用方向

凭借 **1.3 ms 级 CIE Lab / 0.6 ms 级巡线** 与 **20 KB 跑 720p/960p 的零帧缓冲能力**，这套固件底座可直接落地于：

- **高速巡线与竞速机器人**：视觉算法延迟压缩到 `< 1.3 ms`，结合 DMA 串口二进制协议实现极低相位滞后的底盘闭环控制（换装全局快门传感器后可直冲 120–240 FPS）。
- **高精度激光打靶 / 二维舵机云台追踪**：用 **Mode B HD 720p 零帧缓冲** 解决 320×240 远距离丢失微小光斑的痛点，免外挂 SDRAM 实现高清激光追踪。
- **低成本无 SDRAM 工业流水线分拣相机**：单颗 STM32H743 边采边算色标/缺陷计数，GPIO 毫秒级触发剔除气阀。
- **无人机伴侣视觉定位模块**：无 GC 抖动、零 `malloc` 确定性延迟，`0xAA55 + CRC16` 协议直连飞控完成穿框/降落靶标引导。
- **脱机便携视觉开发掌机**：插上 1.8" ST7735 LCD 上电即用，兼具教学演示、现场调阈值与嵌入式底层系统工程参考价值。

---

## 项目目录结构

```text
awesome-miniCV/
├── ARCHITECTURE.md               # 架构铁律与 STM32H743 多域内存规划
├── CMakeLists.txt / stm32h743.ld # 双后端构建、ITCM/DTCM/AXI/D2 分域链接脚本
├── cmake/                        # Cortex-M7 工具链 + 跨平台纯 Python MicroPython genhdr 生成器
├── common/                       # arm_dsp, cortex_m7_cache, dwt_perf, fb_alloc, framebuffer, omv_csi, lcd, storage, hw_io, usb_cdc
├── examples/                     # laser_turret_720p, highspeed_line_follower, host_c_decoder/minorcv_rx.h
├── lib/
│   ├── imlib/                    # 纯 C 视觉库: imlib_dtcm, pipeline (Mode A/B), blob, filter, stats, features, draw, jpeg
│   └── micropython/              # MicroPython Git 子模块（最小裁剪 + 字节码解释主循环迁入 ITCM + 硬浮点 math）
├── mpy_port/ & modules/          # D2 128 KB GC 堆移植层 + csi / image / lcd / proto / storage / time / machine C 扩展
├── ports/
│   ├── renode/                   # Renode 仿真后端（虚拟异步相机 + LCD/Storage/HW-IO/USB 桩）
│   └── stm32h7/                  # OpenMV4 H7 R2 真机后端（480MHz VOS0, USB2 CDC, Bank2 Flash, IWDG, PWM, MT9M114, ST7735, DMA2D 辅助驱动）
├── protocol/                     # 0xAA55 + CMD (0x10 Blob / 0x11 Line / 0x20 Image / 0x21 JPEG) + LEN + Payload + CRC16
├── sim/                          # Renode STM32H743 平台描述 (stm32h7.repl) 与启动脚本 (run.resc)
├── src/                          # 启动汇编、newlib 重定向、Step 0-9 自检、DWT 基准、Bank2 main.py 引导与脱机预览
└── tools/                        # live_web.py 免安装 Web IDE、grab_frame.py 抓图、minorcv_studio.py、run_regression.ps1
```

---

## 已验证真机硬件清单（BOM）

| 组件 | 实测型号 | 关键接线与说明 |
| :--- | :--- | :--- |
| **主控与镜头** | **OpenMV4 H7 R2**（STM32H743VI Rev V + **MT9M114**） | 板载 24 MHz XCLK(PA8)、I2C1(PB8/PB9)、8-bit DCMI、单根 Micro-USB 线完成供电 + 原生 USB CDC (`1209:5301`) + DFU 烧录 |
| **脱机预览屏** | **1.8" SPI ST7735S LCD 扩展板**（OpenMV 官方引脚兼容） | 直插排针即用：`P0(PB15) MOSI`、`P2(PB13) SCK`、`P3(PB12) CS`、`P6(PA5) BL`、`P7(PD12) RST`、`P8(PD13) RS`，15 MHz SPI2 竖屏正像；`P1(PB14)` / `P9(PD14)` 仍保持硬件 PWM 无冲突 |
| **外接串口（可选）** | **CH343P USB-TTL** 或飞控/底盘 MCU（3.3V） | `P4(PB10 USART3_TX)` / `P5(PB11 USART3_RX)`，既可作双路镜像调试串口，也可由 `machine.UART(3, baud)` 独占对接外部控制器 |

---

## 开源协议与引用

- 本项目基于 [MIT License](LICENSE) 开源（内嵌 [MicroPython](lib/micropython/LICENSE) 同样为 MIT 协议）。
- 贡献规范与回归验证流程请见 [CONTRIBUTING.md](CONTRIBUTING.md)，版本演进请见 [CHANGELOG.md](CHANGELOG.md)。
- 如需在论文或工程报告中引用本项目，请参考 [CITATION.cff](CITATION.cff) 或点击仓库右侧的 **Cite this repository**。

---

<div align="center">
<sub>Built from scratch for ARM Cortex-M7 · Every cycle measured on real silicon with DWT CYCCNT · Zero HAL, Zero Image Malloc</sub>
</div>
