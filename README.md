<div align="center">

# awesome-miniCV

**把单颗 STM32H743 压榨到物理极限的零 HAL 裸机嵌入式视觉框架**

*Zero-HAL Bare-Metal Cortex-M7 @ 480 MHz · Dual-Mode (64 KB DTCM 1-Cycle CIE Lab + Zero-FB 720p Line-Streaming) · Single-Pass Fused Vision Pipeline · 1.8" SPI2 15 MHz Handheld LCD · Embedded MicroPython · Renode CI · Live Web & Desktop Studio*

[![Hardware](https://img.shields.io/badge/Real%20Silicon-OpenMV4%20H7%20R2%20%40%20480MHz-03234B?style=for-the-badge&logo=stmicroelectronics)](ports/stm32h7/)
[![Mode A](https://img.shields.io/badge/Mode%20A%20CIE%20Lab-818%20FPS%20(1.22ms)-E53935?style=for-the-badge)](lib/imlib/imlib_dtcm.c)
[![Mode B](https://img.shields.io/badge/Mode%20B%20Zero--FB-HD%20720p%20in%2020KB%20RAM-1565C0?style=for-the-badge)](ports/stm32h7/stm32_csi.c)
[![Speedup](https://img.shields.io/badge/vs%20OpenMV%20v4.8.1-13.6x%20Faster-FF6F00?style=for-the-badge)](lib/imlib/pipeline.c)
[![Runtime](https://img.shields.io/badge/Runtime-MicroPython%20Zero--Copy-2B2728?style=for-the-badge&logo=python)](modules/)
[![CI](https://img.shields.io/github/actions/workflow/status/Project-Rhizome/awesome-miniCV/ci.yml?branch=main&style=for-the-badge&label=Renode%20Step%200-8%20CI)](https://github.com/Project-Rhizome/awesome-miniCV/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-MIT-00A86B?style=for-the-badge)](LICENSE)

</div>

---

## 一句话亮点

在**没有任何外挂 SDRAM、0 行 STM32Cube HAL、0 次 `malloc` 分配图像**的约束下，`awesome-miniCV` 从启动向量表 `Reset_Handler` 到 MicroPython REPL、1.8" 脱机掌机屏和浏览器实时验收台全栈手写打通，在真实 **OpenMV4 H7 R2（STM32H743VI Rev V @ 480 MHz + MT9M114）** 上实现了两项突破传统框架上限的物理极限能力：

1. **算力突破（同板实硅快官方 OpenMV v4.8.1 最高 13.60×）**：
   - 将 **65,536 色 RGB565 → CIE Lab 查表** 预烘焙进零等待 **64 KB DTCM**（单条 `LDRB` = **1 周期/像素**），与 **32 像素/指令位并行形态学** + **硬件 `RBIT/CLZ` 跳边 RLE 并查集** 融进单遍流水线；
   - 实硅 QVGA `320×240` CIE Lab 融合腐蚀找色块仅 **`1,222 μs`（818 FPS）**，线性回归巡线仅 **`594 μs`（1,680 FPS）**。
2. **内存墙突破（无外挂 SDRAM 跑通 VGA 彩色 & HD 720p）**：
   - 独创 **Mode B 零帧缓冲 DCMI + DMA2 硬件双缓冲行流（Double-Buffer Line-Streaming）**——彻底抛弃整帧缓冲，仅用 **10–20 KB 乒乓条带**在 DMA 采图的同时让 480 MHz CPU 并行算完当前条带；
   - 同一块 OpenMV4 H7 R2 上，官方固件在 VGA 灰度即报 `Frame buffer overflow`，而 `awesome-miniCV` 实测 **VGA `640×480` RGB565 CIE Lab（仅占 20 KB vs 614 KB 整帧，`ovr=0`）** 与 **HD `1280×720` 灰度（仅占 20 KB vs 921 KB 整帧，`9.0 ms/帧`，`ovr=0`）** 全部零溢出跑通！

---

## 实硅战报（OpenMV4 H7 R2 · STM32H743VI Rev V @ 480 MHz VOS0）

以下所有数据均在同一块物理 **OpenMV4 H7 R2（`DBGMCU_IDCODE=0x20036450`, 480 MHz VOS0, 16 KB L1 I/D-Cache, MT9M114）** 上通过 Cortex-M7 `DWT->CYCCNT` 逐周期实测（[bench_imlib.c](src/bench_imlib.c)），**零估算、零水分、零内存泄漏**：

### 1. 同板 1:1 硬碰硬：`awesome-miniCV` vs 官方 OpenMV v4.8.1

| 生产级视觉任务（QVGA `320×240` RGB565 / VGA `640×480` / HD `1280×720`） | 官方 OpenMV v4.8.1 真机 | **`awesome-miniCV` 真机实测** | **同板实硅提升** | `fb_alloc` 峰值 |
| :--- | ---: | ---: | :---: | ---: |
| **CIE Lab 融合腐蚀 + `find_blobs` (QVGA RGB565)** | 18,251 μs (54.8 FPS) | **1,222 μs (818 FPS)**（Mode A） | **14.9×** | 16,096 B |
| **RGB 融合腐蚀 + `find_blobs` (QVGA RGB565)** | 18,251 μs (54.8 FPS) | **1,342 μs (744 FPS)**（Mode A） | **13.60×** | 16,096 B |
| **`find_blobs` (QVGA RGB565)** | 7,089 μs (141.1 FPS) | **1,267 μs (788 FPS)** | **5.59×** | 16,096 B |
| **`get_regression` 巡线拟合 (QVGA RGB565)** | 3,474 μs (287.9 FPS) | **594 μs (1,680 FPS)** | **5.85×** | **0 B** |
| **`get_statistics` 直方图 + Otsu (QVGA RGB565)** | 8,987 μs (111.3 FPS) | **2,038 μs (490 FPS)** | **4.41×** | **0 B** |
| **`binary` 二值化 (QVGA RGB565)** | 5,758 μs (173.7 FPS) | **1,129 μs (885 FPS)** | **5.10×** | **0 B** |
| **`erode_3x3` / `sobel_3x3` (QVGA RGB565)** | 8,209 μs / — | **5,073 μs / 5,222 μs** | **1.62×** | **0 B** |
| **Mode A：VGA `640×480` 灰度全帧实拍 + 融合找色块** | ❌ `Frame buffer overflow` | **实拍成功 + 2,885 μs (346 FPS)** | **无 SDRAM 突破** | 18,656 B |
| **Mode B：QVGA `320×240` RGB565 Lab 零帧缓冲行流** | 不支持 | **10 KB RAM · `post_frame=50 μs` · `ovr=0`** | **省 93% RAM** | **10 KB** |
| **Mode B：VGA `640×480` RGB565 Lab 零帧缓冲行流** | ❌ 需 614 KB 爆内存 | **20 KB RAM · `post_frame=88 μs` · `ovr=0`** | **省 96.7% RAM** | **20 KB** |
| **Mode B：HD `1280×720` 灰度零帧缓冲行流** | ❌ 需 921 KB 爆内存 | **20 KB RAM · `9.0 ms/帧` · `ovr=0`** | **省 97.8% RAM** | **20 KB** |

### 2. 单遍融合算子 vs 已优化非融合 3 遍（16 KB L1 D-Cache 带宽墙实证）

| 分辨率与格式（真机 480 MHz） | 已优化非融合 3 遍 | **单遍融合算子 (`fused_find_blobs`)** | **实硅加速** | **AXI SRAM 带宽流量** |
| :--- | ---: | ---: | :---: | :---: |
| **QVGA `320×240` RGB565 (150 KB)** | 3,581,071 cyc (7.46 ms) | **652,245 cyc (1.36 ms / 735 FPS)** | **5.49×** | **750 KB → 150 KB (-80%)** |
| **VGA `640×480` GRAY (300 KB)** | 5,031,605 cyc (10.48 ms) | **1,385,052 cyc (2.89 ms / 346 FPS)** | **3.63×** | **1,500 KB → 300 KB (-80%)** |

---

## 核心架构与双模式设计

### 1. STM32H743 全片硅资源精细编排（196 KB Flash 镜像）

```mermaid
flowchart LR
    subgraph FLASH["FLASH (0x08000000, 2 MB | 实占 196 KB / 9.38%)"]
        BOOT["Vector Table + Firmware + MT9M114 ISP/CCM + MicroPython"]
    end
    subgraph ITCM["ITCM (0x00000000, 64 KB, 0-WS | 实占 48.5 KB / 74.0%)"]
        HOTCODE["imlib Hot Kernels + Fused Pipeline + mp_execute_bytecode"]
    end
    subgraph DTCM["DTCM (0x20000000, 128 KB, 0-WS | 实占 76.6 KB / 58.5%)"]
        LUT["64 KB Direct RGB565/CIE-Lab LUT + 8 KB 3-Row Ring + >=32 KB MSP Stack"]
    end
    subgraph AXI["AXI SRAM (0x24000000, 512 KB, Write-Back)"]
        FB["Mode A: Adaptive Multi-FB (grows UP) / Mode B: 10-20 KB Ping-Pong Strips"]
        FBA["fb_alloc 32B-Aligned LIFO Stack (grows DOWN)"]
    end
    subgraph D2["D2 SRAM (0x30000000, 288 KB | 物理隔离图像池)"]
        DMA[".d2_dma 32 KB (MPU Non-Cacheable): USART3 DMA1 + Proto TX"]
        CHEAP[".d2_heap 64 KB (Hard-capped _sbrk)"]
        MPY[".d2_mpy_heap 128 KB (MicroPython GC Heap)"]
    end

    BOOT -. "Startup Copy" .-> ITCM
    FB -- "Mode A: 1x Read / Mode B: DMA2 DBM Strip" --> HOTCODE
    HOTCODE -- "1-Cycle LDRB + 32px Bit-Parallel Morph" --> LUT
    HOTCODE -- "Zero-Copy Image / Blob List" --> MPY
    MPY -- "0xAA55 + CRC16 / 15MHz SPI2 LCD" --> DMA
```

### 2. Mode A vs Mode B 随心切换

| 维度 | Mode A：全帧融合模式 (`csi.snapshot()` + `img.*`) | Mode B：零帧缓冲行流模式 (`csi.stream_find_blobs()`) |
| :--- | :--- | :--- |
| **底层机制** | 32B 对齐多缓冲帧池 + `SCB_InvalidateDCache_by_Addr()` + 64 KB DTCM 1-Cycle CIE Lab 单遍融合 | DCMI + DMA2 硬件 Double-Buffer Mode (DBM) 8 行乒乓条带，DMA 采第 `N+1` 带的同时 CPU 并行算完第 `N` 带 |
| **内存占用** | QVGA 彩色 150 KB/帧（双缓冲）；VGA 灰度 300 KB（单缓冲） | **QVGA 仅 10 KB / VGA 彩色仅 20 KB / HD 720p 仅 20 KB** |
| **适用场景** | 需要本地 LCD 实时显示、上位机抓图、画框、滤波、边缘、巡线回归 | 远距离小目标（激光点/高速产线/720p 追踪），只需坐标输出、无需留存整张大图 |

### 3. 完整真机驱动栈（零 HAL 手写）
- **MT9M114 完整 ISP 标定**（[stm32_csi.c](ports/stm32h7/stm32_csi.c)）：24 MHz TIM1 XCLK + I2C1 SCCB + onsemi Sensor Optimization & Errata 1/2 + PLL `24→48 MHz` + 3×3 AWB CCM 色彩矩阵 + AWB 高色温去蓝增益 + **动态分辨率同步 AWB 裁剪窗与 5×5 AE 统计窗口** + 硬件正像 (`HMIRROR | VFLIP`) + DCMI `BSM_1_OF_2` 零 CPU 抽灰度。
- **1.8" ST7735S 脱机掌机驱动**（[lcd_st7735.c](ports/stm32h7/lcd_st7735.c)）：零 HAL SPI2 Master Simplex TX @ **15 MHz**（`PLL1_Q 120 MHz / 8`），原生竖屏正像 `128×160`（`rotation=2 / 0xC0`），开机自检后自动进入脱机全屏彩色实时预览 + 红/绿/蓝三色 CIE Lab 目标追踪。
- **免拆线软件 DFU**（[board_stm32h7.c](ports/stm32h7/board_stm32h7.c)）：MicroPython REPL 一行 `csi.dfu()` 干净关闭外设、Cache 与 SysTick 并 `cpsie i` 直跳 STM32H743 原厂 ROM USB DFU（`0x1FF09800`），配合 CH343P 实现全程免碰跳线全自动烧录。

---

## 零拷贝 MicroPython 体验

在 `awesome-miniCV` 上写脚本既像 OpenMV 一样简洁，又能自由在 **Mode A（全帧 + LCD）** 与 **Mode B（720p 零帧缓冲）** 之间无缝切换：

```python
import csi, image, lcd, proto

csi.init()
csi.set_pixformat(csi.RGB565)
csi.set_framesize(csi.QVGA)
lcd.init(rotation=2)               # 1.8" ST7735 15 MHz SPI2 竖屏正像 (128x160)

# --- Mode A: 64 KB DTCM 1-Cycle CIE Lab 单遍融合腐蚀 + 找色块 (实硅 1.22 ms / 818 FPS) ---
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

# --- 线回归巡线 (0.59 ms / 1,680 FPS) / Sobel 边缘 / Otsu 二值化 / 免拆线 DFU ---
# line = img.get_regression([(170, 255, 170, 255, 170, 255)])
# img.find_edges(35)
# csi.dfu()  # 软件直跳 STM32 原厂 ROM USB DFU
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

# 1) OpenMV4 H7 R2 真机固件 (480 MHz VOS0 + MT9M114 + 15 MHz ST7735 LCD + Dual-Mode)
cmake -G Ninja -B build-hw `
  "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" `
  "-DARM_TOOLCHAIN_DIR=$armBin" `
  "-DTARGET_BACKEND=STM32H7_HW" `
  "-DCMAKE_BUILD_TYPE=Release"
cmake --build build-hw --parallel

# 2) Renode 仿真后端（Step 0-6 全量自检 + DWT 基准）
cmake -G Ninja -B build-renode `
  "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" `
  "-DARM_TOOLCHAIN_DIR=$armBin" `
  "-DTARGET_BACKEND=RENODE" `
  "-DENABLE_SELF_TESTS=ON" `
  "-DCMAKE_BUILD_TYPE=Debug"
cmake --build build-renode --parallel

# 3) Renode 纯净 MicroPython REPL 应用模式
cmake -G Ninja -B build-renode-app `
  "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" `
  "-DARM_TOOLCHAIN_DIR=$armBin" `
  "-DTARGET_BACKEND=RENODE" `
  "-DENABLE_SELF_TESTS=OFF" `
  "-DCMAKE_BUILD_TYPE=Release"
cmake --build build-renode-app --parallel
```

### 3. 刷入 OpenMV4 H7 R2（支持 `dfu-util` 或串口免拆线 `csi.dfu()`）

```powershell
# 短接主板 BOOT-3.3V 上电（或在 REPL 执行 csi.dfu()）后：
dfu-util -a 0 -d 0483:df11 -s 0x08000000:leave -D build-hw/minorcv.bin
```

### 4. 上位机工具链（零第三方重依赖，纯 Python 标准库 + `pyserial`）

```powershell
# A) 浏览器实时算法验收台（打开 http://127.0.0.1:8765 一键切 6 种板端算法 + Mode B 实测）
python tools/live_web.py --port COM6 --baud 921600 --http-port 8765

# B) 无损 RGB565 串口抓图 / 实时桌面弹窗（与 1.8" LCD 逐比特同源解码 + CRC16 校验）
python tools/grab_frame.py --port COM6 --scale 1 --out frame.png
python tools/grab_frame.py --port COM6 --live

# C) 桌面端协议上位机 Studio（支持真机串口 / 一键 Renode 仿真 / 20 FPS Demo / CSV 导出）
python tools/minorcv_studio.py

# D) 一键全量回归（三组固件构建 + 协议自测 + Renode Step 0-6 全部断言）
powershell -ExecutionPolicy Bypass -File tools/run_regression.ps1
```

---

## 典型应用方向

凭借 **1.2 ms 级 CIE Lab / 0.6 ms 级巡线** 与 **20 KB 跑 720p 的零帧缓冲能力**，这套固件底座可直接落地于：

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
├── common/                       # arm_dsp, cortex_m7_cache, dwt_perf, fb_alloc, framebuffer, omv_csi, lcd
├── lib/
│   ├── imlib/                    # 纯 C 视觉库: imlib_dtcm (64KB Lab LUT), pipeline (Mode A/B), blob, filter, stats, features, draw
│   └── micropython/              # MicroPython Git 子模块（最小裁剪 + 字节码解释主循环迁入 ITCM）
├── mpy_port/ & modules/          # D2 128 KB GC 堆移植层 + csi / image / lcd / proto 零拷贝 C 扩展
├── ports/
│   ├── renode/                   # Renode 仿真后端（虚拟异步三缓冲相机 + LCD stub）
│   └── stm32h7/                  # OpenMV4 H7 R2 真机后端（480MHz VOS0, Cache/MPU, DMA1 UART, MT9M114 ISP/DBM, 15MHz ST7735 LCD, DMA2D/JPEG）
├── protocol/                     # 0xAA55 + CMD (0x10 Blob / 0x11 Line / 0x20 Image) + LEN + Payload + CRC16
├── sim/                          # Renode STM32H743 平台描述 (stm32h7.repl) 与启动脚本 (run.resc)
├── src/                          # 启动汇编、newlib 重定向、Step 0-6 自检、DWT 基准与脱机掌机主循环
└── tools/                        # live_web.py 网页验收台、grab_frame.py 无损抓图、minorcv_studio.py 桌面上位机、run_regression.ps1
```

---

## 已验证真机硬件清单（BOM）

| 组件 | 实测型号 | 关键接线与说明 |
| :--- | :--- | :--- |
| **主控与镜头** | **OpenMV4 H7 R2**（STM32H743VI Rev V + **MT9M114**） | 板载 24 MHz XCLK(PA8)、I2C1(PB8/PB9)、8-bit DCMI、Micro-USB 供电与 DFU 烧录 |
| **脱机预览屏** | **1.8" SPI ST7735S LCD 扩展板**（OpenMV 官方引脚兼容） | 直插排针即用：`P0(PB15) MOSI`、`P2(PB13) SCK`、`P3(PB12) CS`、`P6(PA5) BL`、`P7(PD12) RST`、`P8(PD13) RS`，15 MHz SPI2 竖屏正像 |
| **高速调试串口** | **CH343P USB-TTL 模块**（3.3V 电平） | `P4(PB10 USART3_TX) → RXD`、`P5(PB11 USART3_RX) → TXD`、`GND → GND`，921,600 bps 稳定支持 REPL + 无损图传 + 免拆线 `csi.dfu()` |

---

## 开源协议与引用

- 本项目基于 [MIT License](LICENSE) 开源（内嵌 [MicroPython](lib/micropython/LICENSE) 同样为 MIT 协议）。
- 贡献规范与回归验证流程请见 [CONTRIBUTING.md](CONTRIBUTING.md)，版本演进请见 [CHANGELOG.md](CHANGELOG.md)。
- 如需在论文或工程报告中引用本项目，请参考 [CITATION.cff](CITATION.cff) 或点击仓库右侧的 **Cite this repository**。

---

<div align="center">
<sub>Built from scratch for ARM Cortex-M7 · Every cycle measured on real silicon with DWT CYCCNT · Zero HAL, Zero Image Malloc</sub>
</div>
