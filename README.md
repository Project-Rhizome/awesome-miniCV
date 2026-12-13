<div align="center">

# awesome-miniCV

**极致压榨 Cortex-M7 硬件红利的轻量类 OpenMV 嵌入式视觉固件框架**

*Zero-HAL Bare-Metal STM32H743 · Dual-Mode (64 KB DTCM 1-Cycle CIE Lab + Zero-FB 720p Line-Streaming) · ARMv7E-M SIMD · 480 MHz ITCM/DTCM · 1.8" ST7735 15 MHz LCD · Embedded MicroPython · Renode CI · Live Web & Desktop Studio*

[![Platform](https://img.shields.io/badge/Hardware%20Verified-OpenMV4%20H7%20R2%20%40%20480MHz-03234B?style=for-the-badge&logo=stmicroelectronics)](ports/stm32h7/)
[![Dual-Mode](https://img.shields.io/badge/Dual--Mode-Lab%20818%20FPS%20%7C%20Zero--FB%20720p-1565C0?style=for-the-badge)](ports/stm32h7/stm32_csi.c)
[![Runtime](https://img.shields.io/badge/Runtime-MicroPython%20Zero--Copy-2B2728?style=for-the-badge&logo=python)](modules/)
[![Simulation](https://img.shields.io/badge/Sim-Renode%201.17%20CI%20Verified-00A86B?style=for-the-badge)](sim/)
[![Speedup](https://img.shields.io/badge/Real%20Silicon%20vs%20OpenMV%20v4.8.1-13.6x%20Faster-E53935?style=for-the-badge)](lib/imlib/pipeline.c)

</div>

---

## 为什么做 `awesome-miniCV`？

传统嵌入式视觉开发长期面临三个痛点：
1. **黑盒庞大**：官方全功能固件动辄数十万行代码与层层 HAL 封装，想改一行内存模型或定制一条算子链路无从下手；
2. **内存带宽墙**：在 STM32H7 上，传统视觉脚本连写 `去畸变 → 滤波 → 二值化 → 腐蚀 → 找色块`，哪怕每步都是 C，也要把整帧 150 KB 图像在 AXI SRAM 上反复读写 5 遍，把 **16 KB L1 D-Cache 彻底冲刷干净**；
3. **无板寸步难行**：没有开发板和摄像头就无法验证链接脚本、中断队列、视觉算法与上位机协议。

**`awesome-miniCV` 用不到 1 万行干净透明的纯 C / 汇编核心代码，从启动向量表 `Reset_Handler` 到 MicroPython REPL、1.8" 掌机 LCD 实时取景与浏览器/桌面端上位机，一次性打穿全栈：**

- **双模式物理极限架构（Dual-Mode Switching）**：
  - **Mode A（64 KB DTCM 1-Cycle CIE Lab 查表 + 单遍融合流水线）**：全 65,536 色 RGB565→CIE Lab 预烘焙进零等待 DTCM，单条 `LDRB` 完成每像素 Lab 分类，实硅 QVGA `320×240` CIE Lab 融合腐蚀找色块高达 **`1,222 μs`（818 FPS）**；
  - **Mode B（零帧缓冲 DCMI + DMA2 双缓冲行流 `csi.stream_find_blobs`）**：彻底抛弃整帧缓冲，仅用 **10–20 KB 乒乓条带**在 DMA 采图同时并行计算——在无外挂 SDRAM 的 STM32H743 上直接跑通 **QVGA RGB565 Lab（10 KB RAM, `post_frame=50 μs`, `ovr=0`）**、**VGA 640×480 RGB565 Lab（20 KB vs 614 KB FB, `ovr=0`）** 与 **HD 1280×720 灰度（20 KB vs 921 KB FB, `9.0 ms/帧`, `ovr=0`）**！
- **完整 MT9M114 ISP + 1.8" SPI2 15 MHz ST7735 脱机掌机预览**：内置 onsemi Errata 1/2 修复、3×3 AWB CCM 色彩矩阵、动态分辨率同步 5×5 AE 统计窗口与硬件正像 (`HMIRROR|VFLIP`)，开机即在 1.8" ST7735 LCD 上以 15 MHz SPI2 实时全屏彩色预览 + 红/绿/蓝三色 CIE Lab 目标框追踪，同时提供纯标准库浏览器实时验收台 [tools/live_web.py](tools/live_web.py) 与无损抓图工具 [tools/grab_frame.py](tools/grab_frame.py)。

- **硬核零依赖裸机底座**： Cortex-M7 启动汇编、分域链接脚本、寄存器映射、I/D-Cache + MPU、DWT 周期计数与 DMA1 环形串口，**0 行 STM32Cube HAL，0 次 `malloc` 分配大图像**。
- **单遍流式融合视觉算子（Single-Pass Fused Operator）**：把 `[径向去畸变] → [64 KB DTCM 1 周期直接查表二值化] → [32 像素/指令位压缩形态学腐蚀·膨胀·开运算] → [硬件 RBIT/CLZ 跳边 RLE + 并查集找色块]` 融进**单遍行流式流水线**——**整帧只读 AXI SRAM 1 遍、0 写回原图**，单条 32 位 `AND/OR` 指令同时腐蚀 **32 像素**。
- **把 STM32H743 每一块硅片都用出花**：
  - **ITCM (64 KB @ `0x00000000`)**：开机自动搬运全部热点 CV 算子 + MicroPython 字节码解释主循环 `mp_execute_bytecode`，实现 480 MHz 零等待双发射取指（已驻留 **54 KB**）；
  - **DTCM (128 KB @ `0x20000000`)**：主栈 + **64 KB 直接映射 RGB565→8色查表**（单条 `LDRB` = 1 周期/像素，帧间记忆化）+ **8 KB 零等待滤波滑窗暂存池**（全滤波算子 `fb_alloc = 0 B`）；
  - **AXI SRAM (512 KB @ `0x24000000`)**：400 KB OpenMV 风格自适应共享视觉池（QVGA RGB565 150 KB 双缓冲 / QVGA 灰度 75 KB 三缓冲 / **VGA 灰度 300 KB 单缓冲——无 SDRAM 突破官方固件溢出上限**，始终保留 ≥64 KB `fb_alloc` 32B 对齐栈向下生长）；
  - **D2 SRAM (288 KB @ `0x30000000`)**：MPU 独立划出 32 KB **Non-Cacheable** `.d2_dma` 专供 DMA1 串口环形队列（921,600 bps 零 CPU 空等，搭配 Cortex-M7 `DSB` 屏障零乱码）与二进制协议缓冲，64 KB 硬限幅 C 小堆 + 128 KB MicroPython GC 堆，**彻底物理隔离图像池**。
- **OpenMV4 H7 R2 真机实拍点亮 + 免拔线 `csi.dfu()`**：原生零 HAL 驱动 **MT9M114**（24 MHz TIM1 XCLK + I2C1 SCCB + DCMI + DMA2 多段自动链式传输 + **STM32H7 DCMI 硬件 `BSM_1_OF_2` 零 CPU 抽灰度** + 32B 对齐 D-Cache Invalidate），并支持在 MicroPython 中一行 `csi.dfu()` 软件直跳 STM32 原厂 ROM USB DFU。
- **双后端无缝切换 + Renode 全链路 CI**：一个 CMake 宏 `-DTARGET_BACKEND=RENODE|STM32H7_HW` 在仿真与真机之间零改动切换；没买板子也能用 Renode 跑完 Step 0 ~ Step 6 全套真实 Cortex-M7 指令集回归。
- **开箱即用桌面端上位机 `minorCV Studio`**：纯 Python 标准库 `tkinter` 打造，零强制依赖，支持真机串口、**一键拉起 Renode 解析**、20 FPS Demo 演示流、实时色块/巡线画布叠加、交互式融合流水线代码生成与 REPL 一键下发。

---

## 硬核真机实测战报（OpenMV4 H7 R2 · STM32H743VI Rev V @ 480 MHz 实硅 1:1 对比）

以下所有真机数据均在**同一块物理 OpenMV4 H7 R2（STM32H743VI Rev V, `DBGMCU_IDCODE=0x20036450`, 480 MHz VOS0, MT9M114, 16 KB L1 I/D-Cache）**上、使用**完全相同的 QVGA `320×240` 双色块场景**逐周期实测（[bench_imlib.c](src/bench_imlib.c) `DWT->CYCCNT`），**零仿真估算、零水分、零内存泄漏**：

### 1. 同板真机硬碰硬：`minorCV` vs 官方 OpenMV v4.8.1（同一块 OpenMV4 H7 R2 @ 480 MHz）

| 生产级视觉基准（QVGA `320×240` RGB565 / VGA `640×480` 灰度） | 官方 OpenMV v4.8.1 真机 | **`minorCV` 真机 (`DWT CYCCNT`)** | **同板实硅加速** | `fb_alloc` 峰值 |
| :--- | ---: | ---: | :---: | ---: |
| **`binary + erode + find_blobs` QVGA 320×240** | 18,251 μs (54.8 FPS) | **1,342 μs (744 FPS)**（单遍融合） | **13.60×** | 16,096 B |
| **`find_blobs` QVGA 320×240 RGB565** | 7,089 μs (141.1 FPS) | **1,273 μs (785 FPS)** | **5.57×** | 16,096 B |
| **`get_regression` QVGA 320×240 RGB565**（巡线回归） | 3,474 μs (287.9 FPS) | **597 μs (1,674 FPS)** | **5.82×** | **0 B** |
| **`get_statistics` QVGA 320×240 RGB565**（直方图+Otsu） | 8,987 μs (111.3 FPS) | **2,038 μs (490 FPS)** | **4.41×** | **0 B** |
| **`binary` QVGA 320×240 RGB565** | 5,758 μs (173.7 FPS) | **1,152 μs (867 FPS)** | **5.00×** | **0 B** |
| **`erode_3x3` QVGA 320×240 RGB565** | 8,209 μs (121.8 FPS) | **5,549 μs (180 FPS)** | **1.48×** | **0 B** |
| **`sobel_3x3` QVGA 320×240 RGB565** | — | **5,056 μs (197 FPS)** | — | **0 B** |
| **VGA `640×480` GRAY 实拍 + `find_blobs`** | ❌ `Frame buffer overflow` | **实拍成功 + 2,671 μs (374 FPS)** | **无 SDRAM 突破!** | 18,656 B |
| **VGA `640×480` GRAY `fused_find_blobs`** | ❌ `Frame buffer overflow` | **2,899 μs (344 FPS)** | **无 SDRAM 突破!** | 18,656 B |
| **VGA `640×480` GRAY `dilate / median / sobel`** | ❌ `Frame buffer overflow` | **203 / 69 / 74 FPS** | **全 0 B `fb_alloc`!** | **0 B** |

### 2. 单遍融合算子 vs 已优化非融合 3 遍（真机 16 KB L1 D-Cache 实测）

| 生产分辨率场景（实硅 480 MHz） | 已优化非融合 3 遍 | **单遍融合算子 (`fused_find_blobs`)** | **实硅加速** | **AXI SRAM 总流量** |
| :--- | ---: | ---: | :---: | :---: |
| **QVGA `320×240` RGB565 (150 KB)** | 3,822,824 cyc (7.96 ms) | **644,437 cyc (1.34 ms / 744 FPS)** | **5.93×** | **750 KB → 150 KB (-80%)** |
| **VGA `640×480` GRAY (300 KB)** | 5,127,726 cyc (10.68 ms) | **1,391,658 cyc (2.90 ms / 344 FPS)** | **3.68×** | **1,500 KB → 300 KB (-80%)** |

> **真实 L1 D-Cache 验证**：在真实 STM32H743 硬件（16 KB L1 D-Cache）上，非融合 3 遍反复冲刷 150–300 KB 帧缓冲带来的 Cache Miss 惩罚显著放大，单遍融合算子的实硅加速比（QVGA **5.93×** / VGA **3.68×**）高于 Renode 纯指令周期比值（QVGA 5.42× / VGA 3.29×），完整验证了单遍流式架构对内存带宽墙的突破。
>
> **MT9M114 实拍验证**：已在 OpenMV4 H7 R2 实物上零 HAL 跑通 **MT9M114 QVGA 320×240 RGB565 双缓冲**（`0x24000000`/`0x24025800` 乒乓切换）及 **VGA 640×480 灰度实拍**（DCMI 硬件 `BSM_1_OF_2` 零 CPU 抽取灰度 + DMA2 两段链式传输）。

---

## 架构总览

### 多域内存铁律 & 单遍融合流水线

```mermaid
flowchart LR
    subgraph FLASH["FLASH (0x08000000, 2 MB)"]
        BOOT["Vector Table + Firmware + MicroPython"]
    end
    subgraph ITCM["ITCM (0x00000000, 64 KB, 0-WS)"]
        HOTCODE["imlib Hot Kernels + mp_execute_bytecode (54 KB)"]
    end
    subgraph DTCM["DTCM (0x20000000, 128 KB, 0-WS)"]
        STACK["MSP Stack (>=32 KB) + 64KB RGB565 Direct LUT + 8KB Row Ring"]
    end
    subgraph AXI["AXI SRAM (0x24000000, 512 KB, Write-Back)"]
        FB["vbuffer Triple-Queue (grows UP)"]
        FBA["fb_alloc 32B-Aligned LIFO Stack (grows DOWN)"]
    end
    subgraph D2["D2 SRAM (0x30000000, 288 KB)"]
        DMA[".d2_dma 32 KB (MPU Non-Cacheable): UART DMA1 + Proto TX"]
        CHEAP[".d2_heap 64 KB (Hard-capped _sbrk)"]
        MPY[".d2_mpy_heap 128 KB (MicroPython GC Heap)"]
    end

    BOOT -. "Startup Copy" .-> ITCM
    FB -- "1x AXI Read Only (0 Write-Back)" --> HOTCODE
    HOTCODE -- "3-Row L1 Ring & Bit-Parallel Morph" --> FBA
    HOTCODE -- "Zero-Copy Image / Blob List" --> MPY
    MPY -- "0xAA55 + CRC16" --> DMA
```

详细内存规范、外设寄存器布局与模块边界请参阅 [ARCHITECTURE.md](ARCHITECTURE.md)。

---

## 优雅的零拷贝 MicroPython 体验

在 `minorCV` 上写嵌入式视觉脚本，像 OpenMV 一样直观，却拥有单遍融合算子与严格零拷贝的内存保障：

```python
import csi, image, proto

csi.init()
csi.set_pixformat(csi.RGB565)      # 支持 RGB565 / GRAYSCALE
csi.set_framesize(csi.QVGA)        # 原生 QVGA 320x240 (150 KB 双缓冲)，亦支持 VGA 640x480 灰度

img = csi.snapshot()               # 零拷贝 Image 包装对象，img.data_addr() 直指 AXI SRAM
st  = img.get_statistics()         # 直方图 + Otsu 自动阈值 {'mean','median','otsu',...}

# 单遍流式融合算子：去畸变 -> 3x3 降噪 -> 二值化 -> 32px 位并行腐蚀/膨胀/开运算 -> CTZ 跳边找色块
# OpenMV4 H7 R2 真机 QVGA 320x240 RGB565 实测仅 1.34 ms (744 FPS)，较官方 OpenMV 快 13.6x！
thresholds = [
    (200, 255, 0, 50, 0, 50),      # Code 0x01: 红色目标
    (0, 50, 200, 255, 0, 50),      # Code 0x02: 绿色目标
]
blobs = img.fused_find_blobs(
    thresholds,
    morph=image.MORPH_ERODE,       # MORPH_NONE / MORPH_ERODE / MORPH_DILATE / MORPH_OPEN
    denoise=False,
    lens_k1=0.0,                   # 可选径向去畸变系数 (如 -0.15)
    roi=(0, 0, 320, 240),
)

# 线性回归巡线 (真机 QVGA 仅 0.60 ms / 1,674 FPS, 0 B 临时内存) & 3x3 中值滤波
line = img.get_regression(thresholds)
img.median()

# 原地标注与形态学 / Sobel 边缘
for b in blobs:
    img.draw_rectangle(b.x(), b.y(), b.w(), b.h(), color=0xFFFF)
    img.draw_cross(b.cx(), b.cy(), size=3, color=0xFFFF)

# 打包为 0xAA55 + CMD + LEN + Payload + CRC16 经 D2 DMA 串口发给上位机
proto.send_blobs(blobs, seq=csi.frame_seq(), width=img.width(), height=img.height())
if line:
    proto.send_line(line, seq=csi.frame_seq(), width=img.width(), height=img.height())
```

---

## 快速上手（构建 · 仿真 · 上位机）

### 1. 克隆仓库（含 MicroPython 子模块）

```bash
git clone --recursive https://github.com/Project-Rhizome/minorCV.git
cd minorCV
```

### 2. 编译固件（CMake + Ninja + `arm-none-eabi-gcc`）

```powershell
$armBin = "$env:LOCALAPPDATA\Programs\Arm-GNU-15.2\bin"

# 1) Renode 仿真后端（全量自检 + DWT 基准模式，默认 ENABLE_SELF_TESTS=ON）
cmake -G Ninja -B build-renode `
  "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" `
  "-DARM_TOOLCHAIN_DIR=$armBin" `
  "-DTARGET_BACKEND=RENODE" `
  "-DENABLE_SELF_TESTS=ON" `
  "-DCMAKE_BUILD_TYPE=Debug"
cmake --build build-renode

# 2) Renode 纯净 MicroPython REPL 应用模式（ENABLE_SELF_TESTS=OFF）
cmake -G Ninja -B build-renode-app `
  "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" `
  "-DARM_TOOLCHAIN_DIR=$armBin" `
  "-DTARGET_BACKEND=RENODE" `
  "-DENABLE_SELF_TESTS=OFF" `
  "-DCMAKE_BUILD_TYPE=Release"
cmake --build build-renode-app

# 3) 真实 STM32H743 硬件后端（480MHz VOS0 + I/D-Cache + MPU + DMA1 UART + DMA2D/JPEG）
cmake -G Ninja -B build-hw `
  "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" `
  "-DARM_TOOLCHAIN_DIR=$armBin" `
  "-DTARGET_BACKEND=STM32H7_HW" `
  "-DCMAKE_BUILD_TYPE=Release"
cmake --build build-hw
```

### 3. 一键全量回归（三组构建 + 主机协议自测 + Renode Step 0–6 全部断言）

```powershell
powershell -ExecutionPolicy Bypass -File tools/run_regression.ps1
```

### 4. 启动桌面端上位机 `minorCV Studio`

```powershell
# 启动图形界面（支持真机串口 / 一键 Renode 仿真 / 20 FPS Demo 流 / 融合流水线脚本生成 / CSV 导出）
python tools/minorcv_studio.py

# 命令行协议解析与无头自测
python tools/proto_parser.py --self-test
python tools/minorcv_studio.py --self-test
python tools/proto_parser.py --port COM5 --baud 921600
```

---

## 项目目录一览

```text
minorCV/
├── ARCHITECTURE.md               # 架构铁律与多域内存设计规范
├── CMakeLists.txt / stm32h743.ld # 双后端构建、ITCM/DTCM/AXI/D2 分域链接脚本
├── cmake/                        # Cortex-M7 工具链 + 跨平台纯 Python MicroPython genhdr 生成器
├── common/                       # arm_dsp.h, cortex_m7_cache.h, dwt_perf.h, fb_alloc, framebuffer, omv_csi
├── lib/
│   ├── imlib/                    # 纯 C 零依赖视觉库: blob, stats, filter, draw, features, pipeline (单遍融合)
│   └── micropython/              # MicroPython Git 子模块（最小裁剪 + 零改动迁入 ITCM）
├── mpy_port/ & modules/          # D2 128 KB GC 堆移植层 + csi / image / proto 零拷贝 C 扩展
├── ports/
│   ├── renode/                   # Renode 仿真后端（无 PLL 阻塞时钟 + 50 ms SysTick 异步三缓冲虚拟相机）
│   └── stm32h7/                  # 真机后端（480MHz VOS0 + Cache/MPU + DMA1 UART + DMA2D/JPEG + CSI 骨架）
├── protocol/                     # 0xAA55 + CMD (0x10 Blob / 0x11 Line) + LEN + Payload + CRC16
├── sim/                          # Renode STM32H743 平台描述 (stm32h7.repl) 与启动脚本 (run.resc)
├── src/                          # 启动汇编、newlib 重定向、Step 0-6 自检与 DWT 周期微基准
└── tools/                        # minorcv_studio.py 桌面端上位机、proto_parser.py、run_regression.ps1
```

---

## 推荐线下硬件部署（BOM 速览）

- **主控板**：WeAct MiniSTM32H743VIT6（板载 24-pin DCMI 摄像头座 + SPI 屏座，2 MB Flash / 1 MB RAM）或 OpenMV Cam H7
- **摄像头**：OV2640 / OV7725（**无 FIFO、标准 24-pin 0.5mm DVP 接口**）
- **调试与通信**：ST-Link V3MINIE / DAPLink + CH343P USB-TTL（3.3V，支持 921,600 bps / 2 Mbps 高速回传）
- **推荐选配**：1.8" SPI ST7789 预览屏、5V 恒流环形补光灯、M12 可调焦镜头

---

<div align="center">
<sub>Built from scratch for ARM Cortex-M7 · Every cycle measured with DWT CYCCNT · Zero HAL, Zero Image Malloc</sub>
</div>
