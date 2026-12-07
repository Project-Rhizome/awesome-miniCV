<div align="center">

# minorCV

**从零手写、极致压榨 Cortex-M7 硬件红利的轻量类 OpenMV 嵌入式视觉固件框架**

*Zero-HAL Bare-Metal STM32H743 · Single-Pass Fused Vision Pipeline · ARMv7E-M SIMD · 480 MHz ITCM/DTCM · Embedded MicroPython · Renode CI · Desktop Studio*

[![Platform](https://img.shields.io/badge/MCU-STM32H743%20Cortex--M7%20%40%20480MHz-03234B?style=for-the-badge&logo=stmicroelectronics)](ARCHITECTURE.md)
[![Runtime](https://img.shields.io/badge/Runtime-MicroPython%20Zero--Copy-2B2728?style=for-the-badge&logo=python)](modules/)
[![Simulation](https://img.shields.io/badge/Sim-Renode%201.17%20CI%20Verified-00A86B?style=for-the-badge)](sim/)
[![Footprint](https://img.shields.io/badge/Release%20Flash-121.7%20KB%20(5.8%25)-FF6F00?style=for-the-badge)](CMakeLists.txt)
[![Speedup](https://img.shields.io/badge/Fused%20Pipeline-Up%20to%2050.3x%20Faster-E53935?style=for-the-badge)](lib/imlib/pipeline.c)

</div>

---

## 为什么做 `minorCV`？

传统嵌入式视觉开发长期面临三个痛点：
1. **黑盒庞大**：官方全功能固件动辄数十万行代码与层层 HAL 封装，想改一行内存模型或定制一条算子链路无从下手；
2. **内存带宽墙**：在 STM32H7 上，传统视觉脚本连写 `去畸变 → 滤波 → 二值化 → 腐蚀 → 找色块`，哪怕每步都是 C，也要把整帧 150 KB 图像在 AXI SRAM 上反复读写 5 遍，把 **16 KB L1 D-Cache 彻底冲刷干净**；
3. **无板寸步难行**：没有开发板和摄像头就无法验证链接脚本、中断队列、视觉算法与上位机协议。

**`minorCV` 用不到 1 万行干净透明的纯 C / 汇编核心代码，从启动向量表 `Reset_Handler` 到 MicroPython REPL 与桌面端上位机，一次性打穿全栈：**

- **硬核零依赖裸机底座**：手写 Cortex-M7 启动汇编、分域链接脚本、寄存器映射、I/D-Cache + MPU、DWT 周期计数与 DMA1 环形串口，**0 行 STM32Cube HAL，0 次 `malloc` 分配大图像**。
- **单遍流式融合视觉算子（Single-Pass Fused Operator）**：把 `[径向去畸变] → [DTCM 查表二值化] → [3×3 降噪 / 位并行形态学腐蚀·膨胀·开运算] → [RLE + 并查集找色块]` 融进**单遍行流式流水线**——**整帧只读 AXI SRAM 1 遍、0 写回原图**，单条 32 位 `AND/OR` 指令同时腐蚀 **4 像素 × 8 色通道 = 32 路二值平面**。
- **把 STM32H743 每一块硅片都用出花**：
  - **ITCM (64 KB @ `0x00000000`)**：开机自动搬运全部热点 CV 算子 + MicroPython 字节码解释主循环 `mp_execute_bytecode`，实现 480 MHz 零等待双发射取指（已驻留 **29.2 KB**）；
  - **DTCM (128 KB @ `0x20000000`)**：主栈 + 128 B 亮度查表 + 256 B 多色阈值位掩码表，每像素分类退化为 3 次零等待查表 + 2 次按位与；
  - **AXI SRAM (512 KB @ `0x24000000`)**：400 KB OpenMV 风格共享视觉池（三缓冲 `vbuffer` 向上生长、`fb_alloc` 32B 对齐栈向下生长，碰撞触发可捕获 OOM 回调，绝不静默踩踏）；
  - **D2 SRAM (288 KB @ `0x30000000`)**：MPU 独立划出 32 KB **Non-Cacheable** `.d2_dma` 专供 USART1 DMA1 环形队列（921,600 bps 零 CPU 空等）与二进制协议缓冲，64 KB 硬限幅 C 小堆 + 128 KB MicroPython GC 堆，**彻底物理隔离图像池**。
- **双后端无缝切换 + Renode 全链路 CI**：一个 CMake 宏 `-DTARGET_BACKEND=RENODE|STM32H7_HW` 在仿真与真机之间零改动切换；没买板子也能用 Renode 跑完 Step 0 ~ Step 6 全套真实 Cortex-M7 指令集回归。
- **开箱即用桌面端上位机 `minorCV Studio`**：纯 Python 标准库 `tkinter` 打造，零强制依赖，支持真机串口、**一键拉起 Renode 解析**、20 FPS Demo 演示流、实时色块/巡线画布叠加、交互式融合流水线代码生成与 REPL 一键下发。

---

## 硬核实测战报（Cortex-M7 `DWT CYCCNT` @ 480 MHz）

所有数据均由固件内建 [bench_imlib.c](src/bench_imlib.c) 通过 Cortex-M7 `DWT->CYCCNT` 硬件周期计数器在 Renode 中逐周期实测，**零估算、零水分**：

### 1. 算子内循环优化（DTCM 查表 + 3 行滑窗 + 32 位宽读写 + ARMv7E-M SIMD + ITCM + `-O3`）

| 视觉算子基准测试 | 初始基线 Cycles (耗时) | 优化后 Cycles (耗时) | **实测加速** | 优化前 `fb_alloc` | 优化后 `fb_alloc` | **内存降幅** |
| :--- | ---: | ---: | :---: | ---: | ---: | :---: |
| `find_blobs` RGB565 80×60 (2色) | 453,659 (945 μs) | **60,360 (125 μs)** | **7.52×** | 14,176 B | 14,176 B | 0 B 泄漏 |
| `stats + Otsu` RGB565 80×60 | 277,939 (579 μs) | **51,528 (107 μs)** | **5.39×** | 1,088 B | 1,088 B | 0 B 泄漏 |
| `binary` RGB565 80×60 | 456,308 (950 μs) | **46,762 (97 μs)** | **9.76×** | 0 B | 0 B | — |
| `erode_3x3` RGB565 80×60 | 2,649,537 (5,519 μs) | **156,967 (327 μs)** | **16.88×** | 9,664 B | **832 B** | **-91.4%** |
| `sobel_3x3` RGB565 80×60 | 722,322 (1,504 μs) | **144,472 (300 μs)** | **5.00×** | 4,864 B | **320 B** | **-93.4%** |
| `find_blobs` GRAY 160×120 | 802,848 (1,672 μs) | **89,345 (186 μs)** | **8.99×** | 14,816 B | 14,816 B | 0 B 泄漏 |
| `dilate_3x3` GRAY 160×120 (`USUB8+SEL`) | 3,395,681 (7,074 μs) | **148,262 (308 μs)** | **22.90×** | 19,264 B | **544 B** | **-97.2%** |
| `sobel_3x3` GRAY 160×120 | 1,917,072 (3,993 μs) | **460,737 (959 μs)** | **4.16×** | 19,264 B | **544 B** | **-97.2%** |
| `get_regression` RGB565 80×60 | — | **43,322 (90 μs)** | — | — | **0 B** | 零临时内存 |

### 2. 单遍融合算子 vs 非融合 3 遍流水线（`binary → erode_3x3 → find_blobs`）

| 流水线场景 | 初始未优化 3 遍 | 已优化非融合 3 遍 | **单遍融合算子 (`fused_find_blobs`)** | **融合再加速** | **AXI SRAM 带宽** |
| :--- | ---: | ---: | ---: | :---: | :---: |
| **RGB565 80×60** | 3,559,504 cyc (7.42 ms) | 262,719 cyc (547 μs) | **70,822 cyc (147 μs)** | **3.70×**（总计 **50.3×**） | 5× 读写 → **1× 只读 / 0 写回** |
| **GRAY 160×120** | ~4,800,000+ cyc | 287,033 cyc (598 μs) | **177,325 cyc (369 μs)** | **1.61×**（真机 D-Cache 下更大） | 5× 读写 → **1× 只读 / 0 写回** |

> **极致的固件体量**：含完整 MicroPython 编译器 + REPL + GC + 全部 `imlib` 融合/SIMD 视觉库 + 二进制通信协议 + DMA2D/JPEG 硬件加速驱动，**Release (`-flto=auto`) 仅占 121.7 KB Flash（5.80%）与 2.2 KB DTCM（1.71%）**！

---

## 架构总览

### 多域内存铁律 & 单遍融合流水线

```mermaid
flowchart LR
    subgraph FLASH["FLASH (0x08000000, 2 MB)"]
        BOOT["Vector Table + Firmware + MicroPython"]
    end
    subgraph ITCM["ITCM (0x00000000, 64 KB, 0-WS)"]
        HOTCODE["imlib Hot Kernels + mp_execute_bytecode (29 KB)"]
    end
    subgraph DTCM["DTCM (0x20000000, 128 KB, 0-WS)"]
        STACK["MSP Main Stack (>=32 KB) + LUTs (128B Luma / 256B RGB)"]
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
csi.set_framesize(csi.QQQVGA)      # 80x60，亦支持 QQVGA / QVGA / VGA

img = csi.snapshot()               # 零拷贝 Image 包装对象，img.data_addr() 直指 AXI SRAM
st  = img.get_statistics()         # 直方图 + Otsu 自动阈值 {'mean','median','otsu',...}

# 单遍流式融合算子：去畸变 -> 3x3 降噪 -> 二值化 -> 位并行腐蚀/膨胀/开运算 -> 找色块
# 全程仅读 AXI SRAM 1 遍、0 写回原图！
thresholds = [
    (200, 255, 0, 50, 0, 50),      # Code 0x01: 红色目标
    (0, 50, 200, 255, 0, 50),      # Code 0x02: 绿色目标
]
blobs = img.fused_find_blobs(
    thresholds,
    morph=image.MORPH_ERODE,       # MORPH_NONE / MORPH_ERODE / MORPH_DILATE / MORPH_OPEN
    denoise=False,
    lens_k1=0.0,                   # 可选径向去畸变系数 (如 -0.15)
    roi=(0, 0, 80, 60),
)

# 线性回归巡线 (90 us, 0 B 临时内存) & 3x3 中值滤波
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
