<div align="center">

# minorCV

**极致压榨 Cortex-M7 硬件红利的轻量类 OpenMV 嵌入式视觉固件框架**

*Zero-HAL Bare-Metal STM32H743 · Single-Pass Fused Vision Pipeline · ARMv7E-M SIMD · 480 MHz ITCM/DTCM · Embedded MicroPython · Renode CI · Desktop Studio*

[![Platform](https://img.shields.io/badge/MCU-STM32H743%20Cortex--M7%20%40%20480MHz-03234B?style=for-the-badge&logo=stmicroelectronics)](ARCHITECTURE.md)
[![Resolution](https://img.shields.io/badge/Verified-QVGA%20320x240%20%26%20VGA%20640x480-1565C0?style=for-the-badge)](src/bench_imlib.c)
[![Runtime](https://img.shields.io/badge/Runtime-MicroPython%20Zero--Copy-2B2728?style=for-the-badge&logo=python)](modules/)
[![Simulation](https://img.shields.io/badge/Sim-Renode%201.17%20CI%20Verified-00A86B?style=for-the-badge)](sim/)
[![Speedup](https://img.shields.io/badge/QVGA%20Fused%20Pipeline-4.13x%20(482%20FPS)-E53935?style=for-the-badge)](lib/imlib/pipeline.c)

</div>

---

## 为什么做 `minorCV`？

传统嵌入式视觉开发长期面临三个痛点：
1. **黑盒庞大**：官方全功能固件动辄数十万行代码与层层 HAL 封装，想改一行内存模型或定制一条算子链路无从下手；
2. **内存带宽墙**：在 STM32H7 上，传统视觉脚本连写 `去畸变 → 滤波 → 二值化 → 腐蚀 → 找色块`，哪怕每步都是 C，也要把整帧 150 KB 图像在 AXI SRAM 上反复读写 5 遍，把 **16 KB L1 D-Cache 彻底冲刷干净**；
3. **无板寸步难行**：没有开发板和摄像头就无法验证链接脚本、中断队列、视觉算法与上位机协议。

**`minorCV` 用不到 1 万行干净透明的纯 C / 汇编核心代码，从启动向量表 `Reset_Handler` 到 MicroPython REPL 与桌面端上位机，一次性打穿全栈：**

- **硬核零依赖裸机底座**： Cortex-M7 启动汇编、分域链接脚本、寄存器映射、I/D-Cache + MPU、DWT 周期计数与 DMA1 环形串口，**0 行 STM32Cube HAL，0 次 `malloc` 分配大图像**。
- **单遍流式融合视觉算子（Single-Pass Fused Operator）**：把 `[径向去畸变] → [DTCM 查表二值化] → [3×3 降噪 / 位并行形态学腐蚀·膨胀·开运算] → [RLE + 并查集找色块]` 融进**单遍行流式流水线**——**整帧只读 AXI SRAM 1 遍、0 写回原图**，单条 32 位 `AND/OR` 指令同时腐蚀 **4 像素 × 8 色通道 = 32 路二值平面**。
- **把 STM32H743 每一块硅片都用出花**：
  - **ITCM (64 KB @ `0x00000000`)**：开机自动搬运全部热点 CV 算子 + MicroPython 字节码解释主循环 `mp_execute_bytecode`，实现 480 MHz 零等待双发射取指（已驻留 **29.2 KB**）；
  - **DTCM (128 KB @ `0x20000000`)**：主栈 + 128 B 亮度查表 + 256 B 多色阈值位掩码表，每像素分类退化为 3 次零等待查表 + 2 次按位与；
  - **AXI SRAM (512 KB @ `0x24000000`)**：400 KB OpenMV 风格自适应共享视觉池（按分辨率自动切换缓冲深度：QVGA RGB565 150 KB 双缓冲 / QVGA 灰度 75 KB 三缓冲 / VGA 灰度 300 KB 单缓冲，始终保留 ≥64 KB `fb_alloc` 32B 对齐栈向下生长，碰撞触发可捕获 OOM 回调，绝不静默踩踏）；
  - **D2 SRAM (288 KB @ `0x30000000`)**：MPU 独立划出 32 KB **Non-Cacheable** `.d2_dma` 专供 USART1 DMA1 环形队列（921,600 bps 零 CPU 空等）与二进制协议缓冲，64 KB 硬限幅 C 小堆 + 128 KB MicroPython GC 堆，**彻底物理隔离图像池**。
- **双后端无缝切换 + Renode 全链路 CI**：一个 CMake 宏 `-DTARGET_BACKEND=RENODE|STM32H7_HW` 在仿真与真机之间零改动切换；没买板子也能用 Renode 跑完 Step 0 ~ Step 6 全套真实 Cortex-M7 指令集回归。
- **开箱即用桌面端上位机 `minorCV Studio`**：纯 Python 标准库 `tkinter` 打造，零强制依赖，支持真机串口、**一键拉起 Renode 解析**、20 FPS Demo 演示流、实时色块/巡线画布叠加、交互式融合流水线代码生成与 REPL 一键下发。

---

## 硬核实测战报（原生 QVGA `320×240` & VGA `640×480` · `DWT CYCCNT` @ 480 MHz）

所有数据均由固件内建 [bench_imlib.c](src/bench_imlib.c) 通过 Cortex-M7 `DWT->CYCCNT` 硬件周期计数器在 Renode 中对**全尺寸生产分辨率**（**QVGA 320×240 RGB565 150 KB** 与 **VGA 640×480 灰度 300 KB**）逐周期实测，**零估算、零水分、零内存泄漏**：

### 1. 原生 QVGA `320×240` RGB565（150 KB / 76,800 px，AXI 双缓冲）实测

| 视觉算子（ITCM + DTCM LUT + 3 行滑窗 + ARMv7E-M SIMD + `-O3`） | 实测 Cycles | 耗时 @ 480 MHz | **理论吞吐 FPS** | `fb_alloc` 峰值 | 内存降幅（vs 整帧拷贝） |
| :--- | ---: | ---: | :---: | ---: | :---: |
| `find_blobs` (2 组 RGB565 阈值) | 867,310 | **1.81 ms** | **553 FPS** | 16,096 B | 0 B 泄漏 |
| **`fused_find_blobs`（单遍融合：二值化+3×3腐蚀+找色块）** | **994,925** | **2.07 ms** | **482 FPS** | **18,432 B** | **AXI 读 750 KB → 150 KB** |
| `get_regression`（线性回归巡线） | 652,015 | **1.36 ms** | **736 FPS** | **0 B** | 零临时内存 |
| `get_statistics`（直方图 + Otsu 自动阈值） | 675,594 | **1.41 ms** | **710 FPS** | 1,088 B | 0 B 泄漏 |
| `binary`（原地 RGB565 查表二值化） | 701,650 | **1.46 ms** | **684 FPS** | **0 B** | 零临时内存 |
| `erode_3x3`（3 行环形滑窗腐蚀） | 2,543,831 | **5.30 ms** | **188 FPS** | **2,976 B** | **-98.0%** (vs 150 KB) |
| `sobel_3x3`（3 行环形滑窗梯度） | 2,346,474 | **4.89 ms** | **204 FPS** | **1,024 B** | **-99.3%** (vs 150 KB) |

### 2. 原生 VGA `640×480` Grayscale（300 KB / 307,200 px，AXI 单缓冲）实测

| 视觉算子（30 万像素大图，400 KB AXI 池内零溢出） | 实测 Cycles | 耗时 @ 480 MHz | **理论吞吐 FPS** | `fb_alloc` 峰值 | 内存降幅（vs 300 KB 拷贝） |
| :--- | ---: | ---: | :---: | ---: | :---: |
| `find_blobs` GRAY 640×480 | 1,282,503 | **2.67 ms** | **374 FPS** | 18,656 B | 0 B 泄漏 |
| **`fused_find_blobs`（单遍融合：二值化+3×3腐蚀+找色块）** | **2,627,349** | **5.47 ms** | **182 FPS** | **23,232 B** | **AXI 读 1.5 MB → 300 KB** |
| `dilate_3x3` GRAY 640×480 (`__USUB8 + __SEL` 4px SIMD) | 2,288,583 | **4.77 ms** | **209 FPS** | **1,984 B** | **-99.3%** (vs 300 KB) |
| `sobel_3x3` GRAY 640×480（3 行环形滑窗梯度） | 7,445,716 | **15.51 ms** | **64 FPS** | **1,984 B** | **-99.3%** (vs 300 KB) |

### 3. 单遍融合算子 vs 已优化非融合 3 遍流水线（`binary → erode_3x3 → find_blobs`）

| 生产分辨率场景 | 已优化非融合 3 遍 | **单遍融合算子 (`fused_find_blobs`)** | **实测加速** | **AXI SRAM 总流量** |
| :--- | ---: | ---: | :---: | :---: |
| **QVGA `320×240` RGB565 (150 KB)** | 4,110,743 cyc (8.56 ms) | **994,925 cyc (2.07 ms / 482 FPS)** | **4.13×** | **750 KB → 150 KB (-80%)** |
| **VGA `640×480` GRAY (300 KB)** | 4,337,165 cyc (9.04 ms) | **2,627,349 cyc (5.47 ms / 182 FPS)** | **1.65×** | **1,500 KB → 300 KB (-80%)** |

> **注**：在真实 STM32H743 硬件（16 KB L1 D-Cache）上，非融合 3 遍反复冲刷 150–300 KB D-Cache 会叠加严重的 Cache Miss 惩罚，单遍融合算子的真实端到端加速比还将高于上述纯指令周期比值。
>
> **极致的固件体量**：含完整 MicroPython 编译器 + REPL + GC + 全部 `imlib` 融合/SIMD 视觉库 + 二进制通信协议 + DMA2D/JPEG 硬件加速驱动，**真机 Release (`-flto=auto`) 仅占 132.7 KB Flash（6.48%）与 2.9 KB DTCM（2.29%）**！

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
csi.set_framesize(csi.QVGA)        # 原生 QVGA 320x240 (150 KB 双缓冲)，亦支持 VGA 640x480 灰度

img = csi.snapshot()               # 零拷贝 Image 包装对象，img.data_addr() 直指 AXI SRAM
st  = img.get_statistics()         # 直方图 + Otsu 自动阈值 {'mean','median','otsu',...}

# 单遍流式融合算子：去畸变 -> 3x3 降噪 -> 二值化 -> 位并行腐蚀/膨胀/开运算 -> 找色块
# QVGA 320x240 RGB565 实测仅 2.07 ms (482 FPS)，全程只读 AXI SRAM 1 遍、0 写回原图！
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

# 线性回归巡线 (QVGA 仅 1.36 ms, 0 B 临时内存) & 3x3 中值滤波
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
