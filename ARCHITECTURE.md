# minorCV — STM32H743 轻量嵌入式视觉固件架构设计

> 本文档定义 `minorCV`（类 OpenMV 轻量嵌入式视觉固件框架）的核心架构约束、硬件解耦边界、STM32H743 内存铁律与分阶段演进路线。所有后续模块开发必须严格遵守本文档约定。

---

## 1. 设计目标与工程定位

- **目标平台**：STM32H743（ARM Cortex-M7 @ 400–480 MHz，双精度/单精度 FPU，2 MB Flash，1 MB 分域 SRAM）。
- **仿真先行、无缝迁移**：所有核心视觉框架、内存管理器与算法层首先在 **Renode** 中完成全链路闭环验证，再通过编译宏切换无缝迁移到真实 STM32H743 硬件，上层代码零修改。
- **零重依赖**：不绑定庞大 RTOS 或厂商 IDE，采用纯 `arm-none-eabi-gcc` + `CMake` 交叉编译体系，启动代码、链接脚本、寄存器抽象完全透明可控。

---

## 2. 编译后端切换机制

构建系统通过 CMake 选项 `TARGET_BACKEND` 自动注入互斥编译宏，并按需编译对应的 `ports/` 实现文件：

| `TARGET_BACKEND` | 注入宏定义 | 编译后端目录 | 典型用途 |
| :--- | :--- | :--- | :--- |
| `RENODE`（默认） | `TARGET_RENODE=1` | `ports/renode/` | Renode 仿真运行、CI 自动化回归、算法单步验证 |
| `STM32H7_HW` | `TARGET_STM32H7_HW=1` | `ports/stm32h7/` | 真实 STM32H743 开发板烧录、DCMI 真实摄像头采集 |

**隔离原则**：
1. 严禁在 `src/` 或未来 `imlib/` 算法层中直接访问裸寄存器或出现平台特定分支。
2. 时钟初始化必须由 `ports/` 隔离：`TARGET_RENODE` 下跳过 HSE/PLL 锁定死循环等待（避免仿真器卡死），仅打开必要外设门控；`TARGET_STM32H7_HW` 下执行完整 PWR VOS + PLL 时钟树配置与 Flash 等待周期设置。

---

## 3. 目录结构与模块边界

```text
minorCV/
├── ARCHITECTURE.md               # 本架构文档
├── CMakeLists.txt                # 主构建配置（控制宏切换、链接脚本与固件产物）
├── stm32h743.ld                  # STM32H743 分域内存链接脚本
├── cmake/
│   └── arm-none-eabi-gcc.cmake   # Cortex-M7 硬浮点交叉编译工具链定义
├── common/                       # 跨后端稳定契约与公共头
│   ├── stm32h743_regs.h          # 精简 STM32H743 外设寄存器定义
│   ├── mem_layout.h              # 链接脚本内存段边界符号与分区自检接口
│   ├── board.h                   # 板级时钟、串口与系统节拍抽象接口
│   ├── fb_alloc.h / .c           # 向下生长的 32B 对齐栈式临时分配器
│   ├── framebuffer.h / .c        # 单/双/三缓冲 ISR 安全 vbuffer 队列与 image_t
│   └── omv_csi.h                 # 摄像头采集统一抽象接口 (Camera Sensor Interface)
├── ports/                        # 硬件/仿真后端实现
│   ├── renode/
│   │   ├── board_renode.c        # Renode 后端：无 PLL 阻塞时钟 + USART1 + SysTick
│   │   ├── renode_test_img_qvga.h  # Flash const QVGA 320x240 RGB565 & VGA 640x480 Gray 测试图
│   │   └── renode_csi.c          # Renode 后端：SysTick 50ms VSYNC 虚拟摄像头
│   └── stm32h7/
│       ├── board_stm32h7.c       # 硬件后端：PWR/PLL 时钟树 + GPIOA/USART1 + SysTick
│       └── stm32_csi.c           # 硬件后端：SCCB(I2C) + DCMI + DMA 采集实现骨架
├── lib/
│   ├── imlib/                    # 与硬件完全解耦的纯 C 视觉算法库（零 HAL / 零 malloc）
│   │   ├── imlib.h               # 阈值分割与色块检测契约
│   │   └── blob.c                # 单遍 RLE + Union-Find 连通域找色块（全走 fb_alloc）
│   └── micropython/              # MicroPython Git 子模块（最小裁剪：编译器 + REPL + GC）
├── mpy_port/                     # 极简 MicroPython 移植层（D2 128 KB GC 堆 + DTCM 栈）
│   ├── mpconfigport.h / mphalport.h / qstrdefsport.h
│   └── mpy_runtime.h / .c
├── modules/                      # Python C 扩展绑定模块
│   ├── py_image.h / .c           # 零拷贝 Image 与 Blob 对象、img.find_blobs()
│   └── py_csi.c                  # csi.init/set_pixformat/set_framesize/snapshot()
├── protocol/
│   ├── minorcv_proto.h           # 0xAA55 + CMD + LEN + Payload + CRC16 通信协议头
│   └── minorcv_proto.c           # 帧打包、CRC-16/CCITT-FALSE 校验与 D2_DMA UART 发送
├── src/                          # 平台无关固件主干
│   ├── startup_stm32h743.s       # 向量表、FPU 使能、.data/.bss 初始化
│   ├── syscalls.c                # newlib-nano 重定向 (_write -> USART1, _sbrk -> D2小堆)
│   └── main.c                    # 固件入口与启动自检
└── sim/                          # Renode 仿真配置
    ├── stm32h7.repl              # STM32H743 平台外设与内存映射描述
    └── run.resc                  # Renode 自动化加载与串口运行脚本
```

---

## 4. 硬件解耦规范：`common/omv_csi.h`

借鉴 OpenMV 的 `omv_csi` 设计，所有摄像头控制与帧捕获通过统一抽象结构体 `omv_csi_t` 与 `omv_csi_ops_t` 解耦：

- **上层可见契约 (`common/omv_csi.h`)**：
  - 像素格式：`OMV_PIXFORMAT_GRAYSCALE` (1 Bpp)、`OMV_PIXFORMAT_RGB565` (2 Bpp)、`OMV_PIXFORMAT_BINARY`。
  - 分辨率枚举：`QQVGA (160x120)`、`QVGA (320x240)`、`VGA (640x480)` 等。
  - 统一帧描述符 `omv_image_t`（`w`, `h`, `bpp`, `pixfmt`, `uint8_t *data`）。
  - 统一生命周期 API：`omv_csi_init()`、`omv_csi_reset()`、`omv_csi_set_pixformat()`、`omv_csi_set_framesize()`、`omv_csi_snapshot()`。
- **后端实现职责**：
  - `ports/renode/omv_csi_renode.c`：向 AXI SRAM Framebuffer 写入程序化测试图（棋盘格、渐变条、标定靶）或通过 Renode 外部注入的原始图像帧。
  - `ports/stm32h7/omv_csi_stm32h7.c`：配置 XCLK、I2C/SCCB 传感器寄存器、DCMI + DMA 双缓冲直写 AXI SRAM，并在帧完成中断后执行必要的 D-Cache Invalidate。

---

## 5. STM32H743 内存铁律（严格分域）

STM32H743 拥有非对称多域 SRAM 架构，不同总线域的访问延迟、DMA 可达性与 D-Cache 行为差异巨大。本项目确立以下**不可违背的内存铁律**：

### 5.1 物理内存映射与职责划分

| 物理域 | 起始地址 | 结束地址 (含) | 总容量 | 链接段 / 用途 | 访问与约束规则 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **ITCM** | `0x00000000` | `0x0000FFFF` | 64 KB | `.itcm_code`（预留） | 零等待指令紧耦合内存；后期放置高频 CV 内核循环与 ISR |
| **FLASH** | `0x08000000` | `0x081FFFFF` | 2048 KB | `.isr_vector`, `.text`, `.rodata` | 固件代码与只读常量 |
| **DTCM** | `0x20000000` | `0x2001FFFF` | 128 KB | `.data`, `.bss`, `.dtcm_hot`, **主栈 MSP** | CPU 零等待数据总线；**禁止 DMA1/DMA2 直接访问**；严禁存放整帧图像 |
| **AXI SRAM (D1)** | `0x24000000` | `0x2407FFFF` | 512 KB | `_fb_base`~`_fb_end` (400 KB 共享池) + 112 KB 保留尾区 | **唯一合法的大图像与算法临时帧池**；Framebuffer 从 `_fb_base` 向上生长、`fb_alloc` 从 `_fb_end` 向下生长，按 32 字节（Cache Line）对齐 |
| **D2 SRAM (SRAM1+2+3)** | `0x30000000` | `0x30047FFF` | 288 KB | `.d2_dma` (32 KB) + `.d2_heap` (64 KB) + `.d2_mpy_heap` (128 KB) | DMA1/DMA2 原生可达；`_sbrk` 与 MicroPython GC 堆均硬锁定在此区域，绝不触碰 AXI SRAM |
| **D3 SRAM (SRAM4)** | `0x38000000` | `0x3800FFFF` | 64 KB | `.d3_sram`（预留） | BDMA 与低功耗域数据缓冲 |

### 5.2 四条内存红线

1. **严禁使用标准 `malloc()` 分配图像或大缓冲区**：
   - `syscalls.c` 中的 `_sbrk()` 被硬编码锁定在 D2 SRAM 的 `.d2_heap`（上限 64 KB），一旦超限立即返回 `ENOMEM`。
   - 所有图像帧缓冲必须来自 AXI SRAM 的 `.fb_memory`；所有视觉算法的临时缓冲（如卷积缓存、连通域表、积分图、二值掩码）必须通过 `fb_alloc` / `fb_free` 从 `.fb_alloc_memory` LIFO 临时栈分配并即时归还。
2. **DTCM 仅保留给栈与高频热点**：
   - 主栈（MSP）位于 DTCM 顶端（`0x20020000` 向下生长），链接脚本强制校验至少保留 32 KB 主栈空间，防止静默栈溢出覆盖 `.bss`。
   - 由于 DTCM 位于内核私有总线，通用 DMA 无法直接访问 DTCM，串口/外设 DMA 缓冲必须显式标注 `__attribute__((section(".d2_dma"), aligned(32)))`。
3. **32 字节 Cache Line 对齐**：
   - Cortex-M7 的 D-Cache 行宽为 32 字节。所有 `.fb_memory`、`.fb_alloc_memory` 和 `.d2_dma` 边界在链接脚本中均强制 `ALIGN(32)`，为真实硬件开启 D-Cache 后执行 `SCB_InvalidateDCache_by_Addr` / `SCB_CleanDCache_by_Addr` 奠定基础。
4. **大内存段采用 `NOLOAD`**：
   - AXI SRAM 与 D2 SRAM 池均标记 `(NOLOAD)`，不占用 Flash 镜像体积，也不在启动汇编中耗时清零，由运行时管理器按需初始化。

---

## 6. 分阶段演进路线

- **Step 0（当前阶段 — 最小闭环）**：
  - 搭建 `CMake` + `arm-none-eabi-gcc` 双后端构建框架、`stm32h743.ld` 分域链接脚本、`startup_stm32h743.s` 启动代码。
  - 实现 `USART1` 驱动与 `printf` 重定向（`_write`）、D2 小堆保护（`_sbrk`）。
  - 在 Renode 中跑通启动流程，串口输出 `[PASS] Step0 STM32H7 Boot OK` 及全部内存段起止地址。
- **Step 1（内存管理器与帧池）**：
  - 实现基于 AXI SRAM 的 `framebuffer` 管理与 `fb_alloc` / `fb_free` / `fb_mark` LIFO 临时分配器及单元测试。
- **Step 2（虚拟摄像头闭环）**：
  - 完善 `ports/renode/omv_csi_renode.c`，在 Renode 中输出可控合成测试图像，打通 `omv_csi_snapshot()` -> `omv_image_t`。
- **Step 3（轻量视觉算法库 `imlib`）**：
  - 实现灰度化、阈值二值化、直方图统计、色块查找 (`find_blobs`)、边缘/特征检测等，在 Renode 中做确定性数值验收。
- **Step 4（真机迁移 `TARGET_STM32H7_HW`）**：
  - 补全 `ports/stm32h7/omv_csi_stm32h7.c`（SCCB + DCMI + DMA + D-Cache 同步），切换 `-DTARGET_BACKEND=STM32H7_HW` 直接烧录真实 STM32H743 硬件。
