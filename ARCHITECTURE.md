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
1. 严禁在 `lib/imlib/` 纯 C 算法层中直接访问裸寄存器或出现平台特定分支；`src/main.c` 仅允许按构建目标编排启动/自检流程，外设驱动与寄存器访问收口至 `ports/`（`modules/py_time.c` 仅读取 Cortex-M7 内核标准 `SysTick`/`DWT` 计数器）。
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
│   ├── stm32h743_regs.h          # 精简 STM32H743 外设寄存器定义 (含 Flash Bank2 / IWDG / TIM / DCMI / SPI2)
│   ├── mem_layout.h              # 链接脚本内存段边界符号与分区自检接口
│   ├── board.h                   # 板级时钟、双路串口/USB、SysTick、IWDG 与复位原因接口
│   ├── fb_alloc.h / .c           # 向下生长的 32B 对齐栈式临时分配器
│   ├── framebuffer.h / .c        # 单/双/三缓冲 ISR 安全 vbuffer 队列与 image_t
│   ├── omv_csi.h                 # 摄像头采集统一抽象接口 (Mode A + Mode B 行流/亚像素峰值 + ISP 手动控制)
│   ├── storage.h                 # Bank 2 Flash 持久化契约 (USER_CFG + USER_SCRIPT + CRC32)
│   ├── hw_io.h                   # GPIO / RGB LED / 6 路硬件 PWM 抽象
│   └── usb_cdc.h                 # 零 HAL 单线 USB 2.0 CDC-ACM 接口
├── examples/                     # 开箱即用落地工程 (720p 激光云台 / 多 ROI 巡线 / C99 下位机解码头文件)
├── ports/                        # 硬件/仿真后端实现
│   ├── renode/                   # Renode 仿真后端 (board / csi / lcd / storage / hw_io / usb_cdc 桩)
│   └── stm32h7/                  # OpenMV4 H7 R2 真机后端 (480MHz VOS0 / USB2 CDC / Bank2 Flash / PWM / MT9M114 / ST7735 / DMA2D 辅助驱动)
├── lib/
│   ├── imlib/                    # 零 HAL 零 malloc 纯 C 视觉库 (imlib_dtcm, pipeline, blob, filter, stats, features, draw, jpeg)
│   └── micropython/              # MicroPython Git 子模块 (最小裁剪 + ITCM VM + 硬浮点 math)
├── mpy_port/                     # 极简 MicroPython 移植层 (D2 128 KB GC 堆 + DTCM 栈)
├── modules/                      # Python C 扩展 (image / csi / lcd / proto / storage / time / machine)
├── protocol/                     # 0xAA55 + CMD (0x10/0x11/0x20/0x21) + LEN + Payload + CRC16
├── src/                          # 启动汇编、newlib 重定向、Step 0-9 自检、DWT 基准与 Bank2 main.py 启动引导
├── tools/                        # live_web.py Web IDE、grab_frame.py、minorcv_studio.py、run_regression.ps1
└── sim/                          # Renode 仿真配置 (stm32h7.repl + run.resc)
```

---

## 4. 硬件解耦规范：`common/omv_csi.h`

借鉴 OpenMV 的 `omv_csi` 设计，所有摄像头控制与帧捕获通过零间接跳转开销的链接期契约 `common/omv_csi.h` 与 `common/framebuffer.h` 解耦：

- **上层可见契约 (`common/omv_csi.h` + `common/framebuffer.h`)**：
  - 像素格式：`framebuffer.h` 定义 `PIXFORMAT_BINARY`、`PIXFORMAT_GRAYSCALE` (1 Bpp)、`PIXFORMAT_RGB565` (2 Bpp)；其中 CSI 采集输入支持 `GRAYSCALE` 与 `RGB565`（`BINARY` 由 `imlib` 二值化生成）。
  - 分辨率枚举：`FRAMESIZE_QQQVGA (80x60)`、`FRAMESIZE_QQVGA (160x120)`、`FRAMESIZE_QVGA (320x240)`、`FRAMESIZE_VGA (640x480)`、`FRAMESIZE_HD (1280x720)`、`FRAMESIZE_960P (1280x960，Python 常量 `csi.HD960`，Mode B 零帧缓冲专用)`。
  - 统一帧描述符 `image_t`（`w`, `h`, `size`, `pixfmt`, `uint8_t *data`）。
  - 统一生命周期与双模式 API：`csi_init()`、`csi_deinit()`、`csi_set_pixformat()`、`csi_set_framesize()`（失败回滚事务语义，Mode A 请求 `HD960` 返回 `CSI_ERR_NOMEM`/`MemoryError`）、`csi_snapshot()`、Mode B `csi_stream_find_blobs()` / `csi_stream_find_peak()`、手动 ISP `csi_set_auto_exposure()` / `csi_set_auto_gain()` / `csi_set_auto_whitebal()`。
- **后端实现职责**：
  - `ports/renode/renode_csi.c`：向 AXI SRAM Framebuffer 写入确定性测试图并通过 SysTick 异步 VSYNC 驱动 Mode A/Mode B 全流程。
  - `ports/stm32h7/stm32_csi.c`：配置 24 MHz TIM1 XCLK、I2C1/SCCB MT9M114 ISP（1280px 自动展开 `1296×976` 全阵列读出窗口，≤640px 保持 30 FPS 工厂窗口）、DCMI + DMA2（Mode A `s_buf_count >= 2` 后台连续多缓冲 / 单缓冲保底单拍 / Mode B 8 行 DBM 乒乓条带）直写 AXI SRAM，严格执行 Pre-DMA 与 Post-DMA 32B 对齐 `scb_invalidate_dcache_by_addr()`，并在 Mode A/B 切换与重配前停稳后台 DMA。

---

## 5. STM32H743 内存铁律（严格分域）

STM32H743 拥有非对称多域 SRAM 架构，不同总线域的访问延迟、DMA 可达性与 D-Cache 行为差异巨大。本项目确立以下**不可违背的内存铁律**：

### 5.1 物理内存映射与职责划分

| 物理域 | 起始地址 | 结束地址 (含) | 总容量 | 链接段 / 用途 | 访问与约束规则 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **ITCM** | `0x00000000` | `0x0000FFFF` | 64 KB | `.itcm_code` (~50.0 KB / 76.3%) | 零等待指令紧耦合内存；放置高频 CV 内核循环、零溢出 SIMD Sobel、`Ctrl-C` VM 轮询钩子与 MicroPython 字节码解释主循环 |
| **FLASH (Bank 1+2)** | `0x08000000` | `0x081BFFFF` | 1792 KB | `.isr_vector`, `.text`, `.rodata` | 固件代码与只读常量（v0.3.1 生产固件实占 ~233.5 KB / 12.7%） |
| **USER_CFG (Bank 2 S6)** | `0x081C0000` | `0x081DFFFF` | 128 KB | `storage` 配置槽 (CRC32) | 持久化阈值/参数，Bank 2 RWW 独立擦写不阻塞 Bank 1 取指 |
| **USER_SCRIPT (Bank 2 S7)** | `0x081E0000` | `0x081FFFFF` | 128 KB | `storage` `main.py` 槽 (CRC32) | 用户脱机自启脚本（Payload 先行 + Header 尾提交，250 ms Ctrl-C 逃生口） |
| **DTCM** | `0x20000000` | `0x2001FFFF` | 128 KB | `.data`, `.bss`, `.dtcm_hot` (64 KB LUT + 8 KB 环), `32 B .boot_magic`, **主栈 MSP** | CPU 零等待数据总线；**禁止 DMA1/DMA2 直接访问**；强制保留 32 B 跨复位魔法区 + ≥ 32 KB 主栈 |
| **AXI SRAM (D1)** | `0x24000000` | `0x2407FFFF` | 512 KB | `_fb_base`~`_fb_end` (400 KB 共享池) + 112 KB `.axi_reserved` | 400 KB 供多缓冲帧池与 `fb_alloc` 双向生长；112 KB 尾区专供 Baseline JPEG 编码输出缓冲 |
| **D2 SRAM (SRAM1+2+3)** | `0x30000000` | `0x30047FFF` | 288 KB | `.d2_dma` (32 KB: USART3 DMA + USB2 CDC + Proto) + `.d2_heap` (64 KB) + `.d2_mpy_heap` (128 KB) | DMA1/DMA2 原生可达；`_sbrk` 与 MicroPython GC 堆硬锁定在此区域，绝不触碰 AXI SRAM |
| **D3 SRAM (SRAM4)** | `0x38000000` | `0x3800FFFF` | 64 KB | `.d3_sram`（预留） | BDMA 与低功耗域数据缓冲 |

### 5.2 四条内存红线

1. **严禁使用标准 `malloc()` 分配图像或大缓冲区**：
   - `syscalls.c` 中的 `_sbrk()` 被硬编码锁定在 D2 SRAM 的 `.d2_heap`（上限 64 KB），一旦超限立即返回 `ENOMEM`。
   - 所有图像帧缓冲必须来自 AXI SRAM 的 `.fb_memory`（`_fb_base` 向上生长）；所有视觉算法的临时缓冲（如卷积缓存、连通域表、积分图、二值掩码、Mode B 乒乓条带）必须通过 `fb_alloc` / `fb_free` 从同一 400 KB 共享池顶端（`_fb_end` 向下生长）LIFO 分配并即时归还。
2. **DTCM 仅保留给栈、跨复位魔法区与高频热点**：
   - 主栈（MSP）位于 DTCM 顶端（`0x20020000` 向下生长），下方紧邻链接脚本显式保留的 32 B `.boot_magic`（`0x20017FE0..0x20017FFF`，存放 DFU 与 USB 冷启动重试标志），静态断言强制校验 `__dtcm_hot_end__ <= __boot_magic_start__`，防止静默栈溢出或 `.bss` 踩踏。
   - 由于 DTCM 位于内核私有总线，通用 DMA 无法直接访问 DTCM，串口/外设 DMA 缓冲必须显式标注 `__attribute__((section(".d2_dma"), aligned(32)))`。
3. **32 字节 Cache Line 对齐**：
   - Cortex-M7 的 D-Cache 行宽为 32 字节。所有 `.fb_memory`（`_fb_base`/`_fb_end`）、`.axi_sram_reserved` 和 `.d2_dma` 边界在链接脚本中均强制 `ALIGN(32)`，为真实硬件开启 D-Cache 后执行 `SCB_InvalidateDCache_by_Addr` / `SCB_CleanDCache_by_Addr` 奠定基础。
4. **大内存段采用 `NOLOAD`**：
   - AXI SRAM 与 D2 SRAM 池均标记 `(NOLOAD)`，不占用 Flash 镜像体积，也不在启动汇编中耗时清零，由运行时管理器按需初始化。

---

## 6. 演进里程碑（均已通过 Renode CI + OpenMV4 H7 R2 实硅验证）

- **Step 0–3（底层底座与视觉库）**：双后端构建、`stm32h743.ld` 分域隔离、`fb_alloc` + 多缓冲帧池、纯 C `imlib` 视觉库与 `0xAA55 + CRC16` 协议。
- **Step 4–6（MicroPython 与单遍融合）**：D2 128 KB GC 堆零拷贝绑定、64 KB DTCM 查表 + 32px 位并行形态学 + 硬件 `RBIT/CLZ` 单遍融合（QVGA RGB565 726–819 FPS，巡线 1,680 FPS）。
- **Step 7–8（双模式 720p 与健壮性加固）**：Mode A 1-Cycle CIE Lab + Mode B 20 KB 零帧缓冲 VGA 彩色 / HD 720p 行流、1.8" SPI2 ST7735 LCD、失效 `Image` 句柄保护与 DBM 溢出无竞争状态机。
- **Step 9（v0.3.0 实用化全闭环）**：Bank 2 Flash `main.py`/配置持久化 + 250 ms Ctrl-C 逃生口、`time`/`math`/`machine`（Pin/PWM/LED/WDT/UART）、MT9M114 手动 AE/Gain/AWB、零 `malloc` Baseline JPEG 流（`CMD 0x21`）、零 HAL 单线 `USB2_OTG_FS` CDC-ACM、Mode B 720p 亚像素峰值追踪与 Web IDE / 范例工程。
- **v0.3.1（极限提速、960p 全阵列与全链路健壮性加固）**：全向量 16-bit 零溢出 SIMD `sobel_3x3`、Mode A 后台连续双/三缓冲 + 活跃 USB CDC 直通 30 FPS 连续 JPEG 图传、Mode B 全传感器 `1280×960`（`csi.HD960`）灰度与 `1280×720` RGB565 CIE Lab（$O(R)$ 双指针连段 + 4 像素零溢出展开）、运行态 `Ctrl-C` `KeyboardInterrupt` VM Hook（可随时打断死循环与自启 `main.py`）、旋转不变 PCA 巡线线性度、相位安全 `time.sleep_us()`，以及四大上位机工具（`live_web.py` / `grab_frame.py` / `minorcv_studio.py` / `proto_parser.py`）全覆盖真机实测加固。
