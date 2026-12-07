# minorCV — STM32H743 轻量类 OpenMV 嵌入式视觉固件框架

`minorCV` 是一个从零构建、面向 **STM32H743 (ARM Cortex-M7)** 的轻量嵌入式视觉固件框架，支持 **Renode 仿真先行、零修改迁移真机**：

- **双后端无缝切换**：通过 `-DTARGET_BACKEND=RENODE|STM32H7_HW` 自动切换宏 `TARGET_RENODE` / `TARGET_STM32H7_HW` 与 `ports/` 驱动。
- **严格分域内存铁律**：DTCM 仅放主栈与热点；AXI SRAM 400 KB 共享池供 Framebuffer（向上）与 `fb_alloc`（向下，32B D-Cache 对齐）；D2 SRAM 独立承载 DMA 缓冲（32 KB）、硬限幅 C 小堆（64 KB）与 MicroPython GC 堆（128 KB），严禁 `malloc()` 分配图像。
- **纯 C 硬件无关视觉库 `lib/imlib/`**：零 HAL、零 `malloc`，支持 RGB565/灰度阈值与 ROI 色块检测（RLE + Union-Find）、直方图统计与 Otsu 自动阈值、二值化、3×3 形态学腐蚀/膨胀、Sobel 边缘检测与图形标注。
- **嵌入式 MicroPython 零拷贝绑定 + REPL**：暴露 `csi`、`image`、`proto` 模块，`csi.snapshot()` 零拷贝直指 AXI SRAM。
- **极简二进制串口通信协议 `protocol/`**：`0xAA55 + CMD + LEN + Payload + CRC16`，配套 PC 端 Python 解析工具。

详细架构与内存规范见 [ARCHITECTURE.md](ARCHITECTURE.md)。

---

## 快速构建与仿真

### 1. 编译固件（CMake + Ninja + arm-none-eabi-gcc）

```powershell
$armBin = "$env:LOCALAPPDATA\Programs\Arm-GNU-15.2\bin"

# 1) Renode 仿真后端（自检模式，默认 ENABLE_SELF_TESTS=ON）
cmake -G Ninja -B build-renode `
  "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" `
  "-DARM_TOOLCHAIN_DIR=$armBin" `
  "-DTARGET_BACKEND=RENODE" `
  "-DENABLE_SELF_TESTS=ON" `
  "-DCMAKE_BUILD_TYPE=Debug"
cmake --build build-renode

# 2) Renode 仿真后端（纯净 MicroPython REPL 应用模式）
cmake -G Ninja -B build-renode-app `
  "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" `
  "-DARM_TOOLCHAIN_DIR=$armBin" `
  "-DTARGET_BACKEND=RENODE" `
  "-DENABLE_SELF_TESTS=OFF" `
  "-DCMAKE_BUILD_TYPE=Release"
cmake --build build-renode-app

# 3) 真实 STM32H743 硬件后端
cmake -G Ninja -B build-hw `
  "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" `
  "-DARM_TOOLCHAIN_DIR=$armBin" `
  "-DTARGET_BACKEND=STM32H7_HW" `
  "-DCMAKE_BUILD_TYPE=Debug"
cmake --build build-hw
```

### 2. 在 Renode 中运行

```powershell
$renode = "$env:LOCALAPPDATA\Programs\Renode-1.17.1\renode_1.17.1-portable\renode.exe"

# 无头一键验证（自动打印 Step0~Step5 结果并退出）
& $renode --disable-xwt --port -1 -e "include @sim/run.resc; sleep 6; quit"

# 交互式 GUI 模式（弹出 USART1 终端，可直接体验 MicroPython >>> REPL）
& $renode sim/run.resc
```

### 3. 一键全量回归脚本

```powershell
powershell -ExecutionPolicy Bypass -File tools/run_regression.ps1
```

该脚本自动编完 `build-renode` / `build-renode-app` / `build-hw` 三个目标、运行主机端 `tools/proto_parser.py --self-test`，并在 Renode 中断言全部 6 个 `[PASS]` 标志。

---

## MicroPython API 速查

```python
import csi, proto

csi.init()
csi.set_pixformat(csi.RGB565)      # 或 csi.GRAYSCALE
csi.set_framesize(csi.QQQVGA)      # 80x60 (亦支持 QQVGA / QVGA / VGA)

img = csi.snapshot()               # 零拷贝 Image 对象，img.data_addr() 在 AXI SRAM
st  = img.get_statistics()         # {'pixels','min','max','mean','median','lq','uq','otsu'}
blobs = img.find_blobs(
    [(200, 255, 0, 50, 0, 50)],    # RGB565 6元组 或 灰度 2元组
    pixels_threshold=16,
    area_threshold=16,
    roi=(0, 0, 40, 60),            # 可选 ROI
)

for b in blobs:
    print(b.rect(), b.cx(), b.cy(), b.pixels(), b.code())
    img.draw_rectangle(b.x(), b.y(), b.w(), b.h(), color=0xFFFF)
    img.draw_cross(b.cx(), b.cy(), size=3, color=0xFFFF)

# 融合流水线单遍算子 (去畸变 -> 降噪 -> 二值化 -> 3x3 腐蚀/膨胀/开运算 -> 找色块, 仅读 AXI 1 遍、0 写回!)
blobs = img.fused_find_blobs(
    [(200, 255, 0, 50, 0, 50)],
    morph=image.MORPH_ERODE,       # MORPH_NONE / MORPH_ERODE / MORPH_DILATE / MORPH_OPEN
    denoise=False,
    lens_k1=0.0,                   # 可选径向去畸变系数 (如 -0.15)
    roi=(0, 0, 80, 60),
)

# 线性回归巡线 & 3x3 中值滤波
line = img.get_regression([(200, 255, 0, 50, 0, 50)])
img.median()

# 形态学 & Sobel 边缘
img.binary([(200, 255, 0, 50, 0, 50)]).erode().dilate().find_edges(threshold=80)

# 二进制协议帧打包 / 串口发送 (0xAA55 + CMD + LEN + Payload + CRC16)
pkt = proto.pack_blobs(blobs, seq=csi.frame_seq(), width=img.width(), height=img.height())
proto.send_blobs(blobs, seq=csi.frame_seq(), width=img.width(), height=img.height())
if line:
    proto.send_line(line, seq=csi.frame_seq(), width=img.width(), height=img.height())
```

---

## 上位机与协议调试工具

```powershell
# 启动桌面端可视化上位机 minorCV Studio（支持真机串口 / 一键 Renode 仿真 / Demo 流 / 融合流水线脚本生成 / CSV 导出）
python tools/minorcv_studio.py

# 命令行协议解析与自测
python tools/proto_parser.py --self-test
python tools/minorcv_studio.py --self-test
python tools/proto_parser.py --port COM5 --baud 921600
```
