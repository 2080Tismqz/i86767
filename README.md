# i86767

[简体中文](README.md) · [English](README.en.md) · [日本語](README.ja.md)

Verilog 实现的独立 x87 风格 80 位硬件浮点协处理器（8 个 80 位栈寄存器 `ST(0)`–`ST(7)`）。可直接通过原生命令/访存接口挂到 x86 软核，也可通过 `i86767_spi` 包装走 SPI 外挂到独立 FPGA 或主机。

## 架构与指令集

- **数据格式**：内部统一 80 位扩展精度（1 位符号 + 15 位指数 + 64 位显式尾数），支持 `m32`/`m64`/`m80` 浮点、`m16`/`m32`/`m64` 有符号整数及 80 位压缩 BCD（`FBLD`/`FBSTP`）的硬件转换。
- **80+ MHz 流水化核心通路（v0.3.0）**：
  - **64×64 流水线乘法阵列**：16 个 `DSP48E1` 级联（开启 `AREG`/`BREG`/`MREG`/`PREG`）。
  - **单级进位链并行试减 Radix-4 除法与开方**：利用预计算的 `3×D` 与递推 `3×R+1` 并行执行两步试减，每拍产出 2 bit，64 位尾数四种 IEEE 舍入模式均为 0-ULP，并按 `CW.PC`（24 / 53 / 64 位）动态早停。
  - **独立对阶 / 下溢 / 并行舍入流水**：将 80 位加减拆分为对阶黏滞位提取与 68 位加减两拍，下溢右移独立成态，舍入自增器与黏滞位判据并行执行，在 Zynq-7020（`-2`）上实现 **80.0 MHz 零违例收敛（整机实测等效 Fmax `82.14 MHz`）**。
  - **共享移位与串行 BCD**：超越通路使用 BRAM 角度/对数表与 `2.0 - m` 余量递推比较；`FBLD`/`FBSTP` 采用串行移位加 3 状态机。
- **387 / Pentium P5 对齐**：支持 `FSIN`/`FCOS`/`FSINCOS`/`FPTAN`/`FPATAN`/`F2XM1`/`FYL2X`/`FYL2XP1`/`FPREM`/`FPREM1`/`FRNDINT`/`FUCOM*`；强制仿射无穷大，`FDISI`/`FENI`/`FSETPM` 视为 NOP；三角函数支持 $|x| < 2^{63}$ 范围规约，超范围置 `SW.C2 = 1` 且保持 `ST(0)` 不变。

## 指令周期、实板实测与理想值对比（80 MHz XC7Z020-2 vs `TetriumDX` / `z486`）

实测基于 MicroPhase Mizar Z7（`xc7z020clg400-2`，80.0 MHz 1:1 同步时钟，`WNS = +0.325 ns`），同时列出 **实板 `RDTSC` 实测值**、**纯算子热状态理想值** 及公开的 `TetriumDX`、`z486` 同频（80 MHz）对照：

| 指标 / 指令 | `i86767` v0.3.0 **80 MHz 实板实测** | `i86767` v0.3.0 **80 MHz 纯算子理想值** | `TetriumDX` 内置 FPU（80 MHz 同频参考） | `z486` 内置 FPU（EU3） |
|---|---|---|---|---|
| 形态 | 独立硬件协处理器（原生总线 / L1 融合 / SPI） | 同左 | 紧耦合在 8 级 CPU 内（BRAM 微码） | 紧耦合在 CPU 内 |
| 精度 | 完整 80 位（全算术 + 超越向量 0-ULP 舍入，含 BCD） | 同左 | 完整 80 位（超越函数有 3–12% 1-ULP 差异） | 53 位双精度子集 |
| 面积 | 16,870 LUT + 16 DSP + 2 BRAM（XC7Z020） | 同左 | ~6.3k LUT + ~21 DSP（Artix-7 增量）/ ~3.7k ALM（Cyclone V） | ~5.1k ALM（Cyclone V） |
| `FADD + FMUL` 吞吐 | 混合基准 **25.01 MFLOPS**；纯有限规格化循环 **9.89 MFLOPS** | 规格化 `FADD=7 拍, FMUL=9 拍`（**10.00 MFLOPS**）；特殊值快路径 `2–3 拍` | `FADD=4 拍, FMUL=4 拍`（**20.00 MFLOPS**） | — |
| `FDIV`（24b / 53b / 64b） | 含循环 **20.0–22.0 / 36.0 / 42.0 拍**（24b 实测 **4.00 Mops/s**） | 纯算子 **~19 / 33 / 39 拍**（独立总线模式 33 / 47 / 53 拍） | **29 / 58 / 69 拍**（Radix-2，2.76 / 1.38 / 1.16 Mops/s） | — |
| `FSQRT`（24b / 53b / 64b） | `FDIV+FSQRT+FADD(64b)` 实测 **2.791 MFLOPS**（`86.0 拍/组`） | 纯算子 **18 / 33 / 38 拍**（三算子组 `84 拍` = **2.857 MFLOPS**） | **28 / 57 / 68 拍**（三算子组 `141 拍` = 1.702 MFLOPS） | — |
| `FPTAN + FPATAN` | 实板 `196.0 拍/对` — **816.33 Kops/s**（含 `FLD1+FSTP+LOOP`） | 同循环仿真 **817.57 Kops/s**；纯算子 `~180 拍/对`（**888.9 Kops/s**） | 纯算子平均 **262 拍/对**（`103+159`，610.7 Kops/s，最坏 495 拍） | — |

说明：`TetriumDX` 采用 BRAM 微码复用单条 68 位数据通路，LUT 面积约为 `i86767` 的 1/3，且简单 `FADD`/`FMUL` 延迟更短（4 拍）；`i86767` 作为独立全硬件协处理器，在提频至同为 **80 MHz** 后，凭借并行试减 Radix-4 与硬件 CORDIC/BKM，在 **`FDIV`（快 1.53×–1.77×）、`FSQRT`（快 1.56×–1.79×）和超越函数 `FPTAN+FPATAN`（快 1.34×–1.46× 且 0-ULP 精确舍入）** 的绝对墙钟吞吐上全面领先。

## FPGA 实现结果

| 器件 | 工具 | 频率 | 逻辑资源 | BRAM | DSP | 慢角时序余量 |
|---|---|---|---|---|---|---|
| Zynq-7020 (`xc7z020clg400-2`) | Vivado 2026.1（布局布线签核） | **80.0 MHz**（等效 Fmax `82.14 MHz`） | 16,870 Slice LUT、5,035 FF | 2 BRAM36 | 16 DSP48E1 | WNS = `+0.325 ns`，WHS = `+0.105 ns`（0 违例） |

## 仿真与验证

- 随包提供自检 `test.py`（算术/转换/超越/动态 `CW.PC`/栈回绕 + 20/24/32 位 SPI 包装测试）。
- 完整核在回归中通过了 5,360 组精确 FP80 算术/舍入向量、640 组超越函数 0-ULP 比对，以及整机 XSim / Verilator 锁步回归。

Linux（Debian / Ubuntu）下安装 Icarus Verilog 即可运行，无需 FPGA：

    sudo apt install python3 iverilog
    python3 test.py

Windows 下可用 Vivado XSim：

    ./test.ps1 -Bin C:/AMDDesignTools/2026.1/Vivado/bin

## Linux SPI 示例

[double.py](examples/double.py) 读入 21，执行 `FADD ST(0), ST(0)` 并写回内存，正常打印 `42`。将 `i86767_spi` 接到主机并确认 `/dev/spidev0.0` 可读写，复位 FPGA 后运行：

    sudo apt install python3-spidev
    python3 examples/double.py

## 接口与接入

将 `rtl/` 下的 `.v` 文件加入工程，并将 `rtl/` 加入头文件搜索路径；复位时 `rst_n` 保持低电平至少两个时钟周期。

- **原生直连（`i86767_fpu`）**：`fpu_busy` 为低时拉高一拍 `cmd_valid`，送入 `D8`–`DF` 低 3 位、ModR/M、访存标志和有效地址；每次 `mem_req` 用一拍 `mem_ready` 应答，等请求撤销后再响应下一次。数据按小端读写。
- **片外 SPI（`i86767_spi`）**：SPI 模式 0，高位先发，每帧 8 字节；SCLK 半周期、片选建立/保持及帧间隔各留至少 5 个核心时钟周期。帧格式见 [host.py](examples/host.py)。
- **主机职责**：`ADDR_W` 对应 8086/8088、286、386–Pentium 分别设为 20、24、32。主机负责 ESC 译码、地址/权限检查、访存、WAIT 和异常处理；接实体 CPU 需要外部适配逻辑。

## 已知限制

- 独立总线版 `i86767_fpu` 的 `FSTENV`/`FSAVE` 仅实现实模式 14/94 字节布局（L1 融合模式支持全部 16/32 位实模式与保护模式布局）。
- 精确异常指令重启与极少数超大自变量超越函数的末位舍入仍有限制。
- SPI 包装目前仅在仿真中验证。

[Apache-2.0](LICENSE)
