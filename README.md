# i86767

[简体中文](README.md) · [English](README.en.md) · [日本語](README.ja.md)

Verilog 实现的独立 x87 风格 80 位硬件浮点协处理器（8 个 80 位栈寄存器 `ST(0)`–`ST(7)`）。可直接通过原生命令/访存接口挂到 x86 软核，也可通过 `i86767_spi` 包装走 SPI 外挂到独立 FPGA 或主机。

## 架构与指令集

- **数据格式**：内部统一 80 位扩展精度（1 位符号 + 15 位指数 + 64 位显式尾数），支持 `m32`/`m64`/`m80` 浮点、`m16`/`m32`/`m64` 有符号整数及 80 位压缩 BCD（`FBLD`/`FBSTP`）的硬件转换。
- **核心运算通路**：
  - **64×64 流水线乘法阵列**：16 个 `DSP48E1` 级联（开启 `AREG`/`BREG`/`MREG`/`PREG`），单次乘法不阻塞长组合链。
  - **Radix-4 精确除法与开方**：每拍产出 2 bit，64 位尾数 0 ULP 精确舍入（RNE/RTZ/RDN/RUP 四种舍入模式），并按控制字 `CW.PC`（24 / 53 / 64 位）动态早停。
  - **共享移位与串行 BCD**：算术与超越通路共享宽位桶形移位器；`FBLD`/`FBSTP` 采用串行移位加 3 状态机以压缩 LUT。
- **387 / Pentium P5 对齐**：支持 `FSIN`/`FCOS`/`FSINCOS`/`FPTAN`/`FPATAN`/`F2XM1`/`FYL2X`/`FYL2XP1`/`FPREM`/`FPREM1`/`FRNDINT`/`FUCOM*`；强制仿射无穷大，`FDISI`/`FENI`/`FSETPM` 视为 NOP；三角函数支持 $|x| < 2^{63}$ 范围规约，超范围置 `SW.C2 = 1` 且保持 `ST(0)` 不变。

## 指令周期与性能对比

实测基于 XC7Z020-2（40 MHz 同步时钟，`WNS = +4.224 ns`），并与公开的 `TetriumDX`、`z486` 内置 FPU 同口径对照：

| 指标 / 指令 | `i86767`（独立 IP，40 MHz 实板） | `TetriumDX` 内置 FPU（~75–85 MHz） | `z486` 内置 FPU（EU3） |
|---|---|---|---|
| 形态 | 独立协处理器（原生接口 / SPI） | 紧耦合在 8 级 CPU 内 | 紧耦合在 CPU 内 |
| 精度 | 完整 80 位（0 ULP 除/开方，含 BCD 与全超越） | 完整 80 位（含 BCD 与全超越） | 53 位双精度子集 |
| 面积 | 15,676 LUT + 16 DSP + 1 BRAM（XC7Z020） | ~3.7k ALM + 9 DSP + 16 M10K（Cyclone V） | ~5.1k ALM（Cyclone V） |
| `FADD` / `FMUL` (reg) | ~3.6 拍 | 4 拍 | — |
| `FDIV`（64b / 53b / 24b） | **53 / 47 / 33 拍**（Radix-4） | 69 / 58 / 29 拍（Radix-2） | — |
| `FSQRT`（64b / 53b / 24b） | **38 / 33 / 18 拍**（Radix-4） | 68 / 57 / 28 拍（Radix-2） | — |
| `FPTAN` + `FPATAN` | **~99 拍/对**（含循环开销） | 262 拍/对（103 + 159 平均） | — |

实板 40 MHz `RDTSC` 吞吐：`FADD+FMUL` **10.93 MFLOPS**、`FDIV+FSQRT+FADD` **1.41 MFLOPS**、`FPTAN+FPATAN` **404 Kops/s**、`FDIV (PC=24b)` **2.00 Mops/s**。

说明：同频单算子拍数上，`i86767` 凭借 Radix-4 除/开方与 16-DSP 乘法阵列占优；`TetriumDX` 采用 BRAM 微码与双拷贝 BRAM 寄存器堆，将 LUT 压至约 1/3 且同频跑在 ~85 MHz，因此在绝对墙钟时间上 `TetriumDX` 快约 1.2×–2.4×。

## FPGA 实现结果

| 器件 | 工具 | 频率 | 逻辑资源 | BRAM | DSP | 慢角时序余量 |
|---|---|---|---|---|---|---|
| Zynq-7020 (`xc7z020clg400-2`) | Vivado 2026.1（布局布线后） | 40 MHz（80 MHz 同源 ÷2） | 15,676 Slice LUT、3,695 FF | 1 BRAM36 | 16 DSP48E1 | WNS = `+4.224 ns`，WHS = `+0.135 ns` |

## 仿真与验证

- 随包提供自检 `test.py`（算术/转换/超越/动态 `CW.PC`/栈回绕 + 20/24/32 位 SPI 包装测试）。
- 完整核在回归中通过了 5,360 组精确浮点算术/舍入向量、640 组超越函数参考比对，以及 38 组 Verilator + Unicorn 整机锁步（含长 `FDIV` 整浮并发与嵌套异常）。

Linux（Debian / Ubuntu）下安装 Icarus Verilog 即可运行，无需 FPGA：

    sudo apt install python3 iverilog
    python3 test.py

Windows 下可用 Vivado XSim：

    ./test.ps1 -Bin C:/AMDDesignTools/2026.1/Vivado/bin

## Linux SPI 示例

[double.py](examples/double.py) 读入 21，执行 `FADD ST(0), ST(0)`，再把结果写回内存，正常打印 `42`。将 `i86767_spi` 接到主机并确认 `/dev/spidev0.0` 可读写，复位 FPGA 后运行：

    sudo apt install python3-spidev
    python3 examples/double.py

## 接口与接入

将 `rtl/` 下的 `.v` 文件加入工程，并将 `rtl/` 加入头文件搜索路径；复位时 `rst_n` 保持低电平至少两个时钟周期。

- **原生直连（`i86767_fpu`）**：`fpu_busy` 为低时拉高一拍 `cmd_valid`，送入 `D8`–`DF` 低 3 位、ModR/M、访存标志和有效地址；每次 `mem_req` 用一拍 `mem_ready` 应答，等请求撤销后再响应下一次。数据按小端读写。
- **片外 SPI（`i86767_spi`）**：SPI 模式 0，高位先发，每帧 8 字节；SCLK 半周期、片选建立/保持及帧间隔各留至少 5 个核心时钟周期。帧格式见 [host.py](examples/host.py)。
- **主机职责**：`ADDR_W` 对应 8086/8088、286、386–Pentium 分别设为 20、24、32。主机负责 ESC 译码、地址/权限检查、访存、WAIT 和异常处理；接实体 CPU 需要外部适配逻辑。

## 已知限制

- `FSTENV`/`FSAVE` 仅实现实模式布局。
- 精确异常重启与部分大自变量超越函数的末位舍入仍有限制。
- SPI 包装目前仅在仿真中验证。

[AGPL-3.0-only](LICENSE)
