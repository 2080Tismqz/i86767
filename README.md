# i86767

[简体中文](README.md) · [English](README.en.md) · [日本語](README.ja.md)

Verilog 写的 x87 浮点协处理器，带 8 个 80 位栈寄存器。软核可以直连，独立 FPGA 可以走 SPI。

## 仿真

Linux 下用 Icarus Verilog 就能跑算术和 SPI 测试。Debian / Ubuntu 上执行

    sudo apt install python3 iverilog
    python3 test.py

四组测试分别覆盖算术和 20、24、32 位 SPI 地址。Windows 下也可以用 Vivado XSim。

    ./test.ps1 -Bin C:/AMDDesignTools/2026.1/Vivado/bin

## Linux SPI 示例

[double.py](examples/double.py) 读入 21，执行 FADD ST(0), ST(0)，再把结果写回内存。正常会打印 42。

将 i86767_spi 接到主机，确认当前用户可读写 `/dev/spidev0.0`。复位 FPGA 后运行

    sudo apt install python3-spidev
    python3 examples/double.py

## 接入

加入 rtl 下的 .v 文件，把 rtl 加到头文件搜索路径。复位时 rst_n 拉低至少两个时钟周期。

- 直连用 i86767_fpu。fpu_busy 为低时，cmd_valid 拉高一拍，送入 D8–DF 的低三位、ModR/M、访存标志和有效地址。每次 mem_req 用一拍 mem_ready 应答，等请求撤销后再处理下一次。数据按小端读写。
- 片外用 i86767_spi。SPI 模式 0，高位先发，每帧 8 字节。SCLK 半周期、片选前后余量和帧间隔各留至少 5 个核心时钟周期。帧格式见 [host.py](examples/host.py)。
- ADDR_W 对应 8086/8088、286、386 到 586，分别设为 20、24、32。主机负责 ESC 译码、地址检查、访存、WAIT 和异常处理。接实体 CPU 需要适配电路。

## 实测性能与对比

在 XC7Z020-2（40 MHz，`WNS = +4.22 ns`）实板布局布线结果：**15,676 Slice LUT、16 DSP48E1、1 BRAM**。实板 `RDTSC` 吞吐：`FADD+FMUL` **10.93 MFLOPS**、`FDIV+FSQRT+FADD` **1.41 MFLOPS**、`FPTAN+FPATAN` **404 Kops/s**、`FDIV (PC=24b)` **2.00 Mops/s**。

与其他开源 FPGA x87 FPU 的同口径对比：

| 指标 | `i86767`（独立 IP，40 MHz 实板） | `TetriumDX` 内置 FPU（~75–85 MHz） | `z486` 内置 FPU（EU3） |
|---|---|---|---|
| 形态 | 独立协处理器（直连 / SPI） | 紧耦合在 8 级 CPU 内 | 紧耦合在 CPU 内 |
| 精度 | 完整 80 位（64 位尾数，0 ULP 除/开方，含 BCD 与全超越） | 完整 80 位（含 BCD 与全超越） | 53 位双精度子集（面向 DOS 3D 游戏） |
| 资源占用 | 15,676 LUT + 16 DSP + 1 BRAM（XC7Z020） | ~3.7k ALM + 9 DSP + 16 M10K（Cyclone V，BRAM 微码） | ~5.1k ALM（Cyclone V） |
| `FADD` / `FMUL` (reg) | ~3.6 拍 | 4 拍 | — |
| `FDIV`（64b / 53b / 24b） | **53 / 47 / 33 拍**（Radix-4） | 69 / 58 / 29 拍（Radix-2） | — |
| `FSQRT`（64b / 53b / 24b） | **38 / 33 / 18 拍**（Radix-4） | 68 / 57 / 28 拍（Radix-2） | — |
| `FPTAN` + `FPATAN` | **~99 拍/对**（含循环开销） | 262 拍/对（103 + 159 平均） | — |

说明：同频单算子拍数上，`i86767` 靠 Radix-4 除/开方、16-DSP 乘法阵列和硬连线超越通路占优；`TetriumDX` 用 BRAM 微码 + 双拷贝 BRAM 寄存器堆把 LUT 压到约 1/3，且同频跑到 85 MHz，因此在绝对墙钟时间上 `TetriumDX` 快约 1.2×–2.4×。

目前只支持实模式格式的环境保存。精确异常重启和超越函数舍入仍有限制。

[AGPL-3.0-only](LICENSE)
