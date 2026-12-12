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

目前只支持实模式格式的环境保存。精确异常重启和超越函数舍入仍有限制。

[AGPL-3.0-only](LICENSE)
