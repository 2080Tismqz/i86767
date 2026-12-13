# i86767

[简体中文](README.md) · [English](README.en.md) · [日本語](README.ja.md)

A standalone x87-style 80-bit hardware floating-point coprocessor written in Verilog, with eight 80-bit stack registers (`ST(0)`–`ST(7)`). Connect `i86767_fpu` directly to a soft x86 CPU or use `i86767_spi` to attach it over SPI on a separate FPGA.

## Architecture and ISA

- **Format**: 80-bit extended precision internally (1-bit sign, 15-bit exponent, explicit 64-bit significand), with hardware conversion for `m32`/`m64`/`m80` reals, `m16`/`m32`/`m64` signed integers, and 80-bit packed BCD (`FBLD`/`FBSTP`).
- **Datapath**:
  - **64×64 pipelined multiplier**: 16 cascaded `DSP48E1` slices (`AREG`/`BREG`/`MREG`/`PREG` enabled).
  - **Radix-4 divide and square root**: 2 bits per cycle, 0-ULP rounding across all four IEEE rounding modes, with dynamic early-stop by `CW.PC` (24 / 53 / 64 bits).
  - **Shared shifters and serial BCD**: arithmetic and transcendental units share wide shifters; `FBLD`/`FBSTP` run on a serial double-dabble state machine to keep LUT usage down.
- **387 / Pentium P5 behavior**: supports `FSIN`/`FCOS`/`FSINCOS`/`FPTAN`/`FPATAN`/`F2XM1`/`FYL2X`/`FYL2XP1`/`FPREM`/`FPREM1`/`FRNDINT`/`FUCOM*`; affine infinity only; `FDISI`/`FENI`/`FSETPM` are NOPs; trig range reduction covers $|x| < 2^{63}$ and sets `SW.C2 = 1` leaving `ST(0)` unchanged when out of range.

## Cycle counts and comparison

Measured on XC7Z020-2 at 40 MHz (`WNS = +4.224 ns`), compared with published figures for `TetriumDX` and `z486`:

| Metric / Instruction | `i86767` (standalone, 40 MHz board) | `TetriumDX` FPU (~75–85 MHz) | `z486` FPU (EU3) |
|---|---|---|---|
| Form | Standalone IP (native bus / SPI) | Tightly coupled in 8-stage CPU | Tightly coupled in CPU |
| Precision | Full 80-bit (0-ULP div/sqrt, BCD + transcendentals) | Full 80-bit (BCD + transcendentals) | 53-bit double subset |
| Area | 15,676 LUTs + 16 DSP + 1 BRAM (XC7Z020) | ~3.7k ALMs + 9 DSP + 16 M10K (Cyclone V) | ~5.1k ALMs (Cyclone V) |
| `FADD` / `FMUL` (reg) | ~3.6 cycles | 4 cycles | — |
| `FDIV` (64b / 53b / 24b) | **53 / 47 / 33 cycles** (Radix-4) | 69 / 58 / 29 cycles (Radix-2) | — |
| `FSQRT` (64b / 53b / 24b) | **38 / 33 / 18 cycles** (Radix-4) | 68 / 57 / 28 cycles (Radix-2) | — |
| `FPTAN` + `FPATAN` | **~99 cycles/pair** (incl. loop) | 262 cycles/pair (103 + 159 avg) | — |

Measured 40 MHz board throughput: `FADD+FMUL` **10.93 MFLOPS**, `FDIV+FSQRT+FADD` **1.41 MFLOPS**, `FPTAN+FPATAN` **404 Kops/s**, `FDIV (PC=24b)` **2.00 Mops/s**.

Per clock, `i86767` takes fewer cycles on `FDIV`, `FSQRT`, and `FPTAN`/`FPATAN` via Radix-4 div/sqrt and a 16-DSP multiplier array. `TetriumDX` uses BRAM microcode and dual-copy BRAM register storage for roughly one-third the LUT count and runs at CPU clock (~85 MHz), yielding ~1.2×–2.4× faster wall-clock time.

## FPGA implementation

| Device | Tool | Clock | Logic | BRAM | DSP | Slow-corner slack |
|---|---|---|---|---|---|---|
| Zynq-7020 (`xc7z020clg400-2`) | Vivado 2026.1 (routed) | 40 MHz (80 MHz ÷2) | 15,676 Slice LUTs, 3,695 FFs | 1 BRAM36 | 16 DSP48E1 | WNS = `+4.224 ns`, WHS = `+0.135 ns` |

## Simulation and verification

- `test.py` runs arithmetic, conversion, transcendental, dynamic `CW.PC`, stack wraparound, and 20/24/32-bit SPI tests.
- Full-core regression additionally checks 5,360 exact arithmetic/rounding vectors, 640 transcendental reference inputs, and 38 Verilator + Unicorn lockstep suites (including concurrent `FDIV` + integer execution and nested exceptions).

On Debian or Ubuntu (no board required):

    sudo apt install python3 iverilog
    python3 test.py

On Windows with Vivado XSim:

    ./test.ps1 -Bin C:/AMDDesignTools/2026.1/Vivado/bin

## Linux SPI example

[double.py](examples/double.py) loads 21, executes `FADD ST(0), ST(0)` and stores the result (prints `42`). Connect `i86767_spi` to the host with `/dev/spidev0.0` accessible, reset the FPGA, then run:

    sudo apt install python3-spidev
    python3 examples/double.py

## Integration

Add all `.v` files in `rtl/` to your project and add `rtl/` to the include search path. Hold `rst_n` low for at least two clock cycles.

- **Native bus (`i86767_fpu`)**: when `fpu_busy` is low, pulse `cmd_valid` for one cycle with the low three bits of `D8`–`DF`, ModR/M, the memory flag and effective address. Pulse `mem_ready` once per `mem_req` and wait for `mem_req` to drop before servicing the next transfer. Transfers are little-endian.
- **SPI (`i86767_spi`)**: mode 0, MSB first, 8 bytes per frame. Keep at least 5 core clocks for each SCLK half-period, CS setup/hold, and inter-frame gap. See [host.py](examples/host.py) for the frame layout.
- **Host**: set `ADDR_W` to 20 (8086/8088), 24 (286), or 32 (386–Pentium). The host handles ESC decoding, address/permission checks, memory access, WAIT and exceptions. Physical CPUs need external adapter logic.

## Known limits

- `FSTENV`/`FSAVE` implement the real-mode layout only.
- Precise exception restart and ULP rounding for very large transcendental arguments are incomplete.
- The SPI wrapper has been tested in simulation only.

[AGPL-3.0-only](LICENSE)
