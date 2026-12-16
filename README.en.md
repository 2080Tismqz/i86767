# i86767

[简体中文](README.md) · [English](README.en.md) · [日本語](README.ja.md)

A standalone x87-style 80-bit hardware floating-point coprocessor written in Verilog, with eight 80-bit stack registers (`ST(0)`–`ST(7)`). Connect `i86767_fpu` directly to a soft x86 CPU or use `i86767_spi` to attach it over SPI on a separate FPGA.

## Architecture and ISA

- **Format**: 80-bit extended precision internally (1-bit sign, 15-bit exponent, explicit 64-bit significand), with hardware conversion for `m32`/`m64`/`m80` reals, `m16`/`m32`/`m64` signed integers, and 80-bit packed BCD (`FBLD`/`FBSTP`).
- **80+ MHz pipelined datapath (v0.3.0)**:
  - **64×64 pipelined multiplier**: 16 cascaded `DSP48E1` slices (`AREG`/`BREG`/`MREG`/`PREG` enabled).
  - **Parallel speculative single-carry-chain Radix-4 divide and square root**: evaluates both trial subtractions in parallel using precomputed `3×D` and recursive `3×R+1`, producing 2 bits per cycle with 0-ULP rounding across all four IEEE modes and dynamic early-stop by `CW.PC` (24 / 53 / 64 bits).
  - **Split alignment / underflow / parallel rounding states**: separates mantissa alignment + sticky extraction from the 68-bit adder, moves subnormal right-shifting out of the rounder, and runs the 65-bit rounding incrementer in parallel with sticky reduction, closing **80.0 MHz with zero timing violations on Zynq-7020 (`-2`, routed Fmax `82.14 MHz`)**.
  - **Shared shifters and serial BCD**: BRAM CORDIC/BKM lookup tables with `2.0 - m` residual tracking; serial double-dabble `FBLD`/`FBSTP`.
- **387 / Pentium P5 behavior**: supports `FSIN`/`FCOS`/`FSINCOS`/`FPTAN`/`FPATAN`/`F2XM1`/`FYL2X`/`FYL2XP1`/`FPREM`/`FPREM1`/`FRNDINT`/`FUCOM*`; affine infinity only; `FDISI`/`FENI`/`FSETPM` are NOPs; trig range reduction covers $|x| < 2^{63}$ and sets `SW.C2 = 1` leaving `ST(0)` unchanged when out of range.

## Measured Silicon vs. Ideal Operator Values vs. `TetriumDX` / `z486` (80 MHz)

Measured live on MicroPhase Mizar Z7 (`xc7z020clg400-2`, 80.0 MHz 1:1 clock, `WNS = +0.325 ns`), listing both **measured board `RDTSC` throughput** and **ideal bare-operator cycles/rates** alongside published `TetriumDX` and `z486` figures normalized to 80 MHz:

| Metric / Instruction | `i86767` v0.3.0 **80 MHz Measured Board** | `i86767` v0.3.0 **80 MHz Ideal Bare Operator** | `TetriumDX` FPU (80 MHz Reference) | `z486` FPU (EU3) |
|---|---|---|---|---|
| Form | Standalone hardware IP (native bus / L1-fused / SPI) | Same | Tightly coupled in 8-stage CPU (BRAM microcode) | Tightly coupled in CPU |
| Precision | Full 80-bit (0-ULP arithmetic & 640-vec transcendentals, BCD) | Same | Full 80-bit (3–12% 1-ULP diff on transcendentals) | 53-bit double subset |
| Area | 16,870 LUTs + 16 DSP + 2 BRAM (XC7Z020) | Same | ~6.3k LUTs + ~21 DSPs (Artix-7 delta) / ~3.7k ALMs (Cyclone V) | ~5.1k ALMs (Cyclone V) |
| `FADD + FMUL` rate | Mixed bench **25.01 MFLOPS**; finite bounded loop **9.89 MFLOPS** | Normal finite `FADD=7 cyc, FMUL=9 cyc` (**10.00 MFLOPS**); special-value fast path `2–3 cyc` | `FADD=4 cyc, FMUL=4 cyc` (**20.00 MFLOPS**) | — |
| `FDIV` (24b / 53b / 64b) | Loop **20.0–22.0 / 36.0 / 42.0 cyc** (24b measured **4.00 Mops/s**) | Bare **~19 / 33 / 39 cyc** (standalone bus mode 33 / 47 / 53 cyc) | **29 / 58 / 69 cyc** (Radix-2, 2.76 / 1.38 / 1.16 Mops/s) | — |
| `FSQRT` (24b / 53b / 64b) | `FDIV+FSQRT+FADD(64b)` measured **2.791 MFLOPS** (`86.0 cyc/grp`) | Bare **18 / 33 / 38 cyc** (`84 cyc/grp` = **2.857 MFLOPS**) | **28 / 57 / 68 cyc** (`141 cyc/grp` = 1.702 MFLOPS) | — |
| `FPTAN + FPATAN` | Measured `196.0 cyc/pair` — **816.33 Kops/s** (incl. `FLD1+FSTP+LOOP`) | Same-loop sim **817.57 Kops/s**; bare `~180 cyc/pair` (**888.9 Kops/s**) | Bare avg **262 cyc/pair** (`103+159`, 610.7 Kops/s, worst 495 cyc) | — |

Notes: `TetriumDX` microcodes a single shared 68-bit datapath in ~1/3 the LUTs and retires `FADD`/`FMUL` in 4 cycles. Once clocked at the same **80 MHz**, `i86767`'s parallel speculative Radix-4 and dedicated CORDIC/BKM hardware outperform `TetriumDX` in absolute wall-clock speed on **`FDIV` (`1.53×–1.77×`), `FSQRT` (`1.56×–1.79×`), and `FPTAN+FPATAN` (`1.34×–1.46×` with 0-ULP rounding)**.

## FPGA Implementation

| Device | Tool | Clock | Logic | BRAM | DSP | Slow-corner slack |
|---|---|---|---|---|---|---|
| Zynq-7020 (`xc7z020clg400-2`) | Vivado 2026.1 (routed signoff) | **80.0 MHz** (routed Fmax `82.14 MHz`) | 16,870 Slice LUTs, 5,035 FFs | 2 BRAM36 | 16 DSP48E1 | WNS = `+0.325 ns`, WHS = `+0.105 ns` (0 violations) |

## Simulation and Verification

- `test.py` runs arithmetic, conversion, transcendental, dynamic `CW.PC`, stack wraparound, and 20/24/32-bit SPI tests.
- Full-core regression additionally verifies 5,360 exact FP80 arithmetic/rounding vectors, 640 transcendental reference vectors (0 differences), and full-SoC XSim / Verilator suites.

On Debian or Ubuntu (no board required):

    sudo apt install python3 iverilog
    python3 test.py

On Windows with Vivado XSim:

    ./test.ps1 -Bin C:/AMDDesignTools/2026.1/Vivado/bin

## Linux SPI Example

[double.py](examples/double.py) loads 21, executes `FADD ST(0), ST(0)` and stores the result (prints `42`). Connect `i86767_spi` to the host with `/dev/spidev0.0` accessible, reset the FPGA, then run:

    sudo apt install python3-spidev
    python3 examples/double.py

## Integration

Add all `.v` files in `rtl/` to your project and add `rtl/` to the include search path. Hold `rst_n` low for at least two clock cycles.

- **Native bus (`i86767_fpu`)**: when `fpu_busy` is low, pulse `cmd_valid` for one cycle with the low three bits of `D8`–`DF`, ModR/M, the memory flag and effective address. Pulse `mem_ready` once per `mem_req` and wait for `mem_req` to drop before servicing the next transfer. Transfers are little-endian.
- **SPI (`i86767_spi`)**: mode 0, MSB first, 8 bytes per frame. Keep at least 5 core clocks for each SCLK half-period, CS setup/hold, and inter-frame gap. See [host.py](examples/host.py) for the frame layout.
- **Host**: set `ADDR_W` to 20 (8086/8088), 24 (286), or 32 (386–Pentium). The host handles ESC decoding, address/permission checks, memory access, WAIT and exceptions. Physical CPUs need external adapter logic.

## Known Limits

- Standalone `i86767_fpu` implements the real-mode 14/94-byte `FSTENV`/`FSAVE` layout (L1-fused mode supports all 16/32-bit real and protected layouts).
- Precise exception restart and ULP rounding for extreme transcendental arguments remain limited.
- The SPI wrapper has been tested in simulation only.

[Apache-2.0](LICENSE)
