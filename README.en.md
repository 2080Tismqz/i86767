# i86767

[简体中文](README.md) · [English](README.en.md) · [日本語](README.ja.md)

i86767 is an x87-style floating-point coprocessor written in Verilog. It has eight 80-bit stack registers. Connect it directly to a soft CPU or use SPI to run it on a separate FPGA.

## Simulation

On Debian or Ubuntu, run the tests with Icarus Verilog. No board is required.

    sudo apt install python3 iverilog
    python3 test.py

The four suites cover arithmetic and SPI with 20-, 24- and 32-bit addresses. On Windows you can also use Vivado XSim.

    ./test.ps1 -Bin C:/AMDDesignTools/2026.1/Vivado/bin

## Linux SPI example

[double.py](examples/double.py) loads 21, executes `FADD ST(0), ST(0)` and stores the result. It should print `42`.

Connect `i86767_spi` to the host, check that your user can read and write `/dev/spidev0.0`, then reset the FPGA.

    sudo apt install python3-spidev
    python3 examples/double.py

## Integration

Add the Verilog files in `rtl/` to your project and add that directory to the include path. Hold `rst_n` low for at least two clock cycles.

- **Native bus** — Instantiate `i86767_fpu`. When `fpu_busy` is low, pulse `cmd_valid` for one cycle with the low three bits of the D8–DF opcode, ModR/M, the memory flag and the effective address. Pulse `mem_ready` once per `mem_req` and wait for the request to drop before servicing another. Memory transfers are little-endian.
- **SPI** — Instantiate `i86767_spi`. Use mode 0, MSB first, eight bytes per frame. Allow at least five core clock cycles for each SCLK half-period, chip-select setup and hold, and the gap between frames. See [host.py](examples/host.py) for the frame format.
- **Host** — Set `ADDR_W` to 20 for 8086/8088, 24 for 286 or 32 for 386 through Pentium. The host handles ESC decoding, address checks, memory access, WAIT and exceptions. Physical CPUs need adapter logic.

Environment saves use the real-mode layout. Precise exception restart and transcendental rounding are incomplete.

[AGPL-3.0-only](LICENSE)
