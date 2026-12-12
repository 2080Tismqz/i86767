# SPDX-License-Identifier: AGPL-3.0-only
"""Run with python examples/double.py on a Linux SPI host."""
from host import X87


def double(xfer):
    ram = bytearray([21, 0, 0, 0])

    def read(addr, size):
        return int.from_bytes(ram[addr:addr + size], "little")

    def write(addr, size, value):
        ram[addr:addr + size] = value.to_bytes(size, "little")

    fpu = X87(xfer, read, write)
    fpu.execute(0xDF, 0x06, 0)  # FILD word [0]
    fpu.execute(0xD8, 0xC0)     # FADD ST(0), ST(0)
    fpu.execute(0xDF, 0x1E, 2)  # FISTP word [2]
    return read(2, 2)


if __name__ == "__main__":
    import spidev
    spi = spidev.SpiDev()
    spi.open(0, 0)
    try:
        spi.mode = 0
        spi.max_speed_hz = 500_000
        print(double(lambda frame: bytes(spi.xfer2(list(frame)))))
    finally:
        spi.close()
