# SPDX-License-Identifier: AGPL-3.0-only
"""Synchronous reference host. Supply a mode-0 xfer(bytes)->bytes callback."""
class X87:
    def __init__(self, xfer, read, write, bits=32):
        if bits not in (20, 24, 32):
            raise ValueError("unsupported address width")
        self.xfer, self.read, self.write = xfer, read, write
        self.mask = (1 << bits) - 1

    def frame(self, value):
        reply = self.xfer(value.to_bytes(8, "big"))
        if len(reply) != 8 or reply[-1] != 0x87 or not reply[0] & 0x80:
            raise IOError("bad x87 response")
        return reply[0], int.from_bytes(reply[1:5], "big"), int.from_bytes(reply[5:7], "big")

    def wait(self, limit=1024):
        for _ in range(limit):
            flags, addr, value = self.frame(0)
            if flags & 2:
                raise IOError("previous frame rejected")
            if flags & 16:
                size = 2 if flags & 4 else 1
                mask = (1 << (8 * size)) - 1
                data = 0
                if flags & 8:
                    self.write(addr, size, value & mask)
                else:
                    data = self.read(addr, size) & mask
                self.frame((2 << 56) | ((flags & 8) << 52) | (addr << 16) | data)
            elif not flags & 64:
                return value
        raise TimeoutError("x87 still busy")

    def execute(self, opcode, modrm, addr=0):
        if not (0xd8 <= opcode <= 0xdf and 0 <= modrm <= 255 and 0 <= addr <= self.mask):
            raise ValueError("invalid escape or address")
        status = self.wait()
        if (opcode, modrm) == (0xdf, 0xe0):
            return status  # host writes AX
        self.frame((1 << 56) | (opcode << 48) | (modrm << 40) | addr)
        return self.wait()
