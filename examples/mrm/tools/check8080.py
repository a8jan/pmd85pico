#!/usr/bin/env python3
"""

Run the embedded 8080 test routines against a simulated Mega ROM Module.

The routines in mkpattern.py are hand assembled, and a 16 bit LFSR written by
hand in 8080 is exactly the kind of thing that looks right and is not. This
executes them against a model of the module - the same page masking and the
same address arithmetic examples/mrm implements - over an image built by the
same rule mkpattern.py uses. If the stress routine reports zero mismatches
here, its expectation arithmetic agrees with the emulation.

It does not test the card. It tests the test.

    ./check8080.py

"""

import sys, pathlib, re

PAGE_SIZE = 0x8000
CODE_OFFSET = 0x10
PATTERN_START = 0x100


def image_byte(page, off):
    """The pattern mkpattern.py writes: page ^ high ^ low."""
    return (page ^ (off >> 8) ^ (off & 0xFF)) & 0xFF


class Module:
    """The 8255 plus the page counter, as examples/mrm emulates them."""

    def __init__(self, pages, code):
        self.pages = pages
        self.mask = 0x1F if pages * PAGE_SIZE > 512 * 1024 else 0x0F
        self.page = self.pb = 0
        self.pc = 0x80
        self.code = code

    def out(self, port, val):
        if port == 0x6F:
            self.page = val & self.mask
        elif (port & 4) == 0:                       # CS is A2, active low
            r = port & 3
            if r == 1: self.pb = val
            elif r == 2: self.pc = val

    def read(self, port):
        if (port & 4) or (port & 3) != 0:
            return 0xFF
        off = ((self.pc & 0x7F) << 8) | self.pb
        if self.page >= self.pages:
            return 0xFF
        if off < CODE_OFFSET:
            return 0x4D                             # inside the ASCII tag
        if off < PATTERN_START:
            i = off - CODE_OFFSET
            return self.code[i] if i < len(self.code) else 0xFF
        return image_byte(self.page, off)


class CPU:
    def __init__(self, mem, mod):
        self.m, self.mod = mem, mod
        self.a = self.b = self.c = self.d = self.e = self.h = self.l = 0
        self.z = self.cy = False
        self.pc = 0
        self.halted = False

    def _log(self, v):
        self.z = (v & 0xFF) == 0
        self.cy = False
        return v & 0xFF

    def step(self):
        m, op = self.m, self.m[self.pc]
        nn = lambda: m[self.pc + 1] | (m[self.pc + 2] << 8)
        n = lambda: m[self.pc + 1]

        if   op == 0xC3: self.pc = nn(); return
        elif op == 0xC2: self.pc = nn() if not self.z else self.pc + 3; return
        elif op == 0xCA: self.pc = nn() if self.z else self.pc + 3; return
        elif op == 0xD2: self.pc = nn() if not self.cy else self.pc + 3; return
        elif op == 0xC9: self.halted = True; return

        elif op == 0x3E: self.a = n(); self.pc += 2; return
        elif op == 0x06: self.b = n(); self.pc += 2; return
        elif op == 0x0E: self.c = n(); self.pc += 2; return
        elif op == 0x21: self.l, self.h = m[self.pc+1], m[self.pc+2]; self.pc += 3; return
        elif op == 0x11: self.e, self.d = m[self.pc+1], m[self.pc+2]; self.pc += 3; return
        elif op == 0x32: m[nn()] = self.a; self.pc += 3; return
        elif op == 0x3A: self.a = m[nn()]; self.pc += 3; return

        elif op == 0xD3: self.mod.out(n(), self.a); self.pc += 2; return
        elif op == 0xDB: self.a = self.mod.read(n()); self.pc += 2; return

        elif op == 0xE6: self.a = self._log(self.a & n()); self.pc += 2; return
        elif op == 0xEE: self.a = self._log(self.a ^ n()); self.pc += 2; return
        elif op == 0xB7: self.a = self._log(self.a); self.pc += 1; return
        elif op == 0xAF: self.a = self._log(0); self.pc += 1; return
        elif op == 0xAC: self.a = self._log(self.a ^ self.h); self.pc += 1; return
        elif op == 0xAD: self.a = self._log(self.a ^ self.l); self.pc += 1; return

        elif op == 0x1F:                                    # RAR
            lo = self.a & 1
            self.a = ((self.a >> 1) | (0x80 if self.cy else 0)) & 0xFF
            self.cy = bool(lo); self.pc += 1; return

        elif op == 0x3C: self.a = (self.a + 1) & 0xFF; self.z = self.a == 0; self.pc += 1; return
        elif op == 0x0C: self.c = (self.c + 1) & 0xFF; self.z = self.c == 0; self.pc += 1; return
        elif op == 0x23: 
            v = ((self.h << 8 | self.l) + 1) & 0xFFFF
            self.h, self.l = v >> 8, v & 0xFF; self.pc += 1; return
        elif op == 0x05: self.b = (self.b - 1) & 0xFF; self.z = self.b == 0; self.pc += 1; return

        elif op == 0xFE or op == 0xBE:
            rhs = n() if op == 0xFE else m[self.h << 8 | self.l]
            r = self.a - rhs
            self.z, self.cy = (r & 0xFF) == 0, r < 0
            self.pc += 2 if op == 0xFE else 1; return

        elif op == 0x77: m[self.h << 8 | self.l] = self.a; self.pc += 1; return

        mov = {0x7A: 'd', 0x7B: 'e', 0x7C: 'h', 0x7D: 'l', 0x79: 'c'}
        to  = {0x57: 'd', 0x5F: 'e', 0x67: 'h', 0x6F: 'l'}
        if op in mov: self.a = getattr(self, mov[op]); self.pc += 1; return
        if op in to:  setattr(self, to[op], self.a); self.pc += 1; return
        if op == 0x6B: self.l = self.e; self.pc += 1; return

        raise SystemExit("unimplemented opcode %02X at %04X" % (op, self.pc))

    def run(self, entry, limit=40_000_000):
        self.pc, self.halted, steps = entry, False, 0
        while not self.halted:
            self.step()
            steps += 1
            if steps > limit:
                raise SystemExit("runaway at %04X" % self.pc)
        return steps


def main():
    here = pathlib.Path(__file__).resolve().parent
    src = (here / "mkpattern.py").read_text()
    code = bytes.fromhex(re.search(r'"([0-9A-F]+)"\s*\)', src).group(1))
    print("code: %d bytes (%02Xh)" % (len(code), len(code)))

    pages = 16
    mod = Module(pages, code)
    mem = bytearray(0x10000)
    mem[0x1000:0x1000 + len(code)] = code
    cpu = CPU(mem, mod)

    # test 1 - one byte from offset 0101h of each of sixteen pages
    steps = cpu.run(0x1003)
    got = list(mem[0x1100:0x1110])
    want = list(range(16))
    print("test1: %-4s %s" % ("PASS" if got == want else "FAIL",
                              " ".join("%02X" % b for b in got)))
    if got != want:
        sys.exit("  expected %s" % " ".join("%02X" % b for b in want))

    # test 2 - 65536 random addresses, verified
    steps = cpu.run(0x1030)
    errs = mem[0x1100] | (mem[0x1101] << 8)
    print("test2: %-4s %d errors, %d instructions, page left at %d"
          % ("PASS" if errs == 0 else "FAIL", errs, steps, mod.page))
    if errs:
        sys.exit("  last: page %02X offset %04X expected %02X got %02X"
                 % (mem[0x1104], mem[0x1102] | mem[0x1103] << 8,
                    mem[0x1105], mem[0x1106]))

    # the point of the exercise: a wrong byte must be caught
    class Broken(Module):
        def read(self, port):
            v = Module.read(self, port)
            return v ^ 0x01 if self.pb == 0x42 else v

    cpu2 = CPU(bytearray(mem), Broken(pages, code))
    cpu2.m[0x1000:0x1000 + len(code)] = code
    cpu2.run(0x1030)
    caught = cpu2.m[0x1100] | (cpu2.m[0x1101] << 8)
    print("sanity: %-4s corrupting one offset gives %d errors"
          % ("PASS" if caught else "FAIL", caught))
    if not caught:
        sys.exit("  the test cannot detect a wrong byte - it is not testing anything")


if __name__ == "__main__":
    main()
