#!/usr/bin/env python3
"""

Generate the placeholder bootable ROM module image, romload.rmm.

This exists so the example builds and so the boot header format is written down
somewhere executable. It is meant to be replaced by real 8080 code assembled
with z80asm; the header below is the part worth keeping.

HOW THE PMD 85 BOOTS A MODULE

The monitor (PMD 85-2 and later) copies the first sixteen bytes of the module
into RAM and, if byte 0 is CDh - a CALL - jumps into that copy. So those
sixteen bytes are a tiny loader:

    CD 00 8C        CALL 8C00h          ROM_TRANSFER, a monitor routine
    dw src          0010h               where the program sits in the module
    dw len - 1 + 100h                   see below
    dw dst          7010h               where it goes in RAM
    C3 lo hi        JMP  start          enter the program just copied
    00 00 00 00                         padding to sixteen bytes

ROM_TRANSFER takes its three parameters inline, immediately after the CALL, and
returns past them - so execution continues at the JMP. The block uses only
absolute addresses, which is why it works wherever the monitor happened to
stage it.

The length field carries two adjustments that are easy to mistake for one:

    -1      ROM_TRANSFER's own convention - it wants one less than the number
            of bytes to move
    +100h   a workaround for a PMD 85-1 monitor bug, where the routine moves
            256 bytes fewer than asked

Nothing makes the workaround conditional, so on a PMD 85-2 or later the
transfer runs 256 bytes past the end of the image. Those reads are answered
with filler and do no harm.

Sixteen bytes is also exactly src, so the program starts at module offset 10h.
That is the same offset examples/mrm uses for its test routines, which keeps
JOB 0010,... working on both.

The placeholder program is a single JMP back to the monitor, so booting it is
harmless.

    ./mkstub.py

"""

import pathlib
import struct

ROM_TRANSFER = 0x8C00       # monitor routine, copies module -> RAM
MONITOR      = 0x8C40       # monitor entry, where the placeholder returns
PROG_OFFSET  = 0x0010       # program start within the module = header size
LOAD_ADDR    = 0x7010       # where the program is copied to in RAM

OUT = pathlib.Path(__file__).resolve().parent.parent / "romload.rmm"


def main():
    # The placeholder program: JMP MONITOR
    prog = bytes((0xC3, MONITOR & 0xFF, MONITOR >> 8))

    header = (
        bytes((0xCD,)) + struct.pack("<H", ROM_TRANSFER)    # CALL ROM_TRANSFER
        + struct.pack("<H", PROG_OFFSET)                    # src_rom_addr
        + struct.pack("<H", len(prog) - 1 + 0x100)          # len - 1 + 100h
        + struct.pack("<H", LOAD_ADDR)                      # dst_ram_addr
        + bytes((0xC3,)) + struct.pack("<H", LOAD_ADDR)     # JMP start
    )
    header += bytes(PROG_OFFSET - len(header))              # pad to 16

    assert len(header) == PROG_OFFSET, len(header)

    OUT.write_bytes(header + prog)
    print("%s: %d bytes, header %d, program %d at offset %04Xh"
          % (OUT.name, len(header) + len(prog), len(header), len(prog),
             PROG_OFFSET))


if __name__ == "__main__":
    main()
