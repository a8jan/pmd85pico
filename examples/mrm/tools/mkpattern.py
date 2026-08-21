#!/usr/bin/env python3
"""

Generate a test pattern image for the Mega ROM Module emulation.

Real module images are collections of software and tell you nothing useful when
paging is broken - a wrong page looks like a corrupt program. This makes the
page number readable from any byte in the image, and carries the 8080 test
routine so the monitor can load it rather than you typing it:

    offset 0000h..000Fh     "MRM PAGE nn     "
    offset 0010h..00BAh     the test routines, 171 bytes, same in every page
    offset 00BBh..00FFh     FFh filler
    offset 0100h..7FFFh     page ^ (offset >> 8) ^ (offset & FFh)

The body pattern depends on the OFFSET as well as the page, which the earlier
"every byte equals the page number" version did not. That mattered: if the
card ever served a byte from the wrong offset within the right page, a
page-constant pattern returns the correct value anyway and the fault is
invisible. This one catches it.

So an 8080 test routine can select a page, read one byte from anywhere in the
body, and compare it against the page it asked for. The text at each end of the
page also makes page boundaries visible in a hex dump, which catches an
off-by-one in the 15-bit offset arithmetic.

    ./mkpattern.py rom.bin 8

Load once, then run either routine:

    JOB 0010,00AB,1000

    JUMP 1003    quick check - one byte from offset 0101h of each of sixteen
                 pages into 1100h..110Fh. DUMP 1100 should show 00 01 02 ...
                 up to the last page in the image, FFh beyond it.

    JUMP 1030    soak - 65536 reads at pseudo-random offsets across all
                 sixteen pages, every byte verified. Takes about seven
                 seconds. DUMP 1100 afterwards:

                     1100/1101   mismatches, 16 bit, low byte first
                     1102/1103   offset of the last mismatch
                     1104        page of the last mismatch, as written
                     1105/1106   expected, got

                 Anything but zero at 1100h and 1101h is a real fault.

The listing and the reasoning are in the header comment of ../main.c; keep the
two in step if you change either, and run check8080.py, which executes both
routines against a simulated module and will not let them drift.

1000h jumps to the monitor at 8C40h, because JOB jumps to the loaded code
rather than calling it, so a RET at the end has nothing sane to return to. This
way JOB is a plain load that hands you back the prompt.

The routines are position dependent - absolute jumps and 1100h references - so
they have to be loaded at 1000h.

"""

import sys

PAGE_SIZE   = 0x8000
TAG_LEN     = 16
CODE_OFFSET = 0x10

# See ../main.c for the assembly listing these bytes came from.
CODE = bytes.fromhex(
    "C3408C3E90D3FB2100110E0079D36F3E01D3F9D3FADBF877230C79FE10C20C10AFD36FC90000000000000000000000003E90D3FBAF32001132011111E1AC06000E007AB71F577B1F5FD250107AEEB4577AE67FC257103C676B79E60FACAD32071179D36F7DD3F97CD3FADBF8210711BECA9F103206117B3202117AE67FC281103C320311793204113A07113205113A00113C320011C29F103A01113C3201110CC2421005C24210AFD36FC9"
)

assert len(CODE) == 0xAB
assert CODE_OFFSET + len(CODE) <= PAGE_SIZE - TAG_LEN


PATTERN_START = 0x100


def page_bytes(page):
    body = bytearray(0xFF for _ in range(PAGE_SIZE))
    for off in range(PATTERN_START, PAGE_SIZE):
        body[off] = (page ^ (off >> 8) ^ (off & 0xFF)) & 0xFF
    body[0:TAG_LEN] = b"MRM PAGE %02d     " % page
    body[CODE_OFFSET:CODE_OFFSET + len(CODE)] = CODE
    return body


def main():
    if len(sys.argv) != 3:
        sys.exit("usage: mkpattern.py <output.bin> <pages>")

    path, pages = sys.argv[1], int(sys.argv[2])

    if not 1 <= pages <= 32:
        sys.exit("pages must be 1..32 - the 74193 pair latches five bits")

    with open(path, "wb") as f:
        for page in range(pages):
            f.write(page_bytes(page))

    print("%s: %d pages, %d bytes, routine at offset %04Xh"
          % (path, pages, pages * PAGE_SIZE, CODE_OFFSET))


if __name__ == "__main__":
    main()
