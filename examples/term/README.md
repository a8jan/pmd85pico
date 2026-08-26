# term

A bootable ROM module **and** a serial port, in one card. The module carries the
8080 program; the serial port lets it talk to a terminal emulator on the PC.

The point is that nothing has to be typed in. The monitor finds the module at
boot, starts the program out of it, and that program has a UART-shaped device
waiting at two I/O ports.

## Ports

    IN  3Eh     status
    IN  3Fh     read a byte received from the PC
    OUT 3Fh     send a byte to the PC
    OUT 3Eh     discard input the PC sent that the 8080 never read

    F8h-FBh     the ROM module's 8255A, mirrored on every port with A2 low

**The two halves cannot collide.** 3Eh and 3Fh both have A2 *high*, so they fall
outside the 8255's chip select. That is the same property that makes decoding
the module on A2 alone workable: every documented PMD 85 device sits at a port
with A2 high.

## Status bits

| bit | | |
|:--|:--|:--|
| 0 (`01h`) | `ST_TXRDY` | there is room to send a byte to the PC |
| 1 (`02h`) | `ST_RXRDY` | a byte from the PC is waiting |

**These match the PMD 85 emulator**, which maps port `3Fh` to a TCP socket and
reports data availability on `3Eh` bit 1. Same layout on both, so the same 8080
code runs against the emulator and against this card.

TX ready is free to test, since bit 0 rotates straight into carry:

```asm
    IN   3Eh
    RRC             ; bit 0 -> carry   (or RAR)
    JC   can_send
```

RX ready is bit 1, so it costs a mask:

```asm
    IN   3Eh
    ANI  02h
    JNZ  have_byte
```

The A2Pico demo does the equivalent for a 6502, shifting its FIFO status into
bits 6 and 7 so a single `BIT` drops them into V and N — put the flags where
the CPU can reach them cheaply, and let the device model do the shifting. Same
idea, but matching the emulator wins where the two disagree.

## The split strobe

The PMD 85 delivers every read strobe twice. Harmless for the status port and
for the module's `PA` reads, which are **passive** — ask twice, get the same
answer. Not harmless for `IN 3Fh`, which **consumes** a byte: read it twice and
a character vanishes from the stream.

**`PMD85_FI2_FILTER` handles it in the library**, and is on by default. The
runt is discarded in PIO on its FI2 phase, core 1 sees one cycle per read, and
the pop is just a pop. Verified by pasting a large block through a full buffer
in both directions with `TERM_DEDUP=0` — no characters lost, doubled or
corrupted.

`TERM_DEDUP` is the software fallback for when the filter is off: a SysTick
timestamp absorbing a repeat within ~2 µs, gated on the previous bus cycle
having been a read of this same port. See [`fifo`](../fifo) for why both
conditions are needed.

Writes are never split, and the [`mrm`](../mrm) soak is the evidence: exactly
65537 page writes and exactly 131073 address writes against an 8080 program
that performed exactly those numbers.

## Buffering and flow control

Two 4 KB rings, one per direction, each with a single producer and a single
consumer — so free-running head/tail indices need no locking.

**Deliberately not the SIO inter-core FIFO** that A2Pico's demo uses. It holds
only four entries on RP2350, and the SDK reserves it for its own purposes,
`multicore_lockout` in particular — which is exactly what a future firmware
needs to quiesce core 1 while writing flash.

Flow control in the PC→PMD direction is free and lossless: core 0 stops taking
from the CDC port when the ring is full, TinyUSB starts NAKing, and the sender's
`write()` eventually blocks. Nothing is dropped and no protocol arranges it.

Core 0 blocking never disturbs the bus, because core 1 is independent.

CRLF translation is switched off. A bridge should pass bytes through untouched,
and anything binary would be corrupted by it.

## The image

`term.rmm` is a **placeholder** — a valid boot header plus a program that
jumps straight back to the monitor, so it builds and booting it is harmless.
Replace it with real 8080 code; the header is the part to keep.

The monitor copies the module's first sixteen bytes into RAM and, if byte 0 is
`CDh` (a `CALL`), jumps into the copy:

```
CD 00 8C          CALL 8C00h     ROM_TRANSFER, a monitor routine
dw src            0010h          where the program sits in the module
dw len - 1 + 100h                see below
dw dst            7010h          where it goes in RAM
C3 lo hi          JMP  start
00 00 00 00                      padding to sixteen bytes
```

`ROM_TRANSFER` takes its parameters inline after the `CALL` and returns past
them, so execution falls through to the `JMP`. The block uses only absolute
addresses, which is why it runs correctly wherever the monitor staged it.

**The length field carries two separate adjustments**, which is easy to
misread as one:

| | |
|:--|:--|
| `-1` | `ROM_TRANSFER`'s own convention — it wants one *less* than the number of bytes to move |
| `+100h` | a workaround for a **PMD 85-1 monitor bug**, where the routine moves 256 bytes fewer than asked |

Nothing makes the workaround conditional, so on a PMD 85-2 or later the
transfer runs **256 bytes past the end of the image**. Those reads are answered
with filler and do no harm — and they were genuinely useful while debugging,
since filler comes from a different code path than a real read.

Sixteen bytes is also exactly `src`, so the program starts at module offset
`0010h` — the same offset [`mrm`](../mrm) uses, which keeps `JOB 0010,…`
working on both.

The console decodes all this at boot, so you can see whether an image will
actually start:

```
term: rom 19 bytes, head CD 00 8C 10 00 02 01 10 70 C3 10 70
  bootable: transfer=8C00 src=0010 len=0003 dst=7010 start=7010
```

Note the raw field is `0102h` while the decode says `0003` — the console undoes
both adjustments, so `len` is the number of bytes that actually get moved.

or, if the first byte is wrong:

```
  NOT bootable: first byte is 4D, the monitor wants CDh
```

[`tools/mkstub.py`](tools/mkstub.py) regenerates the placeholder and documents
the header format in code.

## Status line

```
term: rx 0/4096 tx 0/4096  usb up  in=0 out=0 rom=0 dup=0
```

`dup` counts read strobes absorbed by the software de-duplication. With
`PMD85_FI2_FILTER` on it stays at **zero** — there is nothing to absorb, since
the runt never reaches core 1. With the filter off it should track `in`
closely, the machine delivering every read twice. The LED follows the USB
connection.
