# fifo

A 32KB FIFO behind two I/O ports. The first thing built on this library, and
still the easiest way to prove a card is alive on the bus.

## What it does

    IN  3Fh     pop a byte, or FFh if the FIFO is empty
    OUT 3Fh     push a byte, discarded if the FIFO is full
    IN  3Eh     1 if the FIFO holds anything, 0 if empty
    OUT 3Eh     clear the FIFO (the value written is ignored)

The Pico's LED is lit while the FIFO holds anything, so writes can be confirmed
before any 8080 code has been typed in. The USB console prints the fill level
once a second, along with the first few bytes in pop order.

The header comment in [`main.c`](main.c) carries an 8080 exercise for the
monitor - two routines with three entry points - as an assembly listing plus
the machine code to type in.

## How it works

Free-running `head` and `tail` indices into a 32KB buffer: empty is
`head == tail`, full is `head - tail == FIFO_SIZE`, and clearing is the single
store `tail = head`. No locks, because only core 1 ever writes them.

With `PMD85_FI2_FILTER` on — the default — a pop is just a pop. The PMD 85
delivers every read strobe twice, and a FIFO pop is destructive, but the
library discards the runt in PIO before it ever reaches core 1. See the
PLATFORM QUIRK block in [`pmd85pico.h`](../../pmd85pico.h).

With the filter off, this example is where the software fallback lives: a
SysTick timestamp absorbs a repeat arriving within ~2 µs, gated on the previous
bus cycle having been a read of this same port. **Both conditions are needed** —
core 1 sees every I/O cycle in the machine, so a timestamp alone goes stale
during traffic to other ports while the 24-bit counter wraps every 83.9 ms, and
good reads get eaten. That bug was real, and hid here for a long time because a
wrongly suppressed read re-presents FFh and an empty FIFO returns FFh anyway.

The ROM module emulations never needed either mechanism - their reads are
passive, so asking twice was always harmless.

## Ports

3Eh and 3Fh are decoded on all eight address bits, which real PMD 85 hardware
would not bother with - most devices decode partially and mirror across many
addresses. Neither port collides with anything documented.

## Bench use without a PMD 85

Setting `BENCH_FI2` to 1 and jumpering GP21 to GP1 feeds the sync state machine
a synthetic 2.048 MHz FI2, which is enough to exercise the firmware on a desk.
Set it back to 0 before wiring to K1 - GP21 is the SD card chip select. See
[`Wiring.md`](../../Wiring.md).
