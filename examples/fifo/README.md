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

The one piece of real complexity is **de-duplication**. The PMD 85 delivers
every I/O read strobe twice - see the PLATFORM QUIRK block in
[`pmd85pico.h`](../../pmd85pico.h) - and a FIFO pop is destructive, so a naive
implementation loses every other byte. Core 1 timestamps reads with SysTick and
absorbs a repeat arriving within ~2us; genuine consecutive `IN` instructions are
at least 10 T-states, ~4.9us, apart.

That is the only example that needs the workaround. The ROM module emulations
are immune because their reads are passive.

## Ports

3Eh and 3Fh are decoded on all eight address bits, which real PMD 85 hardware
would not bother with - most devices decode partially and mirror across many
addresses. Neither port collides with anything documented.

## Bench use without a PMD 85

Setting `BENCH_FI2` to 1 and jumpering GP21 to GP1 feeds the sync state machine
a synthetic 2.048 MHz FI2, which is enough to exercise the firmware on a desk.
Set it back to 0 before wiring to K1 - GP21 is the SD card chip select. See
[`Wiring.md`](../../Wiring.md).
