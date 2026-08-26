# fifo

A 32KB FIFO behind two I/O ports. The simplest thing that proves a card is
alive on the bus.

## Ports

    IN  3Fh     pop a byte, or FFh if the FIFO is empty
    OUT 3Fh     push a byte, discarded if the FIFO is full
    IN  3Eh     1 if the FIFO holds anything, 0 if empty
    OUT 3Eh     clear the FIFO (the value written is ignored)

Both have A2 high, so they cannot collide with a ROM module, which selects its
8255A with A2 low.

The Pico LED is lit while the FIFO holds anything — useful for confirming that
writes land before any byte has been read back. The console prints the fill
level once a second:

```
FIFO 2/32768
```

## How it works

Free-running `head` and `tail` indices into a 32KB buffer: empty is
`head == tail`, full is `head - tail == FIFO_SIZE`, and clearing is the single
store `tail = head`. No locks, because only core 1 writes them.

A FIFO pop is **destructive**, so this example relies on the library filtering
the PMD 85's split read strobe — see the top-level [README](../../README.md).
The build fails if `PMD85_FI2_FILTER` is off.

[`fifo-read-dedupe`](../fifo-read-dedupe) is this same card with the filter
disabled, showing what a device model must do for itself instead.

## Trying it

The header comment in [`main.c`](main.c) carries an 8080 exercise for the
monitor — two routines with three entry points, as an assembly listing plus the
machine code to type in.
