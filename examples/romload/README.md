# romload

A **Mega ROM module whose content the other end can replace while the machine
is running**, plus a byte pipe between two PMD 85 I/O ports and the USB host.

This is [`portproxy`](../portproxy) with two additions. Core 0 watches the
PC→8080 direction for SLIP-framed FujiBus packets, answers them itself and
keeps them out of the 8080's input — that is how FujiNet pushes a ROM image
across. And the module it serves is a paged one — sixteen 32 KB pages selected
by a write to port `6Fh`, the same register [`mrm`](../mrm) emulates.

A plain 32 KB image still works, with the page left at 0.

## What happens on a mount

Nothing is asked for and the 8080 is not involved. FujiNet mounts the image and
pushes it:

```
PC   -> card    SEGMENT_OPEN   segment 0, image size
card -> PC      ACK                                    or NAK, which ends it
PC   -> card    SEGMENT_WRITE  512 bytes               repeated to the size
card -> PC      ACK
PC   -> card    SEGMENT_CLOSE                          no data = commit, 01 = abort
card -> PC      ACK                                    the image is live
```

Pages are staged as they arrive and published as one table at CLOSE, so a push
that fails part-way never leaves a half-written image on the bus. A page that
is one repeated byte costs no slot, so a 512 KB `.mrm` with blank padding fits
in twelve.

An image over sixteen pages is refused at OPEN and the current one stays. If
the content pages run out mid-push, or the PMD 85 is reset during one, the
built-in image is put back.

The protocol itself is in `dbc.c`/`dbc.h`, shared unchanged with FujiNet Go.
Its vectors run on the host:

```bash
gcc -I. dbc.c dbc_test.c -o dbc_test && ./dbc_test
```

## Double reset restores the built-in image

| | |
|:--|:--|
| **one reset** | restart on whatever image is currently loaded, reset to page 0 |
| **two resets within a second** | revert to `romload.rmm`, the image built into the firmware |

## Configuration

| | default | |
|:--|--:|:--|
| `ROMLOAD_VERBOSE` | 0 | console output — breaks transparency, bring-up only |


```bash
cmake -B build -DROMLOAD_VERBOSE=1 . && cmake --build build
```

## Ports

    IN  3Eh     status: bit 0 = room to send, bit 1 = byte waiting
    IN  3Fh     read a byte received from the PC
    OUT 3Fh     send a byte to the PC
    OUT 3Eh     control: bit 0 discard pending output, bit 1 pending input
                (write 1 to discard, 03h for both, 00h is a no-op)

    OUT 6Fh     select a page (0-15, wrapping)
    F8h-FBh     the ROM module's 8255A

Identical to [`term`](../term) — see its [README](../term/README.md) for the
status bits, the control bits, the buffering, the flow control and the boot
header format.

## The LED

Lit for 25 ms after any byte crosses either port, or any pushed packet is
answered, so a transfer that is over in microseconds still shows up as a blink
and a sustained one as a steady glow.
