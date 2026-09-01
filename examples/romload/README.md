# romload

A **Mega ROM module whose content the other end can replace while the machine
is running**, plus a byte pipe between two PMD 85 I/O ports and the USB host.

This is [`portproxy`](../portproxy) with two additions. Core 0 reads the byte
stream as it passes, recognises the DriveWire command that mounts a ROM image,
and fetches that image over the same connection. And the module it serves is a
paged one — sixteen 32 KB pages selected by a write to port `6Fh`, the same
register [`mrm`](../mrm) emulates.

A plain 32 KB image still works, with the page left at 0.

## What happens on a mount

```
8080            OUT E2 00 · IN 01 · OUT E2 F8 03 <slot>      the mount command
card            ... forwards all of it, then stops being a pipe
card -> PC      R+128, drive 3, sector 0                     its own request
PC   -> card    32768 bytes
card -> PC      16-bit big-endian checksum
PC   -> card    RC 0
card -> PC      R+128, drive 3, sector 1
PC   -> card    RC 211  (E_EOF)
card            publishes the image, resumes being a pipe
```

## Double reset restores the built-in image

| | |
|:--|:--|
| **one reset** | restart on whatever image is currently loaded |
| **two resets within a second** | revert to `romload.rmm`, the image built into the firmware |

## Configuration

| | default | |
|:--|--:|:--|
| `ROMLOAD_BLOCK` | 32768 | bytes per `OP_READ`; also the RAM buffer size |
| `ROMLOAD_DRIVE` | 3 | the device slot carrying the ROM image |
| `ROMLOAD_SLOTS` | 12 | RAM slots for pages with content |
| `ROMLOAD_VERBOSE` | 0 | console output — breaks transparency, bring-up only |

Defaults match the emulator's `BeckerPort`, so an existing DriveWire server
works unchanged.

```bash
cmake -B build -DROMLOAD_VERBOSE=1 . && cmake --build build
```

## Ports

    IN  3Eh     status: bit 0 = room to send, bit 1 = byte waiting
    IN  3Fh     read a byte received from the PC
    OUT 3Fh     send a byte to the PC
    OUT 3Eh     discard input the PC sent that the 8080 never read

    OUT 6Fh     select a page (0-15, wrapping)
    F8h-FBh     the ROM module's 8255A

Identical to [`term`](../term) — see its [README](../term/README.md) for the
status bits, the buffering, the flow control and the boot header format.

## The LED

Lit for 100 ms after any byte crosses either port, so a transfer that is over in
microseconds still shows up as a blink and a sustained one as a steady glow.
