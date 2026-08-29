# romload

A byte pipe between two PMD 85 I/O ports and the USB host — plus a ROM module
whose **content the other end can replace while the machine is running**.

This is [`portproxy`](../portproxy) with one addition. Core 0 reads the byte
stream as it passes, recognises the DriveWire command that mounts a ROM image,
and when it sees one it fetches that image over the same connection and swaps
it in underneath core 1.

## Why the card has to help

A DriveWire **disk** image is served on demand: the 8080 asks for a sector when
it wants one, and a dumb pipe carries that fine.

A **ROM module** is not. Its content has to be present in the card *before* the
8080 reads it, because the 8080 reads it as memory rather than as a device.
There is no request to forward — so something on this side has to go and fetch
it.

This mirrors `BeckerPort` in the PMD 85 emulator, which does the same thing
against a TCP socket. The emulator hands the bytes to `RomMegaModule::LoadRom`;
here they go into a RAM buffer that core 1 serves from.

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

**The 8080 sees nothing except a slow reply.** While the loader runs, core 0
stops servicing the rings: `rx` stays empty, the status port reports no data,
and the 8080 spins in whatever read loop it was already in. Its writes keep
landing in `tx_buf` untouched and go out when the loader finishes, so the
command it was in the middle of completes normally.

The emulator does this with a separate `_tmp_buffer`. Here the ring *is* the
temporary buffer, so nothing has to be copied or replayed.

**Core 1 is not involved.** It keeps serving the bus throughout.

## The swap

`rom_base` and `rom_len` are read by core 1 only in `refresh_pa()`, which runs
on a **write** or a reset — never inside the 237 ns read window. So an image
swap can never make a read late. The worst it can do is leave one PA byte stale
until the next write to PB, PC or the control word, and the 8080 has to write an
address before it can read one.

Publishing is three stores in a deliberate order:

```c
rom_len  = 0;           // stop serving: every address now reads as filler
rom_base = loaded_rom;  // repoint
rom_len  = total;       // start serving the new image
```

Shrinking the length **first** is what makes this safe without stopping core 1.
The dangerous interleave is core 1 reading the new base against the old length
or the reverse; a length of zero is harmless either way, so the window between
the stores serves filler rather than a wrong byte.

A failed or timed-out load publishes nothing, leaving the current image intact —
which matters when the 8080 is running out of it.

## Double reset restores the built-in image

| | |
|:--|:--|
| **one reset** | restart on whatever image is currently loaded |
| **two resets within a second** | revert to `romload.rmm`, the image built into the firmware |

One reset is the common case — load an image, reset, boot it, reset again to
restart it. Two in quick succession are the escape hatch back to the built-in
image, which needs no button and no host command, and is a gesture nobody
performs by accident. Same convention as BOOTSEL-via-double-reset.

After a restore the counter is cleared, so the reset that boots the restored
image is an ordinary single one rather than half of the next pair.

Both images live in RAM at once, so reverting is a pointer store — no copying,
nothing read from flash, nothing that can make a read late. It happens inside
the reset handler that already runs on core 1.

The timestamp comes from `timer_hw->timerawl`: 32-bit, 1 MHz regardless of the
system clock, wrapping about every 71 minutes, and the comparison is unsigned
so it survives the wrap. **Not SysTick**, which is 24-bit and wraps every
83.9 ms at 200 MHz — far inside the one-second window, and stale-timestamp bugs
of exactly that shape have bitten this codebase before (see
[`fifo-read-dedupe`](../fifo-read-dedupe)).

## Storage

The loaded image lives in a **RAM buffer**, `ROMLOAD_BLOCK` bytes of `.bss`.
It does not survive a power cycle; mount again after boot.

RAM rather than flash because writing flash means quiescing core 1 through
`multicore_lockout` — the bus goes dead for the duration, and the 8080 would
have to be spinning somewhere that tolerates it. Nothing here needs that: at
32 KB a ROM module page fits in SRAM with room to spare, and the image the
emulator loads is one 32768-byte block, one page.

**An image too big for the buffer is abandoned, not truncated.** A partially
loaded image means running code whose second half is missing, which fails in
ways that look like a hardware fault rather than a missing file — so the loader
publishes nothing and the current image stays live. The transaction that
revealed the overflow is still closed properly, leaving the server clean for
the next mount.

For images larger than a page, [`mrm`](../mrm) is where paging lives.

## Configuration

| | default | |
|:--|--:|:--|
| `ROMLOAD_BLOCK` | 32768 | bytes per `OP_READ`; also the RAM buffer size |
| `ROMLOAD_DRIVE` | 3 | the device slot carrying the ROM image |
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

    F8h-FBh     the ROM module's 8255A

Identical to [`term`](../term) — see its [README](../term/README.md) for the
status bits, the buffering, the flow control and the boot header format.

## The sniffer

The matched sequence is the one `BeckerMonitor` keys on:

    OUT E2   OUT 00   IN 01   OUT E2   OUT F8   OUT 03   OUT <any>

Both directions matter: a byte arriving the wrong way resets the match, which is
what keeps the near-identical `E2 F9 07` command from triggering it. The last
byte is the slot number and is matched as *any*, so the sniffer fires on a mount
to any slot — whether it was the ROM slot is settled by asking the server for
the image, not by the sniff.

**This is ROM management wearing a proxy's clothes.** It does not really belong
in a byte pipe; it lives here because the mount command is only visible here.
The emulator has the same wart, for the same reason.

## The LED

Lit for 100 ms after any byte crosses either port, so a transfer that is over in
microseconds still shows up as a blink and a sustained one as a steady glow.
