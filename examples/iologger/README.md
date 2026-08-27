# iologger

Watches the PMD 85's I/O bus and reports what the machine is doing. **Emulates
nothing** — it answers no port, drives no data, and is invisible to the
software running on the machine.

That makes it a companion to a real peripheral rather than a replacement for
one: on a pass-through connector it can sit between the PMD 85 and whatever is
plugged into K1, and watch the two talk.

## Output

Once a second, if anything happened:

```
IOLOG int: 3 (low)
    rd: F5=142 F8=1054 F9=2 FA=2
    wr: 6F=17 F9=527 FA=527 FB=1

IOLOG int: 0 (high)  ** RESET **
    rd: 1E=460 1F=6894 F4=6893 F5=7150 F6=2 F8=14 F9=14 FA=2
    wr: 1E=1 1F=4 4F=3 5D=2 5F=1 F4=6893 F6=3 F9=15 FA=4 FB=1
```

`** RESET **` marks a second in which the machine restarted. It is worth having
because a reset is followed by a burst of ports that never appear otherwise —
hardware detection, the ROM module probe, the startup beep — and without the
marker that looks like unexplained traffic.

Port number, then how many times it was accessed in that second. A second with
no I/O at all prints nothing, so a quiet machine leaves a quiet console. The
LED is lit while there is traffic.

Counters are 32-bit. A tight unrolled polling loop — `IN 3Eh` three times then
`JMP` — reaches about 62 000 reads per second on a 2.048 MHz 8080, close enough
to 65 536 that 16-bit counters wrapped and reported plausible but wrong
numbers. The giveaway was an *eight*-times-unrolled loop appearing to do fewer
reads than a single one.

**Counts are logical accesses** — one per 8080 `IN` or `OUT` instruction, not
per bus strobe. The PMD 85 delivers every read strobe twice and the library
filters the repeat out; see the top-level [README](../../README.md). The build
fails without `PMD85_FI2_FILTER`, since raw strobe counts would answer a
different question.

## /INT

`int:` counts assertions — high-to-low transitions — and the bracketed level is
where the line sits at the moment of printing. That distinguishes a busy
interrupt line from one **stuck low with an unacknowledged interrupt**.

The pin is only ever read. The library leaves `/INT` an input unless
`a2pico_irq()` is called, and this example never calls it.

It is sampled on core 1 between bus cycles rather than by GPIO interrupt,
because the library already owns the GPIO IRQ callback for `RES`. `/INT` is
level-sensitive and the 8080 holds it until its handler acknowledges, so
anything long enough to interrupt the CPU is long enough to be seen.

## Why this works at all

`/IOR` and `/IOW` reach K1 **undecoded**, straight off the 8228 with no address
pre-decoding anywhere between. Every card therefore sees every I/O cycle in the
machine, not only the ones addressed to it.

That is normally a nuisance — it is why a card has to decode A0–A7 itself — but
it is what makes a logger free.

## Reading the output

A worked example, from a PMD 85-2A sitting at the monitor prompt:

| ports | what |
|:--|:--|
| `1F`, `F4`, `F5` at identical counts, `F4` written as often as read | keyboard scanning — the system 8255 at `F4`–`F7`, written to select a column and read back |
| `F6` read and written in equal small numbers | the beeper. `PC` on the system 8255, so a click is read-modify-write. Key clicks show up here directly |
| `4F`, `5D`, `5F`, appearing only after a reset | detection for peripherals not fitted |
| `F8`–`FB` after a reset | the ROM module probe |

None of that came from documentation — it came from watching the counts move
and correlating them with what the machine was doing.

## Uses

- finding which ports an unfamiliar program talks to
- checking whether a peripheral is being addressed at all, and how often
- spotting a device that answers a port you thought was yours
- watching an interrupt that is asserted but never acknowledged
