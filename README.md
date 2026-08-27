# PMD85Pico

PMD85Pico turns a [Raspberry Pi Pico 2](https://www.raspberrypi.com/products/raspberry-pi-pico-2/)
into a peripheral card for the Tesla **PMD 85**, a Czechoslovak Intel 8080
computer, by plugging it into the ROM module connector **K1**.

It is a port of [A2Pico](https://github.com/oliverschmidt/a2pico) by Oliver
Schmidt, and more specifically of the
[A2Pico2Lite](https://github.com/rallepalaveev/A2Pico2Lite) variant by Ralle
Palaveev - Apple II cards built on the same idea of connecting a Pico directly
to a vintage bus. A2Pico2Lite takes advantage of the Pico 2's true 5V tolerance
to drop all level shifting and get down to no ICs at all beyond the Pico module
itself, and that is exactly what makes this port possible: the PMD 85's bus is
5V TTL, and every signal on K1 lands on a 5V-tolerant GPIO.

The PIO programs, the dual-core split and the overall shape of the library are
A2Pico's. What changed is the bus underneath, and the function names have
deliberately been left as `a2pico_*` to keep the diff against upstream readable.

## Differences from the Apple II

The Apple II slot is memory-mapped; **K1 is I/O only**, reached with the 8080's
`IN` and `OUT` instructions. That changes the whole shape of the interface:

| | Apple II slot | PMD 85 K1 |
|:--|:--|:--|
| access | memory-mapped, /DEVSEL, /IOSEL, /IOSTRB | I/O only, /IOR and /IOW |
| address | A0-A11, pre-decoded to the slot | A0-A7, **not** decoded at all |
| direction | R/W line | separate /IOR and /IOW strobes |
| reset | /RESET, active low | RES, active **high** |
| interrupt | /IRQ | /INT, active low, wired-OR |
| clock | $\Phi$ 0 | FI2, 2.048 MHz |

The address lines arrive undecoded, straight off the 8228 system controller, so
a card sees **every I/O cycle in the machine** and must decode A0-A7 itself.
That is a nuisance, but it also means the card can watch what any software is
doing, which makes it useful as a bus analyser.

## Hardware

There is no PCB. A Pico 2 wired to K1 with 21 signals is the whole card:

* all bus signals sit on GP0-GP20, which are 5V tolerant, so **no level shifters
  anywhere**
* GP26-28 are the ADC pins and are *not* 5V tolerant, so they are reserved for a
  3.3V SD card
* power comes from K1's +5V through a Schottky diode into VSYS

Two things are not optional. **RES needs an RC filter**, 1k in series and 100nF
to ground: without it the line picks up enough interference that switching on a
nearby CRT injects false resets. And **K1's pin order is not sequential** - D0
is pin 15 and D7 is pin 1, the address lines are scattered, and A5 sits alone on
the odd row.

[`Wiring.md`](Wiring.md) has the full pin map in both connector order and GPIO
order, the power details, and every signal polarity verified against the
schematics rather than assumed.

## Examples

Each has its own README.

| | |
|:--|:--|
| [`fifo`](examples/fifo) | A 32KB FIFO behind two I/O ports. The simplest thing that proves a card is alive. |
| [`fifo-read-dedupe`](examples/fifo-read-dedupe) | `fifo` with the split-strobe filter off, showing what a device model must do for itself instead. Documentation, not a card you would use. |
| [`rmm`](examples/rmm) | ROM module emulation, v1 and v3 in one implementation. The PMD 85 boots from it. |
| [`mrm`](examples/mrm) | Mega ROM Module - the v3 module plus a page register, serving 512KB images from flash. |
| [`term`](examples/term) | A bootable ROM module and a serial port together: the module carries the 8080 program, the ports bridge it to a terminal on the PC. |
| [`portproxy`](examples/portproxy) | `term` with the console output removed, so the CDC port carries the PMD 85's bytes and nothing else. |
| [`iologger`](examples/iologger) | Watches the bus and reports which ports the machine touched. Emulates nothing, so it can sit alongside a real peripheral. |
| [`xipbench`](examples/xipbench) | Not a card. Measures flash read latency under the exact conditions the bus code runs in; the numbers that decided `mrm`'s design. |

## Flashing

Hold `BOOTSEL` while connecting the Pico to a PC, then copy the `.uf2` to the
`RP2350` drive that appears.

Once a firmware with USB stdio is running, the button is avoidable entirely:

    stty -F /dev/ttyACM0 1200

The SDK's `pico_stdio_usb` treats 1200 baud as a request to reboot into the
bootloader, so the drive appears without touching the board.

## Theory of Operation

### GPIO mapping

| GPIO | Usage | K1 |
|:--|:--|:--|
| 0 | /INT | 4 |
| 1 | FI2 | 6 |
| 2 - 9 | A0 - A7 | 20, 18, 8, 10, 12, 21, 14, 16 |
| 10 - 17 | D0 - D7 | 15, 13, 11, 9, 7, 5, 3, 1 |
| 18 | /IOR | 22 |
| 19 | /IOW | 19 |
| 20 | RES | 17 |

GPIO 2-19 must stay contiguous and in this order: the __addr__ state machine
latches all eighteen lines with a single `in pins, 18`.

### State machines

Six: __addr__, __read__, __write__ and __sync__ on PIO0, plus __ior__ and
__iow__ on PIO1. As in A2Pico, core 0 is operated traditionally - running from
cached flash, calling into the C library, interrupted by USB - while **core 1 is
dedicated to the bus**: it runs from RAM, calls only inline functions, and is
never interrupted.

The Apple II combines its three select lines into one ENBL with an AND gate.
Here the two strobes are independent and mean different directions, so each gets
its own state machine on the second PIO. On the falling edge of /IOR or /IOW,
__ior__ or __iow__ triggers __addr__, which latches A0-A7, D0-D7 and both
strobes and pushes the word into its RX FIFO. Core 1 waits on that FIFO and
branches on the /IOR bit - note the inverted sense against the Apple II's R/W
line: an 8080 read is `!(pico & IOR_BIT)`.

On an `OUT` cycle the __write__ state machine latches D0-D7 once the data has
settled and pushes the byte into its RX FIFO.

On an `IN` cycle it is up to core 1 to produce a byte in time. It pushes it into
the __read__ state machine's TX FIFO, and that machine drives D0-D7 until /IOR
goes high again.

### The platform quirk

**Every I/O read strobe on this machine arrives in two pieces.** Measured at K1
with no card attached: /IOR low 145ns, high 542ns, low 417ns.

The cause is by design. The 8228's BUSEN is driven by the VIDEO net, which also
switches the DRAM address multiplexers between the CPU address and the video
counters. While VIDEO is high the 8228 tri-states its control outputs, including
/IOR, so one strobe is chopped in half. The total low time, 562ns, is a normal
single strobe: the cycle is split, not stretched.

**The library handles this, so device models do not have to.** The split is
phase-locked to FI2 — the video counter runs off the same 8224 timebase — so
the runt always falls with FI2 low and the real strobe with FI2 high. The
`ior_fi2` state machine triggers on the runt only and `read_fi2` holds the byte
until the real strobe, giving one bus cycle per read *and* about 688 ns to
produce the byte instead of 216 ns.

That is `PMD85_FI2_FILTER`, on by default. Set it to 0 and both halves reach
core 1 as they used to, in which case **a read must have no side effect** or
the device model must de-duplicate in software — see [`fifo`](examples/fifo),
which shows how and why it is easy to get wrong.

Stock PMD 85 hardware was always immune because every I/O read goes to an 8255
port, which returns the same value however often you ask. This is also why
reading a 16-bit 8253 counter as two bytes from one port does not work on a
PMD 85. Writes are never split; see the PLATFORM QUIRK block in
[`pmd85pico.h`](pmd85pico.h) for the evidence and the measurements.

The read budget that falls out of the 8080/8228 timing is about **237ns** from
/IOR falling to data needed on the bus - not more relaxed than the Apple II, as
one might hope, but tighter.

## References

No PMD 85 documentation is redistributed here. Everything this port relies on
was verified against material published on the
[PMD 85 Infoserver](https://pmd85.borik.net/) and bitsavers:

* [Konektory na PMD 85](https://pmd85.borik.net/wiki/Konektory_na_PMD_85) — the
  K1 pin assignment
* [ROM Modul](https://pmd85.borik.net/wiki/ROM_Modul) — the 8255A interface and
  the 16KB / 32KB variants
* [Obsadenie vstupno-výstupných adries](https://pmd85.borik.net/wiki/Obsadenie_vstupno_v%C3%BDstupn%C3%BDch_adries_PMD_85)
  — the I/O port map, and the reason A2 works as a chip select
* [Mega ROM Module](https://web.archive.org/web/20170906110934/http://www.nostalcomp.cz/pmd_megamodul.php)
  — nostalcomp.cz, via the Wayback Machine
* [98-153B Intel 8080 Microcomputer Systems User's Manual](https://www.bitsavers.org/components/intel/MCS80/98-153B_Intel_8080_Microcomputer_Systems_Users_Manual_197509.pdf)
  — where the 237 ns read budget comes from, pp. 5-10, 5-16, 5-17
* [sapi.cz PMD 85](https://www.sapi.cz/pmd-85/pmd-85.php) — an index by model,
  with the schematics applicable to each. The Infoserver's ROM Modul page
  points here for the complete set of ROM module schematics.

## License

MIT, see [`LICENSE`](LICENSE). Copyright (c) 2022 Oliver Schmidt for the
original A2Pico work this is derived from.
