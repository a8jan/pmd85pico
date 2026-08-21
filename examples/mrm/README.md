# mrm

Mega ROM Module emulation - the v3 module plus a page register, serving 512KB
and larger images straight from flash.

Traced from the rev 2.0 schematic on the [nostalcomp.cz Mega ROM module
page](https://web.archive.org/web/20170906110934/http://www.nostalcomp.cz/pmd_megamodul.php).
Everything in [`rmm`](../rmm) applies, and a plain 32KB v3 image runs here
unchanged with the page left at zero:

    address = (page << 15) | ((PC & 7Fh) << 8) | PB

## Three differences from the v1/v3 module

**The page register is at port 6Fh, write only, fully decoded.** A 7430 8-input
NAND takes /A7, /A4, A1, A0, A2, A3, A5, A6, so it answers only to `0110 1111`.
Nothing drives the bus on a read of 6Fh, and because A2 is *high* there it falls
outside the 8255's decode - which is how the hardware keeps the two from
colliding.

**The page is four or five bits, and the rest mirror.** One 74LS193 latches
D0-D3; a second latches D4 as the select between two EPROM sockets. A 512KB
module has one socket and only the first counter, so the page **wraps modulo
16** - writing 255 selects page 15. A 1MB module wraps modulo 32. The mask
follows the image size; `MRM_PAGE_BITS` overrides it.

This is not academic: real software drives the page register with an unmasked
byte counter running 0 to 254 and relies entirely on the wrap.

**PC7 is not connected.** On the schematic it is a stub. There are no bias rails
to switch and no 7442 to steer, so the customary "disconnect" write does
nothing and the module answers for ever. We reproduce that, but still drive the
LED from the bit, since software written for older modules still toggles it.

## How a 512KB image is served from flash

A 512KB image misses the RP2350's RAM ceiling by exactly one page, so it stays
in flash - where [`xipbench`](../xipbench) measured the problem:

| | |
|:--|--:|
| XIP warm (cache hit) | 0 ns |
| XIP cold (cache miss) | 550 ns typical, 1065 ns worst |
| budget | **237 ns** |

A cold read is two to four times over budget, and no RAM cache can fix that: a
miss cannot be repaired inside the strobe that caused it.

It does not have to be. **The hardware announces every address before it asks
for the byte.** An 8255 offers no way to name an address except by writing PB
and PC, so a read from a new address is always preceded by writes naming it -
not usually, by construction. And the warning is enormous: about 4.6us as the
module's own loader writes it, and never less than ~3.4us even for the tightest
sequence the 8080 permits.

So on every write to PB, PC or the page register, core 1 reads one cache line
into a small RAM buffer. The read that follows is served from SRAM.

The buffer matters rather than just touching the address and trusting the XIP
cache: core 0 runs printf and the USB stack out of flash, streaming instruction
fetches through the same 16KB cache, and it *will* evict the line - measured at
0.03% of reads, which is exactly the rate that produces a game which usually
loads.

Measured on a real 512KB collection: `win_min` 3830ns, `pf_max` 620ns (2740ns
under synthetic worst case), and no late or slow read in over 130000 bus cycles.

An SD card will not fit in that window - milliseconds, three orders of magnitude
too slow - so image sources other than flash will need a chunk cache with the
resident set prepared in advance.

## Instrumentation

Two CMake options, both on by default:

* `MRM_INSTRUMENT` - counts reads that missed (`slow`), prefetches that finished
  with a cycle already waiting (`late`), the narrowest window seen (`win_min`)
  and the longest prefetch (`pf_max`). `slow` is the headline, but it cannot see
  an overrun on its own - that is what `win_min` and `late` are for.
* `MRM_PORT_LOG` - a bitmap of every I/O port the *machine* touched, ours or
  not, plus the sequence of page-register writes. /IOR and /IOW arrive
  undecoded, so the card sees every cycle in the system and doubles as a bus
  analyser.

## Testing without a real image

[`tools/mkpattern.py`](tools/mkpattern.py) generates a pattern image carrying
two 8080 test routines at offset 10h of every page, so the monitor can load them
from the module itself:

    JOB 0010,00AB,1000      load, and return to the prompt
    JUMP 1003               quick check - one byte from each page
    JUMP 1030               soak - 65536 verified random reads, ~7 seconds
    DUMP 1100               results; 1100/1101 is the mismatch count

The soak is deliberately the worst case: every read is a fresh address, so none
is served from a leftover window; nothing sits between `OUT 0FAh` and `IN 0F8h`,
giving the narrowest window the 8080 can produce; and the page is written
unmasked so most writes exercise the counter's wrap.

The body pattern is `page ^ (offset >> 8) ^ (offset & FFh)` - it depends on the
*offset* as well as the page, because a page-constant pattern cannot catch a
byte served from the wrong offset within the right page.

[`tools/check8080.py`](tools/check8080.py) runs both routines in a small 8080
interpreter against a simulated module before any of it reaches hardware, and
checks that a deliberately corrupted byte *is* detected - so the test is known
to be capable of failing.
