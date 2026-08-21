# xipbench

Measures how long a flash read actually takes, under the exact conditions the
bus code runs in. Not a card firmware - it touches no bus pins at all, so it can
be flashed with the card still wired to K1.

## Why

[`mrm`](../mrm) needs images larger than the RP2350's SRAM, so `rom_byte()` has
to reach flash. There are two ways to do that and one number decides between
them:

* if a cold XIP read fits in the ~237ns read budget, read flash directly
* if it does not, the data has to be in RAM before the strobe arrives

Guessing is possible - 8 byte cache line, ~66MHz flash clock, a few dozen serial
clocks for address, dummy and data - but it lands close enough to 237ns that the
answer would be a coin toss.

## What it measures

Conditions match `mrm` deliberately: 200MHz, core 1, `BUSCTRL` priority set to
PROC1, interrupts off, and the timing routines in RAM so their own instruction
fetches cannot miss and pollute the result.

| | |
|:--|:--|
| baseline | the harness itself, against an SRAM byte - subtracted from the rest |
| warm | an XIP byte already cached; the floor |
| **cold** | **an XIP byte whose line is not cached - the number that decides** |
| line probe | 16 consecutive bytes from a cold line, timed one at a time |
| bulk | a 32KB page filled by CPU word loop and by DMA |

Cold samples walk a 1MB window with a prime stride of 4099 cache lines. Being
coprime with the line count the walk never revisits a line, so every sample is a
genuine first touch - no accidental hits from the 2048-line cache.

It also dumps the real QMI configuration - `CLKDIV`, `RXDELAY`, `DUMMY_LEN` -
rather than trusting the board header, then prints a verdict against the budget.

## Result

```
QMI clkdiv 3  -> flash clock 66 MHz
cache      16 KB, 8 byte lines

                       min      mean       max
baseline (SRAM)      20 ns     20 ns     20 ns
XIP warm (hit)        0 ns      0 ns      0 ns
XIP cold (miss)       0 ns    595 ns   1065 ns

line probe:  550   0   0   0   0   0   0   0 550   0 ...
32KB page fill:  DMA 1103 us, 29 MB/s
```

A miss every eighth byte confirms the line size empirically. A cold read
overruns the budget by 2 to 4 times, which is what sent `mrm` to the
address-write prefetch. And 29 MB/s against a 33 MB/s theoretical ceiling says
the QSPI link is the bottleneck, not the DMA - so bulk copying cannot be made
much faster.

The `cold min` of 0 is an artifact: with a 4099-line stride the walk eventually
lands on the one line the warm phase left resident. The mean and the line probe
agree at ~550ns, and those are the real figures.
