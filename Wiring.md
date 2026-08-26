# Wiring — PMD 85 K1 connector to Raspberry Pi Pico 2

Pin map for connecting a Raspberry Pi Pico 2 (RP2350) to the PMD 85 ROM module
connector **K1** (`PMD_K1_TX`).

The GPIO assignment here must stay in sync with the `.define` block at the top
of [`pmd85pico2.pio`](pmd85pico2.pio). GPIO 2–19 in particular **must remain
contiguous and in this order** — the `addr` state machine latches all eighteen
lines with a single `in pins, 18` instruction, so reordering them silently
breaks the bit layout that `PORT_MASK`, `IOR_BIT` and `IOW_BIT` depend on.

## Direction

Relative to the card:

| | |
|:--:|:--|
| `-->` | driven by the PMD 85, the Pico reads it |
| `<--` | driven by the Pico |
| `<->` | bidirectional |

## K1 connector layout

Rows are ordered to match the physical connector: **odd pins 1–29 in one row,
even pins 2–30 in the other, with pin 29/30 at the top and pin 1/2 at the
bottom.** Each table row is one facing pair.

| K1 | Signal | Dir | GPIO | Pico | ⋮ | K1 | Signal | Dir | GPIO | Pico |
|--:|:--|:--:|--:|--:|:--:|--:|:--|:--:|--:|--:|
| 29 | GND | — | — | GND | ⋮ | 30 | GND | — | — | GND |
| 27 | +5V | — | — | → VSYS | ⋮ | 28 | +5V | — | — | → VSYS |
| 25 | −5V | — | — | n.c. | ⋮ | 26 | −5V | — | — | n.c. |
| 23 | +12V | — | — | n.c. | ⋮ | 24 | +12V | — | — | n.c. |
| 21 | A5 | `-->` | GP7 | 10 | ⋮ | 22 | /IOR | `-->` | GP18 | 24 |
| 19 | /IOW | `-->` | GP19 | 25 | ⋮ | 20 | A0 | `-->` | GP2 | 4 |
| 17 | RES | `-->` | GP20 | 26 | ⋮ | 18 | A1 | `-->` | GP3 | 5 |
| 15 | D0 | `<->` | GP10 | 14 | ⋮ | 16 | A7 | `-->` | GP9 | 12 |
| 13 | D1 | `<->` | GP11 | 15 | ⋮ | 14 | A6 | `-->` | GP8 | 11 |
| 11 | D2 | `<->` | GP12 | 16 | ⋮ | 12 | A4 | `-->` | GP6 | 9 |
| 9 | D3 | `<->` | GP13 | 17 | ⋮ | 10 | A3 | `-->` | GP5 | 7 |
| 7 | D4 | `<->` | GP14 | 19 | ⋮ | 8 | A2 | `-->` | GP4 | 6 |
| 5 | D5 | `<->` | GP15 | 20 | ⋮ | 6 | FI2 | `-->` | GP1 | 2 |
| 3 | D6 | `<->` | GP16 | 21 | ⋮ | 4 | /INT | `<--` | GP0 | 1 |
| 1 | D7 | `<->` | GP17 | 22 | ⋮ | 2 | INTE | — | — | n.c. |

Three things this view makes obvious:

- **D7–D0 fill odd pins 1–15 as one descending block**, mapping to GP17 down to
  GP10 — also contiguous. The whole data bus is a single clean ribbon run.
- **Pins 23–30 carry no signal wires at all**, in both rows: power, ground and
  the two unused bias rails.
- **A5 on pin 21 is the anomaly.** Every other address line is on the even row
  (8, 10, 12, 14, 16, 18, 20); A5 alone sits on the odd row, between `/IOW` and
  `+12V`. Confirmed in both the mainboard and the ROM module schematics, so it
  is real and not a drawing error — and it is the wire most likely to be placed
  from memory and got wrong.

## Sorted by GPIO

The same map, ordered for cross-checking against the `.define` block in
`pmd85pico2.pio`.

| GPIO | Pico 2 pin | Signal | Dir | K1 pin |
|--:|--:|:--|:--:|--:|
| GP0 | 1 | /INT | `<--` | 4 |
| GP1 | 2 | FI2 | `-->` | 6 |
| GP2 | 4 | A0 | `-->` | 20 |
| GP3 | 5 | A1 | `-->` | 18 |
| GP4 | 6 | A2 | `-->` | 8 |
| GP5 | 7 | A3 | `-->` | 10 |
| GP6 | 9 | A4 | `-->` | 12 |
| GP7 | 10 | A5 | `-->` | 21 |
| GP8 | 11 | A6 | `-->` | 14 |
| GP9 | 12 | A7 | `-->` | 16 |
| GP10 | 14 | D0 | `<->` | 15 |
| GP11 | 15 | D1 | `<->` | 13 |
| GP12 | 16 | D2 | `<->` | 11 |
| GP13 | 17 | D3 | `<->` | 9 |
| GP14 | 19 | D4 | `<->` | 7 |
| GP15 | 20 | D5 | `<->` | 5 |
| GP16 | 21 | D6 | `<->` | 3 |
| GP17 | 22 | D7 | `<->` | 1 |
| GP18 | 24 | /IOR | `-->` | 22 |
| GP19 | 25 | /IOW | `-->` | 19 |
| GP20 | 26 | RES | `-->` | 17 |

## Power details

| K1 pin | Signal | Connect to |
|--:|:--|:--|
| 27, 28 | +5V | Schottky (1N5819) anode; cathode to **VSYS, Pico pin 39**. Polyfuse (500 mA) in series. |
| 29, 30 | GND | any Pico GND — pins **3, 8, 13, 18, 23, 28, 33, 38** |
| 23, 24 | +12V | **not connected** — was 2708 EPROM bias |
| 25, 26 | −5V | **not connected** — was 2708 EPROM bias |
| 2 | INTE | **not connected** — 8080 interrupt-enable status output |

**VBUS (Pico pin 40) is left unconnected.** That only forgoes the ability to
power a bus-powered USB device from the card; USB flashing and the USB serial
console still work normally, because pin 40 is tied to the Pico's own USB
connector internally. Storage is an SD card on GP26–28 instead.

## Signal polarities

Each of these was verified against the schematics rather than assumed — see
[Sources](#sources).

- **RES is ACTIVE HIGH.** It drives the 8080's RESET (pin 12) and, on the
  original ROM module, the 8255A's RESET (pin 35) — both active high. This is
  inverted with respect to the Apple II's `/RESET`, and the reset handler in
  `pmd85pico2.c` treats a *rising* edge as "reset asserted" accordingly.
- **/INT is ACTIVE LOW and wired-OR.** The mainboard pulls it up with R4 (2k2)
  and inverts it into the 8080's INT input through IC33C, a 7486 XOR with its
  second input tied to VCC. Assert by driving low, release to Hi-Z — never
  drive it high.
- **/IOR and /IOW are ACTIVE LOW**, straight off the 8228 with no address
  pre-decoding. The card therefore sees *every* I/O cycle in the machine and
  must decode A0–A7 itself.
- **FI2** is the 8224's Φ2(TTL) output, 2.048 MHz.

## RES needs an RC filter

**Fit 1 kΩ in series and 100 nF from the pin to ground, as close to the Pico
as possible.** This is not optional on a breadboard. Without it, RES picks up
enough interference to be a real problem — switching a nearby CRT on was
reliably enough to inject edges, and hot-plugging the card onto an unpowered
PMD 85 produced well over a hundred.

That matters more than it sounds. A false *rising* edge means "reset asserted",
which disables the bus state machines, and only the *falling* edge reports to
the application — so a spike makes the card go silently deaf. The firmware now
rejects spikes (see `a2pico_res_glitches`), but keeping them off the pin is
better than filtering them off it.

τ = 100 µs is harmless: a genuine reset is hundreds of milliseconds at power-on
(set by R2 220k / C1 1.5µF on the 8224's RESIN) and tens of milliseconds from
the keyboard. The card simply leaves reset ~100–200 µs after the machine does.
The slow RC ramp is safe because GP20 keeps its Schmitt trigger — hysteresis is
only disabled on GP2–GP19, the bus pins where it would cost propagation delay.

No other input wants filtering. The read budget is only ~237 ns, so anything
added to `/IOR` would eat it.

## /IOR arrives in two pieces

Every I/O read strobe on this machine is chopped in half by the video circuit
tri-stating the 8228 mid-cycle. The library filters it out using FI2, so device
models see one cycle per read — see the PLATFORM QUIRK block in
[`pmd85pico.h`](pmd85pico.h) for the measurements and the mechanism.

## Notes for wiring

**Only `/INT` is ever driven outright by the Pico**, and `D0–D7` only during an
`IN` cycle addressed to a port the card owns. Everything else is input-only,
which makes a mis-wire comparatively forgiving.

**All bus signals sit on GP0–GP20, which are 5 V tolerant**, so no dividers or
level shifters are needed anywhere. This is the whole reason for the pin map:
GP26–28 are the ADC pins and are *not* 5 V tolerant, so they are reserved for
the 3.3 V SD card.

**Use both grounds and keep them short.** K1 pins 29 and 30 to two different
Pico grounds — pin 3 and pin 23 sit conveniently in the middle of each header
row. With ~500 ns strobes and eight data lines switching together, a single
long ground return is the classic cause of intermittent reads.

**K1 pin order is not sequential.** D0 is pin 15 and D7 is pin 1, descending
through the odd numbers; the address lines are scattered (A2 is pin 8, A5 is
pin 21). Check every wire against the table — there is no pattern to fall back
on.

## Free GPIOs

| GPIO | Pico 2 pin | Reserved for |
|--:|--:|:--|
| GP21 | 27 | SD card /CS — also the bench FI2 clock source, see below |
| GP22 | 29 | free |
| GP25 | — | on-board LED |
| GP26 | 31 | SD card SPI1 SCK |
| GP27 | 32 | SD card SPI1 TX (MOSI) |
| GP28 | 34 | SD card SPI1 RX (MISO) |

## Bench testing without a PMD 85

- **Tie GP20 (RES) low.** Pulls are disabled on it, and the `addr`, `read` and
  `write` state machines only start once the reset handler sees a low level or
  a falling edge. Left floating, the card looks dead.
- **Feed a synthetic FI2** by jumpering **GP21 → GP1** and driving GP21 from
  `clock_gpio_init(GPIO_GPOUT0, CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_CLK_SYS,
  97.65625f)` — 200 MHz / 97.65625 is exactly 2.048 MHz, the PMD 85's CPU
  clock. Remove it before wiring K1; GP21 is the SD chip select.

## Sources

Everything here was checked against the PMD 85-2A mainboard schematic, the ROM
module schematics and the Intel manual. Those are not redistributed here, but
all of it is publicly documented:

| Fact | Source |
|:--|:--|
| K1 pin assignment, RES / FI2 / INT | [Konektory na PMD 85](https://pmd85.borik.net/wiki/Konektory_na_PMD_85) |
| ROM module 8255A wiring, 16KB and 32KB variants | [ROM Modul](https://pmd85.borik.net/wiki/ROM_Modul) |
| I/O port allocations | [Obsadenie vstupno-výstupných adries](https://pmd85.borik.net/wiki/Obsadenie_vstupno_v%C3%BDstupn%C3%BDch_adries_PMD_85) |
| 8080 / 8228 AC timing | [98-153B Intel 8080 Microcomputer Systems User's Manual](https://www.bitsavers.org/components/intel/MCS80/98-153B_Intel_8080_Microcomputer_Systems_Users_Manual_197509.pdf), pp. 5-10, 5-16, 5-17 |

Full schematics per PMD 85 model, including the mainboard variants and the ROM
modules, are indexed at <https://www.sapi.cz/pmd-85/pmd-85.php>.

The connector page is worth a look on its own: it confirms the whole pin map
independently, including the oddity that A5 sits alone on the odd row.
