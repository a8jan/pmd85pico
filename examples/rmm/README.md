# rmm

ROM module emulation. The PMD 85 sees a ROM module and boots from it, with no
EPROMs involved.

Both module generations are covered by one implementation:

| | | |
|:--|:--|:--|
| v1 | PMD 85-1/2 | 16 x 2708 = 16KB, PC0-PC5 = A8-A13 |
| v3 | PMD 85-3 | 16 x 2716 = 32KB, PC0-PC6 = A8-A14 |

Different mechanisms - v1 switches the EPROM bias rails, v3 steers a 7442
chip-select decoder - but an identical programming model, so one address
calculation serves both:

    address = ((PC & 7Fh) << 8) | PB

v1 software simply never sets PC6.

## How it works

The card emulates the module's 8255A. Its `CS` is wired to A2 alone, so it
answers on **every** port with A2 low, canonically F8h-FBh:

    xxxxx000    PA   data     (input to the 8080)
    xxxxx001    PB   address low
    xxxxx010    PC   address high, plus PC7 = disable
    xxxxx011    control word

Decoding on one address line looks reckless until you check the I/O map: every
documented PMD 85 device sits at a port with A2 **high**, so A2 is in effect the
"ROM module versus everything else" bit. We decode exactly as the hardware does.

The image is `.incbin`'d into RAM rather than flash, because a cold flash read
costs far more than the ~237ns an 8080 `IN` cycle allows. That caps the image at
32KB here, which is the whole address space of a v3 module anyway.

**No de-duplication is needed**, unlike [`fifo`](../fifo). Reads of PA are
passive - the address was set by the two preceding writes - so both halves of
the PMD 85's split read strobe return the same byte. This is exactly why the
original module works on this machine.

The Pico LED follows PC7, so it shows what that bit meant on real hardware: lit
while the module is selected, dark once software writes 80h to disconnect it.

## Use

Put a raw image at `rom.bin` - no header, just the ROM contents - and build.
