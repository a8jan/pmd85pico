/*

The ROM image, left in flash.

Earlier revisions of this example placed the image in RAM, because a cold XIP
read costs far more than the ~237ns an 8080 IN cycle allows. That capped the
image at fifteen 32KB pages - a full 512KB image missed by exactly one - and
the measurements behind it are in examples/xipbench:

    XIP warm (cache hit)      0 ns, below the measurement floor
    XIP cold (cache miss)   550 ns typical, 1065 ns worst

The way out is not to make the miss cheaper but to make sure it has already
happened. The 8255 gives no way to name an address except by writing PB and
PC, so every read of a new address is announced several microseconds ahead of
time, and main.c uses that warning to pull the line into the XIP cache before
the read arrives. See the ADDRESS-WRITE PREFETCH block there.

So the image stays in flash, .rodata, XIP-mapped and never copied. The limit is
now the 4MB of flash on a Pico 2 less the firmware, not the 520KB of SRAM.

*/

.section .rodata.pmd_rom, "a", %progbits
.global pmd_rom
.type pmd_rom, %object
.balign 8
pmd_rom:
.incbin ROM_FILE
pmd_rom_end:
.size pmd_rom, pmd_rom_end - pmd_rom

.section .rodata
.global pmd_rom_size
.type pmd_rom_size, %object
.balign 8
pmd_rom_size:
.word pmd_rom_end - pmd_rom
