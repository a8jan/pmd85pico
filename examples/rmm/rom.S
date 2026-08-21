/*

The ROM image, placed in RAM rather than flash.

This matters. The read budget on a PMD 85 IN cycle is about 237ns, and an XIP
cache miss on a flash read can eat most of that on its own. Upstream A2Pico
does the same thing with its slot firmware for the same reason.

.time_critical.* is placed in RAM by the SDK linker script and initialised
from flash at boot, so the array is a plain RAM read by the time core 1 needs
it.

*/

.section .time_critical.pmd_rom, "a", %progbits
.global pmd_rom
.type pmd_rom, %object
.balign 4
pmd_rom:
.incbin ROM_FILE
pmd_rom_end:
.size pmd_rom, pmd_rom_end - pmd_rom

.section .rodata
.global pmd_rom_size
.type pmd_rom_size, %object
.balign 4
pmd_rom_size:
.word pmd_rom_end - pmd_rom
