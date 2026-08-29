/*

The bootable ROM module image, placed in RAM rather than flash.

The read budget on a PMD 85 IN cycle is about 237ns, and a cold flash read
costs 550ns or more - see examples/xipbench. .time_critical.* is placed in RAM
by the SDK linker script and initialised from flash at boot, so the array is a
plain RAM read by the time core 1 needs it.

That caps the image at 32KB, which is the whole address space of a v3 ROM
module anyway. examples/mrm is where larger images and paging live.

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
