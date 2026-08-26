/*

PMD 85 ROM module emulation.

Emulates the 8255A of a PMD 85 ROM module and serves rom.bin through it, so
the machine sees a module without any EPROMs being involved.

Both module generations are covered by one implementation:

    v1 (PMD 85-1/2)   16 x 2708 = 16KB, PC0-PC5 = A8-A13, PC7 cuts the EPROM
                      bias rails to disable
    v3 (PMD 85-3)     16 x 2716 = 32KB, PC0-PC6 = A8-A14, PC7 drives the D
                      input of the 7442 chip-select decoder, selecting output
                      8 which is unconnected - so all sixteen EPROMs are
                      deselected

Different mechanisms, identical programming model: PC7 set means "module off",
and PC0-PC6 are simply the high address bits. v1 software just never sets PC6.

    address = ((PC & 0x7F) << 8) | PB

Ports. The module's 8255 has CS wired to A2 alone, with A1/A0 selecting the
register, so it answers on every port with A2 low:

    xxxxx000    PA   data     (input to the 8080)
    xxxxx001    PB   address low
    xxxxx010    PC   address high + disable
    xxxxx011    control word

Canonically that is F8h-FBh, mirrored at 88h-8Bh and many others. Decoding on
A2 alone looks reckless until you check the I/O map: every documented PMD 85
device sits at a port with A2 HIGH - F4h, 1Ch, 4Ch, 5Ch, 7Ch, 6Ch, ECh - so A2
is in effect the "ROM module versus everything else" bit. We decode exactly as
the real hardware does.

The 8080 side, as used by the PMD 85 monitor:

    MVI  A,90h  /  OUT FBh      ; mode 0, PA input, PB and PC output
    MOV  A,E    /  OUT F9h      ; address low
    MOV  A,D    /  OUT FAh      ; address high
    IN   F8h                    ; read the byte
    ...
    MVI  A,80h  /  OUT FAh      ; disconnect when finished

Note what is NOT here: de-duplication. The PMD 85 delivers every read strobe
twice (see the PLATFORM QUIRK block in pmd85pico.h), but a PA read has no side
effect - the address was set by the two preceding writes - so both halves of
the split strobe return the same byte. This is exactly why the original module
works on this machine, and why the FIFO demo needed a workaround and this does
not.

*/

#include <stdio.h>
#include <pico/stdlib.h>
#include <pico/multicore.h>
#include <hardware/clocks.h>
#include <hardware/structs/busctrl.h>

#include <pmd85pico.h>

#if !PMD85_FI2_FILTER
#error "examples/rmm needs PMD85_FI2_FILTER. See examples/fifo-read-dedupe \
for what a device model must do without it."
#endif

// 8255 register, from A1:A0
#define REG_PA      0
#define REG_PB      1
#define REG_PC      2
#define REG_CWR     3

#define PC_ADDR     0x7F        // PC0-PC6 = A8-A14
#define PC_OFF      0x80        // PC7 = module disabled

// CS is A2, active low
#define IS_OURS(p)  (((p) & 0x04) == 0)

extern const uint8_t  pmd_rom[];
extern const uint32_t pmd_rom_size;

/*
RAM copies of the image parameters. pmd_rom_size lives in .rodata, so testing
against it directly is a FLASH read on the critical path - and core 0 streams
instruction fetches through the same 16KB XIP cache, so that line gets evicted
and the read costs 550ns or more inside a 237ns budget. See examples/mrm,
where the identical mistake produced 0.03%% corrupted bytes.

Set before core 1 launches, so neither core can observe them half-initialised.
*/
static const uint8_t *rom_base;
static uint32_t       rom_len;

// 8255 state. Only core 1 writes these; core 0 reads them for the status line.
static volatile uint8_t reg_pb;
static volatile uint8_t reg_pc = PC_OFF;    // start disabled, as after reset
static volatile uint8_t reg_cwr;

static volatile uint32_t n_rd, n_wr, n_rom;
static volatile bool     reset;

static void __time_critical_func(resethandler)(bool asserted) {
    if (asserted) {
        a2pico_irq(false);
    } else {
        // An 8255 RESET puts all ports back to input and clears the latches.
        reg_pb  = 0;
        reg_pc  = PC_OFF;
        reg_cwr = 0;
        reset   = true;
    }
}

// Core 1 owns the bus. Runs from RAM, never interrupted.
static void __time_critical_func(board)(void) {

    a2pico_init();

    a2pico_resethandler(&resethandler);

    while (true) {
        uint32_t pico = a2pico_getaddr();
        uint32_t port = pico & PORT_MASK;

        if (!(pico & IOR_BIT)) {                    // 8080 IN cycle

            if (IS_OURS(port)) {
                uint8_t d;

                switch (port & 3) {
                case REG_PA:
                    if (reg_pc & PC_OFF) {
                        d = 0xFF;                   // deselected, bus floats
                    } else {
                        uint32_t a = ((uint32_t)(reg_pc & PC_ADDR) << 8)
                                   | reg_pb;
                        d = a < rom_len ? rom_base[a] : 0xFF;
                        n_rom++;
                    }
                    break;

                // Mode 0 output ports read back their latch.
                case REG_PB:  d = reg_pb;  break;
                case REG_PC:  d = reg_pc;  break;

                // The control register is write only on a real 8255.
                default:      d = 0xFF;    break;
                }

                a2pico_putdata(d);
                n_rd++;
            }

        } else {                                    // 8080 OUT cycle

            // Drain the write state machine even for foreign ports - its RX
            // FIFO is four deep and stale entries desynchronise later writes.
            uint32_t data = a2pico_getdata();

            if (IS_OURS(port)) {
                switch (port & 3) {
                case REG_PB:
                    reg_pb = data;
                    break;

                case REG_PC:
                    reg_pc = data;
                    break;

                case REG_CWR:
                    if (data & 0x80) {
                        reg_cwr = data;             // mode set
                    } else {
                        // Bit set/reset addresses a single PC bit.
                        uint8_t bit = 1u << ((data >> 1) & 7);
                        if (data & 1) {
                            reg_pc |= bit;
                        } else {
                            reg_pc &= (uint8_t)~bit;
                        }
                    }
                    break;

                default:                            // PA is an input
                    break;
                }
                n_wr++;
            }
        }
    }
}

int main(void) {
    set_sys_clock_khz(200000, false);

    rom_base = pmd_rom;
    rom_len  = pmd_rom_size;

    busctrl_hw->priority = BUSCTRL_BUS_PRIORITY_PROC1_BITS;
    multicore_launch_core1(board);

    const int led = a2pico_led();
    if (led >= 0) {
        gpio_init(led);
        gpio_set_dir(led, GPIO_OUT);
    }

    stdio_usb_init();

    absolute_time_t next = make_timeout_time_ms(1000);

    while (true) {
        if (time_reached(next)) {
            next = make_timeout_time_ms(1000);

            uint8_t  pc = reg_pc;
            uint32_t a  = ((uint32_t)(pc & PC_ADDR) << 8) | reg_pb;

            printf("ROM %u bytes  cwr=%02X pb=%02X pc=%02X  addr=%04lX %s  "
                   "rd=%u wr=%u rom=%u\n",
                   (unsigned)pmd_rom_size, reg_cwr, reg_pb, pc,
                   (unsigned long)a, (pc & PC_OFF) ? "OFF" : "on",
                   (unsigned)n_rd, (unsigned)n_wr, (unsigned)n_rom);

            if (reset) {
                reset = false;
                printf("  ** RESET **\n");
            }
        }

        /*
        The LED follows PC7, so it shows exactly what that bit meant on the
        real hardware: lit while the module is selected and readable, dark
        once the software writes 80h to disconnect it. On a v1 module PC7
        switched the EPROMs' +12V / -5V bias rails through T3/T4, so the LED
        is quite literally a power indicator; on v3 it deselects all sixteen
        chips through the 7442 instead.

        Updated every pass rather than once per second, so short accesses are
        visible.
        */
        if (led >= 0) {
            gpio_put(led, !(reg_pc & PC_OFF));
        }
    }
}
