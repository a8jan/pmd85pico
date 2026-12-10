/*

PMD 85 serial proxy: a bootable ROM module plus a TRANSPARENT byte pipe
between two I/O ports and the USB host.

This is examples/term with the console output removed. Same ports, same rings,
same ROM module - the only difference is that nothing is printed, because with
USB CDC as the transport anything printed is INJECTED INTO THE BYTE STREAM. A
banner or a status line lands in the middle of whatever the PMD 85 is sending,
which is noise to a terminal and corruption to anything carrying data.

So /dev/ttyACM0 carries the PMD 85's bytes and nothing else. Use examples/term
if you want to see what the card is doing; use this if something on the other
end is parsing the stream.

PROXY_VERBOSE turns the printing back on for bring-up. It is off by default and
should stay off in use.

There is no framing. Bytes in, bytes out, in both directions. Framing can be
added later without changing anything below.

    IN  3Eh     status
    IN  3Fh     read a byte received from the PC
    OUT 3Fh     send a byte to the PC
    OUT 3Eh     control: discard a direction's pending bytes

    F8h-FBh     the ROM module's 8255A (mirrored on every port with A2 low)

3Eh and 3Fh both have A2 HIGH, so they fall outside the 8255's chip select and
the two halves cannot collide. That is not luck - every documented PMD 85
device sits at a port with A2 high, which is what makes decoding the module on
A2 alone workable in the first place.

STATUS BITS

    bit 0   01h   there is room to send a byte to the PC
    bit 1   02h   a byte from the PC is waiting

CONTROL BITS (OUT 3Eh)

    bit 0   01h   discard what the 8080 queued but the PC has not been sent
    bit 1   02h   discard what the PC sent but the 8080 has not read
    2-7           reserved, write 0

Write 1 to discard that direction; 03h resets both, 00h does nothing. A
program should reset both before its first exchange: after a machine reset the
dead program can leave a part-written command outbound and an unread answer
inbound, either of which puts every later response one byte out of step.

These positions match the PMD 85 emulator, which maps port 3Fh to a TCP socket
and reports data availability on 3Eh bit 1. Same layout on both, so the same
8080 code runs against the emulator and against this card - worth more than any
cleverness about where the bits sit.

TX ready is still free, since bit 0 rotates straight into carry:

    IN   3Eh
    RRC             ; bit 0 -> carry   (or RAR)
    JC   can_send

RX ready is bit 1, so it costs a mask:

    IN   3Eh
    ANI  ST_RXRDY   ; 02h
    JNZ  have_byte

The A2Pico demo does the equivalent trick for a 6502, shifting its FIFO status
into bits 6 and 7 so a single BIT lands them in V and N. Same idea - put the
flags where the CPU can reach them cheaply - but matching the emulator wins
where the two disagree.

THE SPLIT STROBE

The PMD 85 delivers every read strobe twice - see the PLATFORM QUIRK block in
pmd85pico.h - which matters here because IN 3Fh CONSUMES a byte. Read it twice
and a character disappears from the stream.

PMD85_FI2_FILTER, on by default, deals with it in the library: the runt is
discarded in PIO on its FI2 phase and core 1 sees one cycle per read. Nothing
in this file has to think about it, and the pop is just a pop.

examples/fifo-read-dedupe shows what this file would have to do instead if the
filter were off.

Writes are never de-duplicated and never need to be: the examples/mrm soak
counted exactly 65537 page writes and exactly 131073 address writes against an
8080 program that performed exactly those numbers.

BUFFERING

Two rings, one per direction, each with a single producer and a single
consumer, so free-running head and tail indices need no locking. Core 1 must
never block, and core 0 blocking - which stdio does when the host is slow -
never touches the bus, because the two cores are independent.

Deliberately NOT the SIO inter-core FIFO that A2Pico's demo uses. It is only
four entries deep on RP2350, and the SDK reserves it for its own purposes -
multicore_lockout in particular, which is what a future firmware would need to
quiesce core 1 while writing flash.

*/

#include <stdio.h>
#include <pico/stdlib.h>
#include <pico/multicore.h>
#include <pico/stdio_usb.h>
#include <hardware/clocks.h>
#include <hardware/structs/busctrl.h>
#include <hardware/structs/systick.h>

#include <pmd85pico.h>

/*
Console output, off by default. Every printf goes out the same CDC endpoint the
proxy uses, so with this on the stream is no longer transparent - it is for
bring-up only.

If you want diagnostics AND a clean stream, the alternatives are a UART for
stdio (GP28 is free and UART-capable; pico_enable_stdio_uart, with
PICO_DEFAULT_UART_TX_PIN overridden because the default GP0 is /INT here), or a
second CDC interface on the same physical USB connector, which the host
enumerates as its own tty.
*/
// How long the LED stays lit after any traffic. Long enough to see a transfer
// that is over in microseconds; below about 20ms a blink only gets dimmer, not
// harder to notice, but sustained traffic starts to flicker instead of glow.
#define LED_HOLD_MS 25

#ifndef PROXY_VERBOSE
#define PROXY_VERBOSE 0
#endif

#if PROXY_VERBOSE
#define LOG(...)   printf(__VA_ARGS__)
#else
#define LOG(...)   ((void)0)
#endif

#if !PMD85_FI2_FILTER
#error "examples/portproxy needs PMD85_FI2_FILTER. See examples/fifo-read-dedupe \
for what a device model must do without it."
#endif

// ---- serial ports ----------------------------------------------------------

#define PORT_DATA   0x3F
#define PORT_STAT   0x3E

#define ST_TXRDY    0x01            // bit 0
#define ST_RXRDY    0x02            // bit 1

// OUT 3Eh: write 1 to discard that direction. 0 is a no-op, so a stray write
// cannot throw data away. Same bit as the status read reports the direction on.
#define CTL_TXDISC  0x01            // bit 0
#define CTL_RXDISC  0x02            // bit 1

// ---- ROM module (see examples/rmm) -----------------------------------------

#define REG_PA      0
#define REG_PB      1
#define REG_PC      2
#define REG_CWR     3

#define PC_ADDR     0x7F            // PC0-PC6 = A8-A14
#define PC_OFF      0x80            // PC7 = module disabled

#define IS_OURS(p)  (((p) & 0x04) == 0)     // the 8255's CS is A2, active low

// ---- rings -----------------------------------------------------------------

#define RING_SIZE   4096u           // power of two
#define RING_MASK   (RING_SIZE - 1)

// PC -> PMD 85. Core 0 produces, core 1 consumes.
static uint8_t           rx_buf[RING_SIZE];
static volatile uint32_t rx_head, rx_tail;

// PMD 85 -> PC. Core 1 produces, core 0 consumes.
static uint8_t           tx_buf[RING_SIZE];
static volatile uint32_t tx_head, tx_tail;

// Set by core 1, serviced by core 0: discard whatever the 8080 queued outbound.
static volatile bool tx_discard;

/*
Also core 1 to core 0. Clearing the ring is not the whole input discard: bytes
that reached the card but have not been read into the ring yet would be handed
over straight afterwards. Core 1 cannot drain them - stdio is core 0's.
*/
static volatile bool rx_drain;

#define RX_USED()   (rx_head - rx_tail)
#define TX_USED()   (tx_head - tx_tail)

// ~2us at 200MHz - long enough to absorb a split strobe, far short of the
// ~5us between two genuine IN instructions.
#define DEDUP_TICKS 400u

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

/*
What the 8080 would get from each of the four 8255 registers, RIGHT NOW.

The read path is the only place on this card with a hard deadline - about
237ns from /IOR falling, part of it already spent in the PIO capture. Anything
computed there is computed against the clock. So nothing is: PA's byte is
worked out when PB, PC or the control word is written, which is microseconds
of slack away, and the read becomes a single indexed load.

That is the same trade examples/mrm makes with its prefetch window, for the
same reason. The symptom when there is not enough margin is distinctive:
corrupted bytes are always the correct byte with extra bits SET, never
cleared, because the 8080 samples while the bus is still being pulled down.
*/
static uint8_t reg_read[4];

static volatile uint8_t reg_pb;
static volatile uint8_t reg_pc = PC_OFF;
static volatile uint8_t reg_cwr;

/*
PA reads are counted three ways on purpose. "the module was not read" and "the
module was read and we returned FFh" look identical from the PMD 85 side, and
counting only the successful case cannot tell them apart:

    n_pa    every PA read, whatever came of it
    n_off   returned FFh because PC7 said the module was disabled
    n_oor   returned FFh because the address is past the end of the image
    n_rom   actually served a byte out of the image

PC7 is worth watching in particular. On a v1 module it switched the EPROM bias
rails and on v3 it steered the chip-select decoder, but on a Mega module it is
NOT CONNECTED - so software written for a Mega may leave it set, and a faithful
v1/v3 emulation like this one would blank every read.
*/
static volatile uint32_t n_in, n_out, n_dup;
static volatile bool     reset;

// Off the critical path by construction: only ever called from a write or a
// reset, never from a read.
static __always_inline void refresh_pa(void) {
    uint32_t a = ((uint32_t)(reg_pc & PC_ADDR) << 8) | reg_pb;

    reg_read[REG_PA] = (reg_pc & PC_OFF) ? 0xFF
                     : (a < rom_len)     ? rom_base[a]
                     :                     0x55;
    reg_read[REG_PC] = reg_pc;
}

static void __time_critical_func(resethandler)(bool asserted) {
    if (asserted) {
        a2pico_irq(false);
    } else {
        reg_pb  = 0;
        reg_pc  = PC_OFF;
        reg_cwr = 0;
        reg_read[REG_PB] = 0;
        refresh_pa();

        /*
        Drop anything the PC sent that the machine never read. Only core 1
        touches rx_tail, so this single store is safe against core 0.

        The outbound ring goes too: a half-written command from the program
        that just died would otherwise reach the server and have its answer
        read by the new one, one byte out of step for good. Core 0 has to do
        that one, and the input still short of the ring - see tx_discard and
        rx_drain.
        */
        rx_tail    = rx_head;
        tx_discard = true;
        rx_drain   = true;

        reset = true;
    }
}

// Core 1 owns the bus. Runs from RAM, never interrupted.
static void __time_critical_func(board)(void) {


    reg_read[REG_CWR] = 0xFF;           // write only on a real 8255
    reg_read[REG_PB]  = reg_pb;
    refresh_pa();

    a2pico_init();

    a2pico_resethandler(&resethandler);


    while (true) {
        uint32_t pico = a2pico_getaddr();
        uint32_t port = pico & PORT_MASK;

        if (!(pico & IOR_BIT)) {                    // 8080 IN cycle

            if (port == PORT_DATA) {

                uint8_t b = 0xFF;                       // nothing waiting

                if (rx_head != rx_tail) {
                    b = rx_buf[rx_tail & RING_MASK];
                    rx_tail++;
                }
                a2pico_putdata(b);
                n_in++;

            } else if (port == PORT_STAT) {

                a2pico_putdata((rx_head != rx_tail    ? ST_RXRDY : 0)
                             | (TX_USED() < RING_SIZE ? ST_TXRDY : 0));

            } else
            if (IS_OURS(port)) {

                /*
                Everything this needs was worked out when the address was
                written. Mask, load, drive - nothing else stands between the
                strobe and the data.
                */
                a2pico_putdata(reg_read[port & 3]);

                // ---- past the deadline; bookkeeping is free from here ----
                if ((port & 3) == REG_PA) {
                }
            }

        } else {                                    // 8080 OUT cycle

            // Drain the write state machine even for foreign ports - its RX
            // FIFO is four deep and stale entries desynchronise later writes.
            uint32_t data = a2pico_getdata();

            if (port == PORT_DATA) {

                if (TX_USED() < RING_SIZE) {
                    tx_buf[tx_head & RING_MASK] = (uint8_t)data;
                    tx_head++;
                }
                n_out++;

            } else if (port == PORT_STAT) {

                if (data & CTL_RXDISC) {
                    rx_tail  = rx_head;             // core 1 owns rx_tail
                    rx_drain = true;                // the rest is core 0's
                }
                if (data & CTL_TXDISC) {
                    // Core 0 owns tx_tail: resetting it here would desync its
                    // in-flight drain, so ask instead.
                    tx_discard = true;
                }

            } else
            if (IS_OURS(port)) {
                switch (port & 3) {
                case REG_PB:
                    reg_pb = data;
                    reg_read[REG_PB] = (uint8_t)data;
                    refresh_pa();
                    break;

                case REG_PC:
                    reg_pc = data;
                    refresh_pa();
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
                        refresh_pa();       // PC0-PC6 are address bits
                    }
                    break;

                default:                            // PA is an input
                    break;
                }
            }
        }
    }
}

/*

Decode the module's boot header, so the console says whether the image will
actually start. The PMD 85-2 and later monitors copy the first sixteen bytes
into RAM and, if byte 0 is CDh - a CALL - jump into the copy. That block calls
the monitor's ROM_TRANSFER at 8C00h with its parameters inline, which copies
the real program out of the module, and then falls through to a JMP:

    CD 00 8C    CALL 8C00h              ROM_TRANSFER
    dw          src_rom_addr            where the program sits in the module
    dw          prog_len - 1 + 100h     see below
    dw          dst_ram_addr            where it goes in RAM
    C3 lo hi    JMP  start
    00 00 00 00                         padding to sixteen bytes

The length field carries two separate adjustments:

    -1      ROM_TRANSFER's own convention - the routine wants one less than
            the number of bytes to move
    +100h   a workaround for a PMD 85-1 monitor bug, where the routine
            transfers 256 bytes fewer than asked for

The workaround is not conditional, so on a PMD 85-2 or later the transfer
overshoots by 256 bytes. Those reads land past the end of the image and are
answered with filler, which is harmless - and was quite useful while debugging,
since the filler is a different code path from a real read.

Only absolute references, so it runs correctly wherever the monitor staged it.

*/

#if PROXY_VERBOSE
static void banner(void) {
    LOG("\nPROXY rom %u bytes, head", (unsigned)pmd_rom_size);
    for (unsigned i = 0; i < 12 && i < pmd_rom_size; i++) {
        LOG(" %02X", pmd_rom[i]);
    }
    LOG("\n");

    if (pmd_rom_size >= 16 && pmd_rom[0] == 0xCD) {
        LOG("  bootable: transfer=%04X src=%04X len=%04X dst=%04X start=%04X\n",
               pmd_rom[1] | pmd_rom[2] << 8,
               pmd_rom[3] | pmd_rom[4] << 8,
               (pmd_rom[5] | pmd_rom[6] << 8) - 0x100 + 1,
               pmd_rom[7] | pmd_rom[8] << 8,
               pmd_rom[10] | pmd_rom[11] << 8);
    } else {
        LOG("  NOT bootable: first byte is %02X, the monitor wants CDh\n",
               pmd_rom_size ? pmd_rom[0] : 0xFF);
    }
}
#endif // PROXY_VERBOSE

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

    /*
    No CRLF translation. A terminal bridge should pass bytes through untouched
    - the PMD 85's idea of a line ending is its own business - and the moment
    anything binary crosses this link, translation corrupts it.
    */
    stdio_set_translate_crlf(&stdio_usb, false);

#if PROXY_VERBOSE
    banner();
#endif

    absolute_time_t next = make_timeout_time_ms(1000);
    bool was_connected = false;

    /*
    The LED shows traffic, not connection state. A DriveWire exchange can be a
    handful of bytes and over in microseconds, which would be invisible, so any
    activity lights it for at least LED_HOLD_MS.

    n_in and n_out only ever increase, so their sum is an exact change
    detector - no need to track edges.
    */
    uint32_t        io_seen  = 0;
    absolute_time_t led_off  = get_absolute_time();

    while (true) {

        bool connected = stdio_usb_connected();
#if PROXY_VERBOSE
        if (connected && !was_connected) {
            banner();
        }
#endif
        was_connected = connected;

        /*
        Serviced whether or not the host is there, so a discard always frees
        the ring and ST_TXRDY with it. Clear the flag first: a request arriving
        now is served on the next pass rather than lost.
        */
        if (tx_discard) {
            tx_discard = false;
            tx_tail    = tx_head;
        }

        /*
        Throw away what the host already sent. Stops at the first gap, so it
        takes what has arrived and nothing that follows; the bound is there
        because a host streaming without pause would otherwise hold core 0
        here.
        */
        if (rx_drain) {
            rx_drain = false;
            for (int i = 0; i < 512; i++) {
                if (getchar_timeout_us(0) == PICO_ERROR_TIMEOUT) {
                    break;
                }
            }
        }

        if (connected) {

            /*
            Send in one contiguous run rather than a byte at a time. fwrite
            reaches the USB driver as a single bulk call - the SDK's _write
            hands the whole buffer to stdio_usb_out_chars, which chunks it to
            whatever the endpoint will take.
            */
            uint32_t used = TX_USED();
            if (used) {
                uint32_t off = tx_tail & RING_MASK;
                uint32_t run = RING_SIZE - off;
                if (run > used) {
                    run = used;
                }
                fwrite(&tx_buf[off], 1, run, stdout);
                fflush(stdout);
                tx_tail += run;
            }

            /*
            Take from the host only while there is room. Stopping is the flow
            control: the CDC RX buffer fills, TinyUSB starts NAKing, and the
            sender's write() eventually blocks. Nothing is lost, and no
            protocol is needed to arrange it.
            */
            for (int i = 0; i < 64 && RX_USED() < RING_SIZE; i++) {
                int c = getchar_timeout_us(0);
                if (c == PICO_ERROR_TIMEOUT) {
                    break;
                }
                rx_buf[rx_head & RING_MASK] = (uint8_t)c;
                rx_head++;
            }
        }

#if PROXY_VERBOSE
        if (time_reached(next)) {
            next = make_timeout_time_ms(1000);
            LOG("PROXY usb %s  in=%u out=%u  rx %u/%u tx %u/%u\n",
                connected ? "up" : "down",
                (unsigned)n_in, (unsigned)n_out,
                (unsigned)RX_USED(), RING_SIZE,
                (unsigned)TX_USED(), RING_SIZE);
        }

        if (reset) {
            reset = false;
            LOG("  ** RESET **  input discarded\n");
        }
#else
        (void)next;
        reset = false;                  // nothing reports it; do not accumulate
#endif

        if (led >= 0) {
            uint32_t io_now = n_in + n_out;
            if (io_now != io_seen) {
                io_seen = io_now;
                led_off = make_timeout_time_ms(LED_HOLD_MS);
            }
            gpio_put(led, !time_reached(led_off));
        }
    }
}
