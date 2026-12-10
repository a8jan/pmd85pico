/*

PMD 85 ROM loader: a byte pipe between two I/O ports and the USB host, plus a
ROM module whose CONTENT THE OTHER END CAN REPLACE while the machine runs.

This is examples/portproxy with one addition. The pipe is the same, the ports
are the same, the 8255 emulation is the same; what is new is that FujiNet
PUSHES a ROM image down the same link, as SLIP-framed FujiBus packets (device
FF, "DBC") interleaved with the DriveWire traffic. Core 0 picks the frames out
of the stream, answers each one, and swaps the image in underneath core 1.

dbc.c handles the framing and the protocol - it is shared with FujiNet Go, and
copied here unchanged. This file is the glue: feed the demux, send the reply,
stage the image into pages and slots.

    IN  3Eh     status
    IN  3Fh     read a byte received from the PC
    OUT 3Fh     send a byte to the PC
    OUT 3Eh     control: discard a direction's pending bytes

    OUT 6Fh     select a page (0-15, wrapping)
    F8h-FBh     the ROM module's 8255A (mirrored on every port with A2 low)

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

BUFFERING

Two rings, one per direction, each with a single producer and a single
consumer, so free-running head and tail indices need no locking. Core 1 must
never block, and core 0 blocking - which stdio does when the host is slow -
never touches the bus, because the two cores are independent.

*/

#include <stdio.h>
#include <pico/stdlib.h>
#include <pico/multicore.h>
#include <pico/stdio_usb.h>
#include <hardware/clocks.h>
#include <hardware/structs/busctrl.h>
#include <hardware/structs/timer.h>

#include <pmd85pico.h>

#include "dbc.h"

/*
Console output, off by default. Every printf goes out the same CDC endpoint the
pipe uses, so with this on the stream is no longer transparent - it is for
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

#ifndef ROMLOAD_VERBOSE
#define ROMLOAD_VERBOSE 0
#endif

#if ROMLOAD_VERBOSE
#define LOG(...)   printf(__VA_ARGS__)
#else
#define LOG(...)   ((void)0)
#endif

#if !PMD85_FI2_FILTER
#error "examples/romload needs PMD85_FI2_FILTER. See examples/fifo-read-dedupe \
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

/*
How close two resets have to be to count as a double-reset.

timer_hw->timerawl runs at 1MHz regardless of the system clock, so this is
microseconds and needs no scaling. It is 32-bit and free-running, wrapping
about every 71 minutes - and the comparison below is unsigned subtraction, so
it stays correct across a wrap.

*/
#define DOUBLE_RESET_US 1000000u

extern const uint8_t  pmd_rom[];
extern const uint32_t pmd_rom_size;

/*
=============================================================================
THE PAGED IMAGE

A Mega ROM module is sixteen 32KB pages selected by a write to port 6Fh - see
examples/mrm for the register, the wrapping and the 8080 side. 512KB of image
does not fit in the RP2350's 520KB of SRAM alongside everything else, so this
does not try to hold all of it.

It holds the pages that are worth holding. Blank pages are detected at load time.

    page_slot[n]   which RAM slot serves page n, or -1 for a blank page
    page_fill[n]   the filler byte a blank page reads as

=============================================================================
*/

#define PAGE_SIZE   0x8000u             // 15 bits: PB plus PC0-PC6
#define PAGE_COUNT  16                  // a 512KB MegaROM, IO8 only
#define BANK_PORT   0x6F                // the page register, fully decoded

/*
How many pages can hold real content at once.

Everything else in this file is fixed, so this is simply what is left of SRAM
divided by the page size. Raising it past what will fit does not fail at build
time in any obvious way - it fails as a corrupted heap - so it is deliberately
conservative, and the loader reports running out rather than overrunning.
*/
#define ROMLOAD_SLOTS 12

static uint8_t page_data[ROMLOAD_SLOTS][PAGE_SIZE];

static volatile int8_t  page_slot[PAGE_COUNT];
static volatile uint8_t page_fill[PAGE_COUNT];

/*
The page the 8080 has selected, resolved.

page_slot and page_fill are consulted once per page-register write
cur_page NULL means the selected page is constant and reads as cur_fill.
*/
static const uint8_t * volatile cur_page;
static volatile uint8_t         cur_fill = 0xFF;
static volatile uint8_t         cur_bank;

/*
The built-in image, in RAM copies.
*/
static const uint8_t *builtin_base;
static uint32_t       builtin_len;

/*
One page, assembled from the 512-byte blocks FujiNet pushes.
*/
static uint8_t blk_buf[PAGE_SIZE];

/*
The staging table, filled as pages arrive and copied over the live one on
commit. File scope, not locals: a push spans separate begin/append/commit
calls from the sink below.
*/
static int8_t   new_slot[PAGE_COUNT];
static uint8_t  new_fill[PAGE_COUNT];
static uint32_t stage_page;         // which page blk_buf is collecting
static uint32_t stage_len;          // bytes in blk_buf
static uint32_t used_slots;

/*
Slots are filled in place - there is no RAM to stage a 512K image and swap it
in - so once one is written the live image is already broken. discard() then
has to put the built-in image back rather than leave a mix of the two.
*/
static bool slots_written;

/*
What the 8080 would get from each of the four 8255 registers.
*/
static uint8_t reg_read[4];

static volatile uint8_t reg_pb;
static volatile uint8_t reg_pc = PC_OFF;
static volatile uint8_t reg_cwr;

// Byte counters on data port 0x3F
static volatile uint32_t n_in, n_out;
// Byte counters on ROM reads
static volatile uint32_t r_in;


static volatile bool     reset;
// Double-reset detection. Only core 1 touches these, from the reset handler.
static uint32_t last_reset_us;
static bool     had_reset;

// Set when a double reset put the built-in image back; core 0 reports it.
static volatile bool restored;

/*
Set by core 1 on any reset, cleared by core 0 when a push opens.

A reset during a push is the one case where the two cores write the page table
with no ordering between them. It needs someone to press reset in the second
the push takes - but the outcome is bad enough to be worth one flag:

  - a plain reset selects page 0 out of a table that is still being filled
  - a double reset restores the built-in image, and then the push commits its
    own table over the top, silently undoing the restore the user just asked
    for

Core 0 tests it on the next WRITE and again at the commit, refusing both, so a
reset always wins. The WRITE is what ends the push promptly - FujiNet gives up
on one NAK rather than running to the CLOSE - and the commit stays as the
backstop for a reset after the last WRITE. Both off the bus path.
*/
static volatile bool reset_during_load;

// Off the critical path by construction: only ever called from a write or a
// reset, never from a read.
static __always_inline void refresh_pa(void) {
    uint32_t a = ((uint32_t)(reg_pc & PC_ADDR) << 8) | reg_pb;

    reg_read[REG_PA] = (reg_pc & PC_OFF) ? 0xFF
                     : cur_page          ? cur_page[a]
                     :                     cur_fill;
    reg_read[REG_PC] = reg_pc;
}

/*
Update cur_page on a write to 6Fh and on a reset, never from a read.
*/
static __always_inline void select_bank(uint8_t n) {
    n &= (PAGE_COUNT - 1);
    cur_bank = n;

    int8_t slot = page_slot[n];
    if (slot < 0) {
        cur_page = NULL;
        cur_fill = page_fill[n];
    } else {
        cur_page = page_data[slot];
    }
}

/*
Put the firmware's own image back, as page 0, with every other page empty.
*/
static void __time_critical_func(install_builtin)(void) {
    for (uint32_t i = 0; i < PAGE_COUNT; i++) {
        page_slot[i] = -1;
        page_fill[i] = 0xFF;
    }

    uint32_t n = builtin_len < PAGE_SIZE ? builtin_len : PAGE_SIZE;
    for (uint32_t i = 0; i < n; i++) {
        page_data[0][i] = builtin_base[i];
    }
    for (uint32_t i = n; i < PAGE_SIZE; i++) {
        page_data[0][i] = 0xFF;
    }
    page_slot[0] = 0;

    select_bank(0);
}

static void __time_critical_func(resethandler)(bool asserted) {
    if (asserted) {
        a2pico_irq(false);
    } else {
        /*
        A DOUBLE reset puts the built-in image back.

        One reset restarts the machine on whatever image is loaded. Two resets
        within a second revert to the image built into the firmware.
        */
        reset_during_load = true;       // core 0 clears this when a load starts

        uint32_t now  = timer_hw->timerawl;
        bool     dbl  = had_reset && (uint32_t)(now - last_reset_us) < DOUBLE_RESET_US;

        last_reset_us = now;
        had_reset     = true;

        if (dbl) {
            install_builtin();
            restored = true;

            // Start counting again, so the reset that boots the restored
            // image is an ordinary single one rather than half of the next
            // pair.
            had_reset = false;
        } else {
            // A plain reset keeps the loaded image but returns to page 0
            select_bank(0);
        }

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
                // place a value from 8255's register to data bus
                a2pico_putdata(reg_read[port & 3]);

                // past the deadline; bookkeeping is free from here
                if ((port & 3) == REG_PA) {
                    r_in++;
                }
            }

        } else {                                    // 8080 OUT cycle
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

            } else if (port == BANK_PORT) {

                // page register
                select_bank((uint8_t)data);
                refresh_pa();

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

*/

#if ROMLOAD_VERBOSE
static void banner(void) {
    LOG("\nROMLOAD rom %u bytes, head", (unsigned)pmd_rom_size);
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
#endif // ROMLOAD_VERBOSE

/* ===========================================================================

THE ROM RECEIVER

FujiNet pushes the image: SEGMENT_OPEN with the size, SEGMENT_WRITE every 512
bytes, SEGMENT_CLOSE to commit. Each is a SLIP frame that has to be answered
ACK or NAK within 100ms - its per-byte read timeout.

dbc_rx does the protocol. It has already refused a bad segment, mapper info, a
size of 0 and anything over max_size before the sink below is called, and only
commits when the byte count matches. The sink is just romload's staging: pages
into blk_buf, blank pages into page_fill, the rest into slots.

discard() runs after EVERY segment, a successful one included, so it has to be
harmless when there is nothing to undo.

=========================================================================== */

// Nothing arriving for this long with a segment open means the link died.
#define DBC_IDLE_MS 1000

static dbc_demux demux;
static dbc_rx    rx;

static long long  last_frame_ms;
static uint32_t   n_frames;          // for the LED and the status line
static uint32_t   rx_overflow;       // must stay 0; see the ring guard

static long long now_ms(void) {
    return (long long)(to_us_since_boot(get_absolute_time()) / 1000);
}

/*
Classify the page sitting in blk_buf and give it a slot if it needs one.

The blank-page check is what makes a 512K image fit: a page that is one value
throughout costs a byte in page_fill instead of 32KB of SRAM.
*/
static bool stage_flush_page(void) {
    if (stage_page >= PAGE_COUNT) {
        LOG("  image is more than %u pages\n", (unsigned)PAGE_COUNT);
        return false;
    }

    uint8_t v0 = blk_buf[0];
    bool    blank = true;
    for (uint32_t i = 1; i < PAGE_SIZE; i++) {
        if (blk_buf[i] != v0) {
            blank = false;
            break;
        }
    }

    if (blank) {
        new_slot[stage_page] = -1;
        new_fill[stage_page] = v0;
    } else {
        if (used_slots >= ROMLOAD_SLOTS) {
            LOG("  image needs more than %u content pages\n",
                (unsigned)ROMLOAD_SLOTS);
            return false;
        }
        for (uint32_t i = 0; i < PAGE_SIZE; i++) {
            page_data[used_slots][i] = blk_buf[i];
        }
        new_slot[stage_page] = (int8_t)used_slots;
        used_slots++;
        slots_written = true;
    }

    stage_page++;
    stage_len = 0;
    return true;
}

static bool sink_can_open(void *ctx) {
    (void)ctx;
    return true;
}

static bool sink_begin(void *ctx, uint32_t size) {
    (void)ctx;
    LOG("  push: %u bytes\n", (unsigned)size);

    for (uint32_t i = 0; i < PAGE_COUNT; i++) {
        new_slot[i] = -1;            // a page never sent reads as FFh, as in mrm
        new_fill[i] = 0xFF;
    }
    stage_page    = 0;
    stage_len     = 0;
    used_slots    = 0;
    slots_written = false;

    // Anything from here on that resets the machine invalidates this push.
    reset_during_load = false;
    return true;
}

static bool sink_append(void *ctx, const uint8_t *data, size_t n) {
    (void)ctx;

    /*
    A reset invalidates the push, and refusing the next WRITE ends it within a
    round trip: dbc_rx NAKs this one, FujiNet gives up and sends CLOSE 01, and
    discard puts the built-in image back milliseconds after the reset instead
    of at the commit, seconds later.
    */
    if (reset_during_load) {
        LOG("  reset during push - refusing the rest\n");
        return false;
    }

    while (n) {
        uint32_t room = PAGE_SIZE - stage_len;
        uint32_t take = n < room ? (uint32_t)n : room;

        for (uint32_t i = 0; i < take; i++) {
            blk_buf[stage_len + i] = data[i];
        }
        stage_len += take;
        data      += take;
        n         -= take;

        if (stage_len == PAGE_SIZE && !stage_flush_page()) {
            return false;
        }
    }
    return true;
}

static bool sink_commit(void *ctx) {
    (void)ctx;

    // A short last page is padded with FFh, then classified like any other.
    if (stage_len) {
        for (uint32_t i = stage_len; i < PAGE_SIZE; i++) {
            blk_buf[i] = 0xFF;
        }
        stage_len = PAGE_SIZE;
        if (!stage_flush_page()) {
            return false;
        }
    }

    // A reset while this was running wins.
    if (reset_during_load) {
        LOG("  reset during push - discarding it\n");
        return false;
    }

    for (uint32_t i = 0; i < PAGE_COUNT; i++) {
        page_slot[i] = new_slot[i];
        page_fill[i] = new_fill[i];
    }
    select_bank(0);

    LOG("  %u pages, %u with content\n",
        (unsigned)stage_page, (unsigned)used_slots);

    slots_written = false;          // the live image is the new one now
    return true;
}

static void sink_discard(void *ctx) {
    (void)ctx;
    if (slots_written) {
        // Part old image, part new. Only the built-in one is known complete.
        LOG("  push failed after overwriting - restoring the built-in image\n");
        install_builtin();
        restored      = true;
        slots_written = false;
    }
}

static const dbc_sink sink = {
    .can_open = sink_can_open,
    .begin    = sink_begin,
    .append   = sink_append,
    .commit   = sink_commit,
    .discard  = sink_discard,
    .ctx      = NULL,
};

/*
Bytes that were not part of a frame. They are the 8080's.

Never drops one: the read loop keeps DBC_MAX_WIRE bytes of the ring free, which
is the most a single fed byte can flush out of a capture.
*/
static void on_cpu(void *ctx, const uint8_t *bytes, size_t n) {
    (void)ctx;
    for (size_t i = 0; i < n; i++) {
        if (RX_USED() >= RING_SIZE) {
            rx_overflow++;
            return;
        }
        rx_buf[rx_head & RING_MASK] = bytes[i];
        rx_head++;
    }
}

/*
A frame. Answer it at once, and write the reply with ONE fwrite: FujiNet reads
everything between the opening and closing C0 as the packet, so an 8080 byte
or a printf landing inside it would corrupt the frame. Bytes before or after
are fine - it stashes those as DriveWire traffic.
*/
static void on_frame(void *ctx, const dbc_packet *pkt, const uint8_t *wire, size_t n) {
    (void)ctx; (void)wire; (void)n;

    const uint8_t *reply = dbc_rx_handle(&rx, pkt);

    fwrite(reply, 1, DBC_REPLY_LEN, stdout);
    fflush(stdout);

    last_frame_ms = now_ms();
    n_frames++;
}

int main(void) {
    set_sys_clock_khz(200000, false);

    builtin_base = pmd_rom;
    builtin_len  = pmd_rom_size;
    install_builtin();

    // An image over PAGE_COUNT pages is refused at OPEN, before anything moves
    dbc_demux_reset(&demux);
    dbc_rx_init(&rx, &sink, PAGE_COUNT * PAGE_SIZE);
    last_frame_ms = now_ms();

    busctrl_hw->priority = BUSCTRL_BUS_PRIORITY_PROC1_BITS;
    multicore_launch_core1(board);

    const int led = a2pico_led();
    if (led >= 0) {
        gpio_init(led);
        gpio_set_dir(led, GPIO_OUT);
    }

    stdio_usb_init();

    // No CRLF translation
    stdio_set_translate_crlf(&stdio_usb, false);

#if ROMLOAD_VERBOSE
    banner();
#endif

    absolute_time_t next = make_timeout_time_ms(1000);
    bool was_connected = false;

    // The LED shows traffic
    uint32_t        io_seen  = 0;
    absolute_time_t led_off  = get_absolute_time();

    while (true) {

        bool connected = stdio_usb_connected();
#if ROMLOAD_VERBOSE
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
        here. Any half-captured frame is stale too, and dbc_demux_reset drops
        a capture rather than flushing it at the 8080.
        */
        if (rx_drain) {
            rx_drain = false;
            for (int i = 0; i < 512; i++) {
                if (getchar_timeout_us(0) == PICO_ERROR_TIMEOUT) {
                    break;
                }
            }
            dbc_demux_reset(&demux);
        }

        if (connected) {

            // Send in one contiguous run rather than a byte at a time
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
            Take from the host, through the demux: DBC frames are answered and
            kept out of the ring, everything else is the 8080's.

            The headroom is DBC_MAX_WIRE, not 0. A capture that turns out not
            to be a frame is flushed in one go, and one fed byte can flush up
            to DBC_MAX_WIRE bytes - so that much has to be free before reading
            each byte. Core 1 only drains the ring, so the room cannot vanish
            underneath this.
            */
            for (int i = 0; i < 64 && RING_SIZE - RX_USED() > DBC_MAX_WIRE; i++) {
                int c = getchar_timeout_us(0);
                if (c == PICO_ERROR_TIMEOUT) {
                    break;
                }
                uint8_t b = (uint8_t)c;
                dbc_demux_feed(&demux, &b, 1, now_ms(), on_cpu, on_frame, NULL);
            }

            // An unterminated capture is the 8080's after 50ms of silence.
            dbc_demux_poll(&demux, now_ms(), on_cpu, NULL);

        }

        /*
        Nothing in dbc_rx notices FujiNet going away mid-push. A live push
        never pauses this long - it times out after 100ms per byte - so a gap,
        or the link dropping, means it is gone. The reset's discard puts the
        built-in image back if slots were already overwritten.
        */
        if (dbc_rx_open(&rx) &&
            (!connected || now_ms() - last_frame_ms > DBC_IDLE_MS)) {
            LOG("  push lost - dropping it\n");
            dbc_rx_reset(&rx);
        }

#if ROMLOAD_VERBOSE
        if (time_reached(next)) {
            next = make_timeout_time_ms(1000);
            LOG("ROMLOAD usb %s  in=%u out=%u  rx %u/%u tx %u/%u  rom in=%u  "
                "dbc=%u ovf=%u\n",
                connected ? "up" : "down",
                (unsigned)n_in, (unsigned)n_out,
                (unsigned)RX_USED(), RING_SIZE,
                (unsigned)TX_USED(), RING_SIZE,
                (unsigned)r_in,
                (unsigned)n_frames, (unsigned)rx_overflow);
        }

        if (reset) {
            reset = false;
            LOG("  ** RESET **  input discarded\n");
        }

        if (restored) {
            restored = false;
            LOG("  ** built-in image restored **  %u bytes\n",
                (unsigned)builtin_len);
        }
#else
        (void)next;
        reset    = false;               // nothing reports these; do not
        restored = false;               // accumulate them
#endif

        if (led >= 0) {
            uint32_t io_now = n_in + n_out + r_in + n_frames;
            if (io_now != io_seen) {
                io_seen = io_now;
                led_off = make_timeout_time_ms(LED_HOLD_MS);
            }
            gpio_put(led, !time_reached(led_off));
        }
    }
}
