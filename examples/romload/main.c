/*

PMD 85 ROM loader: a byte pipe between two I/O ports and the USB host, plus a
ROM module whose CONTENT THE OTHER END CAN REPLACE while the machine runs.

This is examples/portproxy with one addition. The pipe is the same, the ports
are the same, the 8255 emulation is the same; what is new is that core 0 reads
the byte stream as it passes and recognises one DriveWire command in it - the
one that mounts a ROM image. When it sees that command it fetches the image
over the same connection and swaps it in underneath core 1.

    IN  3Eh     status
    IN  3Fh     read a byte received from the PC
    OUT 3Fh     send a byte to the PC
    OUT 3Eh     discard anything the PC has sent but the 8080 has not read

    F8h-FBh     the ROM module's 8255A (mirrored on every port with A2 low)

STATUS BITS

    bit 0   01h   there is room to send a byte to the PC
    bit 1   02h   a byte from the PC is waiting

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
// that is over in microseconds.
#define LED_HOLD_MS 100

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

#define ROMLOAD_DRIVE 3
#define ROMLOAD_BLOCK 32768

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

extern const uint8_t  pmd_rom[];
extern const uint32_t pmd_rom_size;

/*
The built-in image, in RAM copies.
*/
static const uint8_t *builtin_base;
static uint32_t       builtin_len;

/*
Buffer for DriveWire sector = one 32K page
*/
static uint8_t blk_buf[PAGE_SIZE];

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
Set by core 1 on any reset, cleared by core 0 when it starts a load.

A reset during a load is the one case where the two cores write the page table
with no ordering between them. The 8080 is normally parked in its mount
routine while the loader runs, so this needs someone to press reset at exactly
the wrong moment - but the outcome is bad enough to be worth one flag:

  - a plain reset selects page 0 out of a table that is still being filled
  - a double reset restores the built-in image, and then the loader commits
    its own table over the top, silently undoing the restore the user just
    asked for

Core 0 tests this before committing and reports LOAD_BROKEN instead, so a
reset always wins. Checked once, off the bus path, after the transfer is
already over.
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

        // Drop anything the PC sent that the machine never read. Only core 1
        // touches rx_tail, so this single store is safe against core 0.
        rx_tail = rx_head;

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

                rx_tail = rx_head;                  // discard pending input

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

THE ROM LOADER

Per block conversation

    -> 'R'+128, drive, sector>>16, sector>>8, sector      5 bytes
    <- one block of ROMLOAD_BLOCK bytes
    -> checksum, 16-bit big-endian, sum of those bytes    2 bytes
    <- return code                                        1 byte

RC 0 means the block is good; ask for the next one. RC 211 is DriveWire's
E_EOF and ends the transfer normally. Anything else is an error.

=========================================================================== */

#define DW_READ     ('R' + 128)     // OP_READEX
#define DW_OK       0
#define DW_EOF      211             // E_EOF

// How long to wait for the server before giving up and going back to being a
// pipe.
#define DW_TIMEOUT_MS   5000

/*
The mount-command sniffer.

It matches this exchange, which is the Fuji SET DEVICE / MOUNT IMAGE sequence
the emulator's BeckerMonitor keys on:

    OUT E2   OUT 00   IN 01   OUT E2   OUT F8   OUT 03   OUT <any>

Two directions, so the matcher has to see both streams. A byte in the wrong
direction resets the match, as does a wrong value.

The final byte is the drive slot and is matched as "any" so the sniffer fires
on a mount to any slot; whether it was OUR slot is settled by asking the
server for the image, not by the sniff.
*/
#define M_OUT   0x000
#define M_IN    0x100
#define M_ANY   0x1000

static const uint16_t mount_pattern[] = {
    M_OUT | 0xE2,
    M_OUT | 0x00,
    M_IN  | 0x01,
    M_OUT | 0xE2,
    M_OUT | 0xF8,
    M_OUT | 0x03,
    M_OUT | M_ANY,
};
#define MOUNT_LEN   (sizeof(mount_pattern) / sizeof(mount_pattern[0]))

static uint32_t mount_idx;

// Offset just past the byte that completed the pattern, or 0 for none. Set by
// the sniffer, consumed once the run it sits in has been forwarded.
static uint32_t mount_at;

// Returns true on the byte that completes the pattern.
static bool mount_sniff(uint8_t value, bool input) {
    uint16_t p     = mount_pattern[mount_idx];
    bool     p_in  = (p & M_IN) != 0;
    bool     match = (p_in == input)
                  && ((p & M_ANY) || (uint8_t)(p & 0xFF) == value);

    if (!match) {
        // A failed match still restarts if this byte begins the pattern.
        mount_idx = 0;
        p = mount_pattern[0];
        if (((p & M_IN) != 0) == input
            && ((p & M_ANY) || (uint8_t)(p & 0xFF) == value)) {
            mount_idx = 1;
        }
        return false;
    }

    if (++mount_idx == MOUNT_LEN) {
        mount_idx = 0;
        return true;
    }
    return false;
}

// blocking helpers, used only while the loader has the connection

// The rings are not serviced in here, on purpose - see WHAT THE 8080 SEES.
static bool dw_send(const uint8_t *buf, uint32_t len) {
    if (!stdio_usb_connected()) {
        return false;
    }
    fwrite(buf, 1, len, stdout);
    fflush(stdout);
    return true;
}

static bool dw_recv(uint8_t *buf, uint32_t len) {
    absolute_time_t deadline = make_timeout_time_ms(DW_TIMEOUT_MS);

    for (uint32_t got = 0; got < len; ) {
        int c = getchar_timeout_us(1000);
        if (c != PICO_ERROR_TIMEOUT) {
            buf[got++] = (uint8_t)c;
            deadline = make_timeout_time_ms(DW_TIMEOUT_MS);
            continue;
        }
        if (!stdio_usb_connected() || time_reached(deadline)) {
            return false;
        }
    }
    return true;
}

/*
Pull the image down and install it.

Two kinds of failure, and they need different handling by the caller:

    LOAD_OK       the new image is live
    LOAD_NONE     nothing was touched; the current image is still intact
    LOAD_BROKEN   slots were already overwritten before the failure, so the
                  current image no longer exists in full

LOAD_BROKEN is the one that matters. Slots are filled in place - at these
sizes there is no room to stage a whole image and swap it in - so a failure
partway through has already destroyed some of what was being served. Carrying
on would mean a module that is part old image and part new, which boots into
something that behaves like a hardware fault. The caller must restore the
built-in image on LOAD_BROKEN; there is nothing else it can safely do.

Anything that fails BEFORE the first slot is written is LOAD_NONE, and the
machine keeps running from whatever it already had.
*/
typedef enum { LOAD_OK, LOAD_NONE, LOAD_BROKEN } load_result;

static load_result rom_load(uint32_t *loaded) {
    uint32_t total      = 0;
    uint32_t used_slots = 0;
    uint32_t n_const    = 0;

    // Built up as blocks arrive, copied over the live table once the whole
    // image is in. Every page starts empty: a page the server never sends
    // reads as FFh, the same as reading past the end of an image in mrm.
    int8_t  new_slot[PAGE_COUNT];
    uint8_t new_fill[PAGE_COUNT];
    for (uint32_t i = 0; i < PAGE_COUNT; i++) {
        new_slot[i] = -1;
        new_fill[i] = 0xFF;
    }

    // Anything from here on that resets the machine invalidates this load.
    reset_during_load = false;

    for (uint32_t blk = 0; ; blk++) {

        uint8_t cmd[5] = { DW_READ, ROMLOAD_DRIVE,
                           (uint8_t)(blk >> 16), (uint8_t)(blk >> 8), (uint8_t)blk };
        if (!dw_send(cmd, sizeof(cmd))) {
            return used_slots ? LOAD_BROKEN : LOAD_NONE;
        }

        if (!dw_recv(blk_buf, ROMLOAD_BLOCK)) {
            LOG("  timed out receiving block %u\n", (unsigned)blk);
            return used_slots ? LOAD_BROKEN : LOAD_NONE;
        }

        uint16_t sum = 0;
        for (uint32_t i = 0; i < ROMLOAD_BLOCK; i++) {
            sum += blk_buf[i];
        }
        uint8_t csum[2] = { (uint8_t)(sum >> 8), (uint8_t)sum };   // big-endian
        if (!dw_send(csum, sizeof(csum))) {
            return used_slots ? LOAD_BROKEN : LOAD_NONE;
        }

        uint8_t rc;
        if (!dw_recv(&rc, 1)) {
            LOG("  timed out waiting for RC on block %u\n", (unsigned)blk);
            return used_slots ? LOAD_BROKEN : LOAD_NONE;
        }

        if (rc == DW_EOF) {
            break;                      // that block was padding; image ends
        }
        if (rc != DW_OK) {
            LOG("  server returned RC %u on block %u\n", (unsigned)rc, (unsigned)blk);
            return used_slots ? LOAD_BROKEN : LOAD_NONE;
        }

        // A real block. Does it need a slot?
        if (blk >= PAGE_COUNT) {
            LOG("  image has more than %u pages - not loading it\n",
                (unsigned)PAGE_COUNT);
            return used_slots ? LOAD_BROKEN : LOAD_NONE;
        }

        uint8_t  v0 = blk_buf[0];
        bool     constant = true;
        for (uint32_t i = 1; i < ROMLOAD_BLOCK; i++) {
            if (blk_buf[i] != v0) {
                constant = false;
                break;
            }
        }

        if (constant) {
            new_slot[blk] = -1;
            new_fill[blk] = v0;
            n_const++;
        } else {
            if (used_slots >= ROMLOAD_SLOTS) {
                LOG("  image needs more than %u content pages - not loading it\n",
                    (unsigned)ROMLOAD_SLOTS);
                return used_slots ? LOAD_BROKEN : LOAD_NONE;
            }
            for (uint32_t i = 0; i < ROMLOAD_BLOCK; i++) {
                page_data[used_slots][i] = blk_buf[i];
            }
            new_slot[blk] = (int8_t)used_slots;
            used_slots++;
        }
        total += ROMLOAD_BLOCK;
    }

    if (total == 0) {
        return LOAD_NONE;               // EOF on block 0: there was no image
    }

    // A reset while this was running wins.
    if (reset_during_load) {
        LOG("  reset during load - discarding it\n");
        return LOAD_BROKEN;
    }

    // Commit the new table.
    for (uint32_t i = 0; i < PAGE_COUNT; i++) {
        page_slot[i] = new_slot[i];
        page_fill[i] = new_fill[i];
    }
    select_bank(0);

    LOG("  %u pages: %u with content, %u constant\n",
        (unsigned)(total / ROMLOAD_BLOCK), (unsigned)used_slots,
        (unsigned)n_const);

    *loaded = total;
    return LOAD_OK;
}

int main(void) {
    set_sys_clock_khz(200000, false);

    builtin_base = pmd_rom;
    builtin_len  = pmd_rom_size;
    install_builtin();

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

        if (connected) {

            // Send in one contiguous run rather than a byte at a time
            uint32_t used = TX_USED();
            if (used) {
                uint32_t off = tx_tail & RING_MASK;
                uint32_t run = RING_SIZE - off;
                if (run > used) {
                    run = used;
                }

                // Sniff before forwarding
                for (uint32_t i = 0; i < run; i++) {
                    if (mount_sniff(tx_buf[off + i], false)) {
                        mount_at = off + i + 1;
                    }
                }

                fwrite(&tx_buf[off], 1, run, stdout);
                fflush(stdout);
                tx_tail += run;

                // Load ROM image if mount command was detected
                if (mount_at) {
                    bool trailing = (mount_at == off + run);
                    mount_at = 0;
                    if (trailing) {
                        LOG("  mount seen - loading ROM image\n");
                        uint32_t n = 0;
                        switch (rom_load(&n)) {
                        case LOAD_OK:
                            LOG("  loaded %u bytes\n", (unsigned)n);
                            break;

                        case LOAD_NONE:
                            LOG("  load failed - keeping the current image\n");
                            break;

                        case LOAD_BROKEN:
                            /*
                            The load overwrote slots before it failed.
                            Put the built-in image back.
                            */
                            LOG("  load failed after overwriting - "
                                "restoring the built-in image\n");
                            install_builtin();
                            restored = true;
                            break;
                        }
                    }
                }
            }

            // Take from the host only while there is room
            for (int i = 0; i < 64 && RX_USED() < RING_SIZE; i++) {
                int c = getchar_timeout_us(0);
                if (c == PICO_ERROR_TIMEOUT) {
                    break;
                }
                mount_sniff((uint8_t)c, true);
                rx_buf[rx_head & RING_MASK] = (uint8_t)c;
                rx_head++;
            }
        }

#if ROMLOAD_VERBOSE
        if (time_reached(next)) {
            next = make_timeout_time_ms(1000);
            LOG("ROMLOAD usb %s  in=%u out=%u  rx %u/%u tx %u/%u  rom in=%u\n",
                connected ? "up" : "down",
                (unsigned)n_in, (unsigned)n_out,
                (unsigned)RX_USED(), RING_SIZE,
                (unsigned)TX_USED(), RING_SIZE),
                (unsigned)r_in;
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
            uint32_t io_now = n_in + n_out + r_in;
            if (io_now != io_seen) {
                io_seen = io_now;
                led_off = make_timeout_time_ms(LED_HOLD_MS);
            }
            gpio_put(led, !time_reached(led_off));
        }
    }
}
