/*

PMD 85 ROM loader: a byte pipe between two I/O ports and the USB host, plus a
ROM module whose CONTENT THE OTHER END CAN REPLACE while the machine runs.

This is examples/portproxy with one addition. The pipe is the same, the ports
are the same, the 8255 emulation is the same; what is new is that core 0 reads
the byte stream as it passes and recognises one DriveWire command in it - the
one that mounts a ROM image. When it sees that command it fetches the image
over the same connection and swaps it in underneath core 1.

Why this needs the card's help at all: a DriveWire disk image is served on
demand, so a dumb pipe carries it fine. A ROM module is not - its content has
to be in the card BEFORE the 8080 reads it, because the 8080 reads it as
memory rather than as a device. There is no request to forward, so something
on this side has to go and fetch it.

This mirrors BeckerPort in the PMD 85 emulator, which does the same thing
against a TCP socket. The loader itself is documented where it lives, further
down.

Console output is off by default, because with USB CDC as the transport
anything printed is INJECTED INTO THE BYTE STREAM: a banner lands in the
middle of whatever the PMD 85 is sending, which is noise to a terminal and
corruption to anything carrying data. ROMLOAD_VERBOSE turns it back on for
bring-up. Use examples/term if you just want to watch the card work.

There is no framing. Bytes in, bytes out, in both directions. Framing can be
added later without changing anything below.

    IN  3Eh     status
    IN  3Fh     read a byte received from the PC
    OUT 3Fh     send a byte to the PC
    OUT 3Eh     discard anything the PC has sent but the 8080 has not read

    F8h-FBh     the ROM module's 8255A (mirrored on every port with A2 low)

3Eh and 3Fh both have A2 HIGH, so they fall outside the 8255's chip select and
the two halves cannot collide. That is not luck - every documented PMD 85
device sits at a port with A2 high, which is what makes decoding the module on
A2 alone workable in the first place.

STATUS BITS

    bit 0   01h   there is room to send a byte to the PC
    bit 1   02h   a byte from the PC is waiting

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

Deliberately NOT SysTick, which is 24 bits and wraps every 83.9ms at 200MHz:
far short of this window, and stale-timestamp bugs of exactly that shape have
bitten this codebase before - see examples/fifo-read-dedupe.
*/
#define DOUBLE_RESET_US 1000000u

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
static const uint8_t * volatile rom_base;
static volatile uint32_t        rom_len;

// The built-in image's length, in RAM for the same reason: the reset handler
// restores it, and that runs on core 1 where a flash read is not affordable.
static uint32_t builtin_len;

/*
The image the DriveWire server most recently sent, and where it goes.

Core 0 fills this while core 1 is still serving the OLD image out of
rom_base - the two never overlap, so no lock is needed for the transfer
itself. Only the handover needs care, and that is a two-word publish:

    rom_len  = 0            stop serving; every address now reads as filler
    rom_base = loaded       repoint
    rom_len  = n            start serving the new image

Shrinking the length FIRST is what makes this safe without stopping core 1.
The dangerous interleave is core 1 reading the new base against the old
length, or vice versa - a length of zero is harmless either way, so the
window between the stores serves filler rather than the wrong byte.

Core 1 only reads these in refresh_pa(), which runs on a WRITE or a reset,
never inside the 237ns read window. So an image swap can never make a read
late; the worst it can do is make one PA byte stale until the next write to
PB, PC or the control word - and the 8080 must write an address before it
can read it.
*/
static uint8_t loaded_rom[ROMLOAD_BLOCK];

/*
Where a block lands before we know what it is.

A DriveWire transaction cannot report its outcome until the return code, which
comes after the block and after our checksum - so a block has to be received
in full before we can know whether it is image data or the padding the server
sends past EOF. Receiving into the image directly would mean writing padding
over it and then having to undo that.

Costs another ROMLOAD_BLOCK of SRAM. Worth it: the alternative is either
trusting the block before the RC confirms it, or abandoning the transaction
early, and abandoning it leaves the server writing into a port nobody is
draining until its own timeout.
*/
static uint8_t blk_buf[ROMLOAD_BLOCK];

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

// Double-reset detection. Only core 1 touches these, from the reset handler.
static uint32_t last_reset_us;
static bool     had_reset;

// Set when a double reset put the built-in image back; core 0 reports it.
static volatile bool restored;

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
        /*
        A DOUBLE reset puts the built-in image back.

        One reset restarts the machine on whatever image is loaded, which is
        what you want almost every time - load an image, reset, boot it, reset
        again to restart it. Two resets within a second revert to the image
        built into the firmware.

        Splitting it this way keeps both operations available without a button
        or a host command: the common case is the plain one, and the escape
        hatch is a gesture the user cannot perform by accident. It is the same
        convention as BOOTSEL-via-double-reset, so it should already feel
        familiar.

        The restore is ordered like the loader's publish, and for the same
        reason: length to zero first, so the window between the stores serves
        filler rather than a new base against an old length. Nothing here can
        actually race - this runs on core 1, which is the only reader - but
        the two places that repoint the image should not look different.
        */
        uint32_t now  = timer_hw->timerawl;
        bool     dbl  = had_reset && (uint32_t)(now - last_reset_us) < DOUBLE_RESET_US;

        last_reset_us = now;
        had_reset     = true;

        if (dbl) {
            rom_len  = 0;
            rom_base = pmd_rom;
            rom_len  = builtin_len;
            restored = true;

            // Start counting again, so the reset that boots the restored
            // image is an ordinary single one rather than half of the next
            // pair.
            had_reset = false;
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

                rx_tail = rx_head;                  // discard pending input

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

DriveWire is a request/response protocol over a byte stream, and normally this
card is a dumb pipe for it: the 8080 talks, the PC answers, nothing here looks
at the bytes. Mounting a ROM image is the one case where that is not enough.

A disk image is served on demand - the 8080 asks for a sector when it wants
one, and the pipe carries that fine. A ROM module is not: its content has to
be present in the card BEFORE the 8080 reads it, because the 8080 reads it as
memory, not as a device. There is no request to forward.

So the card watches the stream for the mount command, and when it sees one it
stops being a pipe for a moment and becomes a DriveWire CLIENT itself, pulling
the image down block by block on the same connection. This mirrors BeckerPort
in the PMD 85 emulator, which does exactly this against a TCP socket.

Strictly this does not belong in a port proxy - it is ROM management wearing a
proxy's clothes. It lives here because the mount command is only visible here.

--------------------------------------------------------------------------
WHAT THE 8080 SEES

Nothing, except that its mount reply takes a while.

While the loader runs, core 0 stops servicing the rings. rx stays empty, so
the status port reports no data and the 8080 spins in whatever read loop it
was already in. Its writes keep landing in tx_buf, untouched, and are sent on
when the loader finishes - so the command it was in the middle of completes
normally. That is the same trick the emulator plays with _tmp_buffer, except
that here the ring IS the temporary buffer and nothing has to be copied.

Core 1 is not involved at all. It keeps serving the bus throughout.

--------------------------------------------------------------------------
THE CONVERSATION

Per block, mirroring the emulator:

    -> 'R'+128, drive, sector>>16, sector>>8, sector      5 bytes
    <- one block of ROMLOAD_BLOCK bytes
    -> checksum, 16-bit big-endian, sum of those bytes    2 bytes
    <- return code                                        1 byte

RC 0 means the block is good; ask for the next one. RC 211 is DriveWire's
E_EOF and ends the transfer normally. Anything else is an error.

In practice a 32KB image is one block, and the second request returns EOF -
which is what the server log shows: SECTOR 0 read, SECTOR 1 answers EOF.

=========================================================================== */

#define DW_READ     ('R' + 128)     // OP_READEX
#define DW_OK       0
#define DW_EOF      211             // E_EOF

// How long to wait for the server before giving up and going back to being a
// pipe. Generous: the server may be fetching over SMB, as the logs show.
#define DW_TIMEOUT_MS   5000

/*
The mount-command sniffer.

It matches this exchange, which is the Fuji SET DEVICE / MOUNT IMAGE sequence
the emulator's BeckerMonitor keys on:

    OUT E2   OUT 00   IN 01   OUT E2   OUT F8   OUT 03   OUT <any>

Two directions, so the matcher has to see both streams. A byte in the wrong
direction resets the match, as does a wrong value - the emulator's monitor
does the same, and it means a partial match costs nothing.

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

// ---- blocking helpers, used only while the loader has the connection ------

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
Pull the image down and publish it. Returns the number of bytes loaded, or 0
if nothing usable arrived - in which case the old image is left alone, which
matters: a failed load must not blank a module the 8080 is running from.
*/
static uint32_t rom_load(void) {
    uint32_t total = 0;

    for (uint32_t blk = 0; ; blk++) {

        uint8_t cmd[5] = { DW_READ, ROMLOAD_DRIVE,
                           (uint8_t)(blk >> 16), (uint8_t)(blk >> 8), (uint8_t)blk };
        if (!dw_send(cmd, sizeof(cmd))) {
            return 0;
        }

        /*
        Every transaction has to be finished once it has been started.

        The server cannot tell us the outcome early. Past the end of the image
        it still sends a full block - padding - and it still waits for the
        checksum, because the return code is the LAST thing in the exchange
        and there is nowhere earlier to put it. From the card's side the
        padding block and a real one are indistinguishable until the RC
        arrives, which is the whole reason the RC exists.

        So: receive, checksum, read the RC, and only then decide what the
        block was. Walking away after sending a request leaves the server
        writing into a port nobody is draining until its own write timeout,
        and every later exchange is off by one block - on the server that
        looks like "TTY write() TIMEOUT" right after an OP_READ.

        This is why the block is received into a scratch buffer rather than
        straight into the image: on EOF the bytes just landed are padding and
        get dropped. The emulator does the same thing, reading into
        _blk_buffer and appending to _rom_data only on RC 0.
        */
        if (!dw_recv(blk_buf, ROMLOAD_BLOCK)) {
            LOG("  timed out receiving block %u\n", (unsigned)blk);
            return 0;
        }

        uint16_t sum = 0;
        for (uint32_t i = 0; i < ROMLOAD_BLOCK; i++) {
            sum += blk_buf[i];
        }
        uint8_t csum[2] = { (uint8_t)(sum >> 8), (uint8_t)sum };   // big-endian
        if (!dw_send(csum, sizeof(csum))) {
            return 0;
        }

        uint8_t rc;
        if (!dw_recv(&rc, 1)) {
            LOG("  timed out waiting for RC on block %u\n", (unsigned)blk);
            return 0;
        }

        if (rc == DW_EOF) {
            break;                      // that block was padding; image ends
        }
        if (rc != DW_OK) {
            LOG("  server returned RC %u on block %u\n", (unsigned)rc, (unsigned)blk);
            return 0;
        }

        /*
        A real block, and it has to fit whole.

        An image too big for the buffer is ABANDONED, not truncated: booting a
        partially loaded image means running code whose second half is missing,
        which fails in ways that look like a hardware fault rather than a
        missing file. Returning 0 here leaves whatever is currently live
        untouched, so the machine keeps a module it can actually boot.

        The transaction that just completed was closed properly, so the server
        is in a clean state and the next mount still works.
        */
        if (total + ROMLOAD_BLOCK > sizeof(loaded_rom)) {
            LOG("  image is larger than %u bytes - not loading it\n",
                (unsigned)sizeof(loaded_rom));
            return 0;
        }

        for (uint32_t i = 0; i < ROMLOAD_BLOCK; i++) {
            loaded_rom[total + i] = blk_buf[i];
        }
        total += ROMLOAD_BLOCK;
    }

    if (total == 0) {
        return 0;
    }

    // Publish. Length down first - see the comment on loaded_rom.
    rom_len  = 0;
    __dmb();
    rom_base = loaded_rom;
    __dmb();
    rom_len  = total;

    return total;
}

int main(void) {
    set_sys_clock_khz(200000, false);

    builtin_len = pmd_rom_size;
    rom_base    = pmd_rom;
    rom_len     = builtin_len;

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

#if ROMLOAD_VERBOSE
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
#if ROMLOAD_VERBOSE
        if (connected && !was_connected) {
            banner();
        }
#endif
        was_connected = connected;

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

                /*
                Sniff before forwarding. The mount command has to reach the
                server either way - the server does its own half of the mount,
                and the image request that follows depends on it - so this
                only watches; it never swallows a byte.
                */
                for (uint32_t i = 0; i < run; i++) {
                    if (mount_sniff(tx_buf[off + i], false)) {
                        mount_at = off + i + 1;
                    }
                }

                fwrite(&tx_buf[off], 1, run, stdout);
                fflush(stdout);
                tx_tail += run;

                /*
                Load only once the mount command has actually gone out, and
                only if it was the last thing in the run - otherwise bytes the
                8080 sent after it would be stranded behind the loader's own
                traffic on the wire.
                */
                if (mount_at) {
                    bool trailing = (mount_at == off + run);
                    mount_at = 0;
                    if (trailing) {
                        LOG("  mount seen - loading ROM image\n");
                        uint32_t n = rom_load();
                        if (n) {
                            LOG("  loaded %u bytes\n", (unsigned)n);
                        } else {
                            LOG("  load failed - keeping the current image\n");
                        }
                    }
                }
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
                mount_sniff((uint8_t)c, true);
                rx_buf[rx_head & RING_MASK] = (uint8_t)c;
                rx_head++;
            }
        }

#if ROMLOAD_VERBOSE
        if (time_reached(next)) {
            next = make_timeout_time_ms(1000);
            LOG("ROMLOAD usb %s  in=%u out=%u  rx %u/%u tx %u/%u\n",
                connected ? "up" : "down",
                (unsigned)n_in, (unsigned)n_out,
                (unsigned)RX_USED(), RING_SIZE,
                (unsigned)TX_USED(), RING_SIZE);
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
            uint32_t io_now = n_in + n_out;
            if (io_now != io_seen) {
                io_seen = io_now;
                led_off = make_timeout_time_ms(LED_HOLD_MS);
            }
            gpio_put(led, !time_reached(led_off));
        }
    }
}
